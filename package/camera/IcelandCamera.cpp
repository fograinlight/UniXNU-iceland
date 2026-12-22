/*
 * iceland w4-camera, boot-arg icecam=5: the Pad's camera stream as an IOKit service for a userspace CoreMediaIO
 * extension.
 *
 * The capture is bsd/dev/IcelandCameraHw.c (IcelandCameraSvc.h, its iceland_camera_* calls): it
 * owns the sensor, the rails, the stream's thread and the ring's order. This file is the shell over it, built as
 * IcelandThermal.cpp and AGXAccelerator.cpp build one in this tree: IcelandCamera is an IOService named
 * "IcelandCamera" with "IcelandCameraABI" = 1 and "IOUserClientClass" = "IcelandCameraUserClient" (so
 * IOService::newUserClient makes the client; no personality, this is a monolithic kernel); IcelandCameraUserClient is
 * an IOUserClient with five scalar-only selectors (0 start, 1 stop, 2 wait for a frame, 3 info, 4 a note for the kernel
 * log) and a read-only mapping of the frame buffers in clientMemoryForType(0).
 * The frame buffers are this file's: one physically contiguous IOBufferMemoryDescriptor (the write master's SMMU window
 * maps it as one range), because memory of the kernel object, which kmem_alloc_contig(KMA_KOBJECT) gives, is refused
 * when a task asks to map it (vm_map.c, _vm_map_remap_check_not_kernel).
 * The extension runs sandboxed as its own user, so any task may open the client: no privilege or entitlement check.
 * The stream is shared and the C side counts its users: a client that called start and has not called stop since asks
 * for one stop when it closes, dies or is freed, so two streaming clients keep the stream up until both are gone.
 * Every line this service logs is the C side's ("icecam: svc: ...").
 */
#if defined(XNU_TARGET_OS_OSX)
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <libkern/OSAtomic.h>
#include <kern/task.h>
#include <libkern/c++/OSMetaClass.h>
#include <mach/kmod.h>

extern kmod_info_t g_kernel_kmod_info;

extern "C" {
void iceland_camera_service_static_init(void) __asm__("__GLOBAL__sub_I_IcelandCamera.cpp");
int iceland_camera_start(void);
void iceland_camera_stop(void);
int iceland_camera_wait(uint32_t last_seq, uint32_t timeout_ms, uint64_t out[8]);
void iceland_camera_info(uint64_t out[8]);
void iceland_camera_note(int pid, uint64_t kind, uint64_t a, uint64_t b);
int iceland_camera_publish(vm_size_t bytes, vm_offset_t *va);
}

namespace {
constexpr uint32_t kABI = 1;
constexpr uint32_t kBufType = 0;                /* clientMemoryForType: the whole frame buffer range */
constexpr uint32_t kMaxWaitMs = 2000;           /* the longest a caller's wait may block the external method */
enum { kSelStart, kSelStop, kSelWait, kSelInfo, kSelNote, kSelCount };
IOBufferMemoryDescriptor *gBuffers;             /* made once at the publication, never freed */
}

class IcelandCamera : public IOService
{
	OSDeclareDefaultStructors(IcelandCamera)

public:
	bool start(IOService *provider) override;
};

OSDefineMetaClassAndStructors(IcelandCamera, IOService)

bool
IcelandCamera::start(IOService *provider)
{
	if (!IOService::start(provider)) {
		return false;
	}
	setName("IcelandCamera");
	setProperty("IOUserClientClass", "IcelandCameraUserClient");
	setProperty("IcelandCameraABI", (unsigned long long)kABI, 32);
	/* kit2-cam: the extension's picture words, read from its service (the extension has no boot-args of its own):
	 * icecam_awb (1: grey-world white balance, 0: the fixed daylight gains) and icecam_fmt (1: the 420v formats beside
	 * BGRA, 0: BGRA 816x612 only). Absent on older kernels: the extension then uses its own defaults. */
	{
		uint32_t awb = 1, fmt = 1;

		(void)PE_parse_boot_argn("icecam_awb", &awb, sizeof(awb));
		(void)PE_parse_boot_argn("icecam_fmt", &fmt, sizeof(fmt));
		setProperty("IcelandCameraAWB", (unsigned long long)awb, 32);
		setProperty("IcelandCameraFormats", (unsigned long long)fmt, 32);
	}
	registerService();              /* the client's IOServiceNameMatching("IcelandCamera") must find it */
	return true;
}

class IcelandCameraUserClient : public IOUserClient
{
	OSDeclareDefaultStructors(IcelandCameraUserClient)

	int pid_;                       /* the opening task's, for the log (the task itself may be gone by the last use) */
	SInt32 streaming_;              /* 1 from a successful selector 0 until this client has asked for its stop */

	/* the swap makes the stop "once per client" even when close, death and free all arrive; why: 0 its stop call, 1 its close, 2 a termination, 3 its release (said in the log: which of them ended a stream) */
	void
	releaseStream(unsigned why)
	{
		if (OSCompareAndSwap(1, 0, &streaming_)) {
			iceland_camera_note(pid_, ~1ull, why, 0);
			iceland_camera_stop();
		}
	}
	static IOReturn
	sStart(OSObject *target, void *, IOExternalMethodArguments *args)
	{
		IcelandCameraUserClient *uc = OSDynamicCast(IcelandCameraUserClient, target);

		if (uc == nullptr) {
			return kIOReturnBadArgument;
		}
		/* a client streams once: a second start of the same client is answered from the first */
		if (!OSCompareAndSwap(0, 1, &uc->streaming_)) {
			args->scalarOutput[0] = 0;
			return kIOReturnSuccess;
		}
		const int error = iceland_camera_start();

		if (error != 0) {
			(void)OSCompareAndSwap(1, 0, &uc->streaming_);
		}
		args->scalarOutput[0] = (uint64_t)(uint32_t)error;
		return kIOReturnSuccess;        /* the C result is the answer, not an IOReturn */
	}
	static IOReturn
	sStop(OSObject *target, void *, IOExternalMethodArguments *)
	{
		IcelandCameraUserClient *uc = OSDynamicCast(IcelandCameraUserClient, target);

		if (uc != nullptr) {
			uc->releaseStream(0);
		}
		return kIOReturnSuccess;
	}
	static IOReturn
	sWait(OSObject *, void *, IOExternalMethodArguments *args)
	{
		uint64_t out[8] = {};
		uint32_t timeout = (uint32_t)args->scalarInput[1];

		if (timeout > kMaxWaitMs) {
			timeout = kMaxWaitMs;
		}
		const int result = iceland_camera_wait((uint32_t)args->scalarInput[0], timeout, out);
		for (unsigned i = 0; i < 8; i++) {
			args->scalarOutput[i] = out[i];
		}
		return result == 0 ? kIOReturnSuccess : result == 1 ? kIOReturnTimeout : kIOReturnNotReady;
	}
	static IOReturn
	sInfo(OSObject *, void *, IOExternalMethodArguments *args)
	{
		uint64_t out[8] = {};
		iceland_camera_info(out);
		for (unsigned i = 0; i < 8; i++) {
			args->scalarOutput[i] = out[i];
		}
		return kIOReturnSuccess;
	}
	static IOReturn
	sNote(OSObject *target, void *, IOExternalMethodArguments *args)
	{
		IcelandCameraUserClient *uc = OSDynamicCast(IcelandCameraUserClient, target);

		/* kinds are small numbers: ~0, the open's own, cannot be asked for from outside */
		if (uc != nullptr && args->scalarInput[0] < 64) {
			iceland_camera_note(uc->pid_, args->scalarInput[0], args->scalarInput[1], args->scalarInput[2]);
		}
		return kIOReturnSuccess;
	}

public:
	bool initWithTask(task_t owningTask, void *securityID, UInt32 type) override;
	bool start(IOService *provider) override;
	void stop(IOService *provider) override;
	void free(void) override;
	IOReturn clientClose(void) override;
	IOReturn clientMemoryForType(UInt32 type, IOOptionBits *options, IOMemoryDescriptor **memory) override;
	IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args, IOExternalMethodDispatch *dispatch,
	    OSObject *target, void *reference) override;
};

OSDefineMetaClassAndStructors(IcelandCameraUserClient, IOUserClient)

bool
IcelandCameraUserClient::initWithTask(task_t owningTask, void *securityID, UInt32 type)
{
	/* before the base init: free() may run on an object whose init then fails */
	pid_ = owningTask != nullptr ? task_pid(owningTask) : -1;
	streaming_ = 0;
	return IOUserClient::initWithTask(owningTask, securityID, type);
}

bool
IcelandCameraUserClient::start(IOService *provider)
{
	if (OSDynamicCast(IcelandCamera, provider) == nullptr || !IOUserClient::start(provider)) {
		return false;
	}
	iceland_camera_note(pid_, ~0ull, 0, 0);       /* "client pid N opened" */
	return true;
}

void
IcelandCameraUserClient::stop(IOService *provider)
{
	releaseStream(2);               /* a termination without a close gives the stream back here */
	IOUserClient::stop(provider);
}

void
IcelandCameraUserClient::free(void)
{
	releaseStream(3);               /* released without a close ever arriving */
	IOUserClient::free();
}

IOReturn
IcelandCameraUserClient::clientClose(void)
{
	releaseStream(1);
	if (getProvider() != nullptr) {
		terminate();            /* as AGXDeviceUserClient::clientClose; stop() then finds nothing left to stop */
	}
	return kIOReturnSuccess;
}

/* type 0: all frame buffers, mapped read-only (the client never writes a frame) */
IOReturn
IcelandCameraUserClient::clientMemoryForType(UInt32 type, IOOptionBits *options, IOMemoryDescriptor **memory)
{
	if (memory == nullptr || options == nullptr) {
		return kIOReturnBadArgument;
	}
	*memory = nullptr;
	if (type != kBufType || gBuffers == nullptr) {
		return kIOReturnBadArgument;
	}
	gBuffers->retain();             /* the caller releases the descriptor it is handed */
	*memory = gBuffers;
	*options = kIOMapReadOnly;
	return kIOReturnSuccess;
}

IOReturn
IcelandCameraUserClient::externalMethod(uint32_t selector, IOExternalMethodArguments *args, IOExternalMethodDispatch *,
    OSObject *, void *)
{
	/* the scalar counts (and no structures) IOUserClient::externalMethod checks before calling a handler */
	static const IOExternalMethodDispatch methods[kSelCount] = {
		{&IcelandCameraUserClient::sStart, 0, 0, 1, 0},
		{&IcelandCameraUserClient::sStop, 0, 0, 0, 0},
		{&IcelandCameraUserClient::sWait, 2, 0, 8, 0},
		{&IcelandCameraUserClient::sInfo, 0, 0, 8, 0},
		{&IcelandCameraUserClient::sNote, 3, 0, 0, 0},
	};

	if (selector >= kSelCount) {
		return kIOReturnUnsupported;
	}
	return IOUserClient::externalMethod(selector, args, const_cast<IOExternalMethodDispatch *>(&methods[selector]), this, nullptr);
}

/*
 * From the camera's thread (IcelandCameraSvc.h) when boot-arg icecam >= 5: the frame buffers, then the service.
 * 0 = published and *va is the buffers' kernel address; 1 = no platform expert yet, ask again; < 0 = failed for good.
 */
extern "C" int
iceland_camera_publish(vm_size_t bytes, vm_offset_t *va)
{
	IOService *platform = IOService::getPlatform();

	if (platform == nullptr) {
		return 1;
	}
	if (gBuffers == nullptr) {
		/* one physical range, page aligned, anywhere: the SMMU window names it by its own address */
		gBuffers = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task,
		    static_cast<IOOptionBits>(kIODirectionInOut) | kIOMemoryPhysicallyContiguous | kIOMemoryKernelUserShared, bytes, ~0ULL);
		if (gBuffers == nullptr) {
			return -1;
		}
		bzero(gBuffers->getBytesNoCopy(), bytes);
	}
	static volatile SInt32 gMetaRegistered = 0;
	if (OSCompareAndSwap(0, 1, &gMetaRegistered)) {
		void *modHandle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
		if (modHandle) {
			iceland_camera_service_static_init();
			(void)OSMetaClass::postModLoad(modHandle);
		}
	}
	IcelandCamera *service = OSTypeAlloc(IcelandCamera);

	if (service == nullptr || !service->init()) {
		OSSafeReleaseNULL(service);
		return -2;
	}
	if (!service->attach(platform)) {
		service->release();
		return -3;
	}
	if (!service->start(platform)) {        /* start() sets the properties and registers it */
		service->detach(platform);
		service->release();
		return -4;
	}
	service->release();                     /* the platform's attachment keeps it */
	*va = (vm_offset_t)gBuffers->getBytesNoCopy();
	return 0;
}
#endif /* XNU_TARGET_OS_OSX */
