// SPDX-License-Identifier: BSD-2-Clause-Patent
// OnePlus Pad 3 Pro (OPD2513 / iceland) macOS 27.3 GOP Legacy Display, AppleKeyStore & SoftwareAES Probe.
// Adapted cleanly from UniXNU-sheng/package/LegacyDisplayProbe.cpp for OPD2513 (3392x2400 @ 13.2", 315 DPI).
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOUserClient.h>
#include <libkern/c++/OSMetaClass.h>
#include <libkern/c++/OSSerialize.h>
#include <libkern/c++/OSData.h>
#include <kern/task.h>
#include <kern/thread.h>
#include <sys/proc.h>
#include <pexpert/pexpert.h>
#include <mach/kmod.h>
#include <machine/machine_routines.h>

extern "C" kmod_info_t g_kernel_kmod_info;
extern "C" void iceland_power_log(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
extern "C" void iceland_backlight_display_power(bool on) __attribute__((weak_import));
extern "C" void native_legacy_display_static_init(void) __asm__("__GLOBAL__sub_I_NativeLegacyDisplay.cpp");
extern "C" IOService *native_legacy_display_allocate(void);
extern "C" void native_gop_presenter_static_init(void) __asm__("__GLOBAL__sub_I_NativeGOPPresenter.cpp");
extern "C" IOService *native_gop_presenter_create(void);
extern "C" bool native_gop_gpu_offer(IOService *, void *display, IOMemoryDescriptor *, uint64_t stride, uint32_t width, uint32_t height, uint32_t format);
extern "C" void native_gop_presenter_set_source(IOService *presenter, IOService *nub);
extern "C" void iceland_dp_init(void) __attribute__((weak_import));

static IOService *pendingLegacyDisplay;
static IOService *activeGOPPresenter, *activeGOPNub;
static IOService *gpuHandoffPresenter;
static IOService *activeLegacyDisplay;
static IOService *activeDpOutDisplay, *activeDpOutNub;
static IOMemoryMap *diagnosticAnchorMapping;
extern "C" int boot_progress_pulse_anchor(uintptr_t, uint64_t, unsigned, unsigned, unsigned) __attribute__((weak_import));

static IORegistryEntry *unitScaleChosen;
static bool unitScaleAdded, unitRotationAdded;

static void finishUnitScalePolicy(bool keep) {
    if (unitScaleChosen && !keep) {
        if (unitScaleAdded) unitScaleChosen->removeProperty("display-scale");
        if (unitRotationAdded) unitScaleChosen->removeProperty("display-rotation");
    }
    OSSafeReleaseNULL(unitScaleChosen);
    unitScaleAdded = false;
    unitRotationAdded = false;
}

static bool publishOrMatchWord(IORegistryEntry *entry, const char *key, uint32_t value, bool &added) {
    OSObject *previous = entry->getProperty(key);
    if (previous) {
        OSData *data = OSDynamicCast(OSData, previous);
        uint32_t word = 0;
        if (!data || data->getLength() != sizeof(word)) return false;
        memcpy(&word, data->getBytesNoCopy(), sizeof(word));
        return word == value;
    }
    OSData *data = OSData::withBytes(&value, sizeof(value));
    bool result = data && entry->setProperty(key, data);
    OSSafeReleaseNULL(data);
    added = result;
    return result;
}

extern "C" {
volatile uint32_t native_legacy_gpu_fallbacks, native_legacy_gpu_last_status;
volatile uint32_t native_legacy_stage;
volatile int native_legacy_meta_status = -1;
volatile uint32_t native_legacy_init_result, native_legacy_start_result, native_legacy_probe_match;
volatile uint32_t native_legacy_parent_match, native_legacy_object_size, native_legacy_released;
volatile uint64_t native_legacy_object, native_legacy_nub, native_legacy_workloop;
volatile uint32_t native_legacy_guard_slot;
volatile uint64_t native_legacy_guard_object, native_legacy_guard_caller;
volatile int native_legacy_surface_status = -1;
volatile uint32_t native_legacy_surface_found;
volatile uint64_t native_legacy_video_base, native_legacy_video_bytes;
volatile uint64_t native_legacy_gop_map, native_legacy_gop_virtual, native_legacy_gop_physical, native_legacy_gop_bytes;
volatile uint32_t native_legacy_gop_width, native_legacy_gop_height;
volatile uint32_t native_legacy_registration_calls, native_legacy_properties_length;
volatile uint32_t native_legacy_dt_attached;
volatile int native_legacy_unit_scale_status = -1;
volatile uint32_t native_legacy_unit_scale_calls, native_legacy_chosen_scale, native_legacy_chosen_rotation;
volatile uint32_t native_legacy_pm_stage, native_legacy_pm_calls, native_legacy_pm_callbacks, native_legacy_pm_ordinal;
volatile int native_legacy_pm_status = -1;
volatile uint32_t native_legacy_swap_validation_calls, native_legacy_swap_validation_result, native_legacy_swap_validation_reason;
volatile uint64_t native_legacy_swap_request, native_legacy_swap_surface;
volatile uint32_t native_legacy_transfer_calls;
volatile int native_legacy_transfer_status = -1;
volatile uint64_t native_legacy_transfer_bytes, native_legacy_transfer_request;
volatile uint32_t native_legacy_retirement_calls, native_legacy_retired_generation, native_legacy_presented_generation, native_legacy_retired_frames;
volatile uint64_t native_legacy_retired_current, native_legacy_retired_pending;
char native_legacy_properties[4096];
volatile uint32_t native_legacy_client_calls, native_legacy_client_type;
volatile int native_legacy_client_pid, native_legacy_client_status = -1;
volatile uint64_t native_legacy_client_task, native_legacy_client_object;
char native_legacy_client_class[64];

extern kern_return_t OSKextLoadKextWithIdentifier(const char *);
extern int boot_progress_prepare_scanout(void) __attribute__((weak_import));
extern void boot_progress_cancel_scanout(void) __attribute__((weak_import));
extern void boot_progress_stage(const char *) __attribute__((weak_import));

volatile uint32_t native_legacy_prepare_calls, native_legacy_prepare_reason, native_legacy_prepare_attempts;
volatile uint32_t native_legacy_prepare_failures, native_legacy_prepare_retried, native_legacy_prepare_max_attempts;
volatile uint64_t native_legacy_prepare_wait_us;

static uint64_t probeNowUs(void) {
    uint64_t ns;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns / 1000;
}

bool native_legacy_prepare_scanout(void) {
    native_legacy_prepare_calls = native_legacy_prepare_calls + 1;
    native_legacy_prepare_reason = 0;
    native_legacy_prepare_attempts = 0;
    if (!boot_progress_prepare_scanout) return true;
    if (ml_at_interrupt_context()) { native_legacy_prepare_reason = 1; return false; }
    if (!ml_get_interrupts_enabled()) { native_legacy_prepare_reason = 2; return false; }
    const uint64_t began = probeNowUs();
    for (unsigned attempt = 0; attempt < 100; ++attempt) {
        native_legacy_prepare_attempts = attempt + 1;
        if (boot_progress_prepare_scanout()) {
            if (attempt) {
                native_legacy_prepare_retried = native_legacy_prepare_retried + 1;
                native_legacy_prepare_wait_us = native_legacy_prepare_wait_us + (probeNowUs() - began);
                if (attempt + 1 > native_legacy_prepare_max_attempts) native_legacy_prepare_max_attempts = attempt + 1;
            }
            return true;
        }
        IOSleep(1);
    }
    native_legacy_prepare_failures = native_legacy_prepare_failures + 1;
    native_legacy_prepare_wait_us = native_legacy_prepare_wait_us + (probeNowUs() - began);
    native_legacy_prepare_reason = 3;
    if (boot_progress_cancel_scanout) boot_progress_cancel_scanout();
    return false;
}

__attribute__((noinline)) void native_legacy_display_checkpoint(void) {
    __asm__ volatile("" ::: "memory");
    if (native_legacy_stage == 10) {
        IOLog("iceland-fb: NativeLegacyDisplay published (%ux%u @ 0x%llx, bytes=%llu, scale=%u)\n",
              native_legacy_gop_width, native_legacy_gop_height,
              (unsigned long long)native_legacy_gop_physical,
              (unsigned long long)native_legacy_gop_bytes,
              native_legacy_chosen_scale);
        return;
    }
    IOLog("iceland-fb: NativeLegacyDisplay NOT published: stage %u meta %d init %u surface %d/%u probe %u start %u dt %u scale %d\n",
          native_legacy_stage, native_legacy_meta_status, native_legacy_init_result, native_legacy_surface_status,
          native_legacy_surface_found, native_legacy_probe_match, native_legacy_start_result, native_legacy_dt_attached,
          native_legacy_unit_scale_status);
}

__attribute__((noinline)) void native_legacy_gop_mapping_checkpoint(void) { __asm__ volatile("" ::: "memory"); }
__attribute__((noinline)) void native_legacy_client_checkpoint(void) { __asm__ volatile("" ::: "memory"); }

void native_legacy_pm_observed(unsigned stage, IOReturn status, unsigned long ordinal) {
    native_legacy_pm_stage = stage;
    native_legacy_pm_status = status;
    native_legacy_pm_ordinal = (uint32_t)ordinal;
    native_legacy_pm_calls = native_legacy_pm_calls + 1;
    if (stage == 3) {
        native_legacy_pm_callbacks = native_legacy_pm_callbacks + 1;
        if (status == kIOReturnSuccess && iceland_backlight_display_power) {
            iceland_backlight_display_power(ordinal != 0);
        }
    }
}

__attribute__((noinline)) void native_legacy_swap_validation_checkpoint(bool, unsigned, const void *, const void *) {
    __asm__ volatile("" ::: "memory");
}

volatile uint32_t native_legacy_swap_accepted_count, native_legacy_swap_rejected_count, native_legacy_rej_reason;
volatile uint64_t native_legacy_rej_surfaces[4];
volatile uint32_t native_legacy_rej_state[3], native_legacy_rej_options[3], native_legacy_rej_size[2], native_legacy_rej_rects[2][4];
char native_legacy_rej_class[32];
volatile uint64_t native_legacy_rej_surface[7];

void native_legacy_surface_rejected(uint64_t width, uint64_t height, uint32_t format, uint32_t planes,
                                    uint64_t stride, uint64_t allocation, uint64_t bytes) {
    native_legacy_rej_surface[0] = width;
    native_legacy_rej_surface[1] = height;
    native_legacy_rej_surface[2] = format;
    native_legacy_rej_surface[3] = planes;
    native_legacy_rej_surface[4] = stride;
    native_legacy_rej_surface[5] = allocation;
    native_legacy_rej_surface[6] = bytes;
}

extern "C" const unsigned native_legacy_request_layout[6] __attribute__((weak_import));

static void recordRejectedSwap(unsigned reason, const void *request, const void *surface) {
    const unsigned char *bytes = reinterpret_cast<const unsigned char *>(request);
    if (!bytes) return;
    static const unsigned ios17[6] = {17, 81, 792, 804, 816, 2624};
    const unsigned *layout = &native_legacy_request_layout ? native_legacy_request_layout : ios17;
    native_legacy_rej_reason = reason;
    uint64_t surfaces[4] = {};
    memcpy(surfaces, bytes + layout[5], sizeof(surfaces));
    for (unsigned i = 0; i < 4; ++i) native_legacy_rej_surfaces[i] = surfaces[i];
    for (unsigned i = 0; i < 3; ++i) {
        uint32_t a = 0, b = 0;
        memcpy(&a, bytes + layout[2] + 4 * i, 4);
        memcpy(&b, bytes + layout[3] + 4 * i, 4);
        native_legacy_rej_state[i] = a;
        native_legacy_rej_options[i] = b;
    }
    uint32_t w = 0, h = 0;
    memcpy(&w, bytes + layout[4], 4);
    memcpy(&h, bytes + layout[4] + 4, 4);
    native_legacy_rej_size[0] = w;
    native_legacy_rej_size[1] = h;
    const unsigned rectOffsets[2] = {layout[0], layout[1]};
    for (unsigned r = 0; r < 2; ++r) {
        uint32_t rect[4] = {};
        memcpy(rect, bytes + rectOffsets[r], sizeof(rect));
        for (unsigned i = 0; i < 4; ++i) native_legacy_rej_rects[r][i] = rect[i];
    }
    char name[32] = {};
    if (surface) {
        const OSObject *object = reinterpret_cast<const OSObject *>(surface);
        const OSMetaClass *meta = object->getMetaClass();
        const char *cls = meta ? meta->getClassName() : nullptr;
        if (cls) strlcpy(name, cls, sizeof(name));
    }
    memcpy(native_legacy_rej_class, name, sizeof(name));
}

#define NATIVE_LEGACY_FRAMES 32
volatile uint32_t native_legacy_frame_count;
volatile uint32_t native_legacy_frame_kind[NATIVE_LEGACY_FRAMES];
volatile uint32_t native_legacy_frame_time[NATIVE_LEGACY_FRAMES];
volatile uint64_t native_legacy_frame_stats[NATIVE_LEGACY_FRAMES][5];
static uint64_t frameEpoch;

void native_legacy_frame_observed(unsigned kind, uint64_t count, uint64_t minx, uint64_t miny, uint64_t maxx, uint64_t maxy) {
    uint32_t n = native_legacy_frame_count;
    uint64_t now, frequency;
    __asm__ volatile("isb\n\tmrs %0, cntpct_el0" : "=r"(now));
    __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(frequency));
    if (!frameEpoch) frameEpoch = now;
    if (n < NATIVE_LEGACY_FRAMES) {
        native_legacy_frame_kind[n] = kind;
        native_legacy_frame_time[n] = frequency ? (uint32_t)((now - frameEpoch) / frequency) : 0;
        native_legacy_frame_stats[n][0] = count;
        native_legacy_frame_stats[n][1] = minx;
        native_legacy_frame_stats[n][2] = miny;
        native_legacy_frame_stats[n][3] = maxx;
        native_legacy_frame_stats[n][4] = maxy;
    }
    native_legacy_frame_count = n + 1;
    if (n < NATIVE_LEGACY_FRAMES || (n % 30 == 0)) {
        printf("iceland-fb: frame %u kind %u: %llu lit pixels in (%llu,%llu)-(%llu,%llu)\n",
               n, kind, (unsigned long long)count,
               (unsigned long long)minx, (unsigned long long)miny,
               (unsigned long long)maxx, (unsigned long long)maxy);
    }
}

volatile uint32_t native_legacy_frame_colors[8][4];
volatile uint64_t native_legacy_frame_color_counts[8][4], native_legacy_frame_color_other[8];

void native_legacy_frame_colors_observed(const uint32_t *colors, const uint64_t *counts, uint64_t other) {
    uint32_t n = native_legacy_frame_count;
    if (!n || n > 8) return;
    n -= 1;
    for (unsigned i = 0; i < 4; ++i) {
        native_legacy_frame_colors[n][i] = colors[i];
        native_legacy_frame_color_counts[n][i] = counts[i];
    }
    native_legacy_frame_color_other[n] = other;
}

struct SwapEvent { uint64_t submitted, offered, done; uint32_t number; };
static SwapEvent swapEvents[64];
static uint32_t swapEventCount;

void native_legacy_swap_stage(unsigned stage) {
    const uint64_t now = probeNowUs();
    uint32_t total = swapEventCount;
    if (stage == 0) {
        SwapEvent &e = swapEvents[total % 64];
        e = {now, 0, 0, total + 1};
        swapEventCount = total + 1;
        return;
    }
    uint32_t first = total > 64 ? total - 64 : 0;
    for (uint32_t i = first; i < total; ++i) {
        SwapEvent &e = swapEvents[i % 64];
        if (stage == 1 && !e.offered && !e.done) { e.offered = now; return; }
        if (stage == 2 && !e.done) { e.done = now; if (!e.offered) e.offered = now; return; }
    }
}

static volatile uint64_t vsyncEvents[6];
static volatile unsigned vsyncHz;
uint64_t *native_legacy_vsync_ring;
volatile uint32_t native_legacy_vsync_count;

void native_legacy_vsync_observed(unsigned event, unsigned hz) {
    if (event < 6) vsyncEvents[event] = vsyncEvents[event] + 1;
    vsyncHz = hz;
    if (uint64_t *ring = native_legacy_vsync_ring) {
        const uint32_t n = __atomic_fetch_add(&native_legacy_vsync_count, 1u, __ATOMIC_RELAXED);
        ring[n & 65535] = (mach_absolute_time() << 3) | (event & 7);
    }
}

void native_legacy_swap_validation_observed(bool accepted, unsigned reason, const void *request, const void *surface) {
    if (accepted) {
        native_legacy_swap_stage(0);
        native_legacy_swap_accepted_count = native_legacy_swap_accepted_count + 1;
        if (native_legacy_swap_accepted_count <= 8) {
            printf("iceland-fb: swap ACCEPTED #%u reason=%u req=%p surf=%p\n",
                   (unsigned)native_legacy_swap_accepted_count, reason, request, surface);
        }
    } else {
        native_legacy_swap_rejected_count = native_legacy_swap_rejected_count + 1;
        recordRejectedSwap(reason, request, surface);
        if (native_legacy_swap_rejected_count <= 8) {
            char rline[384];
            snprintf(rline, sizeof rline,
                     "iceland-fb: swap REJECTED #%u reason=%u class=%s size=%ux%u st=(%x,%x,%x) opt=(%x,%x,%x) s=(%llx,%llx,%llx,%llx) r0=(%u,%u,%u,%u) r1=(%u,%u,%u,%u) surf=%llux%llu fmt=0x%x pl=%llu stride=%llu alloc=%llu len=%llu\n",
                     (unsigned)native_legacy_swap_rejected_count, reason, native_legacy_rej_class,
                     native_legacy_rej_size[0], native_legacy_rej_size[1],
                     native_legacy_rej_state[0], native_legacy_rej_state[1], native_legacy_rej_state[2],
                     native_legacy_rej_options[0], native_legacy_rej_options[1], native_legacy_rej_options[2],
                     (unsigned long long)native_legacy_rej_surfaces[0], (unsigned long long)native_legacy_rej_surfaces[1],
                     (unsigned long long)native_legacy_rej_surfaces[2], (unsigned long long)native_legacy_rej_surfaces[3],
                     native_legacy_rej_rects[0][0], native_legacy_rej_rects[0][1], native_legacy_rej_rects[0][2], native_legacy_rej_rects[0][3],
                     native_legacy_rej_rects[1][0], native_legacy_rej_rects[1][1], native_legacy_rej_rects[1][2], native_legacy_rej_rects[1][3],
                     (unsigned long long)native_legacy_rej_surface[0], (unsigned long long)native_legacy_rej_surface[1],
                     (unsigned)native_legacy_rej_surface[2], (unsigned long long)native_legacy_rej_surface[3],
                     (unsigned long long)native_legacy_rej_surface[4], (unsigned long long)native_legacy_rej_surface[5],
                     (unsigned long long)native_legacy_rej_surface[6]);
            iceland_power_log("%s", rline);
        }
    }
    native_legacy_swap_validation_calls = native_legacy_swap_validation_calls + 1;
    native_legacy_swap_validation_result = accepted;
    native_legacy_swap_validation_reason = reason;
    native_legacy_swap_request = (uintptr_t)request;
    native_legacy_swap_surface = (uintptr_t)surface;
    native_legacy_swap_validation_checkpoint(accepted, reason, request, surface);
}

volatile uint64_t native_legacy_copy_n, native_legacy_copy_last, native_legacy_copy_max, native_legacy_copy_sum;
volatile uint64_t native_legacy_copy_bytes_last, native_legacy_copy_bytes_sum;

void native_legacy_copy_timing_observed(uint64_t ticks, uint64_t bytes) {
    native_legacy_copy_bytes_last = bytes;
    native_legacy_copy_bytes_sum = native_legacy_copy_bytes_sum + bytes;
    native_legacy_copy_n = native_legacy_copy_n + 1;
    native_legacy_copy_last = ticks;
    native_legacy_copy_sum = native_legacy_copy_sum + ticks;
    if (ticks > native_legacy_copy_max) native_legacy_copy_max = ticks;
    if (native_legacy_copy_n <= 16) {
        uint64_t frequency;
        __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(frequency));
        printf("iceland-fb: copy %u: %llu bytes in %llu us\n",
               (unsigned)native_legacy_copy_n, (unsigned long long)bytes,
               (unsigned long long)(frequency ? ticks * 1000000 / frequency : 0));
    }
}

__attribute__((noinline)) void native_legacy_transfer_observed(IOReturn status, const void *request, uint64_t bytes) {
    native_legacy_transfer_calls = native_legacy_transfer_calls + 1;
    if (status == kIOReturnSuccess) native_legacy_swap_stage(2);
    native_legacy_transfer_status = status;
    native_legacy_transfer_request = (uintptr_t)request;
    native_legacy_transfer_bytes = bytes;
    if (status != kIOReturnSuccess && boot_progress_stage) {
        char message[120];
        snprintf(message, sizeof(message), "DISPLAY COPY FAILED status=%08x prepare=%u tries=%u",
                 (unsigned)status, native_legacy_prepare_reason, native_legacy_prepare_attempts);
        boot_progress_stage(message);
    }
}

bool native_legacy_gpu_offer(void *display, IOMemoryDescriptor *memory, uint64_t stride, uint32_t width, uint32_t height, uint32_t format) {
    return gpuHandoffPresenter && native_gop_gpu_offer(gpuHandoffPresenter, display, memory, stride, width, height, format);
}

void native_legacy_gpu_fallback_observed(int status) {
    native_legacy_gpu_last_status = (uint32_t)status;
    native_legacy_gpu_fallbacks = native_legacy_gpu_fallbacks + 1;
}

__attribute__((noinline)) void native_legacy_retirement_observed(IOService *display) {
    const unsigned char *bytes = reinterpret_cast<const unsigned char *>(display);
    uint64_t current = 0, pending = 0;
    uint32_t completed = 0, presented = 0, frames = 0;
    memcpy(&current, bytes + 5472, 8);
    memcpy(&pending, bytes + 5480, 8);
    memcpy(&completed, bytes + 5820, 4);
    memcpy(&presented, bytes + 5824, 4);
    memcpy(&frames, bytes + 252, 4);
    native_legacy_retired_current = current;
    native_legacy_retired_pending = pending;
    native_legacy_retired_generation = completed;
    native_legacy_presented_generation = presented;
    native_legacy_retired_frames = frames;
    native_legacy_retirement_calls = native_legacy_retirement_calls + 1;
}

void native_legacy_registration_observed(IOService *display) {
    native_legacy_registration_calls = native_legacy_registration_calls + 1;
    OSSerialize *xml = OSSerialize::withCapacity(2048);
    if (xml && display->serializeProperties(xml)) {
        unsigned size = xml->getLength();
        if (size >= sizeof(native_legacy_properties)) size = sizeof(native_legacy_properties) - 1;
        memcpy(native_legacy_properties, xml->text(), size);
        native_legacy_properties[size] = 0;
        native_legacy_properties_length = size;
    }
    OSSafeReleaseNULL(xml);
}

void native_legacy_client_enter(task_t task, uint32_t type) {
    native_legacy_client_calls = native_legacy_client_calls + 1;
    native_legacy_client_task = (uintptr_t)task;
    native_legacy_client_type = type;
    native_legacy_client_pid = task ? proc_pid((proc_t)get_bsdtask_info(task)) : 0;
}

void native_legacy_client_observed(IOReturn status, IOUserClient *client) {
    native_legacy_client_status = status;
    native_legacy_client_object = (uintptr_t)client;
    if (client) strlcpy(native_legacy_client_class, client->getMetaClass()->getClassName(), sizeof(native_legacy_client_class));
    if (native_legacy_client_calls <= 16) {
        printf("iceland-fb: userClient open #%u pid=%d type=%u status=0x%x class=%s\n",
               native_legacy_client_calls, native_legacy_client_pid, native_legacy_client_type,
               (unsigned)status, native_legacy_client_class);
    }
    native_legacy_client_checkpoint();
}

__attribute__((noinline)) bool native_legacy_gop_mapping_observed(IOService *object, IOMemoryMap *mapping, uint32_t width, uint32_t height) {
    if ((uintptr_t)object != native_legacy_object) panic("NativeLegacyDisplay: wrong mapping owner");
    native_legacy_gop_map = (uintptr_t)mapping;
    native_legacy_gop_virtual = mapping->getVirtualAddress();
    native_legacy_gop_physical = mapping->getPhysicalAddress();
    native_legacy_gop_bytes = mapping->getLength();
    native_legacy_gop_width = width;
    native_legacy_gop_height = height;
    if (boot_progress_pulse_anchor && !diagnosticAnchorMapping) {
        PE_Video anchorVideo = {};
        if (!PE_current_console(&anchorVideo) && anchorVideo.v_depth == 32 &&
            anchorVideo.v_rowBytes <= 65536 &&
            anchorVideo.v_width == width && anchorVideo.v_height == height &&
            anchorVideo.v_baseAddr == mapping->getPhysicalAddress() && !anchorVideo.v_rotate) {
            mapping->retain();
            if (boot_progress_pulse_anchor(mapping->getVirtualAddress(), mapping->getLength(), width, height,
                                           (unsigned)anchorVideo.v_rowBytes)) {
                diagnosticAnchorMapping = mapping;
            } else {
                mapping->release();
            }
        }
    }
    native_legacy_gop_mapping_checkpoint();
    unsigned enabled = 0;
    PE_parse_boot_argn("offline-legacy-unit-scale", &enabled, sizeof(enabled));
    if (!enabled) return true;
    native_legacy_unit_scale_calls = native_legacy_unit_scale_calls + 1;
    native_legacy_unit_scale_status = 1;
    unsigned phase = 0;
    PE_parse_boot_argn("offline-legacy-phase", &phase, sizeof(phase));
    PE_Video video = {};
    if (enabled < 1 || enabled > 3 || phase != 4 || unitScaleChosen || PE_current_console(&video) ||
        video.v_width != width || video.v_height != height || video.v_rotate ||
        mapping->getPhysicalAddress() != video.v_baseAddr) {
        return false;
    }
    unitScaleChosen = IORegistryEntry::fromPath("/chosen", gIODTPlane);
    if (!unitScaleChosen || !publishOrMatchWord(unitScaleChosen, "display-scale", enabled, unitScaleAdded) ||
        !publishOrMatchWord(unitScaleChosen, "display-rotation", video.v_rotate, unitRotationAdded)) {
        finishUnitScalePolicy(false);
        return false;
    }
    OSData *scale = OSDynamicCast(OSData, unitScaleChosen->getProperty("display-scale"));
    OSData *rotation = OSDynamicCast(OSData, unitScaleChosen->getProperty("display-rotation"));
    uint32_t actualScale = 0, actualRotation = 0;
    if (!scale || !rotation || scale->getLength() != 4 || rotation->getLength() != 4) {
        finishUnitScalePolicy(false);
        return false;
    }
    memcpy(&actualScale, scale->getBytesNoCopy(), 4);
    memcpy(&actualRotation, rotation->getBytesNoCopy(), 4);
    native_legacy_chosen_scale = actualScale;
    native_legacy_chosen_rotation = actualRotation;
    native_legacy_unit_scale_status = (actualScale == enabled && actualRotation == video.v_rotate) ? 0 : 2;
    if (native_legacy_unit_scale_status) { finishUnitScalePolicy(false); return false; }
    return true;
}

__attribute__((noreturn, noinline)) void native_legacy_backend_guard(unsigned slot, void *object, void *caller) {
    native_legacy_guard_slot = slot;
    native_legacy_guard_object = (uintptr_t)object;
    native_legacy_guard_caller = (uintptr_t)caller;
    panic("NativeLegacyDisplay: leaf=%u caller=%llx stage=%u PM=%u swap=%u/%u copy=%08x bytes=%llu retire=%u handoff=%u/%u",
          slot, (uint64_t)(uintptr_t)caller, native_legacy_stage, native_legacy_pm_stage,
          native_legacy_swap_validation_result, native_legacy_swap_validation_reason,
          (unsigned)native_legacy_transfer_status, (unsigned long long)native_legacy_transfer_bytes,
          native_legacy_retirement_calls, native_legacy_prepare_reason, native_legacy_prepare_attempts);
}

void native_legacy_display_probe(void);
void native_legacy_display_probe(void) {
    if (native_legacy_stage) return;
    native_legacy_stage = 1;
    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) { native_legacy_display_checkpoint(); return; }
    native_legacy_display_static_init();
    native_gop_presenter_static_init();
    native_legacy_meta_status = OSMetaClass::postModLoad(handle);
    if (native_legacy_meta_status) { native_legacy_display_checkpoint(); return; }
    PE_Video video = {};
    native_legacy_stage = 2;
    if (PE_current_console(&video) || !video.v_baseAddr || !video.v_width || !video.v_height || video.v_depth != 32 ||
        video.v_rotate || video.v_width > 16384 || video.v_height > 16384 || video.v_rowBytes < video.v_width * 4 ||
        video.v_rowBytes > UINT64_MAX / video.v_height) {
        native_legacy_display_checkpoint();
        return;
    }
    IOService *display = native_legacy_display_allocate();
    native_legacy_object = (uintptr_t)display;
    if (!display) { native_legacy_display_checkpoint(); return; }
    native_legacy_object_size = display->getMetaClass()->getClassSize();
    native_legacy_parent_match = (display->metaCast("IOMobileFramebufferLegacy") &&
                                  display->metaCast("IOMobileFramebuffer") &&
                                  display->metaCast("IOService"));
    native_legacy_stage = 3;
    native_legacy_init_result = display->init();
    unsigned phase = 1;
    PE_parse_boot_argn("offline-legacy-phase", &phase, sizeof(phase));
    if (native_legacy_init_result && (phase == 2 || phase == 3 || phase == 4)) {
        pendingLegacyDisplay = display;
        return;
    }
    native_legacy_stage = 7;
    display->release();
    native_legacy_released = 1;
    native_legacy_stage = 8;
    native_legacy_display_checkpoint();
}

extern void native_keystore_probe(void);
extern void minimal_appleacm_probe(void);
extern void sheng_software_aes_probe(void);
extern void sheng_ethernet_probe(void);
extern void iceland_adreno840_probe(void);
extern void native_soft_gpu_probe(void);
extern void iceland_hid_probe(void);
extern void iceland_touch_probe(void);
extern void iceland_usb_probe(void);
extern void iceland_audio_probe(void);
extern void iceland_wifi_probe(void);
extern void iceland_bluetooth_probe(void);
extern void iceland_power_probe(void);
extern void iceland_video_probe(void);
extern void iceland_camera_init(void);

extern volatile uint32_t native_legacy_swapstat[16];
extern volatile uint32_t native_legacy_formats[10];
extern volatile uint64_t native_legacy_c2_stats[8];

namespace {
extern "C" void opd2513_log_putc(char c);
extern "C" volatile uint32_t armcpu_smp_running __attribute__((weak_import));
extern "C" volatile uint32_t armcpu_core_timer[8] __attribute__((weak_import));
extern "C" volatile uint32_t armcpu_core_sgi[8] __attribute__((weak_import));
extern "C" void iceland_adreno840_irq_diag(uint32_t out[6]);
extern "C" volatile uint64_t native_gop_gpu_offers, native_gop_gpu_completions, native_gop_gpu_failures;

static void fb_opd_puts(const char *s) {
    while (*s) opd2513_log_putc(*s++);
}

static void fb_dump_snap_b64(const volatile uint32_t *fb) {
    static const char kB64[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    constexpr unsigned kStep = 16;
    constexpr unsigned kW = 3392 / kStep; // 212
    constexpr unsigned kH = 2400 / kStep; // 150
    fb_opd_puts("\n===FB_SNAP_BEGIN 212 150 RGB565_BGRA===\n");
    uint8_t trip[3];
    unsigned tn = 0;
    unsigned col = 0;
    auto emit_byte = [&](uint8_t b) {
        trip[tn++] = b;
        if (tn == 3) {
            opd2513_log_putc(kB64[trip[0] >> 2]);
            opd2513_log_putc(kB64[((trip[0] & 3) << 4) | (trip[1] >> 4)]);
            opd2513_log_putc(kB64[((trip[1] & 0xf) << 2) | (trip[2] >> 6)]);
            opd2513_log_putc(kB64[trip[2] & 0x3f]);
            tn = 0;
            col += 4;
            if (col >= 120) { opd2513_log_putc('\n'); col = 0; }
        }
    };
    for (unsigned y = 0; y < kH; ++y) {
        const volatile uint32_t *row = fb + (uint64_t)(y * kStep) * 3392ULL;
        for (unsigned x = 0; x < kW; ++x) {
            const uint32_t px = row[x * kStep];
            // XRGB8888 / BGRA8888 in memory: B=[7:0], G=[15:8], R=[23:16]
            const uint32_t b = px & 0xffu;
            const uint32_t g = (px >> 8) & 0xffu;
            const uint32_t r = (px >> 16) & 0xffu;
            const uint16_t rgb565 = (uint16_t)(((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3));
            emit_byte((uint8_t)(rgb565 & 0xffu));
            emit_byte((uint8_t)(rgb565 >> 8));
        }
    }
    if (tn == 1) {
        opd2513_log_putc(kB64[trip[0] >> 2]);
        opd2513_log_putc(kB64[(trip[0] & 3) << 4]);
        opd2513_log_putc('=');
        opd2513_log_putc('=');
    } else if (tn == 2) {
        opd2513_log_putc(kB64[trip[0] >> 2]);
        opd2513_log_putc(kB64[((trip[0] & 3) << 4) | (trip[1] >> 4)]);
        opd2513_log_putc(kB64[(trip[1] & 0xf) << 2]);
        opd2513_log_putc('=');
    }
    fb_opd_puts("\n===FB_SNAP_END===\n");
}

void fbStatsReport(void *, wait_result_t) {
    unsigned wantSnap = 0;
    (void)PE_parse_boot_argn("fb-snap", &wantSnap, sizeof wantSnap);
    bool dumpedFirst = false;
    bool dumpedLate = false;
    uint64_t prevCopyN = 0;
    uint64_t prevCopySum = 0;
    uint64_t prevGpresDone = 0;
    uint64_t prevDirectFlips = 0;
    uint64_t prevVsyncSent = 0;
    extern volatile uint32_t native_legacy_direct[9] __attribute__((weak_import));
    uint64_t freq = 19200000ULL;
    __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(freq));
    if (!freq) freq = 19200000ULL;
    for (unsigned round = 1; round <= 40; ++round) {
        IOSleep(5000);
        if (round < 7 && !native_legacy_swap_validation_calls && !native_legacy_transfer_calls) continue;
        uint32_t nonzero = 0, sampleMid = 0;
        if (native_legacy_gop_virtual && native_legacy_gop_bytes >= 3392ULL * 2400 * 4) {
            const volatile uint32_t *fb = reinterpret_cast<const volatile uint32_t *>((uintptr_t)native_legacy_gop_virtual);
            sampleMid = fb[1200ULL * 3392 + 1696];
            for (unsigned y = 100; y < 2300; y += 200) {
                for (unsigned x = 100; x < 3300; x += 200) {
                    if ((fb[(uint64_t)y * 3392 + x] & 0x00ffffffu) != 0) nonzero++;
                }
            }
            if (wantSnap != 0 && !dumpedFirst && round >= 12 && native_legacy_transfer_calls > 0 && nonzero > 0) {
                dumpedFirst = true;
                fb_dump_snap_b64(fb);
            } else if (wantSnap != 0 && !dumpedLate && round >= 20) {
                dumpedLate = true;
                fb_dump_snap_b64(fb);
            }
        }
        uint32_t girq[6] = {};
        iceland_adreno840_irq_diag(girq);
        const uint64_t copyN = native_legacy_copy_n;
        const uint64_t copySum = native_legacy_copy_sum;
        const uint64_t dCopy = copyN - prevCopyN;
        const uint64_t dSum = copySum - prevCopySum;
        prevCopyN = copyN;
        prevCopySum = copySum;
        const uint64_t lastUs = native_legacy_copy_last * 1000000ULL / freq;
        const uint64_t avgUs = dCopy ? (dSum * 1000000ULL / (freq * dCopy)) : 0ULL;
        const uint64_t maxUs = native_legacy_copy_max * 1000000ULL / freq;
        const uint64_t vSent = vsyncEvents[1];
        const uint64_t dVsync = vSent - prevVsyncSent;
        prevVsyncSent = vSent;
        const uint64_t gpDone = native_gop_gpu_completions;
        const uint64_t dGp = gpDone - prevGpresDone;
        prevGpresDone = gpDone;
        const uint64_t dirFlips = (&native_legacy_direct) ? native_legacy_direct[0] : 0ULL;
        const uint64_t dDir = dirFlips - prevDirectFlips;
        prevDirectFlips = dirFlips;
        const uint64_t dirFail = (&native_legacy_direct) ? native_legacy_direct[2] : 0ULL;
        (void)lastUs; (void)avgUs; (void)maxUs;
        char line[512];
        snprintf(line, sizeof line,
                 "[fb] t=%us val=%u(acc=%u rej=%u) xfer=%u(st=0x%x) dir=(%llu +%llu/5s fail=%llu) copy=%llu(+%llu/5s) gpres=(off=%llu done=%llu +%llu/5s fail=%llu fb=%u) vsync=(hz=%u +%llu/5s drop=%llu) px=(nz=%u mid=0x%x) girq=(n=%u fat=0x%x)\n",
                 round * 5,
                 (unsigned)native_legacy_swap_validation_calls,
                 (unsigned)native_legacy_swap_accepted_count,
                 (unsigned)native_legacy_swap_rejected_count,
                 (unsigned)native_legacy_transfer_calls,
                 (unsigned)native_legacy_transfer_status,
                 (unsigned long long)dirFlips,
                 (unsigned long long)dDir,
                 (unsigned long long)dirFail,
                 (unsigned long long)copyN,
                 (unsigned long long)dCopy,
                 (unsigned long long)native_gop_gpu_offers,
                 (unsigned long long)gpDone,
                 (unsigned long long)dGp,
                 (unsigned long long)native_gop_gpu_failures,
                 (unsigned)native_legacy_gpu_fallbacks,
                 (unsigned)vsyncHz,
                 (unsigned long long)dVsync,
                 (unsigned long long)vsyncEvents[3],
                 nonzero, sampleMid,
                 girq[0], girq[2]);
        fb_opd_puts(line);
        if ((round == 7 || round == 12) && &armcpu_smp_running && &armcpu_core_timer && &armcpu_core_sgi) {
            snprintf(line, sizeof line,
                     "[smp] t=%us run=%u tmr=[%u,%u,%u,%u,%u,%u,%u,%u] ipi=[%u,%u,%u,%u,%u,%u,%u,%u]\n",
                     round * 5, (unsigned)armcpu_smp_running,
                     (unsigned)armcpu_core_timer[0], (unsigned)armcpu_core_timer[1],
                     (unsigned)armcpu_core_timer[2], (unsigned)armcpu_core_timer[3],
                     (unsigned)armcpu_core_timer[4], (unsigned)armcpu_core_timer[5],
                     (unsigned)armcpu_core_timer[6], (unsigned)armcpu_core_timer[7],
                     (unsigned)armcpu_core_sgi[0], (unsigned)armcpu_core_sgi[1],
                     (unsigned)armcpu_core_sgi[2], (unsigned)armcpu_core_sgi[3],
                     (unsigned)armcpu_core_sgi[4], (unsigned)armcpu_core_sgi[5],
                     (unsigned)armcpu_core_sgi[6], (unsigned)armcpu_core_sgi[7]);
            fb_opd_puts(line);
        }
    }
    thread_terminate(current_thread());
}

void busyReport(void *, wait_result_t) {
    char last[400] = "";
    for (unsigned round = 1; round <= 60; ++round) {
        IOSleep(10000);
        IOService *root = IOService::getServiceRoot();
        const UInt32 busy = root ? root->getBusyState() : 0;
        char line[400];
        int at = snprintf(line, sizeof line, "IOKit busy %u:", (unsigned)busy);
        unsigned shown = 0;
        if (busy) {
            if (IORegistryIterator *it = IORegistryIterator::iterateOver(gIOServicePlane, kIORegistryIterateRecursively)) {
                while (OSObject *object = it->getNextObject()) {
                    IOService *service = OSDynamicCast(IOService, object);
                    if (!service || !service->getBusyState()) continue;
                    bool busyChild = false;
                    if (OSIterator *children = service->getChildIterator(gIOServicePlane)) {
                        while (OSObject *child = children->getNextObject()) {
                            IOService *c = OSDynamicCast(IOService, child);
                            if (c && c->getBusyState()) { busyChild = true; break; }
                        }
                        children->release();
                    }
                    if (busyChild) continue;
                    if (at < (int)sizeof line - 2) {
                        at += snprintf(line + at, sizeof line - at, " %s(%s,%u,%c)",
                                       service->getName(), service->getMetaClass()->getClassName(),
                                       (unsigned)service->getBusyState(),
                                       (service->getState() & kIOServiceMatchedState) ? 'm' : '-');
                    }
                    if (++shown >= 8) break;
                }
                it->release();
            }
        }
        if (strcmp(line, last)) {
            IOLog("%s\n", line);
            strlcpy(last, line, sizeof last);
        }
        if (!busy && round > 3) break;
    }
    thread_terminate(current_thread());
}
}  // namespace

void native_legacy_display_late_probe(void);
void native_legacy_display_late_probe(void) {
    {
        thread_t thread = nullptr;
        if (kernel_thread_start(busyReport, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
        thread_t fbThread = nullptr;
        if (kernel_thread_start(fbStatsReport, nullptr, &fbThread) == KERN_SUCCESS) thread_deallocate(fbThread);
    }
    // 1. Software AES provider so AppleImage4 finishes matching and IOKit goes quiet.
    sheng_software_aes_probe();
    // 2. AppleKeyStore state service (offline-key-events=1 aks=1).
    native_keystore_probe();
    // 2b. MinimalAppleACM software AppleCredentialManager (acm=1|2|3).
    minimal_appleacm_probe();
    // 3. Virtual en0 IOEthernetInterface (ethernet=1) so IOTimeSyncFamily/clocksyncd get a clock and unblock WindowServer.
    sheng_ethernet_probe();
    // 4. Native Adreno 840 GPU bring-up & AGXAccelerator (iceland-gpu=<1..11>, gpu-metal=1).
    iceland_adreno840_probe();
    // 5. Optional software Metal accelerator stub (soft-gpu=1) for CPU compositing fallback without hardware GPU.
    native_soft_gpu_probe();
    // 6. Native HID digitizer/pointer + NT36536 SPI touchscreen (offline-hid-input=1, touch=<1..4>, touch-hid=1).
    iceland_hid_probe();
    iceland_touch_probe();
    // 7. Native SM8850P DWC3 USB-C device/host controller (usb=<1..3>).
    iceland_usb_probe();
    // 8. Native SM8850P ADSP/AudioReach + TFA98xx speaker amps (audio=<1..7>).
    iceland_audio_probe();
    // 9. Native SM8850P PCIe0 Peach/WCN786x Wi-Fi & Bluetooth (wifi=<1..5>, bluetooth=<1..2>).
    iceland_wifi_probe();
    iceland_bluetooth_probe();
    // 10. Native SM8850P Power Subsystem (PSCI PE_halt_restart, SCMI cpufreq, SOCCP IOPMPowerSource battery, SPMI buttons).
    iceland_power_probe();
    // 11. Native SM8850P Iris VPU 4.0 Hardware Video Decode + AppleVideoToolboxParavirtualizationDriver (icevideo=1).
    iceland_video_probe();
    // 12. Native SM8850P Camera Subsystem (SC820CS/SC1320CS + CAMSS + IcelandCamera IOKit service, default icecam=5).
    iceland_camera_init();

    IOService *display = pendingLegacyDisplay;
    if (!display) { native_legacy_display_checkpoint(); return; }
    pendingLegacyDisplay = nullptr;

    native_legacy_surface_status = OSKextLoadKextWithIdentifier("com.apple.iokit.IOSurface");
    OSDictionary *matching = OSDictionary::withCapacity(1);
    {
        const OSObject *names[] = {OSString::withCString("IOCoreSurfaceRoot"), OSString::withCString("IOSurfaceRoot")};
        OSArray *list = (names[0] && names[1]) ? OSArray::withObjects(names, 2) : nullptr;
        if (!matching || !list || !matching->setObject(gIONameMatchKey, list)) OSSafeReleaseNULL(matching);
        OSSafeReleaseNULL(list);
        for (const OSObject *name : names) if (name) name->release();
    }
    IOService *surface = matching ? IOService::waitForMatchingService(matching, 5000000000ULL) : nullptr;
    native_legacy_surface_found = surface != nullptr;
    OSSafeReleaseNULL(surface);
    OSSafeReleaseNULL(matching);

    PE_Video video = {};
    if (!native_legacy_surface_status && native_legacy_surface_found && !PE_current_console(&video) &&
        video.v_baseAddr && video.v_width && video.v_height && video.v_depth == 32 &&
        !video.v_rotate && video.v_width <= 16384 && video.v_height <= 16384 &&
        video.v_rowBytes >= video.v_width * 4 && video.v_rowBytes <= UINT64_MAX / video.v_height) {
        native_legacy_video_base = video.v_baseAddr;
        native_legacy_video_bytes = video.v_rowBytes * video.v_height;
        native_legacy_stage = 4;
        IOService *nub = new IOService;
        native_legacy_nub = (uintptr_t)nub;
        bool nubAttached = false, nubStarted = false, attached = false, started = false;
        IORegistryEntry *displayTreeParent = nullptr;
        bool dtAttached = false;
        IOService *parent = IOService::getResourceService();
        IODeviceMemory *memory = IODeviceMemory::withRange(video.v_baseAddr, video.v_rowBytes * video.v_height);
        OSArray *ranges = OSArray::withCapacity(1);
        if (nub && memory && ranges && parent && nub->init()) {
            ranges->setObject(memory);
            nub->setDeviceMemory(ranges);
            nub->setName("NativeGOPFramebuffer");
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
            // OnePlus Pad 3 Pro (OPD2513): 13.2-inch 3392x2400 panel -> 315 DPI (~1696x1200 @ 2x Retina)
            {
                const uint32_t dotsPerInch = 315;
                if (OSData *pitch = OSData::withBytes(&dotsPerInch, sizeof(dotsPerInch))) {
                    nub->setProperty("dot-pitch", pitch);
                    pitch->release();
                }
            }
#endif
            nubAttached = nub->attach(parent);
            if (nubAttached) nubStarted = nub->start(parent);
            if (nubStarted) {
                unsigned phase = 0;
                PE_parse_boot_argn("offline-legacy-phase", &phase, sizeof(phase));
                if (phase == 4) {
                    displayTreeParent = IORegistryEntry::fromPath("/arm-io", gIODTPlane);
                    const char type[] = "display-subsystem";
                    OSData *data = OSData::withBytes(type, sizeof(type));
                    if (displayTreeParent && data && nub->setProperty("device_type", data)) {
                        nub->setName("gop-display", gIODTPlane);
                        dtAttached = nub->attachToParent(displayTreeParent, gIODTPlane);
                    }
                    OSSafeReleaseNULL(data);
                    native_legacy_dt_attached = dtAttached;
                }
                if (phase == 3) {
                    IOService *presenter = native_gop_presenter_create();
                    bool presenterAttached = false;
                    if (presenter && presenter->init() && (presenterAttached = presenter->attach(nub)) && presenter->start(nub)) {
                        activeGOPPresenter = presenter;
                        activeGOPNub = nub;
                        nub = nullptr;
                        nubAttached = false;
                        nubStarted = false;
                    } else {
                        if (presenterAttached) presenter->detach(nub);
                        OSSafeReleaseNULL(presenter);
                    }
                } else {
                    SInt32 score = 0;
                    native_legacy_probe_match = (phase != 4 || dtAttached) && display->probe(nub, &score) == display;
                    if (native_legacy_probe_match) attached = display->attach(nub);
                    if (attached) {
                        native_legacy_stage = 5;
                        started = display->start(nub);
                        native_legacy_start_result = started;
                    }
                    if (started && phase == 4) {
                        activeLegacyDisplay = display;
                        activeGOPNub = nub;
                        native_legacy_stage = 10;
                        {
                            unsigned gpu = 0;
                            PE_parse_boot_argn("fb-gpu", &gpu, sizeof gpu);
                            if (gpu == 1) {
                                IOService *handoff = native_gop_presenter_create();
                                IOService *home = IOService::getResourceService();
                                bool handoffAttached = false;
                                if (handoff && home) native_gop_presenter_set_source(handoff, nub);
                                if (handoff && home && handoff->init() && (handoffAttached = handoff->attach(home)) && handoff->start(home)) {
                                    gpuHandoffPresenter = handoff;
                                } else {
                                    if (handoffAttached) handoff->detach(home);
                                    OSSafeReleaseNULL(handoff);
                                }
                            }
                        }
                        finishUnitScalePolicy(true);
                        OSSafeReleaseNULL(displayTreeParent);
                        native_legacy_display_checkpoint();

                        // Start SM8850P DisplayPort Alt Mode link engine (only active when icedp/icedp_s3/icedp_out/icedp_census is set).
                        if (&iceland_dp_init) {
                            iceland_dp_init();
                        }
                        // When icedp_out bit 0 is set, publish the second macOS IOMobileFramebuffer head (starts unplugged until DP trains).
                        {
                            uint32_t dpOutBits = 0;
                            if (PE_parse_boot_argn("icedp_out", &dpOutBits, sizeof(dpOutBits)) && (dpOutBits & 1u)) {
                                const uint32_t dpDpi = 92u;
                                IOService *dpDisp = native_legacy_display_allocate();
                                IOService *dpNub = new IOService;
                                IOService *resParent = IOService::getResourceService();
                                IORegistryEntry *armIo = nullptr;
                                bool dpNubOk = false, dpDtOk = false, dpAtt = false, dpStart = false;
                                if (dpDisp && dpDisp->init() && dpNub && resParent && dpNub->init()) {
                                    dpNub->setName("NativeDpOutFramebuffer");
                                    dpNub->setProperty("iceland-dp-out", 1ULL, 32);
                                    if (OSData *pitch = OSData::withBytes(&dpDpi, sizeof(dpDpi))) {
                                        dpNub->setProperty("dot-pitch", pitch);
                                        pitch->release();
                                    }
                                    dpNubOk = dpNub->attach(resParent) && dpNub->start(resParent);
                                    if (dpNubOk) {
                                        armIo = IORegistryEntry::fromPath("/arm-io", gIODTPlane);
                                        const char dtype[] = "display-subsystem";
                                        OSData *dtData = OSData::withBytes(dtype, sizeof(dtype));
                                        if (armIo && dtData && dpNub->setProperty("device_type", dtData)) {
                                            dpNub->setName("dpout-display", gIODTPlane);
                                            dpDtOk = dpNub->attachToParent(armIo, gIODTPlane);
                                        }
                                        OSSafeReleaseNULL(dtData);
                                    }
                                    if (dpNubOk && dpDtOk) {
                                        SInt32 dpScore = 0;
                                        if (dpDisp->probe(dpNub, &dpScore) == dpDisp && (dpAtt = dpDisp->attach(dpNub))) {
                                            dpStart = dpDisp->start(dpNub);
                                        }
                                    }
                                }
                                if (dpStart) {
                                    activeDpOutDisplay = dpDisp;
                                    activeDpOutNub = dpNub;
                                    iceland_power_log("iceland-fb: DP-out second display head published on /arm-io/dpout-display\n");
                                } else {
                                    if (dpDtOk && armIo) dpNub->detachFromParent(armIo, gIODTPlane);
                                    iceland_power_log("iceland-fb: DP-out second display head FAILED (nub=%d dt=%d att=%d start=%d)\n",
                                                      dpNubOk ? 1 : 0, dpDtOk ? 1 : 0, dpAtt ? 1 : 0, dpStart ? 1 : 0);
                                }
                                OSSafeReleaseNULL(armIo);
                            }
                        }
                        return;
                    }
                }
            }
        }
        native_legacy_stage = 6;
        finishUnitScalePolicy(false);
        if (started) display->stop(nub);
        if (attached) display->detach(nub);
        if (dtAttached) nub->detachFromParent(displayTreeParent, gIODTPlane);
        if (nubStarted) nub->stop(parent);
        if (nubAttached) nub->detach(parent);
        OSSafeReleaseNULL(ranges);
        OSSafeReleaseNULL(memory);
        OSSafeReleaseNULL(nub);
        OSSafeReleaseNULL(displayTreeParent);
    }
    native_legacy_stage = 7;
    display->release();
    native_legacy_released = 1;
    native_legacy_stage = 8;
    native_legacy_display_checkpoint();
}
}
