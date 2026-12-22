/* SPDX-License-Identifier: MIT */
/* Adreno 840 (A8XX) command processor ring and timestamp fence, adapted cleanly from upstream
 * UniXNU/drivers/Adreno740/NativeAdrenoRing.cpp using verified A8XX register offsets from Mesa a6xx.xml. */
#include "NativeAdrenoRing.h"
#include "AdrenoPM4.h"
#include "NativeAdrenoPreempt.h"
#include <IOKit/IOLib.h>

enum : uint32_t {
    RingBase = 0x0800,
    RingControl = 0x0802,
    RingRptrAddress = 0x0804,
    RingRptr = 0x0806,
    RingWptr = 0x0807,
    RingRptrBv = 0x080a,
    RingAperture = 0x081c,       /* CP_APERTURE_CNTL_HOST (A8XX) */
    RingApertureBr = 1u << 12,
    RingApertureBv = 2u << 12,
    RingScratch = 0x082c,        /* CP_SCRATCH_GLOBAL(2) (A8XX) */
    RingFenceOpcode = 0x46,      /* CP_EVENT_WRITE7 */
    RingFenceEvent = 0x31,       /* CACHE_CLEAN */
    RingFenceEnable = 1u << 27,
    RingFenceIrq = 1u << 31,
    RingBlockBytes = 32,
    RingThreadControl = 0x17,
    RingThreadBr = 1,
    RingThreadBv = 2,
    RingThreadBoth = 3,
    RingSyncThreads = 1u << 31,
    RingSetMarker = 0x65,
    RingWaitTimestamp = 0x14,
    RingCcuInvalidateDepth = 0x18,
    RingCcuInvalidateColor = 0x19,
    RingCacheFlush7 = 0x32,
    RingCacheInvalidate7 = 0x33,
    RingWaitForIdle = 0x26,
    RingPrologueWords = 11,
    RingResetContextState = 0x1f,
    RingResetAll = 0xf,
    RingLrzFlushInvalidate = 0x26,
    RingCacheInvalidate = 0x31,
    RingPerfctrSramInit = 0x0449,       /* A8XX RBBM_PERFCTR_SRAM_INIT_CMD */
    RingPerfctrSramInitStatus = 0x019f, /* A8XX RBBM_PERFCTR_SRAM_INIT_STATUS */
    RingWaitRegMem = 0x3c,
    RingWaitWriteEq = 3,
    RingResetWords = 26,
    RingSmmuTableUpdate = 0x53,
    RingTableWords = 7,
    RingMemWrite = 0x3d,
    RingTableSnapshotWords = 6,
    RingTableSnapshotOffset = 128,
    RingPostambleOffset = 64,
    RingPostambleWords = 11,
    RingSetAmble = 0x55,
    RingRegRmw = 0x21,
    RingRegToMem = 0x3e,
    RingAlwaysOnCounter = 0x08e7,       /* A8XX CP_ALWAYS_ON_COUNTER */
    RingStampWords = 4,
    RingStampOffset = 512,
    RingFenceWords = 7,
    RingFramedFenceWords = 31,
    RingSetPseudoReg = 0x56,
    RingPseudoSmmuInfo = 0,
    RingPseudoNonSecureSave = 1,
    RingPseudoNonPrivSave = 3,
    RingPseudoCounter = 4,
    RingPseudoWords = 17,
    RingContextSwitchYield = 0x6b,
    RingYieldWords = 5,
    RingBvFenceOffset = 12
};
static uint32_t ilog2(size_t value)
{
    uint32_t result=0;while(value>1) {value>>=1;++result;}return result;
}
extern "C" {volatile uint32_t native_adreno_ring_log[4][4+112];volatile uint32_t native_adreno_ring_log_count;}
extern "C" {extern volatile uint32_t native_adreno_diag;}
extern "C" {volatile uint32_t native_adreno_table_switches[8];}
IOReturn NativeAdrenoRing::poison()
{
    poisoned_=true;return kIOReturnIOError;
}
extern "C" {volatile uint32_t native_adreno_wptr_fence[4];}
IOReturn NativeAdrenoRing::writeWptr(uint32_t value)
{
    native_adreno_wptr_fence[0]=native_adreno_wptr_fence[0]+1;
    if(io_.write32(io_.cookie,RingWptr,value))return poison();
    if(!io_.fence_status)return kIOReturnSuccess;
    uint32_t status=0;
    for(unsigned tries=0;;++tries) {
        if(io_.barrier(io_.cookie) || io_.fence_status(io_.fence_cookie,0,&status))return poison();
        if(!(status&1u)) {
            if(tries)native_adreno_wptr_fence[1]=native_adreno_wptr_fence[1]+1;
            return kIOReturnSuccess;
        }
        if(tries==200) {
            native_adreno_wptr_fence[3]=native_adreno_wptr_fence[3]+1;
            (void)io_.fence_status(io_.fence_cookie,1,&status);
            return kIOReturnSuccess;
        }
        native_adreno_wptr_fence[2]=native_adreno_wptr_fence[2]+1;
        (void)io_.fence_status(io_.fence_cookie,1,&status);
        if(io_.write32(io_.cookie,RingWptr,value))return poison();
    }
}
IOReturn NativeAdrenoRing::readRptr(uint32_t *value)
{
    uint32_t rptr=0;
    if(secondary_ || preempt_) {
        if(cache_.acquire(cache_.cookie,fence_,fence_bytes_))return poison();
        rptr=fence_[0];
    } else if(io_.read32(io_.cookie,RingRptr,&rptr))return poison();
    if(rptr>=ring_bytes_/4)return poison();
    *value=rptr;rptr_shadow_=rptr;return kIOReturnSuccess;
}
IOReturn NativeAdrenoRing::ibBefore(uint32_t rptr,uint64_t *iova,uint32_t *dwords) const
{
    if(!ring_ || !iova || !dwords)return kIOReturnBadArgument;
    const uint32_t mask=(uint32_t)(ring_bytes_/4-1);
    const uint32_t header=ring_[(rptr-4)&mask];
    if((header>>28)!=7u || ((header>>16)&0x7fu)!=0x3fu || (header&0x3fffu)!=3)return kIOReturnUnsupported;
    *iova=(uint64_t)ring_[(rptr-2)&mask]<<32|ring_[(rptr-3)&mask];
    *dwords=ring_[(rptr-1)&mask]&0xfffffu;
    return kIOReturnSuccess;
}
IOReturn NativeAdrenoRing::stallState(uint32_t *out)
{
    if(!out)return kIOReturnBadArgument;
    for(uint32_t i=0;i<NativeAdrenoRingStallWords;++i)out[i]=0;
    if(io_.read32(io_.cookie,0x0012,&out[0]) || io_.read32(io_.cookie,0x0013,&out[1]) ||
        io_.read32(io_.cookie,0x0015,&out[2]) || io_.read32(io_.cookie,0x08b5,&out[3]) ||
        io_.read32(io_.cookie,0x006a,&out[4]) || io_.read32(io_.cookie,RingRptr,&out[8]) ||
        io_.read32(io_.cookie,RingWptr,&out[9]) || io_.read32(io_.cookie,RingRptrBv,&out[16]))
        return poison();
    if(io_.write32(io_.cookie,RingAperture,RingApertureBr) ||
        io_.read32(io_.cookie,0x08b3,&out[5]) || io_.read32(io_.cookie,0x08bb,&out[6]) ||
        io_.read32(io_.cookie,0x084f,&out[7]) || io_.read32(io_.cookie,0x0900,&out[10]) ||
        io_.read32(io_.cookie,0x0901,&out[11]) || io_.read32(io_.cookie,0x0902,&out[12]) ||
        io_.read32(io_.cookie,0x0904,&out[13]) || io_.read32(io_.cookie,0x0905,&out[14]) ||
        io_.read32(io_.cookie,0x0906,&out[15]) ||
        io_.write32(io_.cookie,RingAperture,RingApertureBv) ||
        io_.read32(io_.cookie,0x0900,&out[17]) || io_.read32(io_.cookie,0x0902,&out[18]) ||
        io_.read32(io_.cookie,0x0906,&out[19]) || io_.read32(io_.cookie,0x0904,&out[20]) ||
        io_.read32(io_.cookie,0x08bb,&out[21]) ||
        io_.write32(io_.cookie,RingAperture,0))
        return poison();
    return kIOReturnSuccess;
}
IOReturn NativeAdrenoRing::kick()
{
    if(!attached_ || poisoned_)return kIOReturnNotReady;
    if(!current_) {restore_wptr_=true;return kIOReturnSuccess;}
    if(io_.barrier(io_.cookie))return poison();
    return writeWptr(next_);
}
IOReturn NativeAdrenoRing::drainBus(uint32_t *ack)
{
    enum : uint32_t {GbifHalt = 0x3c45, GbifHaltAck = 0x3c46, ClientHalt = 1u, ArbHalt = 2u};
    if(!attached_ || poisoned_ || !ack)return kIOReturnNotReady;
    ack[0]=ack[1]=0;
    if(io_.write32(io_.cookie,GbifHalt,ClientHalt))return poison();
    for(unsigned i=0;i<20000 && !(ack[0]&ClientHalt);++i)if(io_.read32(io_.cookie,GbifHaltAck,&ack[0]))return poison();
    if(io_.write32(io_.cookie,GbifHalt,ClientHalt|ArbHalt))return poison();
    for(unsigned i=0;i<20000 && !(ack[1]&ArbHalt);++i)if(io_.read32(io_.cookie,GbifHaltAck,&ack[1]))return poison();
    if(io_.write32(io_.cookie,GbifHalt,0))return poison();
    return kIOReturnSuccess;
}
static size_t packet(uint32_t *words,size_t at,uint32_t opcode,const uint32_t *payload,uint32_t count)
{
    if(AdrenoPM4Type7(opcode,count,&words[at])!=AdrenoPM4Success)return 0;
    for(uint32_t i=0;i<count;++i)words[at+1+i]=payload[i];
    return at+1+count;
}
static size_t stamp(uint32_t *words,size_t at,uint64_t fence_iova,uint32_t seqno,bool end)
{
    const uint64_t to=fence_iova+RingStampOffset+(uint64_t)(seqno&63)*16+(end?8:0);
    const uint32_t payload[3]={RingAlwaysOnCounter|(2u<<18)|(1u<<30),(uint32_t)to,(uint32_t)(to>>32)};
    return packet(words,at,RingRegToMem,payload,3);
}
IOReturn NativeAdrenoRing::emitPrologue(uint32_t at,bool reset,bool table,uint32_t *end,uint32_t number)
{
    const uint32_t mask=(uint32_t)(ring_bytes_/4-1);
    uint32_t words[RingPrologueWords+RingResetWords+RingTableWords+RingTableSnapshotWords+RingStampWords+RingPseudoWords]={0};
    const uint32_t br=RingSyncThreads|RingThreadBr,syncBoth=RingSyncThreads|RingThreadBoth,both=RingThreadBoth,marker=0x101;
    if(table && !reset)return poison();
    const uint32_t count=RingPrologueWords+(reset?RingResetWords:0)+(table?RingTableWords+(preempt_?RingTableSnapshotWords:0):0)+(stamps_?RingStampWords:0)+(preempt_?RingPseudoWords:0);
    size_t n=packet(words,0,RingThreadControl,&br,1);
    if(reset) {
        const uint64_t at4=fence_iova_+4;
        const uint32_t wait[4]={0,(uint32_t)at4,(uint32_t)(at4>>32),seqno_},all=RingResetAll,lrz=RingLrzFlushInvalidate,
            invalidate=RingCacheInvalidate;
        if(n)n=packet(words,n,RingWaitTimestamp,wait,4);
        if(n)n=packet(words,n,RingThreadControl,&syncBoth,1);
        if(n)n=packet(words,n,RingResetContextState,&all,1);
        if(n)n=packet(words,n,RingThreadControl,&syncBoth,1);
        if(n)n=packet(words,n,RingFenceOpcode,&lrz,1);
        if(n)n=packet(words,n,RingThreadControl,&br,1);
        if(n && AdrenoPM4Type4(RingPerfctrSramInit,1,&words[n])==AdrenoPM4Success) {words[n+1]=1;n+=2;} else n=0;
        if(table) {
            const uint32_t update[4]={(uint32_t)table_,(uint32_t)(table_>>32),0,0};
            if(n)n=packet(words,n,RingSmmuTableUpdate,update,4);
            if(n && preempt_) {
                const uint64_t address=fence_iova_+RingTableSnapshotOffset;
                const uint32_t snapshot[5]={(uint32_t)address,(uint32_t)(address>>32),(uint32_t)table_,(uint32_t)(table_>>32),0};
                n=packet(words,n,RingMemWrite,snapshot,5);
            }
            if(n)n=packet(words,n,RingThreadControl,&br,1);
        }
        if(n)n=packet(words,n,RingFenceOpcode,&invalidate,1);
        const uint32_t sram[6]={RingWaitWriteEq,RingPerfctrSramInitStatus,0,1,1,0};
        if(n)n=packet(words,n,RingWaitRegMem,sram,6);
    }
    const uint32_t flush=RingCacheFlush7,invalidate7=RingCacheInvalidate7;
    if(n)n=packet(words,n,RingFenceOpcode,&flush,1);
    if(n)n=packet(words,n,RingFenceOpcode,&invalidate7,1);
    if(n)n=packet(words,n,RingWaitForIdle,nullptr,0);
    if(n && stamps_)n=stamp(words,n,fence_iova_,number,false);
    if(n && preempt_) {
        const uint32_t pseudo[12]={RingPseudoSmmuInfo,0,0,RingPseudoNonSecureSave,(uint32_t)record_iova_,(uint32_t)(record_iova_>>32),
            RingPseudoNonPrivSave,0,0,RingPseudoCounter,0,0};
        if(n)n=packet(words,n,RingSetPseudoReg,pseudo,12);
        const uint64_t address=fence_iova_+RingPostambleOffset;
        const uint32_t amble[3]={(uint32_t)address,(uint32_t)(address>>32),RingPostambleWords|(3u<<20)};
        if(n)n=packet(words,n,RingSetAmble,amble,3);
    }
    if(n)n=packet(words,n,RingThreadControl,&both,1);
    if(n)n=packet(words,n,RingSetMarker,&marker,1);
    if(n!=count)return poison();
    for(uint32_t i=0;i<count;++i)ring_[(at+i)&mask]=words[i];
    *end=(at+count)&mask;return kIOReturnSuccess;
}
IOReturn NativeAdrenoRing::emitFence(uint32_t at,uint32_t seqno,uint32_t *end)
{
    const uint32_t mask=(uint32_t)(ring_bytes_/4-1);
    uint32_t words[RingFenceWords]={0};
    if(AdrenoPM4Type4(RingScratch,1,&words[0])!=AdrenoPM4Success ||
        AdrenoPM4Type7(RingFenceOpcode,4,&words[2])!=AdrenoPM4Success)return poison();
    words[1]=seqno;
    words[3]=RingFenceEvent|RingFenceEnable|RingFenceIrq;
    const uint64_t at4=fence_iova_+4;
    words[4]=(uint32_t)at4;words[5]=(uint32_t)(at4>>32);words[6]=seqno;
    for(uint32_t i=0;i<RingFenceWords;++i)ring_[(at+i)&mask]=words[i];
    *end=(at+RingFenceWords)&mask;return kIOReturnSuccess;
}
IOReturn NativeAdrenoRing::emitFramedFence(uint32_t at,uint32_t seqno,uint32_t *end)
{
    return emitFramedFence(at,seqno,end,preempt_);
}
IOReturn NativeAdrenoRing::emitFramedFence(uint32_t at,uint32_t seqno,uint32_t *end,bool yield)
{
    const uint32_t mask=(uint32_t)(ring_bytes_/4-1);
    uint32_t words[RingFramedFenceWords+RingStampWords+RingYieldWords]={0};
    const uint32_t total=RingFramedFenceWords+(stamps_?RingStampWords:0)+(yield?RingYieldWords:0);
    if(AdrenoPM4Type4(RingScratch,1,&words[0])!=AdrenoPM4Success)return poison();
    words[1]=seqno;
    const uint64_t at4=fence_iova_+4,bv=fence_iova_+RingBvFenceOffset;
    const uint32_t br=RingThreadBr,bvThread=RingThreadBv,both=RingThreadBoth,depth=RingCcuInvalidateDepth,
        color=RingCcuInvalidateColor,marker=0x100;
    const uint32_t bvWrite[4]={RingFenceEvent|RingFenceEnable,(uint32_t)bv,(uint32_t)(bv>>32),seqno};
    const uint32_t bvWait[4]={0,(uint32_t)bv,(uint32_t)(bv>>32),seqno};
    const uint32_t fence[4]={RingFenceEvent|RingFenceEnable|RingFenceIrq,(uint32_t)at4,(uint32_t)(at4>>32),seqno};
    size_t n=packet(words,2,RingThreadControl,&br,1);
    if(n && stamps_)n=stamp(words,n,fence_iova_,seqno,true);
    if(n)n=packet(words,n,RingFenceOpcode,&depth,1);
    if(n)n=packet(words,n,RingFenceOpcode,&color,1);
    if(n)n=packet(words,n,RingThreadControl,&bvThread,1);
    if(n)n=packet(words,n,RingFenceOpcode,bvWrite,4);
    if(n)n=packet(words,n,RingThreadControl,&br,1);
    if(n)n=packet(words,n,RingWaitTimestamp,bvWait,4);
    if(n)n=packet(words,n,RingFenceOpcode,fence,4);
    if(n)n=packet(words,n,RingThreadControl,&both,1);
    if(n)n=packet(words,n,RingSetMarker,&marker,1);
    if(n && yield) {
        const uint32_t floor[4]={0,0,1,0};
        if(n)n=packet(words,n,RingContextSwitchYield,floor,4);
    }
    if(n!=total)return poison();
    for(uint32_t i=0;i<total;++i)ring_[(at+i)&mask]=words[i];
    *end=(at+total)&mask;return kIOReturnSuccess;
}
IOReturn NativeAdrenoRing::attach(const NativeAdrenoRingIo *io,const NativeAdrenoRingCache *cache,
    void *ring,size_t ring_bytes,uint64_t ring_iova,void *fence,size_t fence_bytes,uint64_t fence_iova)
{
    if(attached_ || poisoned_ || ring_ || fence_)return kIOReturnBusy;
    if(!io || !io->write32 || !io->read32 || !io->barrier || !cache ||
        !cache->publish || !cache->acquire || !ring || !fence ||
        ring_bytes<8192 || ring_bytes>(1u<<20) || (ring_bytes&(ring_bytes-1)) ||
        ((ring_iova|ring_bytes)&(ring_bytes-1)) || (ring_iova&4095) ||
        fence_bytes<64 || (fence_iova&7) || fence_bytes>=(1u<<24))return kIOReturnBadArgument;
    io_=*io;cache_=*cache;ring_=static_cast<volatile uint32_t *>(ring);
    ring_bytes_=ring_bytes;ring_iova_=ring_iova;
    fence_=static_cast<volatile uint32_t *>(fence);fence_bytes_=fence_bytes;fence_iova_=fence_iova;
    for(size_t i=0;i<fence_bytes_/4;++i)fence_[i]=0;
    control_=(uint32_t)(ilog2(ring_bytes_/8)&0x3f)|(ilog2(RingBlockBytes/8)<<8);
    IOReturn status=program();
    if(status)return status;
    seqno_=0;completed_=0;submissions_=0;
    attached_=true;return kIOReturnSuccess;
}
IOReturn NativeAdrenoRing::attachSecondary(const NativeAdrenoRingIo *io,const NativeAdrenoRingCache *cache,
    void *ring,size_t ring_bytes,uint64_t ring_iova,void *fence,size_t fence_bytes,uint64_t fence_iova)
{
    if(attached_ || poisoned_ || ring_ || fence_)return kIOReturnBusy;
    if(!io || !io->write32 || !io->read32 || !io->barrier || !cache || !cache->publish || !cache->acquire || !ring || !fence ||
        ring_bytes<8192 || ring_bytes>(1u<<20) || (ring_bytes&(ring_bytes-1)) ||
        ((ring_iova|ring_bytes)&(ring_bytes-1)) || (ring_iova&4095) ||
        fence_bytes<64 || (fence_iova&7) || fence_bytes>=(1u<<24))return kIOReturnBadArgument;
    io_=*io;cache_=*cache;ring_=static_cast<volatile uint32_t *>(ring);
    ring_bytes_=ring_bytes;ring_iova_=ring_iova;
    fence_=static_cast<volatile uint32_t *>(fence);fence_bytes_=fence_bytes;fence_iova_=fence_iova;
    for(size_t i=0;i<ring_bytes_/4;++i)ring_[i]=0;
    for(size_t i=0;i<fence_bytes_/4;++i)fence_[i]=0;
    control_=(uint32_t)(ilog2(ring_bytes_/8)&0x3f)|(ilog2(RingBlockBytes/8)<<8);
    next_=0;rptr_shadow_=0;seqno_=0;completed_=0;submissions_=0;
    secondary_=true;current_=false;attached_=true;
    return kIOReturnSuccess;
}
IOReturn NativeAdrenoRing::setPreempt(uint64_t record,uint64_t smmu_info,uint64_t bv_rptr_addr)
{
    if(!attached_ || poisoned_)return kIOReturnNotReady;
    if(!record || !smmu_info || fence_bytes_<RingTableSnapshotOffset+12)return kIOReturnBadArgument;
    record_iova_=record;smmu_iova_=smmu_info;bv_rptr_iova_=bv_rptr_addr;
    preempt_=true;
    initPreemptPage();
    if(cache_.publish(cache_.cookie,fence_,fence_bytes_))return poison();
    return kIOReturnSuccess;
}
void NativeAdrenoRing::initPreemptPage()
{
    uint32_t words[RingPostambleWords]={};
    const uint32_t init[3]={RingPerfctrSramInit,0,1};
    const uint32_t wait[6]={RingWaitWriteEq,RingPerfctrSramInitStatus,0,1,1,0};
    size_t n=packet(words,0,RingRegRmw,init,3);
    n=packet(words,n,RingWaitRegMem,wait,6);
    for(size_t i=0;i<n;++i)fence_[RingPostambleOffset/4+i]=words[i];
}
IOReturn NativeAdrenoRing::resetExecutedTable(uint64_t ttbr0)
{
    if(!attached_ || poisoned_ || !preempt_)return kIOReturnNotReady;
    if(!ttbr0)return kIOReturnBadArgument;
    if(cache_.acquire(cache_.cookie,fence_,fence_bytes_))return poison();
    fence_[RingTableSnapshotOffset/4]=(uint32_t)ttbr0;
    fence_[RingTableSnapshotOffset/4+1]=(uint32_t)(ttbr0>>32);
    fence_[RingTableSnapshotOffset/4+2]=0;
    return cache_.publish(cache_.cookie,fence_,fence_bytes_)?poison():kIOReturnSuccess;
}
IOReturn NativeAdrenoRing::executedTable(uint64_t *ttbr0)
{
    if(!ttbr0)return kIOReturnBadArgument;
    if(!attached_ || poisoned_ || !preempt_)return kIOReturnNotReady;
    if(cache_.acquire(cache_.cookie,fence_,fence_bytes_))return poison();
    *ttbr0=(uint64_t)fence_[RingTableSnapshotOffset/4]|(uint64_t)fence_[RingTableSnapshotOffset/4+1]<<32;
    return *ttbr0?kIOReturnSuccess:kIOReturnNotReady;
}
IOReturn NativeAdrenoRing::writePreemptRecord(uint8_t *record) const
{
    if(!record)return kIOReturnBadArgument;
    if(!NativeAdrenoPreempt::writeRecord(record,ring_iova_,fence_iova_,bv_rptr_iova_,control_,next_))return kIOReturnBadArgument;
    return kIOReturnSuccess;
}
IOReturn NativeAdrenoRing::writePreemptWptr(uint8_t *record) const
{
    if(!record)return kIOReturnBadArgument;
    return NativeAdrenoPreempt::setRecordWptr(record,next_)?kIOReturnSuccess:kIOReturnBadArgument;
}
IOReturn NativeAdrenoRing::restoreWptr()
{
    if(!attached_ || poisoned_)return kIOReturnNotReady;
    if(!restore_wptr_)return kIOReturnSuccess;
    if(writeWptr(next_))return kIOReturnIOError;
    restore_wptr_=false;
    return kIOReturnSuccess;
}
IOReturn NativeAdrenoRing::nudgePreemptYield(uint32_t hw_wptr)
{
    if(!attached_ || poisoned_ || !preempt_)return kIOReturnNotReady;
    const uint32_t size_words=(uint32_t)(ring_bytes_/4),mask=size_words-1;
    if(hw_wptr>=size_words)return kIOReturnBadArgument;
    if(next_!=hw_wptr) {
        if(io_.barrier(io_.cookie))return poison();
        if(writeWptr(next_))return kIOReturnIOError;
        restore_wptr_=false;
        return kIOReturnSuccess;
    }
    uint32_t rptr=0;IOReturn status=readRptr(&rptr);
    if(status)return status;
    const uint32_t used=(next_-rptr)&mask;
    if(RingYieldWords+8>size_words-used)return kIOReturnNoResources;
    uint32_t words[RingYieldWords]={0};
    const uint32_t floor[4]={0,0,1,0};
    if(packet(words,0,RingContextSwitchYield,floor,4)!=RingYieldWords)return poison();
    for(uint32_t i=0;i<RingYieldWords;++i)ring_[(next_+i)&mask]=words[i];
    const uint32_t end=(next_+RingYieldWords)&mask;
    if(cache_.publish(cache_.cookie,ring_,ring_bytes_) || io_.barrier(io_.cookie))return poison();
    if(writeWptr(end))return kIOReturnIOError;
    next_=end;
    restore_wptr_=false;
    return kIOReturnSuccess;
}
IOReturn NativeAdrenoRing::program()
{
    const uint32_t control=control_?control_:(uint32_t)(ilog2(ring_bytes_/8)&0x3f)|(ilog2(RingBlockBytes/8)<<8);
    const uint32_t base_lo=(uint32_t)ring_iova_,base_hi=(uint32_t)(ring_iova_>>32);
    const uint32_t rptr_lo=(uint32_t)fence_iova_,rptr_hi=(uint32_t)(fence_iova_>>32);
    const uint32_t writes[]={RingBase,base_lo,RingBase+1,base_hi,RingControl,control,
        RingRptrAddress,rptr_lo,RingRptrAddress+1,rptr_hi,RingWptr,0,RingScratch,0};
    for(size_t i=0;i<sizeof(writes)/sizeof(writes[0]);i+=2)
        if(io_.write32(io_.cookie,writes[i],writes[i+1]))return poison();
    uint32_t rptr=0;IOReturn status=readRptr(&rptr);
    if(status)return status;
    next_=rptr;return kIOReturnSuccess;
}
IOReturn NativeAdrenoRing::restart(uint32_t completed)
{
    if(!attached_)return kIOReturnNotReady;
    poisoned_=false;
    for(size_t i=0;i<fence_bytes_/4;++i)fence_[i]=0;
    fence_[1]=completed;fence_[RingBvFenceOffset/4]=completed;
    if(preempt_)initPreemptPage();
    for(size_t i=0;i<ring_bytes_/4;++i)ring_[i]=0;
    if(cache_.publish(cache_.cookie,fence_,fence_bytes_) || cache_.publish(cache_.cookie,ring_,ring_bytes_))return poison();
    IOReturn status=program();
    if(status)return status;
    seqno_=completed;completed_=completed;
    context_=0;reset_pending_=true;table_=0;table_pending_=false;
    return kIOReturnSuccess;
}
IOReturn NativeAdrenoRing::restartSecondary(uint32_t completed)
{
    if(!attached_ || !secondary_)return kIOReturnNotReady;
    poisoned_=false;
    for(size_t i=0;i<fence_bytes_/4;++i)fence_[i]=0;
    fence_[1]=completed;fence_[RingBvFenceOffset/4]=completed;
    if(preempt_)initPreemptPage();
    for(size_t i=0;i<ring_bytes_/4;++i)ring_[i]=0;
    if(cache_.publish(cache_.cookie,fence_,fence_bytes_) || cache_.publish(cache_.cookie,ring_,ring_bytes_))return poison();
    next_=0;rptr_shadow_=0;seqno_=completed;completed_=completed;
    restore_wptr_=false;reset_pending_=true;table_pending_=false;
    return kIOReturnSuccess;
}
uint32_t NativeAdrenoRing::timeline(uint32_t fence,uint64_t *start,uint64_t *end)
{
    if(!start || !end)return 0;
    *start=*end=0;
    uint32_t status=(attached_?1u:0u)|(stamps_?2u:0u)|(fence_bytes_>=RingStampOffset+64*16?4u:0u);
    if(status!=7)return status;
    if(cache_.acquire(cache_.cookie,fence_,fence_bytes_))return status;
    status|=8;
    const volatile uint32_t *slot=fence_+(RingStampOffset+(fence&63)*16)/4;
    *start=(uint64_t)slot[1]<<32|slot[0];*end=(uint64_t)slot[3]<<32|slot[2];
    return status|16;
}
IOReturn NativeAdrenoRing::fenceValue(uint32_t *value)
{
    if(!value)return kIOReturnBadArgument;*value=0;
    if(!attached_)return kIOReturnNotReady;
    if(cache_.acquire(cache_.cookie,fence_,fence_bytes_))return kIOReturnIOError;
    *value=fence_[1];
    return kIOReturnSuccess;
}
IOReturn NativeAdrenoRing::submitUnfenced(const uint32_t *words,size_t word_count)
{
    if(!attached_ || poisoned_)return kIOReturnNotReady;
    if(!words || !word_count)return kIOReturnBadArgument;
    const uint32_t size_words=(uint32_t)(ring_bytes_/4),mask=size_words-1;
    if(word_count>size_words-8)return kIOReturnNoResources;
    uint32_t rptr=0;IOReturn status=readRptr(&rptr);
    if(status)return status;
    if(word_count+8>size_words-((next_-rptr)&mask))return kIOReturnNoResources;
    for(size_t i=0;i<word_count;++i)ring_[(next_+i)&mask]=words[i];
    const uint32_t end=(next_+(uint32_t)word_count)&mask;
    if(cache_.publish(cache_.cookie,ring_,ring_bytes_) || io_.barrier(io_.cookie))return poison();
    if(writeWptr(end))return kIOReturnIOError;
    next_=end;
    return kIOReturnSuccess;
}
IOReturn NativeAdrenoRing::idle(const NativeAdrenoRingClock *clock,uint32_t timeout_us)
{
    enum : uint32_t {RbbmStatus=0x0012,GpuBusyIgnAhb=1u<<23};
    if(!attached_ || poisoned_)return kIOReturnNotReady;
    if(!clock || !clock->now_us)return kIOReturnBadArgument;
    const uint64_t start=clock->now_us(clock->cookie);
    for(;;) {
        uint32_t rptr=0,status=0;
        IOReturn read=readRptr(&rptr);
        if(read)return read;
        if(rptr==next_) {
            if(io_.read32(io_.cookie,RbbmStatus,&status))return poison();
            if(!(status&GpuBusyIgnAhb))return kIOReturnSuccess;
        }
        if(clock->now_us(clock->cookie)-start>=timeout_us)return kIOReturnTimeout;
        IODelay(10);
    }
}
IOReturn NativeAdrenoRing::progressState(uint32_t out[6])
{
    enum : uint32_t {Ib1Base=0x0900,Ib1Rem=0x0902,Ib2Base=0x0904,Ib2Rem=0x0906,RoqAvailIb1=0x0919,RoqAvailIb2=0x091a};
    if(!out)return kIOReturnBadArgument;
    if(!attached_)return kIOReturnNotReady;
    uint32_t roq1=0,roq2=0;
    if(io_.write32(io_.cookie,RingAperture,RingApertureBr) ||
        io_.read32(io_.cookie,Ib1Base,&out[0]) || io_.read32(io_.cookie,Ib1Base+1,&out[1]) ||
        io_.read32(io_.cookie,Ib2Base,&out[2]) || io_.read32(io_.cookie,Ib2Base+1,&out[3]) ||
        io_.read32(io_.cookie,Ib1Rem,&out[4]) || io_.read32(io_.cookie,Ib2Rem,&out[5]) ||
        io_.read32(io_.cookie,RoqAvailIb1,&roq1) || io_.read32(io_.cookie,RoqAvailIb2,&roq2) ||
        io_.write32(io_.cookie,RingAperture,0))return kIOReturnIOError;
    out[4]+=roq1>>16;out[5]+=roq2>>16;
    return kIOReturnSuccess;
}
IOReturn NativeAdrenoRing::bvProgressState(uint32_t out[5])
{
    enum : uint32_t {Ib1Base=0x0900,Ib1Rem=0x0902,Ib2Base=0x0904,Ib2Rem=0x0906,RoqAvailIb1=0x0919,RoqAvailIb2=0x091a};
    if(!out)return kIOReturnBadArgument;
    if(!attached_)return kIOReturnNotReady;
    uint32_t roq1=0,roq2=0;
    if(io_.read32(io_.cookie,RingRptrBv,&out[0]) ||
        io_.write32(io_.cookie,RingAperture,RingApertureBv) ||
        io_.read32(io_.cookie,Ib1Base,&out[1]) || io_.read32(io_.cookie,Ib2Base,&out[2]) ||
        io_.read32(io_.cookie,Ib1Rem,&out[3]) || io_.read32(io_.cookie,Ib2Rem,&out[4]) ||
        io_.read32(io_.cookie,RoqAvailIb1,&roq1) || io_.read32(io_.cookie,RoqAvailIb2,&roq2) ||
        io_.write32(io_.cookie,RingAperture,0))return kIOReturnIOError;
    out[3]+=roq1>>16;out[4]+=roq2>>16;
    return kIOReturnSuccess;
}
IOReturn NativeAdrenoRing::busHalt(bool gx_off,unsigned spins)
{
    enum : uint32_t {RbbmGbifHalt=0x000a,RbbmGbifHaltAck=0x000b,GbifHalt=0x3c45,GbifHaltAck=0x3c46,ClientHalt=1u,ArbHalt=2u};
    if(!attached_)return kIOReturnNotReady;
    uint32_t ack=0;unsigned i=0;
    if(gx_off) {
        if(io_.write32(io_.cookie,RbbmGbifHalt,1))return kIOReturnIOError;
        for(i=0;i<spins;++i) {if(io_.read32(io_.cookie,RbbmGbifHaltAck,&ack))return kIOReturnIOError;if(ack&1)break;}
        if(i==spins)return kIOReturnTimeout;
    }
    if(io_.write32(io_.cookie,GbifHalt,ClientHalt))return kIOReturnIOError;
    for(i=0;i<spins;++i) {if(io_.read32(io_.cookie,GbifHaltAck,&ack))return kIOReturnIOError;if((ack&ClientHalt)==ClientHalt)break;}
    if(i==spins)return kIOReturnTimeout;
    if(io_.write32(io_.cookie,GbifHalt,ArbHalt))return kIOReturnIOError;
    for(i=0;i<spins;++i) {if(io_.read32(io_.cookie,GbifHaltAck,&ack))return kIOReturnIOError;if((ack&ArbHalt)==ArbHalt)break;}
    if(i==spins)return kIOReturnTimeout;
    return io_.write32(io_.cookie,GbifHalt,0)?kIOReturnIOError:kIOReturnSuccess;
}
IOReturn NativeAdrenoRing::detach()
{
    if(poisoned_)return kIOReturnBusy;
    if(!attached_)return kIOReturnNotReady;
    if(outstanding())return kIOReturnBusy;
    attached_=false;ring_=nullptr;fence_=nullptr;ring_bytes_=fence_bytes_=0;
    ring_iova_=fence_iova_=0;next_=rptr_shadow_=seqno_=completed_=submissions_=0;
    return kIOReturnSuccess;
}
IOReturn NativeAdrenoRing::submit(const uint32_t *words,size_t word_count,uint32_t *fence)
{
    if(!fence)return kIOReturnBadArgument;
    return submitWords(words,word_count,seqno_+1,false,true,fence);
}
IOReturn NativeAdrenoRing::submitFramed(const uint32_t *words,size_t word_count,uint32_t *fence)
{
    if(!fence)return kIOReturnBadArgument;
    return submitWords(words,word_count,seqno_+1,true,current_,fence);
}
IOReturn NativeAdrenoRing::submitFramed(const uint32_t *words,size_t word_count,uint32_t number,uint32_t *issued)
{
    if(!issued)return kIOReturnBadArgument;*issued=0;
    if(!number || (int32_t)(number-seqno_)<=0)return kIOReturnBadArgument;
    return submitWords(words,word_count,number,true,current_,issued);
}
IOReturn NativeAdrenoRing::submitWords(const uint32_t *words,size_t word_count,uint32_t number,bool framed,bool give_wptr,uint32_t *fence)
{
    if(!fence)return kIOReturnBadArgument;*fence=0;
    if(!attached_ || poisoned_)return kIOReturnNotReady;
    if(!words || !word_count || word_count>SIZE_MAX/sizeof(uint32_t))return kIOReturnBadArgument;
    const uint32_t size_words=(uint32_t)(ring_bytes_/4),mask=size_words-1;
    const bool reset=framed && reset_pending_,table=reset && table_pending_;
    const uint32_t extra=framed?RingPrologueWords+(reset?RingResetWords:0)+(table?RingTableWords+(preempt_?RingTableSnapshotWords:0):0)+RingFramedFenceWords+
        (stamps_?2*RingStampWords:0)+(preempt_?RingPseudoWords+RingYieldWords:0):RingFenceWords;
    if(word_count>size_words-extra-8)return kIOReturnNoResources;
    uint32_t rptr=0;IOReturn status=readRptr(&rptr);
    if(status)return status;
    const uint32_t used=(next_-rptr)&mask;
    if(word_count+extra+8>size_words-used)return kIOReturnNoResources;
    uint32_t at=next_;
    if(framed) {
        status=emitPrologue(at,reset,table,&at,number);
        if(status)return status;
    }
    for(size_t i=0;i<word_count;++i)ring_[(at+i)&mask]=words[i];
    at=(at+(uint32_t)word_count)&mask;
    uint32_t end=0;
    status=framed?emitFramedFence(at,number,&end,preempt_):emitFence(at,number,&end);
    if(status)return status;
    if(native_adreno_diag) {
        const uint32_t slot=native_adreno_ring_log_count&3;
        const uint32_t total=(end-next_)&mask;
        volatile uint32_t *record=native_adreno_ring_log[slot];
        record[0]=seqno_+1;record[1]=next_;record[2]=end;record[3]=total;
        for(uint32_t i=0;i<112;++i)record[4+i]=i<total?ring_[(next_+i)&mask]:0;
        native_adreno_ring_log_count=native_adreno_ring_log_count+1;
    }
    if(cache_.publish(cache_.cookie,ring_,ring_bytes_))return poison();
    if(io_.barrier(io_.cookie))return poison();
    if(give_wptr) {if(writeWptr(end))return kIOReturnIOError;}
    else restore_wptr_=true;
    next_=end;seqno_=number;*fence=number;++submissions_;
    if(reset)reset_pending_=false;
    if(table) {table_pending_=false;native_adreno_table_switches[0]=native_adreno_table_switches[0]+1;}
    return kIOReturnSuccess;
}
NativeAdrenoRingFence NativeAdrenoRing::observeFence(uint32_t fence,
    const NativeAdrenoRingClock *clock,uint32_t timeout_us,uint32_t *observed)
{
    if(observed)*observed=0;
    if(!attached_ || poisoned_)return NativeAdrenoRingFencePoisoned;
    if(!fence || fence>seqno_)return NativeAdrenoRingFenceArgument;
    uint64_t start=clock && clock->now_us?clock->now_us(clock->cookie):0;
    for(;;) {
        if(cache_.acquire(cache_.cookie,fence_,fence_bytes_)) {poison();return NativeAdrenoRingFencePoisoned;}
        const uint32_t value=fence_[1];
        if(observed)*observed=value;
        if(value>seqno_) {poison();return NativeAdrenoRingFencePoisoned;}
        if(value>=fence)return NativeAdrenoRingFenceComplete;
        if(!clock || !clock->now_us)return NativeAdrenoRingFenceTimeout;
        if(clock->now_us(clock->cookie)-start>=timeout_us)return NativeAdrenoRingFenceTimeout;
        if(clock->idle && clock->idle(clock->cookie))return NativeAdrenoRingFenceTimeout;
    }
}
NativeAdrenoRingFence NativeAdrenoRing::wait(uint32_t fence,const NativeAdrenoRingClock *clock,
    uint32_t timeout_us,uint32_t *observed)
{
    if(observed)*observed=0;
    if(!attached_ || poisoned_)return NativeAdrenoRingFencePoisoned;
    if(!fence || fence>seqno_)return NativeAdrenoRingFenceArgument;
    uint64_t start=clock && clock->now_us?clock->now_us(clock->cookie):0;
    for(;;) {
        if(cache_.acquire(cache_.cookie,fence_,fence_bytes_)) {poison();return NativeAdrenoRingFencePoisoned;}
        const uint32_t value=fence_[1];
        if(observed)*observed=value;
        if(value>=fence) {if(value>seqno_) {poison();return NativeAdrenoRingFencePoisoned;}completed_=value;
            return NativeAdrenoRingFenceComplete;}
        if(!clock || !clock->now_us)return NativeAdrenoRingFenceTimeout;
        if(clock->now_us(clock->cookie)-start>=timeout_us)return NativeAdrenoRingFenceTimeout;
        if(clock->idle && clock->idle(clock->cookie))return NativeAdrenoRingFenceTimeout;
    }
}
