// SPDX-License-Identifier: BSD-2-Clause-Patent
// TB710FU SM8650Q-AB Adreno 750 (0x43051401) native macOS 27.3 kernel driver.
//
// Origin-Commit: breezeczz/UniXNU-caihong@5052611 (PadA750* SM8650/A750 bring-up)
// Upstream-Ref:  UniXNU/UniXNU@0c1bac3d51a3009dca1708b15a5198f4b43d057a (drivers/Adreno740)
//
// TB710FU deltas from caihong:
//   1. Native 4 KiB CPU pages (PAGE_SIZE == 4096, TG0=0, TG1=2), using unmodified
//      4 KiB UniXNU Adreno740 VM/BO/Publish/UserClient core.
//   2. Local stock firmware (gmu_gen70900.bin, gen70900_sqe.fw, Lenovo-signed
//      gen70900_zap.mbn) is extracted synchronously from NGPUADD2 RAM addon
//      (native_ram_block_gpu_addon) during native_tb710fu_services_start() before
//      kern_exec releases the addon, and SHA-256 verified before any register write.
//   3. Keeps Gate 1 GopDisplay (3200x2000) + SourceStorage + COM5 CDC intact;
//      gated off by default unless gpu-metal=1 or gpu-power>=1 is passed.

#include "Tb710fuA750.h"
#include "../Tb710fuPowerPolicy.h"
#include "Tb710fuAddon.h"
#include "GpuPowerBoard.h"
#include "QcomRpmh.h"
#include "ShengGmu.h"
#include "ShengGmuCommandDb.h"
#include "ShengGmuCommandDbSource.h"
#include "ShengGmuSource.h"
#include "Tb710fuA750CpSource.h"
#include "Tb710fuA750DcvsSource.h"
#include "Tb710fuA750HfiSource.h"
#include "Tb710fuA750ZapSource.h"
#include "Tb710fuQualcommScm.h"

#include "AdrenoFirmware.h"
#include "AdrenoPM4.h"
#include "ArmSmmu4KMmio.h"
#include "ArmSmmu4KStreams.h"
#include "NativeAdrenoABI.h"
#include "NativeAdrenoCpInit.h"
#include "NativeAdrenoGpuContext.h"
#include "NativeAdrenoMemory.h"
#include "NativeAdrenoPwrup.h"
#include "NativeAdrenoRing.h"
#include "NativeAdrenoSha256.h"
#include "NativeAdrenoSubmit.h"
#include "NativeAdrenoTimer.h"

#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <kern/clock.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <libkern/OSKextLib.h>
#include <libkern/c++/OSSymbol.h>
#include <libkern/libkern.h>
#include <mach/kmod.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include <string.h>

extern "C" {
extern kmod_info_t g_kernel_kmod_info;
extern int get_preemption_level(void);
IOReturn armcpu_spi_attach(uint32_t intid, bool edge, void (*handler)(void *), void *context,
                           uint32_t *state, uint64_t *count);
IOReturn armcpu_spi_mask(uint32_t intid, bool masked);

IOReturn native_adreno_publish(NativeAdrenoVm *, NativeAdrenoSubmit *, NativeAdrenoRing *,
                               const NativeAdrenoRingClock *, const NativeAdrenoTimer *,
                               const NativeAdrenoAbiDeviceInfo *, uint32_t, uint32_t);
void native_adreno_set_restart(NativeAdrenoRestart, void *);
void native_adreno_gpu_interrupt(uint32_t);
uint32_t native_adreno_publish_stats(uint32_t *);
bool native_adreno_fences(uint32_t *, uint32_t *);
uint64_t tb710fu_touch_last_mach(void);
bool tb710fu_backlight_is_off(void);
void tb710fu_a750_accelerator_init(void) __asm__("__GLOBAL__sub_I_NativeAdrenoAccelerator.cpp");
IOService *native_adreno_accelerator_allocate(void);
unsigned native_adreno_accelerator_instance_size(void);

extern volatile uint32_t native_adreno_wc_enabled;
extern volatile uint32_t native_adreno_io_coherent;
extern volatile uint32_t native_adreno_owned_coherent;
extern volatile uint32_t native_adreno_global_fault[4];
extern volatile uint32_t native_adreno_cp_aperture[4];
extern volatile uint32_t native_adreno_table_switches[8];
extern volatile uint32_t native_adreno_cp_check[6];
extern volatile uint32_t native_adreno_bo_memory[8];
extern volatile uint32_t native_adreno_import_memory[4];

struct NativeAdrenoMetalDiagView {
    uint32_t opens, busy, bad, closes, reports, property_reads, foreign_opens, foreign_type;
    uint32_t name_reads, calls, last_selector, last_status, ext_entries, ext_selector, ext_status;
    uint32_t ext_in, ext_out, tunnel_calls, probes, sel_bits[8], mb_maps, mb_calls;
    uint32_t marks_total, marks[16], chk_macf, chk_res, chk_type, type_pass_lo, type_pass_hi;
    uint32_t attach_status, inflight, inflight_since_calls, forced_unmaps;
    char opener[3][17];
    char reader[3][17];
    char name_reader[17];
    char starter[3][17];
    char report[64];
    char report2[64];
    uint32_t grants;
};
extern NativeAdrenoMetalDiagView native_adreno_metal_diag;

volatile uint32_t native_gpu_dcvs[15];

// Official NativeAdrenoPublish.cpp declares these two strong symbols for optional
// fb-gpu=1 presenter handoff. On TB710FU, GopDisplay stays in GOP CPU-present
// mode (fb-gpu=0), where NativeGOPPresenter itself returns NotReady / nullptr.
IOReturn native_gop_handoff_call(uint32_t op, task_t task, const void *in, size_t inSize,
                                 void *out, size_t outSize)
{
    (void)op; (void)task; (void)in; (void)inSize; (void)out; (void)outSize;
    return kIOReturnNotReady;
}

IOMemoryDescriptor *native_gop_handoff_memory(void)
{
    return nullptr;
}

// Optional UFS pipeline-cache export hook (NativeAdrenoPublish.cpp declares it
// weak_import, which static XNU ld requires resolved). Returning -1 matches the
// absent-provider behavior when optional UFS BootLog export is disabled.
int boot_log_export_put(uint32_t generation, uint32_t total, uint32_t offset,
                        const void *data, uint32_t size)
{
    (void)generation; (void)total; (void)offset; (void)data; (void)size;
    return -1;
}
}

namespace {

// ---- Board physical addresses & constants (TB710FU SM8650Q-AB adt-input.dts) ----
constexpr uint64_t kGccGpuBase      = 0x00171000ull;
constexpr uint64_t kGccVoteBase     = 0x00152000ull;
constexpr uint64_t kGpuCcBase       = 0x03d90000ull;
constexpr uint64_t kGpuCcBytes      = 0x9800ull;
constexpr unsigned kCxGdscr         = 0x9108u;
constexpr unsigned kCxHwCtrl        = 0x9168u;
constexpr unsigned kGxCfgGdsc       = 0x9060u;
constexpr uint64_t kSmmuBase        = 0x03da0000ull;
constexpr uint64_t kSmmuBytes       = 0x40000ull;
constexpr unsigned kGpuCbSctlr      = 0x20000u;
constexpr unsigned kGmuCbSctlr      = 0x21000u;
constexpr unsigned kGmuBank         = 1u;
constexpr uint32_t kStockActlr      = 0x32bu;
constexpr unsigned kGlobalSmmuSpi   = 705u;
constexpr unsigned kGpuSmmuSpi      = 709u;
constexpr unsigned kGmuSmmuSpi      = 710u;
constexpr unsigned kGpuIrqSpi       = 332u;
constexpr uint64_t kRscDrv2Base     = 0x17a20000ull;
constexpr unsigned kRscTcsOffset    = 0xd00u;
constexpr uint32_t kCxProxyLevel    = 0x180u;
constexpr size_t   kCpuPage         = 4096u;
constexpr size_t   kGpuPage         = 4096u;
constexpr uint64_t kOutputLimit     = 1ull << 36;
constexpr size_t   kSqePayloadBytes = TB710FU_A750_SQE_BYTES - sizeof(uint32_t);
constexpr size_t   kSqeMapBytes     = (kSqePayloadBytes + kGpuPage - 1u) & ~(kGpuPage - 1u);

struct GmuExtent { uint32_t iova, bytes; bool executable; };
constexpr GmuExtent kGmuExtents[] = {
    {0x00004000u, 0x00ffc000u, true},   // icache (16 MiB - 16 KiB)
    {0x60000000u, 0x00004000u, false},  // dummy
    {0x60004000u, 0x00004000u, false},  // log
    {0x60008000u, 0x00004000u, false},  // HFI
    {0x60400000u, 0x00007000u, false},  // debug
};
constexpr GmuExtent kGpuKernelExtents[] = {
    {0x100000u, static_cast<uint32_t>(kSqeMapBytes), true},
    {0x200000u, 0x8000u, false},
    {0x300000u, 0x1000u, false},
    {0x301000u, 0x1000u, false},
    {0x302000u, 0x1000u, false},
};

// ---- Small MMIO & buffer helpers ----
inline uint32_t mmioRead32(uintptr_t base, unsigned offset)
{
    return *reinterpret_cast<const volatile uint32_t *>(base + offset);
}

inline void mmioWrite32(uintptr_t base, unsigned offset, uint32_t value)
{
    *reinterpret_cast<volatile uint32_t *>(base + offset) = value;
}

IOMemoryMap *mapMmio(uint64_t physical, uint64_t length, bool writable = false)
{
    IOMemoryDescriptor *desc = IOMemoryDescriptor::withPhysicalAddress(
        physical, length, writable ? kIODirectionInOut : kIODirectionIn);
    if (!desc) return nullptr;
    const IOOptionBits opts = kIOMapInhibitCache | (writable ? 0u : kIOMapReadOnly);
    IOMemoryMap *map = desc->map(opts);
    desc->release();
    return map;
}

struct DmaBuffer {
    IOBufferMemoryDescriptor *memory = nullptr;
    IOMemoryMap *mapping = nullptr;
    uint64_t physical = 0;
    void *cpu = nullptr;
    size_t bytes = 0;
};

IOReturn allocDmaBuffer(DmaBuffer &buf, size_t bytes, bool contiguous, bool writeCombine)
{
    const size_t capacity = (bytes + kCpuPage - 1u) & ~(kCpuPage - 1u);
    const IOOptionBits baseOpts = static_cast<IOOptionBits>(kIODirectionInOut) |
                                  static_cast<IOOptionBits>(kIOMemoryMapperNone);
    const IOOptionBits cache = writeCombine ? kIOMapWriteCombineCache : kIOMapDefaultCache;
    IOBufferMemoryDescriptor *mem = contiguous
        ? IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
              kernel_task, baseOpts | kIOMemoryPhysicallyContiguous, capacity,
              (kOutputLimit - 1ull) & ~(kCpuPage - 1ull))
        : IOBufferMemoryDescriptor::inTaskWithOptions(
              nullptr, baseOpts | kIOMemoryPageable | cache, capacity, kCpuPage);
    if (!mem) return kIOReturnNoMemory;
    IOReturn kr = mem->prepare();
    if (kr != kIOReturnSuccess) {
        mem->release();
        return kr;
    }
    IOMemoryMap *map = contiguous ? nullptr : mem->createMappingInTask(kernel_task, 0, kIOMapAnywhere | cache);
    void *cpu = contiguous ? mem->getBytesNoCopy()
                           : (map ? reinterpret_cast<void *>(map->getVirtualAddress()) : nullptr);
    IOByteCount segLen = 0;
    const uint64_t phys = contiguous ? mem->getPhysicalSegment(0, &segLen, kIOMemoryMapperNone) : 0;
    if (!cpu || (map && map->getLength() != capacity) ||
        (reinterpret_cast<uintptr_t>(cpu) & (kCpuPage - 1u)) ||
        (contiguous && (!phys || (phys & (kCpuPage - 1u)) || segLen < capacity || phys > kOutputLimit - capacity))) {
        OSSafeReleaseNULL(map);
        (void)mem->complete();
        mem->release();
        return kIOReturnUnsupported;
    }
    if (writeCombine) {
        for (size_t off = 0; off < capacity; off += kCpuPage) {
            IOByteCount len = 0;
            const uint64_t pa = mem->getPhysicalSegment(off, &len, kIOMemoryMapperNone);
            if (!pa || (pa & (kCpuPage - 1u)) || len < kCpuPage || pa > kOutputLimit - kCpuPage ||
                NativeAdrenoMaintainPhysicalPages(pa, kCpuPage, NativeAdrenoCleanInvalidate) != kIOReturnSuccess) {
                OSSafeReleaseNULL(map);
                (void)mem->complete();
                mem->release();
                return kIOReturnUnsupported;
            }
        }
    }
    bzero(cpu, capacity);
    if (writeCombine) __asm__ volatile("dsb sy" ::: "memory");
    buf.memory = mem;
    buf.mapping = map;
    buf.physical = phys;
    buf.cpu = cpu;
    buf.bytes = capacity;
    return kIOReturnSuccess;
}

void releaseDmaBuffer(DmaBuffer &buf)
{
    OSSafeReleaseNULL(buf.mapping);
    if (buf.memory) {
        (void)buf.memory->complete();
        OSSafeReleaseNULL(buf.memory);
    }
    buf.physical = 0;
    buf.cpu = nullptr;
    buf.bytes = 0;
}

struct ClockWindows { uintptr_t cc, gcc; };

uintptr_t clockRegAddr(void *cookie, unsigned window, uint32_t offset)
{
    const auto &w = *static_cast<const ClockWindows *>(cookie);
    if (window == GPB_WIN_GPUCC && w.cc && offset <= kGpuCcBytes - 4u) return w.cc + offset;
    if (window == GPB_WIN_GCC_GPU && w.gcc && offset <= 0x1000u - 4u) return w.gcc + offset;
    return 0;
}

gpb_io makeClockIo(ClockWindows &w)
{
    gpb_io io{};
    io.cookie = &w;
    io.read32 = [](void *c, unsigned win, uint32_t off, uint32_t *val) {
        const uintptr_t a = clockRegAddr(c, win, off);
        if (!a) return 1;
        *val = mmioRead32(a, 0);
        return *val == UINT32_MAX ? 1 : 0;
    };
    io.write32 = [](void *c, unsigned win, uint32_t off, uint32_t val) {
        const uintptr_t a = clockRegAddr(c, win, off);
        if (!a) return 1;
        mmioWrite32(a, 0, val);
        return 0;
    };
    io.delay_us = [](void *, unsigned us) { IODelay(us); };
    return io;
}

// ---- Driver global lifetime state ----
struct FirmwareBlob {
    uint8_t *data = nullptr;
    size_t bytes = 0;
    int status = -1;
};

uint32_t gPrepOnce = 0;
uint32_t gStartOnce = 0;
uint32_t gTargetStage = 0;
uint32_t gReachedStage = 0;

FirmwareBlob gFwGmu, gFwSqe, gFwZap;

// SMMU + GMU lifetime resources (never torn down once hardware touches them)
IOMemoryMap *gSmmuMap = nullptr;
IOMemoryMap *gGmuMaps[ShengGmuWindows] = {};
DmaBuffer gGmuBuffers[5];
DmaBuffer gGmuTables;
DmaBuffer gZapMeta;
ArmSmmu4KMmio gSmmuMmio{};
ArmSmmu4KIo gSmmuIo{};
ArmSmmu4KConfig gGmuTableCfg{};
ArmSmmu4KResult gGmuTableRes{};
ArmSmmu4KContextConfig gGmuSmmuCfg{};
ArmSmmu4KStreamState gGmuSmmuRoute{};
ShengGmuDevice gGmuDevice{};
ShengGmuMmio gGmuMmio{};
ShengGmuIo gGmuRawIo{};

volatile uint32_t gSmmuGlobalFault = 0;
volatile uint32_t gSmmuGmuFault = 0;
volatile uint32_t gSmmuGpuFault = 0;
volatile uint32_t gGmuDmaPhase = 0;

// CP / GPU / Graphics lifetime resources
void *gGpuKernelCpu[5] = {};
NativeAdrenoRing gCpRing;
NativeAdrenoSubmit gSubmit;
NativeAdrenoTimer gTimer;
IOService *gAccelerator = nullptr;
bool gGraphicsLive = false;
int32_t gScmInit = -1, gScmAvail = -1, gScmAperture = -1;
uint32_t gScmApertureSupported = 0;
uint32_t gCoherenceStage = 0;
uint32_t gCoherenceCounts[2][3] = {};
uint32_t gDcvsState = 0, gDcvsPeakMHz = 0, gDcvsBusy = 0;
uint64_t gDcvsDisplayWaitMach = 0;
volatile uint64_t gDcvsPendingSubmitWake = 0;
volatile uint32_t gDcvsSubmitWakes = 0;
int gDcvsTempDeciC = 0;
uint32_t gDcvsBcl = 0;

struct GpuLlccSliceState {
    uint32_t stage = 0;
    uint32_t version = 0, banks = 0, config = 0, ways = 0, before = 0, after = 0, route[2] = {};
};
GpuLlccSliceState gLlccGfx{}, gLlccHtw{};

volatile uint32_t gGpuIrqReady = 0;
volatile uint32_t gGpuIdleEvent = 0;
volatile uint32_t gGpuIdleWaiters = 0;
volatile uint32_t gGpuIdleWakeGen = 0;

// Diagnostic report strings (printed live and dumped on COM5 "gpu")
char gRepFw[192] = "not-prepared";
char gRepCx[220] = "not-run";
char gRepSmmu[220] = "not-run";
char gRepGmuClk[220] = "not-run";
char gRepGmuDma[240] = "not-run";
char gRepGmuFw[280] = "not-run";
char gRepHfi[240] = "not-run";
char gRepGx[220] = "not-run";
char gRepGpuDma[240] = "not-run";
char gRepCp[260] = "not-run";
char gRepZap[240] = "not-run";
char gRepClientVm[220] = "not-run";
char gRepGraphics[220] = "not-run";

NativeAdrenoAbiDeviceInfo gDeviceInfo{
    0x43051401u, 3u << 20, 0x01000000ull, 0x1fffffffff000ull,
    GpuClientVaStart, (1ull << 39) - GpuClientVaStart,
    16u, 6u, 1u, 4u, NativeAdrenoDeviceClientIova, 0u,
};

uint32_t parseRequestedStage()
{
    uint32_t metal = 0, power = 0;
    const bool hasMetal = PE_parse_boot_argn("gpu-metal", &metal, sizeof(metal)) && metal >= 1u;
    const bool hasPower = PE_parse_boot_argn("gpu-power", &power, sizeof(power)) && power >= 1u;
    if (hasMetal) return power >= 1u && power < 9u ? power : 9u;
    if (hasPower) return power > 9u ? 9u : power;
    return 0u;
}

// ---- Stage 0: Synchronous NGPUADD2 RAM firmware extraction + SHA-256 ----
int loadOneFirmware(const char *addonPath, size_t expectedBytes, const uint8_t expectedSha[32], FirmwareBlob &out)
{
    uint8_t *buf = nullptr;
    const int rc = tb710fu_a750_addon_extract(addonPath, expectedBytes, &buf);
    if (rc != TB710FU_ADDON_OK || !buf) {
        out.status = rc ? rc : -1;
        return out.status;
    }
    uint8_t digest[32];
    NativeAdrenoSha256::hash(buf, expectedBytes, digest);
    if (memcmp(digest, expectedSha, sizeof(digest)) != 0) {
        tb710fu_a750_addon_free(buf, expectedBytes);
        out.status = -100;
        return out.status;
    }
    out.data = buf;
    out.bytes = expectedBytes;
    out.status = 0;
    return 0;
}

// ---- Fault IRQ handler ----
void handleSmmuFault(uintptr_t base, unsigned offset, uint32_t mask, volatile uint32_t *record, unsigned spi)
{
    const uint32_t value = mmioRead32(base, offset);
    const uint32_t fault = value == UINT32_MAX ? value : (value & mask);
    if (!fault) return;
    if (spi == kGlobalSmmuSpi) {
        __atomic_fetch_add(&native_adreno_global_fault[0], 1u, __ATOMIC_RELAXED);
        __atomic_store_n(&native_adreno_global_fault[1], fault, __ATOMIC_RELEASE);
    }
    uint32_t unset = 0;
    __atomic_compare_exchange_n(record, &unset, fault, false, __ATOMIC_RELEASE, __ATOMIC_RELAXED);
    if (fault != UINT32_MAX) {
        mmioWrite32(base, offset, fault);
        __asm__ volatile("dsb sy" ::: "memory");
    }
    if (fault == UINT32_MAX || (mmioRead32(base, offset) & fault)) {
        (void)armcpu_spi_mask(spi, true);
    }
}

// ---- Ring / CP / HFI low-level I/O ----
int cpRead32(void *cookie, uint32_t reg, uint32_t *value)
{
    const auto &io = *static_cast<const ShengGmuIo *>(cookie);
    return io.read32(io.cookie, ShengGmuGpu, static_cast<size_t>(reg) * 4u, value);
}

// Fast cold-start wakeup when a GPU submission arrives while GX is parked at
// idle clocks (<= level 2 / 231-310 MHz) with a lit panel. Zero overhead once
// the GPU is already active (>= level 3).
void notifyGpuSubmit()
{
    if (!__atomic_load_n(&gGraphicsLive, __ATOMIC_ACQUIRE)) return;
    if (__atomic_load_n(&gDcvsState, __ATOMIC_ACQUIRE) != 3u) return;
    if (__atomic_load_n(&native_gpu_dcvs[1], __ATOMIC_RELAXED) > 2u) return;
    if (tb710fu_backlight_is_off()) return;
    const uint64_t now = mach_absolute_time();
    const uint64_t stamp = now ? now : 1ull;
    uint64_t empty = 0;
    if (__atomic_compare_exchange_n(&gDcvsPendingSubmitWake, &empty, stamp, false,
                                    __ATOMIC_ACQ_REL, __ATOMIC_RELAXED)) {
        tb710fu_interaction_started(stamp);
    }
}

int cpWrite32(void *cookie, uint32_t reg, uint32_t value)
{
    const auto &io = *static_cast<const ShengGmuIo *>(cookie);
    const int rc = io.write32(io.cookie, ShengGmuGpu, static_cast<size_t>(reg) * 4u, value);
    if (!rc && reg == TB_CP_CP_RB_WPTR) notifyGpuSubmit();
    return rc;
}

int hfiCoreRead32(uint32_t reg, uint32_t &value)
{
    auto &io = gGmuDevice.io;
    return io.read32(io.cookie, ShengGmuCore, static_cast<size_t>(reg) * 4u - SHENG_GMU_CORE_GPU_DELTA, &value);
}

int hfiCoreWrite32(uint32_t reg, uint32_t value)
{
    auto &io = gGmuDevice.io;
    return io.write32(io.cookie, ShengGmuCore, static_cast<size_t>(reg) * 4u - SHENG_GMU_CORE_GPU_DELTA, value) ||
           io.barrier(io.cookie);
}

bool hfiHealthy()
{
    uint32_t reset = 0, ready = 0, ao = 0, cm3 = 0;
    return !__atomic_load_n(&gSmmuGlobalFault, __ATOMIC_ACQUIRE) &&
           !__atomic_load_n(&gSmmuGmuFault, __ATOMIC_ACQUIRE) &&
           !hfiCoreRead32(REG_GMU_CM3_SYSRESET, reset) && reset == 0 &&
           !hfiCoreRead32(REG_GMU_HFI_CTRL_STATUS, ready) && (ready & 1u) &&
           !hfiCoreRead32(REG_GMU_AO_HOST_INTERRUPT_STATUS, ao) && !(ao & SHENG_GMU_AO_FATAL_MASK) &&
           !hfiCoreRead32(REG_GMU_GMU2HOST_INTR_INFO, cm3) && !(cm3 & SHENG_GMU_CM3_FATAL_MASK);
}

const NativeAdrenoRingClock kRingClock{
    nullptr,
    [](void *) -> uint64_t {
        uint64_t ns = 0;
        absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
        return ns / 1000u;
    },
    [](void *) -> int {
        if (__atomic_load_n(&gGpuIrqReady, __ATOMIC_ACQUIRE) &&
            ml_get_interrupts_enabled() && !ml_at_interrupt_context() && get_preemption_level() == 0) {
            const uint32_t gen = __atomic_load_n(&gGpuIdleWakeGen, __ATOMIC_ACQUIRE);
            __atomic_add_fetch(&gGpuIdleWaiters, 1u, __ATOMIC_ACQ_REL);
            if (assert_wait_timeout(event_t(&gGpuIdleEvent), THREAD_UNINT, 1000, NSEC_PER_USEC) == THREAD_WAITING) {
                if (__atomic_load_n(&gGpuIdleWakeGen, __ATOMIC_ACQUIRE) != gen) {
                    clear_wait(current_thread(), THREAD_AWAKENED);
                } else {
                    (void)thread_block(THREAD_CONTINUE_NULL);
                }
            }
            __atomic_sub_fetch(&gGpuIdleWaiters, 1u, __ATOMIC_ACQ_REL);
            return 0;
        }
        IODelay(100);
        return 0;
    },
};

// ---- Stage 2: GCC + RPMh cx.lvl/mx.lvl + CX GDSC ----
int stageCxActivate(uint32_t &outMemnoc, uint32_t &outDvm)
{
    IOMemoryMap *gcc = mapMmio(kGccGpuBase, 0x1000, true);
    if (!gcc) return -1;
    const uintptr_t gccBase = gcc->getVirtualAddress();
    uint32_t cfg = mmioRead32(gccBase, GPB_GCC_GPU_CFG_AHB);
    outMemnoc = mmioRead32(gccBase, GPB_GCC_GPU_MEMNOC_GFX);
    outDvm = mmioRead32(gccBase, GPB_GCC_GPU_SNOC_DVM_GFX);
    if (cfg != UINT32_MAX && !(cfg & GPB_CBCR_ENABLE)) {
        mmioWrite32(gccBase, GPB_GCC_GPU_CFG_AHB, cfg | GPB_CBCR_ENABLE);
        IODelay(10);
        cfg = mmioRead32(gccBase, GPB_GCC_GPU_CFG_AHB);
    }
    gcc->release();
    if (cfg == UINT32_MAX || !(cfg & GPB_CBCR_ENABLE)) {
        snprintf(gRepCx, sizeof(gRepCx), "fail gcc cfg=%08x memnoc=%08x dvm=%08x", cfg, outMemnoc, outDvm);
        return -2;
    }

    IOMemoryMap *db = mapMmio(SHENG_GMU_COMMAND_DB_BASE, SHENG_GMU_COMMAND_DB_BYTES);
    auto *copy = db ? static_cast<uint8_t *>(IOMallocData(SHENG_GMU_COMMAND_DB_BYTES)) : nullptr;
    QcomRpmhResource cx{}, mx{};
    int cxSt = QcomRpmhNoDb, mxSt = QcomRpmhNoDb;
    if (copy) {
        for (size_t off = 0; off < SHENG_GMU_COMMAND_DB_BYTES; off += 4u) {
            const uint32_t v = mmioRead32(db->getVirtualAddress(), static_cast<unsigned>(off));
            memcpy(copy + off, &v, 4u);
        }
        cxSt = qcom_cmd_db_find(copy, SHENG_GMU_COMMAND_DB_BYTES, "cx.lvl", &cx);
        mxSt = qcom_cmd_db_find(copy, SHENG_GMU_COMMAND_DB_BYTES, "mx.lvl", &mx);
        IOFreeData(copy, SHENG_GMU_COMMAND_DB_BYTES);
    }
    OSSafeReleaseNULL(db);
    uint32_t cxIdx = 0, mxIdx = 0;
    if (cxSt || mxSt || qcom_rpmh_level_index(&cx, kCxProxyLevel, &cxIdx) ||
        qcom_rpmh_level_index(&mx, kCxProxyLevel, &mxIdx)) {
        snprintf(gRepCx, sizeof(gRepCx), "fail cmd-db cx=%d mx=%d", cxSt, mxSt);
        return -3;
    }

    IOMemoryMap *rsc = mapMmio(kRscDrv2Base, 0x10000, true);
    IOMemoryMap *cc = mapMmio(kGpuCcBase, kGpuCcBytes, true);
    if (!rsc || !cc) {
        OSSafeReleaseNULL(rsc);
        OSSafeReleaseNULL(cc);
        snprintf(gRepCx, sizeof(gRepCx), "fail map rsc/cc");
        return -4;
    }
    const uintptr_t rscBase = rsc->getVirtualAddress();
    const uintptr_t ccBase = cc->getVirtualAddress();
    const uint32_t drvId = mmioRead32(rscBase, 0);
    const QcomRscLayout layout = qcom_rsc_layout(drvId);
    const uintptr_t tcsBase = rscBase + kRscTcsOffset;

    const uint32_t priorIrq = mmioRead32(tcsBase, layout.irq_status);
    const uint32_t control = mmioRead32(tcsBase, layout.control);
    const uint32_t enabled = mmioRead32(tcsBase, layout.cmd_enable);
    const uint32_t waitMask = mmioRead32(tcsBase, layout.wait_for_cmpl);
    if (!(mmioRead32(tcsBase, 0) & 1u) || (priorIrq & 1u) || control || enabled ||
        waitMask == UINT32_MAX || mmioRead32(tcsBase, layout.status) != 1u) {
        snprintf(gRepCx, sizeof(gRepCx), "fail rsc busy drv=%08x ctl=%08x en=%08x", drvId, control, enabled);
        rsc->release(); cc->release();
        return -5;
    }

    const uint32_t addrs[2] = {cx.address, mx.address};
    const uint32_t levels[2] = {cxIdx, mxIdx};
    QcomRpmhWrite writes[12];
    const unsigned nReq = qcom_rpmh_active_request(&layout, 0, addrs, levels, 2, writes, 12);
    for (unsigned i = 0; i < nReq; ++i) {
        mmioWrite32(tcsBase, writes[i].offset, writes[i].value);
    }
    uint32_t doneIrq = 0;
    for (unsigned us = 0; us < 20000; us += 10) {
        doneIrq = mmioRead32(tcsBase, layout.irq_status);
        if (doneIrq & 1u) break;
        IODelay(10);
    }
    const uint32_t cmdSt0 = mmioRead32(tcsBase, 0x40);
    const uint32_t cmdSt1 = mmioRead32(tcsBase, 0x40 + layout.cmd_stride);
    constexpr uint32_t kAmc = 1u << 16;
    mmioWrite32(tcsBase, layout.control, kAmc);
    const unsigned nFin = qcom_rpmh_finish(&layout, 0, writes, 12);
    for (unsigned i = 0; i < nFin; ++i) {
        mmioWrite32(tcsBase, writes[i].offset, writes[i].value);
    }
    mmioWrite32(tcsBase, layout.wait_for_cmpl, waitMask);
    rsc->release();

    constexpr uint32_t kRespOk = (1u << 16) | (1u << 8);
    if (doneIrq == UINT32_MAX || !(doneIrq & 1u) ||
        (cmdSt0 & kRespOk) != kRespOk || (cmdSt1 & kRespOk) != kRespOk) {
        snprintf(gRepCx, sizeof(gRepCx), "fail rpmh irq=%08x st=%08x,%08x", doneIrq, cmdSt0, cmdSt1);
        cc->release();
        return -6;
    }

    uint32_t cxVal = mmioRead32(ccBase, kCxGdscr);
    mmioWrite32(ccBase, kCxGdscr, cxVal & ~1u);
    uint32_t cxHw = 0;
    for (unsigned us = 0; us < 2000; ++us) {
        IODelay(1);
        cxHw = mmioRead32(ccBase, kCxHwCtrl);
        if (cxHw != UINT32_MAX && (cxHw & (1u << 31))) break;
    }
    cxVal = mmioRead32(ccBase, kCxGdscr);
    cc->release();
    const bool ok = (cxHw != UINT32_MAX) && (cxHw & (1u << 31)) && !(cxVal & 1u);
    snprintf(gRepCx, sizeof(gRepCx), "ok=%u drv=%08x cx=%08x hw=%08x idx=%u,%u",
             ok ? 1u : 0u, drvId, cxVal, cxHw, cxIdx, mxIdx);
    return ok ? 0 : -7;
}

// ---- Stage 3: GPUCC HUB/AHB/SMMU clocks + SMMU IDR check ----
int stageSmmuClocks(uint32_t memnoc, uint32_t dvm)
{
    if (!(memnoc & 1u) || memnoc == UINT32_MAX || !(dvm & 1u) || dvm == UINT32_MAX) {
        snprintf(gRepSmmu, sizeof(gRepSmmu), "fail memnoc=%08x dvm=%08x", memnoc, dvm);
        return -1;
    }
    IOMemoryMap *cc = mapMmio(kGpuCcBase, kGpuCcBytes, true);
    if (!cc) return -2;
    const uintptr_t ccBase = cc->getVirtualAddress();
    uint32_t ahb = mmioRead32(ccBase, GPB_CC_AHB_CLK);
    uint32_t hlos = mmioRead32(ccBase, GPB_CC_SMMU_VOTE_CLK);
    mmioWrite32(ccBase, GPB_CC_AHB_CLK, ahb | 1u);
    IODelay(10);
    ahb = mmioRead32(ccBase, GPB_CC_AHB_CLK);
    if ((ahb & (1u | (1u << 31))) != 1u) {
        IOMemoryMap *gccVote = mapMmio(kGccVoteBase, 0x1000, true);
        if (!gccVote) { cc->release(); return -3; }
        mmioWrite32(ccBase, 0x9004u, mmioRead32(ccBase, 0x9004u) | 1u);
        mmioWrite32(ccBase, 0x900cu, mmioRead32(ccBase, 0x900cu) | 1u);
        IODelay(10);
        const uintptr_t gv = gccVote->getVirtualAddress();
        mmioWrite32(gv, 0, mmioRead32(gv, 0) | (1u << 15) | (1u << 16));
        IODelay(10);
        gccVote->release();
        ClockWindows cw{ccBase, 0};
        const gpb_io io = makeClockIo(cw);
        gpb_result obs{};
        uint32_t hubCfg = 0;
        unsigned polls = 0;
        if (gpb_rcg_set(&io, &obs, 0x93ecu, 5u, 5u, &hubCfg, &polls)) {
            cc->release();
            snprintf(gRepSmmu, sizeof(gRepSmmu), "fail hub rcg cfg=%08x", hubCfg);
            return -4;
        }
        mmioWrite32(ccBase, 0x93e8u, mmioRead32(ccBase, 0x93e8u) | 1u);
        for (unsigned us = 0; us < 500; us += 10) {
            IODelay(10);
            if (!(mmioRead32(ccBase, 0x93e8u) & (1u << 31))) break;
        }
        mmioWrite32(ccBase, GPB_CC_AHB_CLK, mmioRead32(ccBase, GPB_CC_AHB_CLK) | 1u);
        IODelay(10);
        ahb = mmioRead32(ccBase, GPB_CC_AHB_CLK);
    }
    mmioWrite32(ccBase, GPB_CC_SMMU_VOTE_CLK, hlos | 1u);
    for (unsigned us = 0; us < 500; us += 10) {
        hlos = mmioRead32(ccBase, GPB_CC_SMMU_VOTE_CLK);
        if (!(hlos & (1u << 31))) break;
        IODelay(10);
    }
    const uint32_t cxHw = mmioRead32(ccBase, kCxHwCtrl);
    cc->release();
    if (!(cxHw & (1u << 31)) || (ahb & (1u << 31)) || (hlos & (1u << 31))) {
        snprintf(gRepSmmu, sizeof(gRepSmmu), "fail clks cx=%08x ahb=%08x hlos=%08x", cxHw, ahb, hlos);
        return -5;
    }
    IOMemoryMap *smmu = mapMmio(kSmmuBase, 0x1000);
    if (!smmu) return -6;
    const uintptr_t sb = smmu->getVirtualAddress();
    const uint32_t id0 = mmioRead32(sb, 0x20), id1 = mmioRead32(sb, 0x24), id2 = mmioRead32(sb, 0x28);
    const uint32_t gfsr = mmioRead32(sb, 0x48);
    smmu->release();
    const bool ok = (id0 == 0x4c017e18u && id1 == 0x40000016u && id2 == 0x00005511u && gfsr == 0u);
    snprintf(gRepSmmu, sizeof(gRepSmmu), "ok=%u ahb=%08x hlos=%08x id=%08x/%08x/%08x gfsr=%08x",
             ok ? 1u : 0u, ahb, hlos, id0, id1, id2, gfsr);
    return ok ? 0 : -7;
}

// ---- Stage 4: GMU PLL1 (520 MHz) + GMU RCG (260 MHz) + branches ----
int stageGmuClocks()
{
    constexpr unsigned kPll1 = 0x1000u, kPllL = 0x1bu, kPllAlpha = 0x1555u;
    IOMemoryMap *cc = mapMmio(kGpuCcBase, kGpuCcBytes, true);
    IOMemoryMap *gcc = mapMmio(kGccGpuBase, 0x1000, true);
    if (!cc || !gcc) { OSSafeReleaseNULL(cc); OSSafeReleaseNULL(gcc); return -1; }
    ClockWindows cw{cc->getVirtualAddress(), gcc->getVirtualAddress()};
    const gpb_io io = makeClockIo(cw);
    gpb_result obs{};
    uint32_t mode = mmioRead32(cw.cc, kPll1 + GPB_PLL_MODE);
    uint32_t op = mmioRead32(cw.cc, kPll1 + GPB_PLL_OPMODE);
    if (!gpb_pll_running(mode, op)) {
        if (gpb_pll_configure(&io, &obs, kPll1, kPllL, kPllAlpha)) {
            cc->release(); gcc->release(); return -2;
        }
        mmioWrite32(cw.cc, kPll1 + GPB_PLL_OPMODE, GPB_PLL_RUN);
        for (unsigned us = 0; us < 1500; ++us) {
            mode = mmioRead32(cw.cc, kPll1 + GPB_PLL_MODE);
            if (mode != UINT32_MAX && (mode & GPB_PLL_LOCK_DET)) break;
            IODelay(1);
        }
        if (mode == UINT32_MAX || !(mode & GPB_PLL_LOCK_DET)) {
            cc->release(); gcc->release();
            snprintf(gRepGmuClk, sizeof(gRepGmuClk), "fail pll1 lock mode=%08x", mode);
            return -3;
        }
        mmioWrite32(cw.cc, kPll1 + GPB_PLL_USER_CTL, mmioRead32(cw.cc, kPll1 + GPB_PLL_USER_CTL) | GPB_PLL_OUT_MASK);
        mmioWrite32(cw.cc, kPll1 + GPB_PLL_MODE, mode | GPB_PLL_OUTCTRL);
    }
    uint32_t rcg = 0;
    unsigned polls = 0;
    if (gpb_rcg_set(&io, &obs, 0x9318u, 3u, 3u, &rcg, &polls) || (rcg & 0x71fu) != 0x303u) {
        cc->release(); gcc->release();
        snprintf(gRepGmuClk, sizeof(gRepGmuClk), "fail gmu rcg=%08x", rcg);
        return -4;
    }
    if (gpb_set_bit0(&io, &obs, GPB_WIN_GPUCC, GPB_CC_CXO_CLK) ||
        gpb_set_bit0(&io, &obs, GPB_WIN_GCC_GPU, GPB_GCC_DDRSS_GPU_AXI) ||
        gpb_set_bit0(&io, &obs, GPB_WIN_GCC_GPU, GPB_GCC_GPU_MEMNOC_GFX) ||
        gpb_set_bit0(&io, &obs, GPB_WIN_GPUCC, GPB_CC_CX_GMU_CLK)) {
        cc->release(); gcc->release();
        return -5;
    }
    uint32_t gmuClk = 0;
    for (unsigned us = 0; us < 500; ++us) {
        gmuClk = mmioRead32(cw.cc, GPB_CC_CX_GMU_CLK);
        if (gpb_clock_on(gmuClk) && (gmuClk & GPB_CBCR_ENABLE)) break;
        IODelay(1);
    }
    mode = mmioRead32(cw.cc, kPll1 + GPB_PLL_MODE);
    cc->release(); gcc->release();
    const bool ok = gpb_clock_on(gmuClk) && (gmuClk & GPB_CBCR_ENABLE);
    snprintf(gRepGmuClk, sizeof(gRepGmuClk), "ok=%u pll=%08x rcg=%08x gmu=%08x", ok ? 1u : 0u, mode, rcg, gmuClk);
    return ok ? 0 : -6;
}

// ---- Stage 5: GMU SMMU CB1 (native 4 KiB CPU pages, SID 5, ACTLR=0x32b) ----
IOReturn stageGmuDma()
{
    NativeAdrenoCpuState cpu4k{};
    if (NativeAdrenoQueryCpu4K(&cpu4k) != kIOReturnSuccess) {
        snprintf(gRepGmuDma, sizeof(gRepGmuDma), "fail not-4k tcr=%llx", (unsigned long long)cpu4k.tcr);
        return kIOReturnUnsupported;
    }
    // Hold GMU in reset before building SMMU bank 1.
    IOMemoryMap *core = mapMmio(0x03d68000ull, 0x37000ull, true);
    if (!core) return kIOReturnNoResources;
    const uintptr_t cb = core->getVirtualAddress();
    const uint32_t rst = mmioRead32(cb, REG_GMU_CM3_SYSRESET * 4u - SHENG_GMU_CORE_GPU_DELTA);
    const uint32_t hfi = mmioRead32(cb, REG_GMU_HFI_CTRL_STATUS * 4u - SHENG_GMU_CORE_GPU_DELTA);
    const uint32_t ini = mmioRead32(cb, REG_GMU_CM3_FW_INIT_RESULT * 4u - SHENG_GMU_CORE_GPU_DELTA);
    if (rst > 1u || hfi == UINT32_MAX || (hfi & 1u) || ini != 0u) {
        core->release();
        snprintf(gRepGmuDma, sizeof(gRepGmuDma), "fail gmu busy rst=%08x hfi=%08x ini=%08x", rst, hfi, ini);
        return kIOReturnBusy;
    }
    mmioWrite32(cb, REG_GMU_CM3_SYSRESET * 4u - SHENG_GMU_CORE_GPU_DELTA, 1u);
    __asm__ volatile("dsb sy" ::: "memory");
    core->release();

    gSmmuMap = mapMmio(kSmmuBase, kSmmuBytes, true);
    if (!gSmmuMap) return kIOReturnNoResources;
    const uintptr_t base = gSmmuMap->getVirtualAddress();
    constexpr ArmSmmu4KStream kGmuStream{5u, 5u};
    gSmmuMmio = {reinterpret_cast<volatile unsigned char *>(base), kSmmuBytes};
    ArmSmmu4KStreamResult route{};
    if (ArmSmmu4KBindMmio(&gSmmuMmio, &gSmmuIo) != ArmSmmu4KSuccess ||
        ArmSmmu4KCheckFaultedStreams(&gSmmuIo, &kGmuStream, 1, kGmuBank, &route) != ArmSmmu4KSuccess) {
        return kIOReturnBusy;
    }

    constexpr size_t kTableBytes = 0x10000u;
    IOReturn kr = allocDmaBuffer(gGmuTables, kTableBytes, true, false);
    if (kr != kIOReturnSuccess) return kr;

    size_t maxRanges = 0;
    for (const auto &e : kGmuExtents) maxRanges += e.bytes / kCpuPage;
    auto *ranges = static_cast<ArmSmmu4KRange *>(IOMallocData(maxRanges * sizeof(ArmSmmu4KRange)));
    if (!ranges) return kIOReturnNoMemory;

    size_t rangeCount = 0, leaves = 0;
    for (size_t i = 0; i < 5u && kr == kIOReturnSuccess; ++i) {
        const auto &ext = kGmuExtents[i];
        kr = allocDmaBuffer(gGmuBuffers[i], ext.bytes, false, !ext.executable);
        if (kr != kIOReturnSuccess) break;
        const unsigned perms = ArmSmmu4KRead | ArmSmmu4KWrite |
                               (ext.executable ? (ArmSmmu4KExecute | ArmSmmu4KPrivileged) : 0u);
        const size_t first = rangeCount;
        for (size_t off = 0; off < ext.bytes; off += kCpuPage) {
            IOByteCount seg = 0;
            const uint64_t pa = gGmuBuffers[i].memory->getPhysicalSegment(off, &seg, kIOMemoryMapperNone);
            if (!pa || (pa & (kCpuPage - 1u)) || seg < kCpuPage || pa > kOutputLimit - kCpuPage) {
                kr = kIOReturnUnsupported;
                break;
            }
            if (rangeCount > first && ranges[rangeCount - 1].physical + ranges[rangeCount - 1].bytes == pa) {
                ranges[rangeCount - 1].bytes += kCpuPage;
            } else {
                ranges[rangeCount++] = {ext.iova + off, pa, kCpuPage, perms, 0u, 2u};
            }
        }
        leaves += ext.bytes / kGpuPage;
    }
    if (kr != kIOReturnSuccess) {
        IOFreeData(ranges, maxRanges * sizeof(ArmSmmu4KRange));
        return kr;
    }

    gGmuTableCfg = {32u, 36u, gGmuTables.physical, leaves};
    const auto built = ArmSmmu4KBuild(&gGmuTableCfg, ranges, rangeCount,
                                      static_cast<uint64_t *>(gGmuTables.cpu), kTableBytes / kGpuPage, &gGmuTableRes);
    IOFreeData(ranges, maxRanges * sizeof(ArmSmmu4KRange));
    if (built != ArmSmmu4KSuccess) return kIOReturnNoResources;
    if (NativeAdrenoMaintainOwnedPages(gGmuTables.cpu, kTableBytes, NativeAdrenoCleanInvalidate) != kIOReturnSuccess)
        return kIOReturnIOError;

    uint32_t gIrq = 0, bIrq = 0;
    kr = armcpu_spi_attach(kGlobalSmmuSpi, false, [](void *o) {
        handleSmmuFault(reinterpret_cast<uintptr_t>(o), 0x48u, UINT32_MAX, &gSmmuGlobalFault, kGlobalSmmuSpi);
    }, reinterpret_cast<void *>(base), &gIrq, nullptr);
    if (kr != kIOReturnSuccess || (gIrq & 7u) != 3u) return kr ? kr : kIOReturnNotReady;
    kr = armcpu_spi_attach(kGmuSmmuSpi, false, [](void *o) {
        handleSmmuFault(reinterpret_cast<uintptr_t>(o), kGmuCbSctlr + 0x58u, 0xc00001feu, &gSmmuGmuFault, kGmuSmmuSpi);
    }, reinterpret_cast<void *>(base), &bIrq, nullptr);
    if (kr != kIOReturnSuccess || (bIrq & 7u) != 3u) return kr ? kr : kIOReturnNotReady;

    ArmSmmu4KProgramResult prog{};
    gGmuSmmuCfg = {&gGmuTableCfg, nullptr, &gGmuTableRes, nullptr, 0x4c017e18u, 0x00005511u, 1u, 1u, 0u, 1u, 0u};
    if (ArmSmmu4KProgramDisabledContext(&gSmmuIo, kGmuBank, &gGmuSmmuCfg, 1000u, &prog) != ArmSmmu4KSuccess)
        return kIOReturnIOError;
    mmioWrite32(base, kGmuCbSctlr + 4u, kStockActlr);
    __asm__ volatile("dsb sy" ::: "memory");
    const uint32_t actlr = mmioRead32(base, kGmuCbSctlr + 4u);
    ArmSmmu4KProgramResult inv{};
    if (actlr != kStockActlr ||
        ArmSmmu4KInvalidateAllOwnedContext(&gSmmuIo, kGmuBank, &gGmuSmmuCfg, 1000u, &inv) != ArmSmmu4KSuccess)
        return kIOReturnIOError;
    if (ArmSmmu4KAttachStreams(&gSmmuIo, &gGmuSmmuRoute, &kGmuStream, 1u, kGmuBank, &gGmuSmmuCfg, &route) != ArmSmmu4KSuccess)
        return kIOReturnIOError;

    __atomic_store_n(&gGmuDmaPhase, 6u, __ATOMIC_RELEASE);
    snprintf(gRepGmuDma, sizeof(gRepGmuDma), "ok sctlr=%08x tcr=%08x ttbr0=%llx actlr=%08x tbl=%lu leaves=%lu",
             prog.readback.sctlr, prog.readback.tcr, (unsigned long long)prog.readback.ttbr0,
             actlr, (unsigned long)gGmuTableRes.table_pages, (unsigned long)gGmuTableRes.leaf_pages);
    return kIOReturnSuccess;
}

// ---- Stage 6: GMU firmware load + CM3 start + Gen7 HFI 2.6.1 startup ----
int gmuReleaseWrite(void *cookie, unsigned window, size_t offset, uint32_t value)
{
    if (window == ShengGmuCore && offset == REG_GMU_CM3_SYSRESET * 4u - SHENG_GMU_CORE_GPU_DELTA && value == 0u) {
        if (gGmuRawIo.barrier(cookie)) return 1;
        if (NativeAdrenoMaintainOwnedPages(gGmuBuffers[0].cpu, kGmuExtents[0].bytes, NativeAdrenoClean) != kIOReturnSuccess)
            return 1;
        uint32_t halt = 0;
        const size_t haltOff = REG_GBIF_HALT * 4u;
        if (gGmuRawIo.read32(cookie, ShengGmuGpu, haltOff, &halt) || halt == UINT32_MAX ||
            gGmuRawIo.write32(cookie, ShengGmuGpu, haltOff, 0u) || gGmuRawIo.barrier(cookie) ||
            gGmuRawIo.read32(cookie, ShengGmuGpu, haltOff, &halt) || halt != 0u)
            return 1;
    }
    return gGmuRawIo.write32(cookie, window, offset, value);
}

AdrenoHfiStatus hfiExchange(unsigned id, const uint32_t *data, size_t words,
                            uint32_t &header, uint32_t &error, uint32_t *outVal = nullptr)
{
    if (!hfiHealthy()) return AdrenoHfiWaitError;
    uint64_t deadline = 0;
    clock_interval_to_deadline(1000, NSEC_PER_MSEC, &deadline);
    AdrenoHfiStatus st = AdrenoHfiSend(&gGmuDevice.hfi, id, data, words, &header);
    if (st != AdrenoHfiSuccess) return st;
    uint32_t reply[16];
    size_t replyWords = 0;
    for (unsigned poll = 0; poll < 1000 && mach_absolute_time() < deadline; ++poll) {
        uint32_t intr = 0;
        if (!hfiHealthy() || hfiCoreRead32(REG_GMU_GMU2HOST_INTR_INFO, intr))
            return AdrenoHfiWaitError;
        if (intr & 1u) {
            if (hfiCoreWrite32(REG_GMU_GMU2HOST_INTR_CLR, 1u)) return AdrenoHfiWaitError;
            st = AdrenoHfiPoll(&gGmuDevice.hfi, reply, 16, &replyWords, &error);
            if (st != AdrenoHfiEmpty) {
                if (outVal && st == AdrenoHfiSuccess) {
                    if (replyWords != 1u) return AdrenoHfiCorrupt;
                    *outVal = reply[0];
                }
                return st;
            }
        }
        IOSleep(1);
    }
    return AdrenoHfiTimeout;
}

int stageGmuFirmwareAndHfi()
{
    if (gFwGmu.status != 0 || !gFwGmu.data || gFwGmu.bytes != SHENG_GMU_FIRMWARE_BYTES) {
        snprintf(gRepGmuFw, sizeof(gRepGmuFw), "fail missing-fw status=%d", gFwGmu.status);
        return -1;
    }
    for (unsigned w = 0; w < ShengGmuWindows; ++w) {
        gGmuMaps[w] = mapMmio(sheng_gmu_window_physical[w], sheng_gmu_window_bytes[w], true);
        if (!gGmuMaps[w]) return -2;
        gGmuMmio.windows[w] = {reinterpret_cast<volatile unsigned char *>(gGmuMaps[w]->getVirtualAddress()),
                               sheng_gmu_window_physical[w], sheng_gmu_window_bytes[w]};
    }
    if (ShengGmuBindMmio(&gGmuMmio, &gGmuRawIo) != ShengGmuSuccess) return -3;
    gGmuDevice.io = gGmuRawIo;
    gGmuDevice.io.write32 = gmuReleaseWrite;
    gGmuDevice.services.sha256 = [](void *, const void *p, size_t n, uint8_t d[32]) {
        NativeAdrenoSha256::hash(static_cast<const uint8_t *>(p), n, d);
        return 0;
    };
    gGmuDevice.services.now_us = [](void *, uint64_t *now) {
        uint64_t ns = 0;
        absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
        *now = ns / 1000u;
        return 0;
    };
    gGmuDevice.services.wait_us = [](void *, unsigned us) { IODelay(us); return 0; };

    auto memOf = [](unsigned idx) -> ShengGmuMemory {
        return {static_cast<volatile uint32_t *>(gGmuBuffers[idx].cpu), kGmuExtents[idx].bytes, kGmuExtents[idx].iova};
    };
    const ShengGmuConfig cfg{
        SHENG_GMU_CHIP_ID, gFwGmu.data, gFwGmu.bytes,
        memOf(0), memOf(1), memOf(4), memOf(2), memOf(3),
        SHENG_GMU_STARTUP_TIMEOUT_US / 100u,
    };
    if (hfiCoreWrite32(REG_GMU_CM3_SYSRESET, 1u)) return -4;
    ShengGmuResult res{};
    const ShengGmuStatus st = ShengGmuLoadAndStartHfi(&gGmuDevice, &cfg, &res);
    snprintf(gRepGmuFw, sizeof(gRepGmuFw),
             "st=%u phase=%u fw=%08x hfi=%08x ao=%08x cm3=%08x polls=%u",
             st, res.phase, res.firmware_init_result, res.hfi_status,
             res.ao_fault_status, res.cm3_fault_status, res.poll_reads);
    if (st != ShengGmuSuccess) return -5;

    // Gen7 HFI 2.6.1 startup sequence (msg 15 versioned perf table -> BW -> CoreStart -> Start)
    uint32_t ver = 0;
    if (!hfiHealthy() || hfiCoreRead32(REG_GMU_CM3_DTCM_START + 0xffcu, ver) || ver != 0x20060001u) {
        snprintf(gRepHfi, sizeof(gRepHfi), "fail dtcm-hfi-ver=%08x", ver);
        return -6;
    }
    IOMemoryMap *dbMap = mapMmio(SHENG_GMU_COMMAND_DB_BASE, SHENG_GMU_COMMAND_DB_BYTES);
    auto *dbCopy = dbMap ? static_cast<uint8_t *>(IOMallocData(SHENG_GMU_COMMAND_DB_BYTES)) : nullptr;
    if (!dbCopy) { OSSafeReleaseNULL(dbMap); return -7; }
    for (size_t off = 0; off < SHENG_GMU_COMMAND_DB_BYTES; off += 4u) {
        const uint32_t v = mmioRead32(dbMap->getVirtualAddress(), static_cast<unsigned>(off));
        memcpy(dbCopy + off, &v, 4u);
    }
    dbMap->release();
    ShengGmuVoteInputs votes{};
    votes.chip_id = SHENG_GMU_CHIP_ID;
    const ShengGmuDbStatus dbSt = ShengGmuCommandDbInputs(dbCopy, SHENG_GMU_COMMAND_DB_BYTES, 1u, &votes);
    AdrenoHfiStartupConfig hfiCfg{};
    const AdrenoHfiStartupStatus buildSt = (dbSt == ShengGmuDbSuccess)
        ? ShengGmuBuildStartup(&votes, &hfiCfg) : AdrenoHfiStartupInvalid;
    IOFreeData(dbCopy, SHENG_GMU_COMMAND_DB_BYTES);
    if (buildSt != AdrenoHfiStartupSuccess) {
        snprintf(gRepHfi, sizeof(gRepHfi), "fail votes db=%u build=%u", dbSt, buildSt);
        return -8;
    }

    uint32_t stockDvfs = 0;
    if (!PE_parse_boot_argn("gpu-stock-dvfs", &stockDvfs, sizeof(stockDvfs)) || stockDvfs != 1u) {
        hfiCfg.gpu_count = 5u; // Off + 4 conservative startup levels (231..422 MHz)
        memset(&hfiCfg.gpu[5], 0, sizeof(hfiCfg.gpu) - 5u * sizeof(hfiCfg.gpu[0]));
    }
    uint32_t payload[160] = {};
    size_t n = 0;
    payload[n++] = 0u;
    payload[n++] = 1u; // HFI_TABLE_GPU_PERF
    payload[n++] = hfiCfg.gpu_count;
    payload[n++] = 3u;
    for (unsigned i = 0; i < hfiCfg.gpu_count; ++i) {
        payload[n++] = hfiCfg.gpu[i].vote;
        payload[n++] = UINT32_MAX;
        payload[n++] = static_cast<uint32_t>(hfiCfg.gpu[i].hz / 1000u);
    }
    payload[n++] = hfiCfg.gmu_count;
    payload[n++] = 2u;
    for (unsigned i = 0; i < hfiCfg.gmu_count; ++i) {
        payload[n++] = hfiCfg.gmu[i].vote;
        payload[n++] = static_cast<uint32_t>(hfiCfg.gmu[i].hz / 1000u);
    }
    uint32_t hdr = 0, err = 0;
    unsigned ackMask = 0;
    AdrenoHfiStatus x = hfiExchange(15u, payload, n, hdr, err);
    if (x == AdrenoHfiSuccess) ackMask |= 1u << 1;
    const AdrenoHfiStartupStage nextStages[] = {AdrenoHfiStageBandwidth, AdrenoHfiStageCoreStart, AdrenoHfiStageStart};
    for (const auto stage : nextStages) {
        if (x != AdrenoHfiSuccess) break;
        uint32_t msgId = 0;
        if (AdrenoHfiStartupEncode(&hfiCfg, stage, &msgId, payload, 160, &n) != AdrenoHfiStartupSuccess) {
            x = AdrenoHfiInvalid;
            break;
        }
        x = hfiExchange(msgId, payload, n, hdr, err);
        if (x == AdrenoHfiSuccess) ackMask |= 1u << static_cast<unsigned>(stage);
    }
    if (x == AdrenoHfiSuccess && !hfiHealthy()) x = AdrenoHfiWaitError;
    snprintf(gRepHfi, sizeof(gRepHfi), "st=%u ack=%08x ver=%08x hdr=%08x err=%08x op=%u",
             x, ackMask, ver, hdr, err, hfiCfg.gpu_count);
    if (x != AdrenoHfiSuccess) {
        gGmuDevice.poisoned = 1u;
        gGmuDevice.hfi.poisoned = 1u;
        (void)hfiCoreWrite32(REG_GMU_CM3_SYSRESET, 1u);
        return -9;
    }
    return 0;
}

// ---- Stage 7: GX power-up via HFI GX_BW_PERF_VOTE + OOB GPU_SET ----
IOReturn stageGxPowerUp()
{
    constexpr uint32_t kGxPwrUp = 1u << 16;
    constexpr uint32_t kOobSet  = 1u << 30;
    constexpr uint32_t kOobAck  = 1u << 31;
    IOMemoryMap *cc = mapMmio(kGpuCcBase, kGpuCcBytes);
    if (!cc || !hfiHealthy()) { OSSafeReleaseNULL(cc); return kIOReturnNotReady; }
    const uintptr_t base = cc->getVirtualAddress();
    const uint32_t gxBefore = mmioRead32(base, kGxCfgGdsc);
    unsigned bw = 0;
    const uint32_t perf = ShengGmuPerfVote(1u, &bw);
    const uint32_t vote[3] = {1u, perf, bw};
    uint32_t hdr = 0, err = 0;
    const AdrenoHfiStatus vst = hfiExchange(30u, vote, 3u, hdr, err);
    if (vst != AdrenoHfiSuccess) {
        cc->release();
        snprintf(gRepGx, sizeof(gRepGx), "fail vote=%u err=%08x", vst, err);
        return kIOReturnIOError;
    }
    uint32_t intr = 0;
    if (hfiCoreRead32(REG_GMU_GMU2HOST_INTR_INFO, intr) || (intr & kOobAck) ||
        hfiCoreWrite32(REG_GMU_HOST2GMU_INTR_SET, kOobSet)) {
        cc->release();
        return kIOReturnIOError;
    }
    IOReturn kr = kIOReturnTimeout;
    uint32_t gxDuring = 0, fence = UINT32_MAX;
    uint64_t deadline = 0;
    clock_interval_to_deadline(20, NSEC_PER_MSEC, &deadline);
    for (unsigned poll = 0; poll < 200 && mach_absolute_time() < deadline; ++poll) {
        if (!hfiHealthy() || hfiCoreRead32(REG_GMU_GMU2HOST_INTR_INFO, intr)) {
            kr = kIOReturnIOError;
            break;
        }
        gxDuring = mmioRead32(base, kGxCfgGdsc);
        if ((intr & kOobAck) && gxDuring != UINT32_MAX && (gxDuring & kGxPwrUp)) {
            kr = hfiCoreRead32(REG_GMU_AO_AHB_FENCE_CTRL, fence) ? kIOReturnIOError : kIOReturnSuccess;
            break;
        }
        IODelay(100);
    }
    cc->release();
    (void)hfiCoreWrite32(REG_GMU_GMU2HOST_INTR_CLR, kOobAck);
    // Keep OOB GPU_SET held while GPU/graphics stays active.
    snprintf(gRepGx, sizeof(gRepGx), "kr=%08x before=%08x during=%08x fence=%08x intr=%08x",
             static_cast<unsigned>(kr), gxBefore, gxDuring, fence, intr);
    return (!kr && fence == 0u) ? kIOReturnSuccess : (kr ? kr : kIOReturnNotReady);
}

// ---- Stage 8: GPU SMMU CB0 via NativeAdrenoGpuContextBringup (39b VA, 36b PA, ACTLR=0x32b) ----
IOReturn stageGpuDma()
{
    if (gFwSqe.status != 0 || !gFwSqe.data || gFwSqe.bytes != TB710FU_A750_SQE_BYTES) {
        snprintf(gRepGpuDma, sizeof(gRepGpuDma), "fail missing-sqe status=%d", gFwSqe.status);
        return kIOReturnNotReady;
    }
    const uintptr_t base = gSmmuMap->getVirtualAddress();
    uint32_t irq = 0;
    IOReturn kr = armcpu_spi_attach(kGpuSmmuSpi, false, [](void *o) {
        handleSmmuFault(reinterpret_cast<uintptr_t>(o), kGpuCbSctlr + 0x58u, 0xc00001feu, &gSmmuGpuFault, kGpuSmmuSpi);
    }, reinterpret_cast<void *>(base), &irq, nullptr);
    if (kr != kIOReturnSuccess || (irq & 7u) != 3u) return kr ? kr : kIOReturnNotReady;

    NativeAdrenoGmuContextReport rep{};
    kr = NativeAdrenoGpuContextBringup(reinterpret_cast<volatile uint8_t *>(base),
                                       gSmmuMap->getLength(), 0u, 2u, 0u, 0u, 1u, 1u, nullptr, &rep);
    const uint32_t actlr = mmioRead32(base, kGpuCbSctlr + 4u);
    auto *ctx = NativeAdrenoGpuContextObject();
    if (kr != kIOReturnSuccess || !ctx || ctx->inputBits() != 39u || rep.output_bits != 36u || actlr != kStockActlr) {
        snprintf(gRepGpuDma, sizeof(gRepGpuDma), "fail kr=%08x in=%u out=%u actlr=%08x",
                 static_cast<unsigned>(kr), ctx ? ctx->inputBits() : 0u, rep.output_bits, actlr);
        return kr ? kr : kIOReturnUnsupported;
    }
    for (unsigned i = 0; i < 5u; ++i) {
        const auto &b = ctx->buffer(i);
        if (!b.mapping() || b.bytes() != kGpuKernelExtents[i].bytes) return kIOReturnUnsupported;
        gGpuKernelCpu[i] = b.mapping();
    }
    memcpy(gGpuKernelCpu[0], gFwSqe.data + sizeof(uint32_t), kSqePayloadBytes);
    kr = NativeAdrenoMaintainOwnedPages(gGpuKernelCpu[0], kSqeMapBytes, NativeAdrenoClean);
    snprintf(gRepGpuDma, sizeof(gRepGpuDma), "ok kr=%08x irq=%08x actlr=%08x tcr=%08x ttbr0=%llx",
             static_cast<unsigned>(kr), irq, actlr, rep.image.tcr, (unsigned long long)rep.image.ttbr0);
    return kr;
}

// ---- SM8650Q-AB LLCC GPU system cache (SCID 9 Graphics 3096 KiB + SCID 11 HTW 512 KiB) ----
// Provenance: TB710FU live-fdt.dtb /soc/cache-controller@25000000 (qcom,pineapple-llcc, llcc-v50,
// llcc_base=0x25000000, llcc_broadcast_base=0x25800000) & caihong PadA750Cp.inc:109-252.
void activateLlccSlice(GpuLlccSliceState &s, unsigned slice, bool tableWalk)
{
    constexpr uint64_t kLlccBase = 0x25000000ull;
    constexpr uint64_t kLlccBroadcast = 0x25800000ull;
    const unsigned capacityKiB = tableWalk ? 512u : 3096u;
    const uint32_t attr = ((capacityKiB * 1024u / 4u / 64u) << 16) | (1u << 4) | (tableWalk ? (1u << 3) : 0u);
    s.stage = 1u;

    IOMemoryMap *common = mapMmio(kLlccBase + 0x34000ull, 0x1000u);
    if (!common) return;
    s.version = mmioRead32(common->getVirtualAddress(), 0u);
    s.banks = mmioRead32(common->getVirtualAddress(), 0xcu) >> 28;
    common->release();
    if ((s.version >> 24) != 5u || s.banks != 4u) return;

    IOMemoryMap *states[4] = {};
    IOMemoryMap *configs[4] = {};
    auto releaseBanks = [&]() {
        for (unsigned i = 0; i < 4u; ++i) {
            OSSafeReleaseNULL(states[i]);
            OSSafeReleaseNULL(configs[i]);
        }
    };

    const uint32_t bit = 1u << slice;
    constexpr unsigned kRegs[] = {0xf00u, 0xf0cu, 0xf10u, 0xf14u, 0xf18u, 0xf1cu,
                                  0xf20u, 0xf24u, 0xf28u, 0xf30u, 0xf2cu};
    constexpr unsigned kRegCount = sizeof(kRegs) / sizeof(kRegs[0]);
    uint32_t original[kRegCount] = {};
    uint32_t wanted[kRegCount] = {};
    bool active = true;
    unsigned emptyBanks = 0u;

    for (unsigned i = 0; i < 4u; ++i) {
        configs[i] = mapMmio(kLlccBase + uint64_t(i) * 0x200000ull + 0x21000ull, 0x1000u);
        states[i] = mapMmio(kLlccBase + uint64_t(i) * 0x200000ull + uint64_t(slice) * 4096ull, 0x1000u);
        if (!configs[i] || !states[i]) { releaseBanks(); return; }
        const uintptr_t cfg = configs[i]->getVirtualAddress();
        s.config = mmioRead32(cfg, 4u + slice * 8u);
        s.ways = mmioRead32(cfg, 0x100u + slice * 4u);
        s.before = mmioRead32(states[i]->getVirtualAddress(), 4u);
        const uint32_t slot0 = mmioRead32(cfg, slice * 8u);
        if (slot0 != 0u || ((s.before & 3u) != 1u && (s.before & 3u) != 2u)) { releaseBanks(); return; }
        const bool empty = (s.config == 0u && s.ways == 0u && (s.before & 3u) == 2u);
        if (empty) ++emptyBanks;
        else if (s.config != attr || s.ways != 0xffffffu) { releaseBanks(); return; }
        for (unsigned j = 0; j < kRegCount; ++j) {
            const uint32_t obs = mmioRead32(cfg, kRegs[j]);
            if ((obs == UINT32_MAX && kRegs[j] != 0xf30u) || (i > 0u && original[j] != obs)) {
                releaseBanks();
                return;
            }
            original[j] = obs;
            wanted[j] = (!tableWalk && kRegs[j] == 0xf2cu) ? (obs | bit) : (obs & ~bit);
            if (!empty && obs != wanted[j]) { releaseBanks(); return; }
        }
        active &= ((s.before & 3u) == 1u);
    }

    if (emptyBanks != 0u) {
        if (emptyBanks != 4u) { releaseBanks(); return; }
        IOMemoryMap *bcast = mapMmio(kLlccBroadcast + 0x21000ull, 0x1000u, true);
        if (!bcast) { releaseBanks(); return; }
        const uintptr_t cfg = bcast->getVirtualAddress();
        for (unsigned j = 0; j < kRegCount; ++j) {
            if (mmioRead32(cfg, kRegs[j]) != original[j]) { bcast->release(); releaseBanks(); return; }
        }
        mmioWrite32(cfg, 4u + slice * 8u, attr);
        mmioWrite32(cfg, 0x100u + slice * 4u, 0xffffffu);
        for (unsigned j = 0; j < kRegCount; ++j) {
            if (original[j] != wanted[j]) mmioWrite32(cfg, kRegs[j], wanted[j]);
        }
        __asm__ volatile("dsb sy" ::: "memory");
        bool verified = true;
        for (unsigned i = 0; i < 4u && verified; ++i) {
            const uintptr_t at = configs[i]->getVirtualAddress();
            s.config = mmioRead32(at, 4u + slice * 8u);
            s.ways = mmioRead32(at, 0x100u + slice * 4u);
            if (s.config != attr || s.ways != 0xffffffu) verified = false;
            for (unsigned j = 0; j < kRegCount && verified; ++j) {
                if (mmioRead32(at, kRegs[j]) != wanted[j]) verified = false;
            }
        }
        if (!verified) {
            for (unsigned j = 0; j < kRegCount; ++j) {
                if (original[j] != wanted[j]) mmioWrite32(cfg, kRegs[j], original[j]);
            }
            mmioWrite32(cfg, 0x100u + slice * 4u, 0u);
            mmioWrite32(cfg, 4u + slice * 8u, 0u);
            __asm__ volatile("dsb sy" ::: "memory");
            bcast->release();
            releaseBanks();
            return;
        }
        bcast->release();
    }

    s.stage = 2u;
    if (!active) {
        IOMemoryMap *ctrl = mapMmio(kLlccBroadcast + uint64_t(slice) * 4096ull, 0x1000u, true);
        if (!ctrl) { releaseBanks(); return; }
        const uintptr_t addr = ctrl->getVirtualAddress();
        mmioWrite32(addr, 0u, 3u);
        __asm__ volatile("dsb sy" ::: "memory");
        mmioWrite32(addr, 0u, 2u);
        __asm__ volatile("dsb sy" ::: "memory");
        for (unsigned us = 0; us < 100u; ++us) {
            active = true;
            for (unsigned i = 0; i < 4u; ++i) {
                s.after = mmioRead32(states[i]->getVirtualAddress(), 4u);
                active &= ((s.after & 0x13u) == 0x11u);
            }
            if (active) break;
            IODelay(1);
        }
        if (!active) { ctrl->release(); releaseBanks(); return; }
        mmioWrite32(addr, 8u, 1u);
        __asm__ volatile("dsb sy" ::: "memory");
        ctrl->release();
    }
    releaseBanks();
    s.stage = 3u;
}

void configureGpuSystemCache()
{
    uint32_t enabled = 1u;
    PE_parse_boot_argn("gpu-system-cache", &enabled, sizeof(enabled));
    if (enabled != 1u) return;

    activateLlccSlice(gLlccGfx, 9u, false);
    if (gLlccGfx.stage != 3u) return;

    auto &io = gGmuDevice.io;
    constexpr uint32_t kSlice = 9u;
    constexpr uint32_t kRoute0 = (kSlice << 10) | (1u << 8);
    constexpr uint32_t kRoute1 = kSlice * 0x2108421u;
    uint32_t prev0 = 0, prev1 = 0;
    if (cpRead32(&io, TB_CP_GBIF_SCACHE_CNTL0, &prev0) ||
        cpRead32(&io, TB_CP_GBIF_SCACHE_CNTL1, &prev1) ||
        prev0 == UINT32_MAX || prev1 == UINT32_MAX) return;
    if (cpWrite32(&io, TB_CP_GBIF_SCACHE_CNTL1, kRoute1) ||
        cpWrite32(&io, TB_CP_GBIF_SCACHE_CNTL0, kRoute0) || io.barrier(io.cookie) ||
        cpRead32(&io, TB_CP_GBIF_SCACHE_CNTL0, &gLlccGfx.route[0]) ||
        cpRead32(&io, TB_CP_GBIF_SCACHE_CNTL1, &gLlccGfx.route[1]) ||
        gLlccGfx.route[0] != kRoute0 || gLlccGfx.route[1] != kRoute1) {
        (void)cpWrite32(&io, TB_CP_GBIF_SCACHE_CNTL0, prev0);
        (void)cpWrite32(&io, TB_CP_GBIF_SCACHE_CNTL1, prev1);
        (void)io.barrier(io.cookie);
        return;
    }
    gLlccGfx.stage = 4u;
    activateLlccSlice(gLlccHtw, 11u, true);
}

// ---- Stage 9: A750 CP init (GMEM=0x01000000/3MiB, UBWC4 NC, a730_protect, a7xx_pwrup, SQE) ----
IOReturn enableCpClockGating()
{
    auto &io = gGmuDevice.io;
    if (hfiCoreWrite32(REG_GPU_GMU_AO_GMU_CGC_MODE_CNTL, TB_CP_A750_GMU_CGC_MODE) ||
        hfiCoreWrite32(REG_GPU_GMU_AO_GMU_CGC_DELAY_CNTL, 0x10111u) ||
        hfiCoreWrite32(REG_GPU_GMU_AO_GMU_CGC_HYST_CNTL, 0x5555u) ||
        cpWrite32(&io, TB_CP_RBBM_CLOCK_CNTL_GLOBAL, 1u) ||
        cpWrite32(&io, TB_CP_RBBM_CGC_GLOBAL_LOAD_CMD, 1u) ||
        cpWrite32(&io, TB_CP_RBBM_CGC_P2S_TRIG_CMD, 1u) ||
        io.barrier(io.cookie))
        return kIOReturnIOError;
    uint32_t st = 0;
    for (unsigned i = 0; i < 10u; ++i) {
        IODelay(1);
        if (cpRead32(&io, TB_CP_RBBM_CGC_P2S_STATUS, &st) || st == UINT32_MAX) return kIOReturnIOError;
        if (st & 1u) {
            return (cpWrite32(&io, TB_CP_RBBM_CLOCK_CNTL_GLOBAL, 0u) || io.barrier(io.cookie))
                ? kIOReturnIOError : kIOReturnSuccess;
        }
    }
    return kIOReturnTimeout;
}

IOReturn initializeCp(bool restarting, uint32_t completed, uint32_t *outRbbm = nullptr)
{
    auto &io = gGmuDevice.io;
    auto wr = [&](uint32_t r, uint32_t v) { return cpWrite32(&io, r, v); };
    auto rd = [&](uint32_t r, uint32_t &v) { return cpRead32(&io, r, &v); };
    auto wr64 = [&](uint32_t r, uint64_t v) { return wr(r, static_cast<uint32_t>(v)) || wr(r + 1u, static_cast<uint32_t>(v >> 32)); };

    if (__atomic_load_n(&gSmmuGpuFault, __ATOMIC_ACQUIRE) || __atomic_load_n(&gSmmuGlobalFault, __ATOMIC_ACQUIRE))
        return kIOReturnNotReady;

    if (!restarting) {
        const auto init = tb710fuScmCall(0x42002801ull, 1u, (1u << 0) | (1u << 3));
        gScmInit = static_cast<int32_t>(init.transport);
        if (init.transport && init.transport != -4) return kIOReturnIOError;
        const auto avail = tb710fuScmCall(0x42000601ull, 1u, 0x02000c1bull);
        gScmAvail = static_cast<int32_t>(avail.transport);
        gScmApertureSupported = (!avail.transport && avail.result) ? 1u : 0u;
        if (gScmApertureSupported) {
            const auto ap = tb710fuScmCall(0x42000c1bull, 4u, 0xffff0000ull, UINT32_MAX, UINT32_MAX, UINT32_MAX);
            gScmAperture = static_cast<int32_t>(ap.transport);
            if (ap.transport) return kIOReturnIOError;
        }
    }

    constexpr uint64_t kUcheTrap = 0x1fffffffff000ull;
    constexpr uint64_t kGmemBase = 0x01000000ull; // 16 MiB — matches NativeMetal NM_ADRENO740_GMEM_BASE
    constexpr uint64_t kGmemBytes = 3u << 20;
    if (wr(TB_CP_RBBM_INT_0_MASK, 0u) || wr(TB_CP_GBIF_HALT, 0u) || wr(TB_CP_RBBM_GBIF_HALT, 0u) ||
        wr(TB_CP_RBBM_GBIF_CLIENT_QOS_CNTL, 0x02120212u) || wr(TB_CP_UCHE_GBIF_GX_CONFIG, 0x010240e0u) ||
        wr(TB_CP_RBBM_PERFCTR_GPU_BUSY_MASKED, UINT32_MAX) ||
        wr64(TB_CP_UCHE_TRAP_BASE, kUcheTrap) || wr64(TB_CP_UCHE_WRITE_THRU_BASE, kUcheTrap) ||
        wr64(TB_CP_UCHE_GMEM_RANGE_MIN, kGmemBase) || wr64(TB_CP_UCHE_GMEM_RANGE_MAX, kGmemBase + kGmemBytes - 1u) ||
        wr(TB_CP_UCHE_CACHE_WAYS, 1u << 23) || wr(TB_CP_CP_AHB_CNTL, 1u) ||
        wr(TB_CP_RBBM_PERFCTR_CNTL, 1u) || wr(TB_CP_RBBM_INTERFACE_HANG_INT_CNTL, 0x40cfffffu) ||
        wr(TB_CP_UCHE_CLIENT_PF, 0x81u) || wr(TB_CP_UCHE_CMDQ_CONFIG, 0x6690eu))
        return kIOReturnIOError;

    uint32_t eco = 0;
    if (rd(TB_CP_RB_CMP_DBG_ECO_CNTL, eco) || wr(TB_CP_RB_CMP_DBG_ECO_CNTL, eco | (1u << 19)) ||
        wr(TB_CP_TPL1_DBG_ECO_CNTL1, 0xc0700u))
        return kIOReturnIOError;

    // Pineapple UBWC 4.0 NC registers (HBB=16, swizzle levels 2/3, macrotile=1, BR+BV GRAS)
    if (wr(TB_CP_RB_NC_MODE_CNTL, (1u << 11) | (1u << 4) | (3u << 1)) ||
        wr(TB_CP_TPL1_NC_MODE_CNTL, 3u << 1) ||
        wr(TB_CP_SP_NC_MODE_CNTL, (2u << 4) | (3u << 1)) ||
        wr(TB_CP_UCHE_MODE_CNTL, 3u << 21) || wr(TB_CP_RBBM_NC_MODE_CNTL, 1u))
        return kIOReturnIOError;
    for (unsigned pipe = 1u; pipe <= 2u; ++pipe) {
        if (wr(TB_CP_CP_APERTURE_CNTL_HOST, pipe << 12) || wr(TB_CP_GRAS_NC_MODE_CNTL, 3u << 5))
            return kIOReturnIOError;
    }
    if (wr(TB_CP_CP_APERTURE_CNTL_HOST, 0u)) return kIOReturnIOError;
    configureGpuSystemCache();

    if (wr(TB_CP_CP_PROTECT_CNTL, 0x0bu)) return kIOReturnIOError;
    for (unsigned i = 0; i < NATIVE_ADRENO_A740_PROTECT_COUNT; ++i) {
        const uint32_t idx = NativeAdrenoA740Protect[i][0];
        const uint32_t val = NativeAdrenoA740Protect[i][1];
        uint32_t rb = 0;
        if (wr(TB_CP_CP_PROTECT + idx, val) || rd(TB_CP_CP_PROTECT + idx, rb) || rb != val)
            return kIOReturnIOError;
    }

    if (const IOReturn cg = enableCpClockGating()) return cg;

    uint32_t pwrupVals[NATIVE_ADRENO_A740_PWRUP_COUNT] = {};
    for (unsigned i = 0; i < NATIVE_ADRENO_A740_PWRUP_COUNT; ++i) {
        if (rd(NativeAdrenoA740PwrupRegs[i], pwrupVals[i])) return kIOReturnIOError;
    }
    size_t written = 0;
    const NativeAdrenoPwrupCounts counts{0u, static_cast<uint32_t>(NATIVE_ADRENO_A740_PWRUP_COUNT), 0u};
    IOReturn kr = NativeAdrenoPwrupList::pack(
        counts, nullptr, nullptr, NativeAdrenoA740PwrupRegs, pwrupVals, nullptr,
        static_cast<uint8_t *>(gGpuKernelCpu[3]), kGpuKernelExtents[3].bytes, &written);
    if (kr != kIOReturnSuccess) return kr;

    if (wr(TB_CP_CP_APRIV_CNTL, 0x6fu) || wr(TB_CP_CP_BV_APRIV_CNTL, 0x0fu) ||
        wr64(TB_CP_CP_SQE_INSTR_BASE, kGpuKernelExtents[0].iova))
        return kIOReturnIOError;

    const NativeAdrenoRingIo ringIo{
        &io, cpWrite32, cpRead32,
        [](void *c) { return static_cast<const ShengGmuIo *>(c)->barrier(static_cast<const ShengGmuIo *>(c)->cookie); },
        nullptr, nullptr,
    };
    const NativeAdrenoRingCache ringCache{
        nullptr,
        [](void *, const volatile uint32_t *, size_t) { __asm__ volatile("dsb oshst" ::: "memory"); return 0; },
        [](void *, volatile uint32_t *, size_t) { __asm__ volatile("dmb oshld" ::: "memory"); return 0; },
    };
    kr = restarting
        ? gCpRing.restart(completed)
        : gCpRing.attach(&ringIo, &ringCache, gGpuKernelCpu[1], kGpuKernelExtents[1].bytes, kGpuKernelExtents[1].iova,
                         gGpuKernelCpu[2], kGpuKernelExtents[2].bytes, kGpuKernelExtents[2].iova);
    if (kr != kIOReturnSuccess) return kr;

    uint32_t bvLo = 0, bvHi = 0;
    const uint64_t bvAddr = kGpuKernelExtents[2].iova + 8u;
    if (wr64(TB_CP_CP_BV_RB_RPTR_ADDR, bvAddr) || io.barrier(io.cookie) ||
        rd(TB_CP_CP_BV_RB_RPTR_ADDR, bvLo) || rd(TB_CP_CP_BV_RB_RPTR_ADDR + 1u, bvHi) ||
        ((uint64_t(bvHi) << 32) | bvLo) != bvAddr)
        return kIOReturnIOError;

    if (wr(TB_CP_CP_SQE_CNTL, 1u) || io.barrier(io.cookie)) return kIOReturnIOError;

    const NativeAdrenoCpInitConfig cpCfg{kGpuKernelExtents[0].iova, kGpuKernelExtents[3].iova, 1u};
    uint32_t unusedFence = 0;
    NativeAdrenoCpInit cpInit;
    kr = cpInit.run(&ringIo, &gCpRing, &cpCfg, &unusedFence, false);
    if (kr != kIOReturnSuccess) return kr;

    uint64_t deadline = 0;
    clock_interval_to_deadline(20, NSEC_PER_MSEC, &deadline);
    uint32_t rp = 0, wp = 0, rbbm = 0, st3 = 0, fault = 0, prot = 0;
    for (unsigned poll = 0; poll < 200 && mach_absolute_time() < deadline; ++poll) {
        if (rd(TB_CP_CP_RB_RPTR, rp) || rd(TB_CP_CP_RB_WPTR, wp) || rd(TB_CP_RBBM_STATUS, rbbm) ||
            rd(TB_CP_RBBM_STATUS3, st3) || rd(TB_CP_CP_HW_FAULT, fault) || rd(TB_CP_CP_PROTECT_STATUS, prot) ||
            __atomic_load_n(&gSmmuGpuFault, __ATOMIC_ACQUIRE) || __atomic_load_n(&gSmmuGlobalFault, __ATOMIC_ACQUIRE))
            return kIOReturnIOError;
        if (rp == 10u && wp == 10u && !(rbbm & (1u << 31)) && fault == 0u && prot == 0u) {
            if (outRbbm) *outRbbm = rbbm;
            if (!restarting) {
                snprintf(gRepCp, sizeof(gRepCp), "ok rp=%u wp=%u rbbm=%08x st3=%08x scm=%d,%d,%u,%d",
                         rp, wp, rbbm, st3, gScmInit, gScmAvail, gScmApertureSupported, gScmAperture);
            }
            return kIOReturnSuccess;
        }
        IODelay(100);
    }
    if (!restarting) {
        snprintf(gRepCp, sizeof(gRepCp), "timeout rp=%u wp=%u rbbm=%08x fault=%08x prot=%08x", rp, wp, rbbm, fault, prot);
    }
    return kIOReturnTimeout;
}

// ---- Stage 10: Lenovo-signed gen70900_zap.mbn PAS auth + CP_SET_SECURE_MODE(0x66) ----
Tb710fuScmResult gpuPasCall(uint32_t cmd, uint32_t args, uint64_t addr, uint64_t bytes)
{
    return tb710fuScmCall(0x42000200ull | cmd, args, 13ull /* GPU PAS ID */, addr, bytes);
}

IOReturn stageZap()
{
    if (gFwZap.status != 0 || !gFwZap.data || gFwZap.bytes != TB_ZAP_IMAGE_BYTES) {
        snprintf(gRepZap, sizeof(gRepZap), "fail missing-zap status=%d", gFwZap.status);
        return kIOReturnNotReady;
    }
    IOReturn kr = allocDmaBuffer(gZapMeta, TB_ZAP_METADATA_BYTES, true, false);
    if (kr != kIOReturnSuccess) return kr;
    auto *meta = static_cast<uint8_t *>(gZapMeta.cpu);
    memcpy(meta, gFwZap.data, TB_ZAP_ELF_HEADER_BYTES);
    memcpy(meta + TB_ZAP_ELF_HEADER_BYTES, gFwZap.data + TB_ZAP_HASH_OFFSET, TB_ZAP_HASH_BYTES);
    kr = NativeAdrenoMaintainOwnedPages(meta, gZapMeta.bytes, NativeAdrenoClean);
    if (kr != kIOReturnSuccess) return kr;

    Tb710fuScmResult rMeta{};
    for (unsigned attempt = 0; attempt < 3u; ++attempt) {
        rMeta = gpuPasCall(1u, 2u | (2u << 6), gZapMeta.physical, 0u);
        if (!rMeta.transport && !rMeta.result) break;
        if (rMeta.transport != -1) break;
        IOSleep(10);
    }
    if (rMeta.transport || rMeta.result) {
        snprintf(gRepZap, sizeof(gRepZap), "fail pas-init %lld:%llx pa=%llx",
                 (long long)rMeta.transport, (unsigned long long)rMeta.result,
                 (unsigned long long)gZapMeta.physical);
        return kIOReturnIOError;
    }
    const auto rMem = gpuPasCall(2u, 3u, TB_ZAP_PHYSICAL_BASE, TB_ZAP_RELOCATED_BYTES);
    if (rMem.transport || rMem.result) {
        snprintf(gRepZap, sizeof(gRepZap), "fail pas-mem %lld:%llx",
                 (long long)rMem.transport, (unsigned long long)rMem.result);
        return kIOReturnIOError;
    }
    {
        IOMemoryDescriptor *desc = IOMemoryDescriptor::withPhysicalAddress(
            TB_ZAP_PHYSICAL_BASE, TB_ZAP_PHYSICAL_BYTES, kIODirectionInOut);
        IOMemoryMap *map = desc ? desc->map(kIOMapWriteCombineCache) : nullptr;
        OSSafeReleaseNULL(desc);
        if (!map || map->getLength() != TB_ZAP_PHYSICAL_BYTES) {
            OSSafeReleaseNULL(map);
            return kIOReturnNoResources;
        }
        const uint8_t *src = gFwZap.data + TB_ZAP_LOAD_OFFSET;
        auto *dst = reinterpret_cast<volatile uint8_t *>(map->getVirtualAddress());
        for (size_t i = 0; i < TB_ZAP_LOAD_FILE_BYTES; ++i) dst[i] = src[i];
        for (size_t i = TB_ZAP_LOAD_FILE_BYTES; i < TB_ZAP_LOAD_MEMORY_BYTES; ++i) dst[i] = 0;
        __asm__ volatile("dsb sy" ::: "memory");
        bool match = true;
        for (size_t i = 0; i < TB_ZAP_LOAD_FILE_BYTES; ++i) {
            if (dst[i] != src[i]) { match = false; break; }
        }
        map->release();
        if (!match) return kIOReturnIOError;
    }
    const auto rAuth = gpuPasCall(5u, 1u, 0u, 0u);
    if (rAuth.transport || rAuth.result) {
        snprintf(gRepZap, sizeof(gRepZap), "fail pas-auth %lld:%llx",
                 (long long)rAuth.transport, (unsigned long long)rAuth.result);
        return kIOReturnIOError;
    }

    uint32_t mode[2] = {}, nop[2] = {}, issued = 0, completed = 0;
    if (AdrenoPM4Type7(0x66u, 1u, mode) != AdrenoPM4Success ||
        AdrenoPM4Type7(0x10u, 1u, nop) != AdrenoPM4Success ||
        gCpRing.submitUnfenced(mode, 2u) || gCpRing.submit(nop, 2u, &issued))
        return kIOReturnIOError;
    if (gCpRing.wait(issued, &kRingClock, 20000u, &completed) != NativeAdrenoRingFenceComplete) {
        snprintf(gRepZap, sizeof(gRepZap), "timeout fence=%u:%u fsr=%08x", issued, completed, gSmmuGpuFault);
        return kIOReturnTimeout;
    }
    snprintf(gRepZap, sizeof(gRepZap), "ok meta=0 mem=0 auth=0 fence=%u:%u", issued, completed);
    return kIOReturnSuccess;
}

// ---- Stage 11: Client per-process VM TTBR0 switch self-test ----
IOReturn stageClientVmCheck()
{
    auto *ctx = NativeAdrenoGpuContextObject();
    if (!ctx || gCpRing.idle(&kRingClock, 20000u)) return kIOReturnNotReady;
    uint64_t kTtbr0 = 0, cTtbr0 = 0, rTtbr0 = 0;
    if (ctx->enableSwitching() || ctx->readTtbr0(&kTtbr0)) return kIOReturnIOError;
    NativeAdrenoProcessVm *client = nullptr;
    IOReturn kr = ctx->createVm(&client);
    if (kr != kIOReturnSuccess || !client || !client->vm()) return kr ? kr : kIOReturnIOError;
    NativeAdrenoMemory bo;
    kr = bo.allocateSystem(kGpuPage, 36u, kGpuPage, false);
    uint64_t handle = 0;
    if (!kr) kr = client->vm()->map(&bo, 0u, GpuClientVaStart, ArmSmmu4KRead | ArmSmmu4KWrite, 0u, 2u, &handle);
    uint32_t issued = 0, completed = 0, word = 0;
    constexpr uint32_t kMagic = 0x54423731u;
    if (!kr) {
        if (ctx->writeTtbr0(client->vm()->ttbr0()) || ctx->readTtbr0(&cTtbr0) || cTtbr0 != client->vm()->ttbr0()) {
            kr = kIOReturnIOError;
        } else {
            uint32_t words[4] = {0u, static_cast<uint32_t>(GpuClientVaStart),
                                 static_cast<uint32_t>(GpuClientVaStart >> 32), kMagic};
            if (AdrenoPM4Type7(0x3du, 3u, words) != AdrenoPM4Success || gCpRing.submit(words, 4u, &issued))
                kr = kIOReturnIOError;
            else if (gCpRing.wait(issued, &kRingClock, 20000u, &completed) != NativeAdrenoRingFenceComplete)
                kr = kIOReturnTimeout;
        }
    }
    if (!kr) {
        if (gCpRing.idle(&kRingClock, 20000u) || ctx->writeTtbr0(kTtbr0) ||
            ctx->readTtbr0(&rTtbr0) || rTtbr0 != kTtbr0)
            kr = kIOReturnIOError;
    }
    if (handle) (void)client->vm()->unmap(handle);
    if (!kr && bo.descriptor()) {
        if (bo.descriptor()->readBytes(0, &word, sizeof(word)) != sizeof(word) || word != kMagic)
            kr = kIOReturnIOError;
    }
    (void)bo.release();
    (void)ctx->destroyVm(client);
    snprintf(gRepClientVm, sizeof(gRepClientVm), "kr=%08x ttbr0=%llx->%llx word=%08x fence=%u:%u",
             static_cast<unsigned>(kr), (unsigned long long)kTtbr0, (unsigned long long)cTtbr0, word, issued, completed);
    return kr;
}

// ---- Stage 12: Live bidirectional IO-coherency qualification (caihong PadA750Coherence) ----
IOReturn qualifyCoherence(NativeAdrenoVm *vm)
{
    constexpr unsigned bytes = 16384u, wordsPerPage = 1024u, wordsPerLine = 16u, lines = 64u;
    constexpr uint64_t iova = 0x18000000ull;
    NativeAdrenoMemory mem[2];
    uint64_t handles[2] = {};
    volatile uint32_t *cpu[2] = {};
    unsigned allocN = 0, mapN = 0;
    uint32_t cmds[25] = {}, fence = 0, retired = 0;
    unsigned cur = 0;
    bool qualified = false;
    IOReturn kr = kIOReturnSuccess;
    uint32_t counts[2][3] = {};

    for (unsigned i = 0; i < 2u; ++i) {
        if (mem[i].allocate(bytes, 36u, false, bytes)) { kr = kIOReturnNoMemory; goto done; }
        ++allocN;
        cpu[i] = static_cast<volatile uint32_t *>(mem[i].mapping());
        const uint64_t base = iova + i * bytes;
        if (vm->map(&mem[i], 0u, base, ArmSmmu4KRead | ArmSmmu4KWrite, i, i ? 3u : 2u, &handles[i])) {
            kr = kIOReturnIOError;
            goto done;
        }
        ++mapN;
        for (unsigned p = 0; p < 2u; ++p) {
            const uint64_t src = base + 8192u * p, dst = src + 4096u;
            if (AdrenoPM4Type7(0x75u, 5u, &cmds[cur]) != AdrenoPM4Success) { kr = kIOReturnError; goto done; }
            cmds[cur + 1] = wordsPerPage;
            cmds[cur + 2] = static_cast<uint32_t>(src);
            cmds[cur + 3] = static_cast<uint32_t>(src >> 32);
            cmds[cur + 4] = static_cast<uint32_t>(dst);
            cmds[cur + 5] = static_cast<uint32_t>(dst >> 32);
            cur += 6u;
        }
    }
    if (AdrenoPM4Type7(0x12u, 0u, &cmds[cur]) != AdrenoPM4Success) { kr = kIOReturnError; goto done; }

    for (unsigned attempt = 0; attempt < 3u && !qualified; ++attempt) {
        const uint32_t salt = 0x12500000u + attempt * 0x100000u;
        for (unsigned i = 0; i < 2u; ++i) {
            for (unsigned j = 0; j < wordsPerPage; ++j) {
                cpu[i][j] = salt + j;
                cpu[i][1024 + j] = 0u;
                cpu[i][2048 + j] = salt + 0x4000u + j;
                cpu[i][3072 + j] = 0u;
            }
            if (NativeAdrenoMaintainOwnedPages(mem[i].mapping(), bytes, NativeAdrenoCleanInvalidate)) goto done;
        }
        for (unsigned line = 0; line < lines; ++line) {
            const unsigned j = ((line * 17u + attempt) % lines) * wordsPerLine;
            for (unsigned i = 0; i < 2u; ++i) {
                cpu[i][j] = cpu[i][j] + 0x2000u;
                (void)cpu[i][3072 + j];
            }
        }
        __asm__ volatile("dsb sy" ::: "memory");
        kr = gCpRing.submit(cmds, cur + 1u, &fence);
        if (kr != kIOReturnSuccess) break;
        if (gCpRing.wait(fence, &kRingClock, 20000u, &retired) != NativeAdrenoRingFenceComplete ||
            gCpRing.idle(&kRingClock, 20000u))
            return kIOReturnTimeout;
        bzero(counts, sizeof(counts));
        for (unsigned i = 0; i < 2u; ++i) {
            for (unsigned j = 0; j < wordsPerPage; ++j)
                counts[i][0] += (cpu[i][3072 + j] == salt + 0x4000u + j) ? 1u : 0u;
            auto *rb = static_cast<uint8_t *>(mem[i].mapping()) + 4096u;
            if (NativeAdrenoMaintainOwnedPages(rb, 4096u, NativeAdrenoInvalidate)) goto done;
            for (unsigned j = 0; j < wordsPerPage; j += wordsPerLine) {
                const uint32_t v = cpu[i][1024 + j];
                counts[i][1] += (v == salt + j) ? 1u : 0u;
                counts[i][2] += (v == salt + 0x2000u + j) ? 1u : 0u;
            }
        }
        qualified = counts[0][0] <= wordsPerPage / 4u && counts[0][1] >= (3u * lines) / 4u &&
                    counts[1][0] == wordsPerPage && counts[1][2] == lines;
    }

done:
    if (kr && gCpRing.idle(&kRingClock, 20000u)) return kr;
    while (mapN) { if (vm->unmap(handles[--mapN])) return kIOReturnIOError; }
    while (allocN) { if (mem[--allocN].release()) return kIOReturnIOError; }
    memcpy(gCoherenceCounts, counts, sizeof(counts));
    if (qualified) {
        native_adreno_owned_coherent = 1u;
        native_adreno_io_coherent = 1u;
        gCoherenceStage = 3u;
    } else {
        gCoherenceStage = 2u;
    }
    return kr;
}

// ---- GPU IRQ & hang restart callbacks ----
void gpuInterruptHandler(void *cookie)
{
    static uint32_t sForeignIrq = 0;
    uint32_t raw = 0;
    if (cpRead32(cookie, TB_CP_RBBM_INT_0_STATUS, &raw) || raw == UINT32_MAX) {
        (void)armcpu_spi_mask(kGpuIrqSpi, true);
        return;
    }
    const auto &io = *static_cast<const ShengGmuIo *>(cookie);
    const uint32_t st = raw & TB_CP_A750_GPU_IRQ_MASK;
    if (!st) {
        if (raw) {
            (void)cpWrite32(cookie, TB_CP_RBBM_INT_CLEAR_CMD, raw);
            (void)io.barrier(io.cookie);
        }
        if (++sForeignIrq == 1u || sForeignIrq == 64u) {
            printf("TB710FU A750: unexpected GPU IRQ #%u raw=%08x\n", sForeignIrq, raw);
        }
        if (sForeignIrq >= 64u) {
            (void)armcpu_spi_mask(kGpuIrqSpi, true);
        }
        return;
    }
    sForeignIrq = 0;
    if (cpWrite32(cookie, TB_CP_RBBM_INT_CLEAR_CMD, st) || io.barrier(io.cookie)) {
        (void)armcpu_spi_mask(kGpuIrqSpi, true);
        return;
    }
    native_adreno_gpu_interrupt(st);
    if (st & (1u << 20)) {
        if (__atomic_load_n(&gGpuIdleWaiters, __ATOMIC_ACQUIRE)) {
            __atomic_add_fetch(&gGpuIdleWakeGen, 1u, __ATOMIC_RELEASE);
            thread_wakeup(event_t(&gGpuIdleEvent));
        }
    }
}

IOReturn gpuRestartHandler(void *, NativeAdrenoRing *ring, uint32_t completed)
{
    if (ring != &gCpRing || !hfiHealthy() || __atomic_load_n(&gSmmuGlobalFault, __ATOMIC_ACQUIRE))
        return kIOReturnNotReady;
    auto &io = gGmuDevice.io;
    auto *ctx = NativeAdrenoGpuContextObject();
    uint32_t rb = 0;
    if (!ctx || cpWrite32(&io, TB_CP_RBBM_INT_0_MASK, 0u) ||
        cpWrite32(&io, TB_CP_CP_SQE_CNTL, 3u) || io.barrier(io.cookie))
        return kIOReturnIOError;
    if (const IOReturn d = ring->busHalt(true, 100000u)) return d;
    if (cpWrite32(&io, TB_CP_RBBM_SW_RESET_CMD, 1u) || cpRead32(&io, TB_CP_RBBM_SW_RESET_CMD, &rb))
        return kIOReturnIOError;
    IODelay(100);
    if (cpWrite32(&io, TB_CP_RBBM_SW_RESET_CMD, 0u) || cpRead32(&io, TB_CP_RBBM_SW_RESET_CMD, &rb))
        return kIOReturnIOError;
    if (ctx->writeTtbr0(ctx->vm()->ttbr0())) return kIOReturnIOError;
    __atomic_store_n(&gSmmuGpuFault, 0u, __ATOMIC_RELEASE);
    if (const IOReturn kr = initializeCp(true, completed)) return kr;
    uint32_t mode[2] = {};
    if (AdrenoPM4Type7(0x66u, 1u, mode) != AdrenoPM4Success || ring->submitUnfenced(mode, 2u) ||
        ring->idle(&kRingClock, 20000u) ||
        cpWrite32(&io, TB_CP_RBBM_INT_CLEAR_CMD, TB_CP_A750_GPU_IRQ_MASK) ||
        cpWrite32(&io, TB_CP_RBBM_INT_0_MASK, TB_CP_A750_GPU_IRQ_MASK) || io.barrier(io.cookie))
        return kIOReturnIOError;
    return kIOReturnSuccess;
}

// ---- Stage 14: Conservative thermal-guarded GPU DCVS thread ----
bool readGpuTemperature(uintptr_t base, int &hottest)
{
    hottest = -400;
    for (unsigned id = 1u; id <= 8u; ++id) {
        const unsigned off = 0xa0u + 4u * id;
        uint32_t v = mmioRead32(base, off);
        for (unsigned t = 1u; !(v & (1u << 21)) && t < 3u; ++t) v = mmioRead32(base, off);
        if (v == UINT32_MAX || !(v & (1u << 21))) return false;
        int temp = static_cast<int>(v & 0xfffu);
        if (temp & 0x800) temp -= 4096;
        if (temp < -400 || temp > 1500) return false;
        if (temp > hottest) hottest = temp;
    }
    __atomic_store_n(&gDcvsTempDeciC, hottest, __ATOMIC_RELAXED);
    return true;
}

bool sendDcvsVote(unsigned level)
{
    unsigned bw = 0;
    if (ShengGmuPerfVote(level, &bw) != level || !bw) return false;
    const uint32_t vote[3] = {1u, level, bw};
    uint32_t hdr = 0, err = 0;
    if (hfiExchange(30u, vote, 3u, hdr, err) != AdrenoHfiSuccess || err != 0u) return false;
    native_gpu_dcvs[1] = level;
    native_gpu_dcvs[2] = native_gpu_dcvs[2] + 1u;
    if (kTbGpuMHz[level] > __atomic_load_n(&gDcvsPeakMHz, __ATOMIC_RELAXED))
        __atomic_store_n(&gDcvsPeakMHz, kTbGpuMHz[level], __ATOMIC_RELAXED);
    return true;
}

void dcvsWorker(void *, wait_result_t)
{
    constexpr uint32_t kBusyMask = 0x23b0eu, kCtrSel = 0x1f841u, kCtrEn = 0x1f840u, kBusyLo = 0x1f844u;
    constexpr unsigned kTop = (sizeof(kTbGpuMHz) / sizeof(kTbGpuMHz[0])) - 1u;
    constexpr unsigned kMediumLevel = 6u; // 578 MHz
    constexpr unsigned kUiAnimLevel = 9u; // 720 MHz
    constexpr int kColdWakeMaxTemp = 750; // 75.0C: cold-wake boost thermal gate
    constexpr uint64_t kDownshiftNs = 180000000ull;
    IOMemoryMap *thermal = mapMmio(kTbGpuThermalBase, 0x100);
    if (!thermal) { __atomic_store_n(&gDcvsState, 5u, __ATOMIC_RELAXED); thread_terminate(current_thread()); return; }
    int temp = 0;
    for (unsigned ms = 32u; !readGpuTemperature(thermal->getVirtualAddress(), temp);) {
        IOSleep(ms);
        if (ms < 1024u) ms *= 2u;
    }
    uint32_t sel = 0, en = 0, mask = 0, prev = 0;
    if (!hfiHealthy() || hfiCoreRead32(kCtrSel, sel) || hfiCoreRead32(kCtrEn, en) ||
        hfiCoreRead32(kBusyMask, mask) || sel == UINT32_MAX || en == UINT32_MAX || mask == UINT32_MAX) {
        thermal->release();
        thread_terminate(current_thread());
        return;
    }
    if (!(en & 1u)) {
        if (hfiCoreWrite32(kBusyMask, 0xff000000u) || hfiCoreWrite32(kCtrSel, (sel & ~0xffu) | 0x20u) ||
            hfiCoreWrite32(kCtrEn, en | 1u)) {
            thermal->release();
            thread_terminate(current_thread());
            return;
        }
    }
    if (hfiCoreRead32(kBusyLo, prev)) { thermal->release(); thread_terminate(current_thread()); return; }

    unsigned stockDvfs = 0;
    PE_parse_boot_argn("gpu-stock-dvfs", &stockDvfs, sizeof(stockDvfs));
    unsigned ceiling = 4u, level = 1u;
    uint64_t prevTime = mach_absolute_time(), quietNs = 0, lastFenceTime = 0, highRateTime = 0;
    uint64_t downshiftNs = 0, uiAnimHoldUntil = 0, uiAnimHoldAbs = 0, uiAnimHoldSaverAbs = 0;
    nanoseconds_to_absolutetime(200000000ull, &uiAnimHoldAbs);
    nanoseconds_to_absolutetime(100000000ull, &uiAnimHoldSaverAbs);
    uint32_t prevSub = 0, prevRet = 0;
    (void)native_adreno_fences(&prevSub, &prevRet);
    uint32_t prevOver8 = native_adreno_job_time[2];
    bool cooling = false;
    native_gpu_dcvs[0] = 1u;
    __atomic_store_n(&gDcvsState, 3u, __ATOMIC_RELEASE);
    __atomic_store_n(&gDcvsPeakMHz, kTbGpuMHz[level], __ATOMIC_RELAXED);

    uint64_t idleSleepMs = (stockDvfs == 1u) ? 16u : 32u;
    for (;;) {
        tb710fu_governor_wait(static_cast<uint32_t>(idleSleepMs), prevTime);
        uint32_t ticks = 0;
        if (!hfiHealthy() || hfiCoreRead32(kBusyLo, ticks)) break;
        const uint64_t submitWake = __atomic_exchange_n(&gDcvsPendingSubmitWake, 0ull, __ATOMIC_ACQ_REL);
        uint64_t now = mach_absolute_time();
        if (now <= prevTime) {
            IODelay(1);
            now = mach_absolute_time();
        }
        uint64_t ns = 0;
        absolutetime_to_nanoseconds(now - prevTime, &ns);
        const uint64_t busyNs = uint64_t(uint32_t(ticks - prev)) * 625u / 12u;
        prev = ticks;
        prevTime = now;
        const bool ok = ns && ns <= 1000000000ull && busyNs <= ns + 1000000ull &&
                        readGpuTemperature(thermal->getVirtualAddress(), temp);
        constexpr int kSoftTemp = 840; /* 84.0C: start smooth frequency taper */
        constexpr int kCoolTemp = 910; /* 91.0C: thermal cool cap (4C below 95C hw trip) */
        constexpr int kHardCoolTemp = 935; /* 93.5C: emergency 231 MHz floor */
        constexpr int kResumeTemp = 860; /* 86.0C: exit thermal cool */
        if (!ok || temp >= kCoolTemp) cooling = true;
        else if (temp <= kResumeTemp) cooling = false;

        if (stockDvfs == 1u && !gDcvsBcl && __atomic_load_n(&gGraphicsLive, __ATOMIC_ACQUIRE) && !cooling && ok) {
            const uint32_t cmd[3] = {11u, 1u, 1u};
            uint32_t hdr = 0, err = 0;
            const auto r = hfiExchange(11u, cmd, 3u, hdr, err);
            gDcvsBcl = (r == AdrenoHfiSuccess && !err) ? 1u : 2u;
            if (gDcvsBcl == 1u) ceiling = kTop;
        }
        uint32_t curSub = 0, curRet = 0;
        if (native_adreno_fences(&curSub, &curRet) && curSub != prevSub) {
            const uint32_t subDelta = curSub - prevSub;
            prevSub = curSub;
            uint64_t gapNs = 0;
            if (lastFenceTime && now > lastFenceTime)
                absolutetime_to_nanoseconds(now - lastFenceTime, &gapNs);
            const bool consecutiveFrame = gapNs && gapNs <= 20000000ull;
            lastFenceTime = now;
            // At 120/144 Hz a short sampling window can see just one submit per
            // tick. Count consecutive frames too, without boosting an isolated job.
            if (subDelta >= 2u || consecutiveFrame) highRateTime = now;
        }
        const uint32_t curOver8 = native_adreno_job_time[2];
        const uint32_t over8Delta = curOver8 - prevOver8;
        prevOver8 = curOver8;
        uint64_t fenceAgeNs = 1000000000ull;
        if (lastFenceTime && now >= lastFenceTime) {
            absolutetime_to_nanoseconds(now - lastFenceTime, &fenceAgeNs);
        }
        uint64_t highRateAgeNs = 1000000000ull;
        if (highRateTime && now >= highRateTime) {
            absolutetime_to_nanoseconds(now - highRateTime, &highRateAgeNs);
        }
        uint64_t touchAgeNs = 1000000000ull;
        const uint64_t lastTouch = tb710fu_touch_last_mach();
        if (lastTouch && now >= lastTouch) {
            absolutetime_to_nanoseconds(now - lastTouch, &touchAgeNs);
        }
        const bool screenOn = !tb710fu_backlight_is_off();
        const int mode = tb710fu_power_mode();
        const auto &policy = TbPower::policies[mode];
        const bool saver = mode == TbPower::Saver;
        const bool touchBoost = screenOn && touchAgeNs <= (saver ? 100000000ull : 200000000ull);
        uint64_t displayWaitAgeNs = 1000000000ull;
        const uint64_t lastDispWait = __atomic_load_n(&gDcvsDisplayWaitMach, __ATOMIC_RELAXED);
        if (lastDispWait && now >= lastDispWait) {
            absolutetime_to_nanoseconds(now - lastDispWait, &displayWaitAgeNs);
        }
        const bool highRateAnim = screenOn && highRateAgeNs <= (saver ? 80000000ull : 160000000ull);
        const bool dispBoost = screenOn && (displayWaitAgeNs <= 120000000ull || highRateAnim);
        const uint64_t busy = ok ? (busyNs < ns ? busyNs : ns) : 0u;
        const unsigned pct = ok ? static_cast<unsigned>((busy * 100u) / ns) : 0u;
        __atomic_store_n(&gDcvsBusy, pct, __ATOMIC_RELAXED);

        // UI floors only apply with a lit panel and a successful BCL handshake.
        // Background compute still scales on real GPU busy time.
        const bool extended = (stockDvfs == 1u && ceiling == kTop);
        // Cold-wake boost from idle (231-310 MHz, level <= 2) -> 578 MHz (level 6;
        // 422 MHz in Saver) immediately on CP_RB_WPTR submit when temp < 75C so
        // Frame 1 of UI animations never stalls at idle clocks (caihong v421-v423).
        const bool coldWake = (submitWake != 0ull) && screenOn && extended && ok &&
                              !cooling && level <= 2u && temp < kColdWakeMaxTemp;
        if (coldWake) __atomic_fetch_add(&gDcvsSubmitWakes, 1u, __ATOMIC_RELAXED);
        // Active high-rate UI animation boost: hold up to 720 MHz (level 9; clamped
        // to 680 MHz in Saver and strictly subject to thermal caps below) when a
        // 120/144 Hz animation sees >8 ms GPU frames or sustained busy load.
        if (screenOn && extended && ok && !cooling && highRateAnim &&
            (over8Delta >= 1u || pct >= 35u || (dispBoost && pct >= 25u))) {
            uiAnimHoldUntil = now + (saver ? uiAnimHoldSaverAbs : uiAnimHoldAbs);
        }
        const bool uiAnimBoost = screenOn && extended && ok && !cooling &&
                                 (now < uiAnimHoldUntil) && (dispBoost || touchBoost || highRateAnim);
        unsigned uiFloor = (extended && ok && (dispBoost || touchBoost))
                               ? policy.gpuFloor
                               : ((screenOn && extended && ok && fenceAgeNs <= 150000000ull) ? 4u : 1u);
        if (coldWake) {
            const unsigned wakeFloor = saver ? policy.gpuFloor : kMediumLevel;
            if (uiFloor < wakeFloor) uiFloor = wakeFloor;
        }
        if (uiAnimBoost) {
            const unsigned animFloor = (over8Delta >= 1u || pct >= 40u)
                                           ? kUiAnimLevel
                                           : ((pct >= 20u || mode == TbPower::Performance)
                                                  ? ((mode == TbPower::Performance && pct >= 25u) ? 8u : 7u)
                                                  : policy.gpuFloor);
            if (uiFloor < animFloor) uiFloor = animFloor;
        }
        if (uiFloor > ceiling) uiFloor = ceiling;
        idleSleepMs = (extended && (dispBoost || touchBoost || coldWake || uiAnimBoost) && !cooling)
                          ? 6u
                          : ((level == 1u && !cooling && !touchBoost && !dispBoost && pct < 3u && fenceAgeNs >= 400000000ull)
                                 ? (screenOn && extended ? policy.idleGpuMs : 40u)
                                 : ((stockDvfs == 1u) ? 16u : 32u));
        const unsigned activeFloor = (pct >= 35u && kMediumLevel > uiFloor) ? kMediumLevel : uiFloor;
        // Downshift only when the next OPP should stay below the 55% ramp-up
        // threshold. A dwell time avoids reacting to gaps between frames.
        const bool canDownshift = !cooling && (pct >= 20u || touchBoost || dispBoost || uiAnimBoost) && pct < 55u &&
            level > activeFloor && busy * kTbGpuMHz[level] * 100u <= ns * kTbGpuMHz[level - 1u] * 50u;
        downshiftNs = canDownshift ? downshiftNs + ns : 0u;
        unsigned target = level;
        if (cooling) {
            if (!ok || temp >= kHardCoolTemp) target = 1u;
            else target = (level > 4u) ? 4u : level;
            quietNs = 0;
        } else if (pct >= 75u) {
            target = (level + 2u <= ceiling) ? level + 2u : ceiling;
            quietNs = 0;
        } else if (pct >= 55u) {
            target = (level + 1u <= ceiling) ? level + 1u : ceiling;
            quietNs = 0;
        } else if (pct >= 20u || touchBoost || dispBoost || coldWake || uiAnimBoost) {
            if (pct >= 35u && level < kMediumLevel && level < ceiling) target = level + 1u;
            else if (level < uiFloor) target = uiFloor;
            else if (downshiftNs >= kDownshiftNs) target = level - 1u;
            quietNs = 0;
        } else if (pct >= 5u) {
            quietNs += ns;
            if (quietNs >= 120000000ull) {
                const unsigned floorLvl = (fenceAgeNs <= 150000000ull) ? uiFloor : 1u;
                target = (level > floorLvl) ? level - 1u : floorLvl;
                quietNs = 0;
            }
        } else {
            quietNs += ns;
            if (quietNs >= 180000000ull) {
                target = 1u;
                quietNs = 0;
            }
        }
        // Apply the interaction floor even when the proportional ramp starts
        // at level 1. Thermal limits below always have the final vote.
        if (!cooling && target < uiFloor) target = uiFloor;
        if (saver && target > 8u) target = 8u; // 680 MHz, never raise the BCL or thermal ceiling
        if (!cooling && extended && ok && temp > kSoftTemp) {
            const unsigned span = static_cast<unsigned>(kCoolTemp - kSoftTemp);
            const unsigned headroom = (temp < kCoolTemp) ? static_cast<unsigned>(kCoolTemp - temp) : 0u;
            const unsigned limit = 6u + (ceiling - 6u) * headroom / span; /* floor 578 MHz */
            if (target > limit) target = limit;
        }
        if (target != level) {
            if (!sendDcvsVote(target)) { native_gpu_dcvs[3] = native_gpu_dcvs[3] + 1u; break; }
            level = target;
            downshiftNs = 0;
        }
    }
    if (hfiHealthy() && level > 1u) (void)sendDcvsVote(1u);
    native_gpu_dcvs[0] = 0u;
    __atomic_store_n(&gDcvsState, 4u, __ATOMIC_RELAXED);
    thermal->release();
    thread_terminate(current_thread());
}

// ---- Stage 13: Publish NativeAdrenoGpu + AGXAccelerator ----
IOReturn stagePublishGraphics()
{
    auto *vm = NativeAdrenoGpuContextVm();
    auto *platform = IOService::getPlatform();
    auto &io = gGmuDevice.io;
    if (!vm || !platform || !hfiHealthy() || gCpRing.idle(&kRingClock, 20000u))
        return kIOReturnNotReady;

    const OSReturn kextRc = OSKextLoadKextWithIdentifier("com.apple.iokit.IOGraphicsFamily");
    if (kextRc != kOSReturnSuccess) {
        snprintf(gRepGraphics, sizeof(gRepGraphics), "fail load-IOGraphicsFamily rc=%x", kextRc);
        return kextRc;
    }
    const OSSymbol *baseSym = OSSymbol::withCString("IOAccelerator");
    const OSMetaClass *baseMeta = baseSym ? OSMetaClass::getMetaClassWithName(baseSym) : nullptr;
    OSSafeReleaseNULL(baseSym);
    if (!baseMeta || baseMeta->getClassSize() != 136u) {
        snprintf(gRepGraphics, sizeof(gRepGraphics), "fail IOAccelerator meta=%p size=%u",
                 baseMeta, baseMeta ? baseMeta->getClassSize() : 0u);
        return kIOReturnNotFound;
    }

    void *reg = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!reg) return kIOReturnNoResources;
    tb710fu_a750_accelerator_init();
    const OSReturn postRc = OSMetaClass::postModLoad(reg);
    if (postRc != kOSReturnSuccess) return postRc;
    if (native_adreno_accelerator_instance_size() != 136u) return kIOReturnUnsupported;

    IOService *accel = native_adreno_accelerator_allocate();
    if (!accel || !accel->init() ||
        !accel->setProperty("MetalPluginName", "NativeAdrenoMetal") ||
        !accel->setProperty("MetalPluginClassName", "NativeAdrenoMetalDevice") ||
        !accel->setProperty("IOGLBundleName", "AppleMetalOpenGLRenderer")) {
        OSSafeReleaseNULL(accel);
        return kIOReturnNoResources;
    }

    IOReturn kr = gSubmit.attach(vm, &gCpRing);
    if (kr != kIOReturnSuccess) { accel->release(); return kr; }

    const NativeAdrenoTimeIo timerIo{&io, cpRead32};
    const IOReturn timerKr = gTimer.attach(&timerIo, NativeAdrenoTimeCp);
    if (timerKr == kIOReturnSuccess) gCpRing.setTimeline(true);

    native_adreno_wc_enabled = 0u;
    kr = qualifyCoherence(vm);
    if (kr != kIOReturnSuccess) { accel->release(); return kr; }
    if (gCoherenceStage == 3u && native_adreno_owned_coherent && native_adreno_io_coherent) {
        gDeviceInfo.flags |= NativeAdrenoDeviceCachedCoherent;
    }
    native_gpu_dcvs[1] = 1u;

    uint32_t gpuIrq = 0;
    kr = armcpu_spi_attach(kGpuIrqSpi, false, gpuInterruptHandler, &io, &gpuIrq, nullptr);
    if (kr != kIOReturnSuccess || (gpuIrq & 7u) != 3u) {
        accel->release();
        return kr ? kr : kIOReturnNotReady;
    }
    if (!accel->attach(platform)) { accel->release(); return kIOReturnNotAttached; }

    native_adreno_set_restart(gpuRestartHandler, nullptr);
    native_adreno_cp_aperture[0] = gScmApertureSupported;
    native_adreno_cp_aperture[1] = gScmApertureSupported ? static_cast<uint32_t>(gScmAperture) : UINT32_MAX;

    kr = native_adreno_publish(vm, &gSubmit, &gCpRing, &kRingClock,
                               timerKr == kIOReturnSuccess ? &gTimer : nullptr,
                               &gDeviceInfo, 39u, 36u);
    if (kr != kIOReturnSuccess) {
        accel->detach(platform);
        accel->release();
        return kr;
    }
    __atomic_store_n(&gGraphicsLive, true, __ATOMIC_RELEASE);
    if (cpWrite32(&io, TB_CP_RBBM_INT_CLEAR_CMD, TB_CP_A750_GPU_IRQ_MASK) ||
        cpWrite32(&io, TB_CP_RBBM_INT_0_MASK, TB_CP_A750_GPU_IRQ_MASK) || io.barrier(io.cookie)) {
        accel->detach(platform);
        accel->release();
        __atomic_store_n(&gGraphicsLive, false, __ATOMIC_RELEASE);
        return kIOReturnIOError;
    }
    accel->registerService();
    gAccelerator = accel;
    __atomic_store_n(&gGpuIrqReady, 1u, __ATOMIC_RELEASE);

    unsigned dcvs = 1u;
    PE_parse_boot_argn("gpu-dcvs", &dcvs, sizeof(dcvs));
    if (dcvs) {
        thread_t th = THREAD_NULL;
        if (kernel_thread_start(dcvsWorker, nullptr, &th) == KERN_SUCCESS) thread_deallocate(th);
    }

    snprintf(gRepGraphics, sizeof(gRepGraphics),
             "ok irq=%08x coh=%u(%u/%u,%u/%u) flags=%x table_mode=%u",
             gpuIrq, gCoherenceStage, gCoherenceCounts[0][0], gCoherenceCounts[0][1],
             gCoherenceCounts[1][0], gCoherenceCounts[1][2],
             gDeviceInfo.flags, native_adreno_cp_aperture[3]);
    return kIOReturnSuccess;
}

} // namespace

extern "C" void tb710fu_a750_prepare_firmware(void)
{
    if (__atomic_exchange_n(&gPrepOnce, 1u, __ATOMIC_ACQ_REL)) return;
    gTargetStage = parseRequestedStage();
    if (gTargetStage == 0u) return;

    const int rGmu = loadOneFirmware("Gpu/Firmware/gmu_gen70900.bin", SHENG_GMU_FIRMWARE_BYTES,
                                     sheng_gmu_firmware_sha256, gFwGmu);
    const int rSqe = loadOneFirmware("Gpu/Firmware/gen70900_sqe.fw", TB710FU_A750_SQE_BYTES,
                                     tb710fu_a750_sqe_sha256, gFwSqe);
    const int rZap = loadOneFirmware("Gpu/Firmware/gen70900_zap.mbn", TB_ZAP_IMAGE_BYTES,
                                     tb710fu_a750_zap_sha256, gFwZap);
    snprintf(gRepFw, sizeof(gRepFw), "gmu=%d(%zu) sqe=%d(%zu) zap=%d(%zu)",
             rGmu, gFwGmu.bytes, rSqe, gFwSqe.bytes, rZap, gFwZap.bytes);
    printf("TB710FU A750: fw-prep %s (target=%u)\n", gRepFw, gTargetStage);
}

extern "C" void tb710fu_a750_start(void)
{
    if (__atomic_exchange_n(&gStartOnce, 1u, __ATOMIC_ACQ_REL)) return;
    if (gTargetStage == 0u) gTargetStage = parseRequestedStage();
    if (gTargetStage == 0u) return;

    printf("TB710FU A750: bringup begin target=%u fw=%s\n", gTargetStage, gRepFw);
    gReachedStage = 1u;
    if (gTargetStage < 2u) return;

    uint32_t memnoc = 0, dvm = 0;
    if (stageCxActivate(memnoc, dvm) != 0) {
        printf("TB710FU A750: CX %s\n", gRepCx);
        return;
    }
    printf("TB710FU A750: CX %s\n", gRepCx);
    gReachedStage = 2u;
    if (gTargetStage < 3u) return;

    if (stageSmmuClocks(memnoc, dvm) != 0) {
        printf("TB710FU A750: SMMU %s\n", gRepSmmu);
        return;
    }
    printf("TB710FU A750: SMMU %s\n", gRepSmmu);
    gReachedStage = 3u;
    if (gTargetStage < 4u) return;

    if (stageGmuClocks() != 0) {
        printf("TB710FU A750: GMU-CLK %s\n", gRepGmuClk);
        return;
    }
    printf("TB710FU A750: GMU-CLK %s\n", gRepGmuClk);
    gReachedStage = 4u;
    if (gTargetStage < 5u) return;

    if (stageGmuDma() != kIOReturnSuccess) {
        printf("TB710FU A750: GMU-DMA %s\n", gRepGmuDma);
        return;
    }
    printf("TB710FU A750: GMU-DMA %s\n", gRepGmuDma);
    gReachedStage = 5u;
    if (gTargetStage < 6u) return;

    if (stageGmuFirmwareAndHfi() != 0) {
        printf("TB710FU A750: GMU-FW %s | HFI %s\n", gRepGmuFw, gRepHfi);
        return;
    }
    printf("TB710FU A750: GMU-FW %s\n", gRepGmuFw);
    printf("TB710FU A750: HFI %s\n", gRepHfi);
    gReachedStage = 6u;
    if (gTargetStage < 7u) return;

    if (stageGxPowerUp() != kIOReturnSuccess) {
        printf("TB710FU A750: GX %s\n", gRepGx);
        return;
    }
    printf("TB710FU A750: GX %s\n", gRepGx);
    gReachedStage = 7u;
    if (gTargetStage < 8u) return;

    if (stageGpuDma() != kIOReturnSuccess) {
        printf("TB710FU A750: GPU-DMA %s\n", gRepGpuDma);
        return;
    }
    printf("TB710FU A750: GPU-DMA %s\n", gRepGpuDma);

    if (initializeCp(false, 0u) != kIOReturnSuccess) {
        printf("TB710FU A750: CP %s\n", gRepCp);
        return;
    }
    printf("TB710FU A750: CP %s\n", gRepCp);

    if (stageZap() != kIOReturnSuccess) {
        printf("TB710FU A750: ZAP %s\n", gRepZap);
        return;
    }
    printf("TB710FU A750: ZAP %s\n", gRepZap);
    gReachedStage = 8u;
    if (gTargetStage < 9u) return;

    if (stageClientVmCheck() != kIOReturnSuccess) {
        printf("TB710FU A750: CLIENT-VM %s\n", gRepClientVm);
        return;
    }
    printf("TB710FU A750: CLIENT-VM %s\n", gRepClientVm);

    if (stagePublishGraphics() != kIOReturnSuccess) {
        printf("TB710FU A750: GRAPHICS %s\n", gRepGraphics);
        return;
    }
    gReachedStage = 9u;
    printf("TB710FU A750: GRAPHICS %s (AGXAccelerator live, chip=0x43051401 gmem=0x01000000/3MiB)\n", gRepGraphics);
}

extern "C" void native_adreno_display_fence_wait(void)
{
    const uint64_t now = mach_absolute_time();
    const uint64_t prev = __atomic_exchange_n(&gDcvsDisplayWaitMach, now, __ATOMIC_RELAXED);
    uint64_t gapNs = 0;
    if (now > prev) absolutetime_to_nanoseconds(now - prev, &gapNs);
    if (!prev || gapNs > 120000000ull) tb710fu_interaction_started(now);
}

extern "C" int tb710fu_a750_temp_deci_c(void)
{
    return __atomic_load_n(&gDcvsTempDeciC, __ATOMIC_RELAXED);
}

extern "C" void tb710fu_a750_report(void)
{
    uint32_t sub = 0, ret = 0, closed = 0;
    const bool haveFences = native_adreno_fences(&sub, &ret);
    const uint32_t opened = native_adreno_publish_stats(&closed);
    printf("TB710FU A750: stage=%u/%u live=%u fw=[%s]\n", gReachedStage, gTargetStage, gGraphicsLive ? 1u : 0u, gRepFw);
    printf("TB710FU A750: CX=[%s] SMMU=[%s] GMU-CLK=[%s]\n", gRepCx, gRepSmmu, gRepGmuClk);
    printf("TB710FU A750: GMU-DMA=[%s] GMU-FW=[%s]\n", gRepGmuDma, gRepGmuFw);
    printf("TB710FU A750: HFI=[%s] GX=[%s]\n", gRepHfi, gRepGx);
    printf("TB710FU A750: GPU-DMA=[%s] CP=[%s] ZAP=[%s]\n", gRepGpuDma, gRepCp, gRepZap);
    printf("TB710FU A750: VM=[%s] GFX=[%s]\n", gRepClientVm, gRepGraphics);
    printf("TB710FU A750: faults=g:%08x/gmu:%08x/gpu:%08x fences=%u:%u(%u) clients=%u/%u\n",
           gSmmuGlobalFault, gSmmuGmuFault, gSmmuGpuFault, sub, ret, haveFences ? 1u : 0u, opened, closed);
    printf("TB710FU A750: metal opens=%u grants=%u busy=%u bad=%u foreign=%u/%x name_rd=%u calls=%u tunnel=%u probes=%u last=%u/%08x bo=%uMiB imp=%uKiB\n",
           native_adreno_metal_diag.opens, native_adreno_metal_diag.grants,
           native_adreno_metal_diag.busy, native_adreno_metal_diag.bad,
           native_adreno_metal_diag.foreign_opens, native_adreno_metal_diag.foreign_type,
           native_adreno_metal_diag.name_reads, native_adreno_metal_diag.calls,
           native_adreno_metal_diag.tunnel_calls, native_adreno_metal_diag.probes,
           native_adreno_metal_diag.last_selector, native_adreno_metal_diag.last_status,
           native_adreno_bo_memory[4], native_adreno_import_memory[1]);
    printf("TB710FU A750: metal openers=[%s,%s,%s] starters=[%s,%s,%s] name_reader=%s report=[%s]\n",
           native_adreno_metal_diag.opener[0], native_adreno_metal_diag.opener[1], native_adreno_metal_diag.opener[2],
           native_adreno_metal_diag.starter[0], native_adreno_metal_diag.starter[1], native_adreno_metal_diag.starter[2],
           native_adreno_metal_diag.name_reader, native_adreno_metal_diag.report);
    printf("TB710FU A750: llcc gfx=%u(v=%08x b=%u r=%04x/%08x) htw=%u dcvs state=%u lvl=%u mhz=%u peak=%u busy=%u%% temp=%d.%dC bcl=%u wakes=%u\n",
           gLlccGfx.stage, gLlccGfx.version, gLlccGfx.banks, gLlccGfx.route[0], gLlccGfx.route[1], gLlccHtw.stage,
           gDcvsState, native_gpu_dcvs[1],
           native_gpu_dcvs[1] < (sizeof(kTbGpuMHz) / sizeof(kTbGpuMHz[0])) ? kTbGpuMHz[native_gpu_dcvs[1]] : 0u,
           gDcvsPeakMHz, gDcvsBusy, gDcvsTempDeciC / 10,
           gDcvsTempDeciC >= 0 ? (gDcvsTempDeciC % 10) : ((-gDcvsTempDeciC) % 10), gDcvsBcl,
           __atomic_load_n(&gDcvsSubmitWakes, __ATOMIC_RELAXED));
}
