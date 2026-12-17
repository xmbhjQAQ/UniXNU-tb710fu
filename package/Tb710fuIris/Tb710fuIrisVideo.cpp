// SPDX-License-Identifier: BSD-2-Clause-Patent
// TB710FU / SM8650 IRIS33 VPU platform glue for QcomIris + VideoToolbox paravirtualization.
// Ported from Caihong (SM8650) PadIrisVideoProbe.cpp with TB710FU RPMh TCS2 lock,
// CDC SMMU settlement gate, 32-bit split Apps SMMU MMIO, and hw.tb710fu_iris33_status sysctl.
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <kern/thread.h>
#include <kern/clock.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include <sys/sysctl.h>
#ifdef ALIGN
#undef ALIGN
#endif
#include "Tb710fuIrisVfsFirmware.h"
#include "PadIrisHfi.h"
#include "PadQualcommScm.h"
#include "QcomIrisDevice.h"

extern "C" {
#include "QcomMdt.h"
#include "QcomRpmh.h"
#include "QcomScm.h"
#include "Sm8550AppsSmmu.h"
#include "PadIrisClock.h"
#include "ArmSmmu4KLive.h"
#include "QcomIrisMmu.h"

boolean_t pmap_valid_page(ppnum_t);
IOLock *tb710fu_rpmh_tcs2_lock(void);
IOLock *tb710fu_apps_smmu_lock(void) __attribute__((weak_import));
uint32_t tb710fu_rpmh_irq_update(uintptr_t, uint32_t, uint32_t);
int tb710fu_cdc_smmu_settled(void) __attribute__((weak_import));
int armcpu_spi_attach(uint32_t, bool, void (*)(void *), void *, uint32_t *, uint64_t *) __attribute__((weak_import));
int armcpu_spi_mask(uint32_t, bool) __attribute__((weak_import));
int vt_paravirt_attach(void) __attribute__((weak_import));

extern volatile uint32_t iris_media_stats[14] __attribute__((weak_import));
extern volatile uint32_t vt_paravirt_stage __attribute__((weak_import));
extern volatile uint32_t vt_paravirt_opens __attribute__((weak_import));
extern volatile uint32_t vt_paravirt_messages __attribute__((weak_import));
extern volatile uint32_t vt_paravirt_sent __attribute__((weak_import));
extern volatile uint32_t vt_paravirt_dropped __attribute__((weak_import));
extern volatile uint32_t vt_paravirt_refused __attribute__((weak_import));
extern volatile uint32_t vt_host_sessions __attribute__((weak_import));
extern volatile uint32_t vt_host_frames_in __attribute__((weak_import));
extern volatile uint32_t vt_host_frames_out __attribute__((weak_import));
extern volatile uint32_t vt_host_errors __attribute__((weak_import));
extern volatile uint32_t vt_host_error_stage __attribute__((weak_import));
extern volatile int32_t vt_host_error_value __attribute__((weak_import));

volatile int32_t tb710fu_video_stats[24];
char tb710fu_video_text[128];
char tb710fu_video_last_log[128];
volatile uint32_t tb710fu_video_smmu_fault;
volatile int tb710fu_vtpv_attach_rc;
}

namespace {
constexpr uint64_t kVpu = TB710FU_IRIS_VPU_BASE;
constexpr uint64_t kVpuSize = TB710FU_IRIS_VPU_BYTES;
constexpr uint64_t kRsc = 0x17a20000ULL;
constexpr uint64_t kCmdDb = 0x81c60000ULL;
constexpr uint64_t kCmdDbSize = 0x20000ULL;
constexpr uint32_t kIntid = 32u + QCOM_IRIS_SPI;
constexpr uint32_t kMvs0Hz = 588000000u;
constexpr uint32_t kRscTcs = 0xd00u;
constexpr unsigned kOwnedTcs = 2u;
constexpr uint32_t kLevelNominal = 256u;
constexpr uint16_t kSids[2] = {TB710FU_IRIS_COMMAND_SID, TB710FU_IRIS_PIXEL_SID};
constexpr unsigned kPollBudget = 1000u;
constexpr uint32_t kSvcBoot = 0x01u, kBootSetRemoteState = 0x0au, kSvcMp = 0x0cu, kMpVideoVar = 0x08u;

struct DevicePage { uint32_t iova; uint64_t physical; };
constexpr DevicePage kDevicePages[3] = {
    {PadIrisTimer, 0x17421000ULL},
    {PadIrisFence, 0x00508000ULL},
    {PadIrisAon,   0x0aae0000ULL},
};

enum Stage { StMapped = 1, StDomain, StQueues, StInterrupt, StThreads, StReady };

struct Window { IOMemoryMap *map; volatile uint8_t *va; uint64_t size; };
bool mapWindow(Window &w, uint64_t base, uint64_t size, IOOptionBits cache = kIOMapInhibitCache)
{
    IODeviceMemory *memory = IODeviceMemory::withRange(base, size);
    w.map = memory ? memory->map(kIOMapAnywhere | cache) : nullptr;
    if (memory) memory->release();
    w.va = w.map ? reinterpret_cast<volatile uint8_t *>(w.map->getVirtualAddress()) : nullptr;
    w.size = size;
    return w.va != nullptr;
}
void unmap(Window &w) { if (w.map) w.map->release(); w = {}; }
void barrier() { __asm__ volatile("dsb sy" ::: "memory"); }
uint32_t rd(const Window &w, uint64_t at) { return *reinterpret_cast<volatile uint32_t *>(w.va + at); }
void wr(const Window &w, uint64_t at, uint32_t value) { *reinterpret_cast<volatile uint32_t *>(w.va + at) = value; barrier(); }
uint64_t nowMs() { uint64_t ns; absolutetime_to_nanoseconds(mach_absolute_time(), &ns); return ns / 1000000; }

void cleanToPoc(const volatile void *start, size_t length)
{
    uint64_t ctr;
    __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
    const uintptr_t line = static_cast<uintptr_t>(4) << ((ctr >> 16) & 15);
    for (uintptr_t a = reinterpret_cast<uintptr_t>(start) & ~(line - 1);
         a < reinterpret_cast<uintptr_t>(start) + length; a += line)
        __asm__ volatile("dc civac, %0" :: "r"(a) : "memory");
    barrier();
}

void fail(int step, int error) { tb710fu_video_stats[1] = error; tb710fu_video_stats[0] = -step; }

struct TablePages {
    struct Page { uint64_t physical; volatile uint64_t *mapping; IOBufferMemoryDescriptor *memory; };
    Page *pages;
    size_t count, capacity;
    uint64_t limit;
    ArmSmmu4KTablePages provider;
    size_t lowerBound(uint64_t physical) const
    {
        size_t lo = 0, hi = count;
        while (lo < hi) {
            const size_t mid = lo + (hi - lo) / 2;
            if (pages[mid].physical < physical) lo = mid + 1;
            else hi = mid;
        }
        return lo;
    }
    static int allocate(void *cookie, uint64_t *physical, volatile uint64_t **mapping)
    {
        auto *self = static_cast<TablePages *>(cookie);
        if (self->count == self->capacity) {
            const size_t grown = self->capacity ? self->capacity * 2 : 16;
            Page *bigger = IONewData(Page, grown);
            if (!bigger) return -ENOMEM;
            if (self->count) memcpy(bigger, self->pages, sizeof(Page) * self->count);
            if (self->pages) IODeleteData(self->pages, Page, self->capacity);
            self->pages = bigger;
            self->capacity = grown;
        }
        IOBufferMemoryDescriptor *page = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
            kernel_task, (IOOptionBits)kIODirectionInOut | (IOOptionBits)kIOMemoryPhysicallyContiguous,
            4096, (self->limit - 1) & ~UINT64_C(4095));
        if (!page || page->prepare() != kIOReturnSuccess) { if (page) page->release(); return -ENOMEM; }
        IOByteCount length = 0;
        const uint64_t at = page->getPhysicalSegment(0, &length, kIOMemoryMapperNone);
        void *virt = page->getBytesNoCopy();
        if (!at || (at & 4095) || length < 4096 || !virt) {
            page->complete(); page->release(); return -ENOMEM;
        }
        bzero(virt, 4096);
        cleanToPoc(virt, 4096);
        const size_t i = self->lowerBound(at);
        memmove(self->pages + i + 1, self->pages + i, sizeof(Page) * (self->count - i));
        self->pages[i] = {at, static_cast<volatile uint64_t *>(virt), page};
        ++self->count;
        *physical = at;
        *mapping = static_cast<volatile uint64_t *>(virt);
        return 0;
    }
    static volatile uint64_t *find(void *cookie, uint64_t physical)
    {
        auto *self = static_cast<TablePages *>(cookie);
        const size_t i = self->lowerBound(physical);
        return i < self->count && self->pages[i].physical == physical ? self->pages[i].mapping : nullptr;
    }
    static int overlaps(void *cookie, uint64_t physical, uint64_t bytes)
    {
        auto *self = static_cast<TablePages *>(cookie);
        if (!bytes || !self->count) return 0;
        const size_t i = self->lowerBound(physical > 4095 ? physical - 4095 : 0);
        return i < self->count && self->pages[i].physical < physical + bytes;
    }
};

int publishTable(void *, volatile uint64_t *page, size_t bytes) { cleanToPoc(page, bytes); return 0; }

struct Video {
    Window vpu, gcc, videocc, smmu, rsc;
    IOLock *lock;
    struct qcom_iris_core core;
    struct qcom_iris_vpu_io vpuIo;
    struct pad_iris_clock_io ccIo;
    struct pad_iris_clock_state cc;
    struct sm8550_apps_smmu_domain domain;
    struct qcom_iris_mmu mmu;
    TablePages tables;
    QcomIrisBuffer uc;
    uint32_t faultIntid;
    bool voted, ready, initSignalled;
    IOSimpleLock *irqLock;
    unsigned irqDepth;
    volatile uint32_t irqPending;
    uint64_t suspendAt, recoveryAt;
    uint32_t workPending;
} v;

uint32_t vpuRead(void *, uint32_t offset) { return rd(v.vpu, offset); }
void vpuWrite(void *, uint32_t offset, uint32_t value) { wr(v.vpu, offset, value); }
void delayUs(void *, unsigned us) { IODelay(us); }
uint32_t ccRead(void *, enum pad_iris_clock_window w, uint32_t offset)
{
    return rd(w == PadIrisVideoGcc ? v.gcc : v.videocc, offset);
}
void ccWrite(void *, enum pad_iris_clock_window w, uint32_t offset, uint32_t value)
{
    wr(w == PadIrisVideoGcc ? v.gcc : v.videocc, offset, value);
}
uint32_t smmuRead(void *, uint32_t offset) { return rd(v.smmu, offset); }
void smmuWrite(void *, uint32_t offset, uint32_t value) { wr(v.smmu, offset, value); }
int kitRead32(void *, size_t at, uint32_t *value) { if (at + 4 > v.smmu.size) return 1; *value = rd(v.smmu, at); return 0; }
int kitRead64(void *, size_t at, uint64_t *value)
{
    if (at + 8 > v.smmu.size || (at & 7)) return 1;
    const uint32_t lo = rd(v.smmu, at);
    const uint32_t hi = rd(v.smmu, at + 4);
    *value = static_cast<uint64_t>(lo) | (static_cast<uint64_t>(hi) << 32);
    return 0;
}
int kitWrite32(void *, size_t at, uint32_t value) { if (at + 4 > v.smmu.size) return 1; wr(v.smmu, at, value); return 0; }
int kitWrite64(void *, size_t at, uint64_t value)
{
    if (at + 8 > v.smmu.size || (at & 7)) return 1;
    wr(v.smmu, at, static_cast<uint32_t>(value));
    wr(v.smmu, at + 4, static_cast<uint32_t>(value >> 32));
    return 0;
}
int kitBarrier(void *) { barrier(); return 0; }

bool scmCall(uint32_t svc, uint32_t cmd, uint32_t args, uint64_t a0, uint64_t a1 = 0, uint64_t a2 = 0, uint64_t a3 = 0)
{
    const auto res = padScmCall(qcom_scm_fn(svc, cmd), args, a0, a1, a2, a3);
    if (res.transport || res.result) {
        tb710fu_video_stats[12] = (int32_t)res.transport;
        tb710fu_video_stats[13] = (int32_t)res.result;
        return false;
    }
    return true;
}

// RPMh vote: MXC and MMCX at nominal (256), MM1 enabled, on TCS slot 2 under tb710fu_rpmh_tcs2_lock().
bool vote()
{
    if (v.voted) return true;
    Window dbw = {};
    uint8_t *db = static_cast<uint8_t *>(IOMallocData(kCmdDbSize));
    bool ok = db && mapWindow(dbw, kCmdDb, kCmdDbSize) && (v.rsc.va || mapWindow(v.rsc, kRsc, 0x10000));
    if (ok && (rd(v.rsc, 0) != 0x30200 || rd(v.rsc, 0xc) != 0x800c8104)) ok = false;
    QcomRpmhResource rail[3] = {};
    uint32_t values[3] = {};
    if (ok) {
        for (uint32_t i = 0; i < kCmdDbSize; i += 4) {
            const uint32_t w = rd(dbw, i);
            memcpy(db + i, &w, 4);
        }
        const char *names[3] = {"mxc.lvl", "mmcx.lvl", "MM1"};
        for (unsigned i = 0; i < 3; ++i) {
            if (qcom_cmd_db_find(db, kCmdDbSize, names[i], &rail[i])) { ok = false; break; }
            tb710fu_video_stats[14] |= (int32_t)(1u << i);
            if (i < 2 && (((rail[i].address >> 16) & 7) != 3 ||
                          qcom_rpmh_level_index(&rail[i], kLevelNominal, &values[i]))) { ok = false; break; }
        }
        if (ok && ((rail[2].address >> 16) & 7) != 5) ok = false;
        values[2] = (1u << 30) | (1u << 29) | 1u;
    }
    unmap(dbw);
    if (db) IOFreeData(db, kCmdDbSize);
    if (!ok) return false;

    const auto layout = qcom_rsc_layout(rd(v.rsc, 0));
    const uint32_t bit = 1u << kOwnedTcs;
    const uint64_t tcs = kRscTcs;
    const uint64_t own = tcs + kOwnedTcs * layout.tcs_stride;
    IOLock *rpmhLock = tb710fu_rpmh_tcs2_lock();
    if (!rpmhLock) return false;
    IOLockLock(rpmhLock);
    const uint32_t waitMask = rd(v.rsc, own + layout.wait_for_cmpl);
    bool complete = false;
    if (waitMask != UINT32_MAX && !(rd(v.rsc, tcs + layout.irq_status) & bit) &&
        rd(v.rsc, own + layout.status) == 1 && !rd(v.rsc, own + layout.control) &&
        !rd(v.rsc, own + layout.cmd_enable)) {
        const uint32_t addresses[3] = {rail[0].address, rail[1].address, rail[2].address};
        QcomRpmhWrite ops[24];
        unsigned n = qcom_rpmh_active_request(&layout, kOwnedTcs, addresses, values, 3, ops, 24);
        const uint32_t irqBefore = n ? tb710fu_rpmh_irq_update(reinterpret_cast<uintptr_t>(v.rsc.va + tcs), bit, bit) : UINT32_MAX;
        if (n && irqBefore != UINT32_MAX) {
            for (unsigned i = 0; i < n; ++i) wr(v.rsc, tcs + ops[i].offset, ops[i].value);
            bool donePoll = false;
            for (unsigned i = 0; i < 2000; ++i) {
                if ((rd(v.rsc, tcs + layout.irq_status) & bit) && rd(v.rsc, own + layout.status) == 1) {
                    donePoll = true;
                    break;
                }
                IODelay(10);
            }
            if (donePoll) {
                complete = true;
                for (unsigned i = 0; i < 3; ++i) {
                    constexpr uint32_t done = (1u << 16) | (1u << 8);
                    if ((rd(v.rsc, own + 0x40 + i * layout.cmd_stride) & done) != done) complete = false;
                }
            }
            wr(v.rsc, own + layout.control, 1u << 16);
            n = qcom_rpmh_finish(&layout, kOwnedTcs, ops, 24);
            for (unsigned i = 0; i < n; ++i) wr(v.rsc, tcs + ops[i].offset, ops[i].value);
            wr(v.rsc, own + layout.wait_for_cmpl, waitMask);
            (void)tb710fu_rpmh_irq_update(reinterpret_cast<uintptr_t>(v.rsc.va + tcs), bit, irqBefore);
        }
    }
    IOLockUnlock(rpmhLock);
    v.voted = complete;
    return complete;
}

int powerOnController(void *)
{
    if (!vote()) return -EIO;
    if (!pad_iris_clock_configure(&v.ccIo, &v.cc, kMvs0Hz) ||
        !pad_iris_clock_controller_on(&v.ccIo, &v.cc)) {
        tb710fu_video_stats[11] = (int32_t)(v.cc.failed_step | (v.cc.failed_value << 8));
        return -EIO;
    }
    return 0;
}
int powerOnHardware(void *)
{
    if (pad_iris_clock_hardware_on(&v.ccIo, &v.cc)) return 0;
    tb710fu_video_stats[11] = (int32_t)(v.cc.failed_step | (v.cc.failed_value << 8));
    return -EIO;
}
int setHwmode(void *) { return pad_iris_clock_hardware_mode(&v.ccIo, &v.cc, true) ? 0 : -EIO; }
void powerOffHardware(void *)
{
    (void)pad_iris_clock_hardware_mode(&v.ccIo, &v.cc, false);
    pad_iris_clock_hardware_off(&v.ccIo, &v.cc);
}
void powerOffController(void *)
{
    constexpr uint32_t kAonMvpNocSwReset = 0xe0018u;
    constexpr uint32_t kAonMvpNocClkCtrl = 0xe0020u;
    constexpr uint32_t kAonSpare = 0xe0028u;
    pad_iris_clock_controller_reset(&v.ccIo);
    wr(v.vpu, kAonMvpNocClkCtrl, rd(v.vpu, kAonMvpNocClkCtrl) | 1u);
    wr(v.vpu, kAonMvpNocSwReset, rd(v.vpu, kAonMvpNocSwReset) | 1u);
    bool spareReady = false;
    for (unsigned waited = 0; waited <= 50000u; waited += 1000u) {
        if ((rd(v.vpu, kAonSpare) & 1u) == 0u) { spareReady = true; break; }
        IODelay(1000);
    }
    if (spareReady) {
        wr(v.vpu, kAonSpare, rd(v.vpu, kAonSpare) | 2u);
        pad_iris_clock_xo_reset(&v.ccIo, true);
        wr(v.vpu, kAonMvpNocSwReset, rd(v.vpu, kAonMvpNocSwReset) & ~1u);
        IODelay(90);
        pad_iris_clock_xo_reset(&v.ccIo, false);
        wr(v.vpu, kAonSpare, 0u);
        wr(v.vpu, kAonMvpNocClkCtrl, rd(v.vpu, kAonMvpNocClkCtrl) & ~1u);
    }
    pad_iris_clock_controller_off(&v.ccIo, &v.cc);
}

int loadFirmwareImage()
{
    for (uint64_t at = TB710FU_IRIS_REGION_BASE; at < (uint64_t)TB710FU_IRIS_REGION_BASE + TB710FU_IRIS_REGION_BYTES; at += PAGE_SIZE)
        if (pmap_valid_page((ppnum_t)(at >> PAGE_SHIFT))) return -EBUSY;

    Tb710fuIrisVfsFirmware *fw = IONewZero(Tb710fuIrisVfsFirmware, 1);
    if (!fw) return -ENOMEM;
    int rc = tb710fu_iris_read_vfs_firmware(fw);
    if (!tb710fu_iris_has_addon_firmware()) {
        for (unsigned wait = 0; (rc == EAGAIN || rc == ENOENT) && wait < 150; ++wait) {
            IOSleep(100);
            rc = tb710fu_iris_read_vfs_firmware(fw);
        }
    }
    if (rc) {
        tb710fu_iris_release_vfs_firmware(fw);
        IODelete(fw, Tb710fuIrisVfsFirmware, 1);
        return -rc;
    }

    Window region = {};
    IOBufferMemoryDescriptor *meta = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task,
        (IOOptionBits)kIODirectionInOut | (IOOptionBits)kIOMemoryPhysicallyContiguous,
        fw->metadata_bytes, UINT64_C(0xfffffffff000));
    bool initialized = false;
    if (!meta || meta->prepare() != kIOReturnSuccess) {
        if (meta) { meta->release(); meta = nullptr; }
        rc = -ENOMEM;
    }
    if (!rc) {
        IOByteCount contiguous = 0;
        const uint64_t phys = meta->getPhysicalSegment(0, &contiguous, kIOMemoryMapperNone);
        void *va = meta->getBytesNoCopy();
        if (!phys || (phys & 4095) || contiguous < fw->metadata_bytes || !va) {
            rc = -EINVAL;
        } else {
            memcpy(va, fw->metadata, fw->metadata_bytes);
            cleanToPoc(va, fw->metadata_bytes);
            if (!scmCall(QCOM_SCM_SVC_PIL, QCOM_SCM_PAS_INIT_IMAGE,
                         qcom_scm_args(2, 0, QCOM_SCM_RW, 0), QCOM_IRIS_PAS_ID, phys))
                rc = -EIO;
            else
                initialized = true;
        }
        meta->complete();
        meta->release();
    }
    if (!rc && !scmCall(QCOM_SCM_SVC_PIL, QCOM_SCM_PAS_MEM_SETUP, 3, QCOM_IRIS_PAS_ID,
                        TB710FU_IRIS_REGION_BASE, qcom_mdt_span(&fw->image)))
        rc = -EIO;
    if (!rc && !mapWindow(region, TB710FU_IRIS_REGION_BASE, TB710FU_IRIS_REGION_BYTES, kIOMapWriteCombineCache))
        rc = -ENOMEM;
    if (!rc) {
        // IODeviceMemory(kIOMapWriteCombineCache) maps as Device-GRE on XNU arm64e:
        // bzero() issues `dc zva` which faults with ESR 0x96000061 (Alignment fault),
        // and memcpy() may issue unaligned vector stores. Use explicit volatile writes.
        auto mmioCopy = [](volatile uint8_t *dst, const uint8_t *src, size_t len) {
            size_t i = 0;
            while (i < len && (reinterpret_cast<uintptr_t>(dst + i) & 7u)) {
                dst[i] = src[i];
                ++i;
            }
            while (i + 8u <= len) {
                uint64_t word = 0;
                memcpy(&word, src + i, sizeof(word));
                *reinterpret_cast<volatile uint64_t *>(dst + i) = word;
                i += 8u;
            }
            while (i < len) {
                dst[i] = src[i];
                ++i;
            }
        };
        auto mmioZero = [](volatile uint8_t *dst, size_t len) {
            size_t i = 0;
            while (i < len && (reinterpret_cast<uintptr_t>(dst + i) & 7u)) {
                dst[i] = 0u;
                ++i;
            }
            while (i + 8u <= len) {
                *reinterpret_cast<volatile uint64_t *>(dst + i) = 0ull;
                i += 8u;
            }
            while (i < len) {
                dst[i] = 0u;
                ++i;
            }
        };
        for (unsigned i = 0; i < fw->image.count; ++i) {
            const auto &seg = fw->image.segment[i];
            if (!seg.load) continue;
            volatile uint8_t *dest = region.va + fw->offsets[i];
            if (seg.file_size) mmioCopy(dest, fw->file + seg.file_offset, seg.file_size);
            if (seg.memory_size > seg.file_size) mmioZero(dest + seg.file_size, seg.memory_size - seg.file_size);
        }
        barrier();
        unmap(region);
        if (!scmCall(QCOM_SCM_SVC_PIL, QCOM_SCM_PAS_AUTH_AND_RESET, 1, QCOM_IRIS_PAS_ID))
            rc = -EIO;
    }
    if (!rc && !scmCall(kSvcMp, kMpVideoVar, 4, 0, TB710FU_IRIS_COMMAND_IOVA, TB710FU_IRIS_CP_BASE, TB710FU_IRIS_CP_BYTES))
        rc = -EIO;
    if (rc && initialized)
        scmCall(QCOM_SCM_SVC_PIL, QCOM_SCM_PAS_SHUTDOWN, 1, QCOM_IRIS_PAS_ID);

    tb710fu_iris_release_vfs_firmware(fw);
    IODelete(fw, Tb710fuIrisVfsFirmware, 1);
    return rc;
}

int loadFirmware(void *)
{
    const int rc = loadFirmwareImage();
    tb710fu_video_stats[10] = rc;
    return rc;
}
void unloadFirmware(void *) { scmCall(QCOM_SCM_SVC_PIL, QCOM_SCM_PAS_SHUTDOWN, 1, QCOM_IRIS_PAS_ID); }
int setRemoteState(void *, bool resume)
{
    if (!scmCall(kSvcBoot, kBootSetRemoteState, 2, resume ? 1 : 0, 0)) return -EIO;
    if (resume) tb710fu_video_stats[9] = tb710fu_video_stats[9] + 1;
    return 0;
}

void irqDepth(int change)
{
    const IOInterruptState state = IOSimpleLockLockDisableInterrupt(v.irqLock);
    const unsigned before = v.irqDepth;
    v.irqDepth = change > 0 ? before + 1 : before ? before - 1 : 0;
    if (!before && v.irqDepth) armcpu_spi_mask(kIntid, true);
    else if (before && !v.irqDepth) armcpu_spi_mask(kIntid, false);
    IOSimpleLockUnlockEnableInterrupt(v.irqLock, state);
}
void enableIrq(void *) { irqDepth(-1); }
void disableIrq(void *) { irqDepth(1); }
void primary(void *)
{
    irqDepth(1);
    tb710fu_video_stats[3] = tb710fu_video_stats[3] + 1;
    __atomic_store_n(&v.irqPending, 1u, __ATOMIC_RELEASE);
    thread_wakeup((event_t)&v.irqPending);
}
void smmuFaultIrq(void *)
{
    const unsigned offset = (v.domain.pages + v.domain.bank) * 4096u;
    const uint32_t fsr = rd(v.smmu, offset + 0x58u);
    __atomic_store_n(&tb710fu_video_smmu_fault, fsr, __ATOMIC_RELEASE);
    if (v.faultIntid) armcpu_spi_mask(v.faultIntid, true);
}

bool waitInit(void *, unsigned ms)
{
    uint64_t deadline;
    clock_interval_to_deadline(ms, kMillisecondScale, &deadline);
    while (!v.initSignalled && mach_absolute_time() < deadline)
        IOLockSleepDeadline(v.lock, &v.initSignalled, deadline, THREAD_UNINT);
    const bool signalled = v.initSignalled;
    v.initSignalled = false;
    return signalled;
}
void signalInit(void *) { v.initSignalled = true; IOLockWakeup(v.lock, &v.initSignalled, false); }
void scheduleWork(uint64_t *slot, unsigned ms)
{
    *slot = nowMs() + ms;
    if (!*slot) *slot = 1;
    __atomic_store_n(&v.workPending, 1u, __ATOMIC_RELEASE);
    thread_wakeup((event_t)&v.workPending);
}
void scheduleRecovery(void *, unsigned ms) { scheduleWork(&v.recoveryAt, ms); }
void scheduleSuspend(void *, unsigned ms) { scheduleWork(&v.suspendAt, ms); }
uint64_t nowOp(void *) { return nowMs(); }
void logText(void *, const char *text)
{
    if (!strncmp(text, "video-firmware", 14) || !strncmp(text, "vfw", 3))
        strlcpy(tb710fu_video_text, text, sizeof tb710fu_video_text);
    else {
        strlcpy(tb710fu_video_last_log, text, sizeof tb710fu_video_last_log);
        IOLog("[tb710fu-iris33] %s\n", text);
    }
}

const struct qcom_iris_core_ops kOps = {
    nullptr, powerOnController, powerOnHardware, setHwmode, powerOffHardware, powerOffController,
    loadFirmware, unloadFirmware, setRemoteState, enableIrq, disableIrq, waitInit, signalInit,
    scheduleRecovery, scheduleSuspend, nowOp, logText
};

void note()
{
    tb710fu_video_stats[5] = (int32_t)v.core.state;
    tb710fu_video_stats[6] = (int32_t)v.core.last_error;
    tb710fu_video_stats[7] = (int32_t)v.core.recoveries;
    tb710fu_video_stats[15] = (int32_t)v.mmu.last_status;
    tb710fu_video_stats[16] = (int32_t)(v.mmu.iova.allocated / 4096);
}

void irqThread(void *, wait_result_t)
{
    thread_set_thread_name(current_thread(), "tb710fu-iris33-irq");
    for (;;) {
        assert_wait((event_t)&v.irqPending, THREAD_UNINT);
        if (__atomic_exchange_n(&v.irqPending, 0u, __ATOMIC_ACQ_REL))
            clear_wait(current_thread(), THREAD_AWAKENED);
        else {
            thread_block(THREAD_CONTINUE_NULL);
            __atomic_store_n(&v.irqPending, 0u, __ATOMIC_RELEASE);
        }
        IOLockLock(v.lock);
        const bool enable = qcom_iris_core_thread(&v.core);
        tb710fu_video_stats[4] = tb710fu_video_stats[4] + 1;
        note();
        IOLockUnlock(v.lock);
        if (enable) irqDepth(-1);
    }
}

void workThread(void *, wait_result_t)
{
    thread_set_thread_name(current_thread(), "tb710fu-iris33-work");
    for (;;) {
        IOLockLock(v.lock);
        const uint64_t now = nowMs();
        if (v.recoveryAt && now >= v.recoveryAt) {
            v.recoveryAt = 0;
            qcom_iris_core_recover(&v.core);
        }
        if (v.suspendAt && nowMs() >= v.suspendAt) {
            v.suspendAt = 0;
            const bool was = v.core.suspended;
            qcom_iris_core_autosuspend(&v.core);
            if (!was && v.core.suspended) tb710fu_video_stats[8] = tb710fu_video_stats[8] + 1;
        }
        note();
        uint64_t next = UINT64_MAX;
        if (v.recoveryAt && v.recoveryAt < next) next = v.recoveryAt;
        if (v.suspendAt && v.suspendAt < next) next = v.suspendAt;
        IOLockUnlock(v.lock);
        if (next == UINT64_MAX) assert_wait((event_t)&v.workPending, THREAD_UNINT);
        else {
            const uint64_t t = nowMs();
            uint64_t deadline;
            clock_interval_to_deadline(next > t ? (uint32_t)(next - t) : 0, kMillisecondScale, &deadline);
            assert_wait_deadline((event_t)&v.workPending, THREAD_UNINT, deadline);
        }
        if (__atomic_exchange_n(&v.workPending, 0u, __ATOMIC_ACQ_REL))
            clear_wait(current_thread(), THREAD_AWAKENED);
        else {
            thread_block(THREAD_CONTINUE_NULL);
            __atomic_store_n(&v.workPending, 0u, __ATOMIC_RELEASE);
        }
    }
}

void *hostAllocate(void *, size_t bytes) { return IOMallocData(bytes); }
void hostRelease(void *, void *memory, size_t bytes) { IOFreeData(memory, bytes); }

int mapPrepared(IOMemoryDescriptor *memory, uint64_t first, uint64_t end, uint32_t align, uint32_t *iova)
{
    size_t count = 0;
    for (uint64_t at = first; at < end;) {
        IOByteCount length = 0;
        const addr64_t pa = memory->getPhysicalSegment(at, &length, kIOMemoryMapperNone);
        if (!pa || (pa & 4095) || !length) return -EFAULT;
        if (pa + length > (UINT64_C(1) << v.mmu.arena.config.output_bits)) return -EFAULT;
        at += length > end - at ? end - at : length;
        ++count;
    }
    struct qcom_iris_segment *segments = IONewData(struct qcom_iris_segment, count);
    if (!segments) return -ENOMEM;
    size_t n = 0;
    for (uint64_t at = first; at < end; ++n) {
        IOByteCount length = 0;
        const addr64_t pa = memory->getPhysicalSegment(at, &length, kIOMemoryMapperNone);
        const uint64_t take = length > end - at ? end - at : length;
        segments[n] = {pa, (take + 4095) & ~UINT64_C(4095)};
        at += take;
    }
    const int rc = qcom_iris_mmu_map(&v.mmu, segments, count, align, iova);
    IODeleteData(segments, struct qcom_iris_segment, count);
    return rc;
}

bool startPlatform()
{
    if (tb710fu_cdc_smmu_settled) {
        for (unsigned wait = 0; !tb710fu_cdc_smmu_settled() && wait < 150; ++wait)
            IOSleep(100);
    }
    /* Short settle window; SMMU bank selection is serialized by tb710fu_apps_smmu_lock. */
    IOSleep(1000);

    if (!mapWindow(v.vpu, kVpu, kVpuSize) || !mapWindow(v.gcc, PAD_IRIS_GCC_BASE, PAD_IRIS_GCC_SIZE) ||
        !mapWindow(v.videocc, PAD_IRIS_CC_BASE, PAD_IRIS_CC_SIZE) ||
        !mapWindow(v.smmu, SM8550_APPS_SMMU_BASE, SM8550_APPS_SMMU_SIZE)) {
        fail(StMapped, -ENOMEM);
        return false;
    }
    v.lock = IOLockAlloc();
    v.irqLock = IOSimpleLockAlloc();
    if (!v.lock || !v.irqLock) { fail(StMapped, -ENOMEM); return false; }
    v.vpuIo = {nullptr, vpuRead, vpuWrite, delayUs};
    v.ccIo = {nullptr, ccRead, ccWrite, delayUs};
    tb710fu_video_stats[0] = StMapped;

    {
        IOLock *smmuLock = tb710fu_apps_smmu_lock ? tb710fu_apps_smmu_lock() : nullptr;
        if (tb710fu_apps_smmu_lock && !smmuLock) { fail(StDomain, -ENOMEM); return false; }
        if (smmuLock) IOLockLock(smmuLock);
        const struct sm8550_apps_smmu_io io = {nullptr, smmuRead, smmuWrite};
        int rc = sm8550_apps_smmu_pick(&io, kSids, 2, &v.domain);
        if (rc) { if (smmuLock) IOLockUnlock(smmuLock); fail(StDomain, rc); return false; }
        static const uint8_t oas[6] = {32, 36, 40, 42, 44, 48};
        const unsigned code = (v.domain.id2 >> 4) & 15, output = code < 6 ? oas[code] : 0;
        if (!output) { if (smmuLock) IOLockUnlock(smmuLock); fail(StDomain, -ENOTSUP); return false; }
        v.tables.limit = UINT64_C(1) << output;
        v.tables.provider = {&v.tables, TablePages::allocate, TablePages::find, TablePages::overlaps};
        const struct qcom_iris_mmu_memory memory = {nullptr, hostAllocate, hostRelease};
        const ArmSmmu4KLiveVisibility visibility = {nullptr, publishTable};
        rc = qcom_iris_mmu_prepare(&v.mmu, &memory, &v.tables.provider, &visibility, output);
        const ArmSmmu4KIo kit = {nullptr, (size_t)SM8550_APPS_SMMU_SIZE, kitRead32, kitRead64, kitWrite32, kitWrite64, kitBarrier};
        constexpr unsigned interrupts[] = TB710FU_IRIS_CB_INTIDS;
        if (!rc && armcpu_spi_attach && v.domain.bank < sizeof(interrupts) / sizeof(*interrupts)) {
            v.faultIntid = interrupts[v.domain.bank];
            (void)armcpu_spi_attach(v.faultIntid, false, smmuFaultIrq, nullptr, nullptr, nullptr);
        }
        if (!rc) rc = qcom_iris_mmu_program(&v.mmu, &kit, v.domain.bank, v.domain.asid, kPollBudget);
        for (unsigned i = 0; !rc && i < 3; ++i)
            rc = qcom_iris_mmu_map_fixed(&v.mmu, kDevicePages[i].iova, kDevicePages[i].physical, 4096, 0, 2);
        if (!rc) rc = sm8550_apps_smmu_route(&io, &v.domain);
        if (smmuLock) IOLockUnlock(smmuLock);
        tb710fu_video_stats[2] = (int32_t)(v.domain.bank | (v.domain.asid << 8) | (output << 24));
        tb710fu_video_stats[15] = (int32_t)v.mmu.last_status;
        if (rc) { fail(StDomain, rc); return false; }
    }
    tb710fu_video_stats[0] = StDomain;

    const uint32_t region = qcom_iris_uc_region_size();
    {
        IOBufferMemoryDescriptor *memory = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task,
            (IOOptionBits)kIODirectionInOut, region,
            ((UINT64_C(1) << v.mmu.arena.config.output_bits) - 1) & ~UINT64_C(4095));
        if (!memory || memory->prepare() != kIOReturnSuccess) {
            if (memory) memory->release();
            fail(StQueues, -ENOMEM);
            return false;
        }
        bzero(memory->getBytesNoCopy(), region);
        memory->performOperation(kIOMemoryIncoherentIOFlush, 0, region);
        uint32_t iova = 0;
        const int rc = mapPrepared(memory, 0, region, 1u << 20, &iova);
        if (rc) { memory->complete(); memory->release(); fail(StQueues, rc); return false; }
        v.uc = {memory, iova, 0, region, memory->getBytesNoCopy(), nullptr};
    }
    uint8_t *base = static_cast<uint8_t *>(v.uc.cpu);
    const struct qcom_iris_queues queues = {base, v.uc.iova};
    qcom_iris_core_setup(&v.core, &kOps, &v.vpuIo, &queues,
                         reinterpret_cast<volatile uint32_t *>(base + PadIrisSfrOffset),
                         v.uc.iova + (uint32_t)PadIrisSfrOffset, 4);
    {
        uint32_t logging = 0;
        if (PE_parse_boot_argn("log-video", &logging, sizeof logging) && logging)
            v.core.debug_level = 1 | 2 | 8;
    }
    tb710fu_video_stats[0] = StQueues;

    v.irqDepth = 1;
    if (!armcpu_spi_attach || !armcpu_spi_mask || armcpu_spi_attach(kIntid, false, primary, nullptr, nullptr, nullptr)) {
        fail(StInterrupt, -EIO);
        return false;
    }
    armcpu_spi_mask(kIntid, true);
    tb710fu_video_stats[0] = StInterrupt;

    thread_t thread = nullptr;
    if (kernel_thread_start(irqThread, nullptr, &thread) != KERN_SUCCESS) { fail(StThreads, -ENOMEM); return false; }
    thread_deallocate(thread);
    if (kernel_thread_start(workThread, nullptr, &thread) != KERN_SUCCESS) { fail(StThreads, -ENOMEM); return false; }
    thread_deallocate(thread);
    __atomic_store_n(&v.ready, true, __ATOMIC_RELEASE);
    tb710fu_video_stats[0] = StReady;
    return true;
}

unsigned startPhase;

static volatile int iris33StartFlag = 0;
void probeWorker(void *, wait_result_t);

void probeWorker(void *, wait_result_t)
{
    thread_set_thread_name(current_thread(), "tb710fu-iris33");
    unsigned enabled = 1;
    PE_parse_boot_argn("tb710fu-iris33", &enabled, sizeof enabled);
    if (enabled && startPlatform() && vt_paravirt_attach) {
        tb710fu_vtpv_attach_rc = vt_paravirt_attach() ? -1 : 1;
    }
    __atomic_store_n(&startPhase, 2u, __ATOMIC_RELEASE);
    thread_terminate(current_thread());
}
}  // namespace

bool QcomIrisDeviceReady(void) { return __atomic_load_n(&v.ready, __ATOMIC_ACQUIRE); }
IOLock *QcomIrisDeviceLock(void) { return v.lock; }
struct qcom_iris_core *QcomIrisDeviceCore(void) { return QcomIrisDeviceReady() ? &v.core : nullptr; }

int QcomIrisDeviceAllocate(uint64_t bytes, QcomIrisBuffer *b)
{
    *b = {};
    bytes = (bytes + 4095) & ~UINT64_C(4095);
    const uint64_t limit = UINT64_C(1) << v.mmu.arena.config.output_bits;
    IOBufferMemoryDescriptor *memory = limit >= (UINT64_C(1) << 36)
        ? IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, (IOOptionBits)kIODirectionInOut | (IOOptionBits)kIOMemoryPageable, bytes, 4096)
        : IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task, (IOOptionBits)kIODirectionInOut, bytes, (limit - 1) & ~UINT64_C(4095));
    if (!memory) return -ENOMEM;
    if (memory->prepare() != kIOReturnSuccess) { memory->release(); return -ENOMEM; }
    bzero(memory->getBytesNoCopy(), (size_t)bytes);
    memory->performOperation(kIOMemoryIncoherentIOFlush, 0, bytes);
    uint32_t iova = 0;
    const int rc = mapPrepared(memory, 0, bytes, 4096, &iova);
    if (rc) { memory->complete(); memory->release(); return rc; }
    *b = {memory, iova, 0, bytes, memory->getBytesNoCopy(), nullptr};
    tb710fu_video_stats[17] = tb710fu_video_stats[17] + 1;
    return 0;
}

int QcomIrisDeviceMap(IOMemoryDescriptor *memory, uint64_t offset, uint64_t length, QcomIrisBuffer *b)
{
    *b = {};
    if (!memory || !length || offset + length > memory->getLength() || offset + length < offset) return -EINVAL;
    const uint64_t first = offset & ~UINT64_C(4095), end = (offset + length + 4095) & ~UINT64_C(4095);
    if (memory->prepare(kIODirectionInOut) != kIOReturnSuccess) return -ENOMEM;
    memory->retain();
    uint32_t iova = 0;
    const int rc = mapPrepared(memory, first, end > memory->getLength() ? memory->getLength() : end, 4096, &iova);
    if (rc) { memory->complete(kIODirectionInOut); memory->release(); return rc; }
    *b = {memory, iova, first, end - first, nullptr, nullptr};
    tb710fu_video_stats[17] = tb710fu_video_stats[17] + 1;
    return 0;
}

void QcomIrisDeviceRelease(QcomIrisBuffer *b)
{
    if (!b->memory) return;
    if (qcom_iris_mmu_unmap(&v.mmu, b->iova, (b->bytes + 4095) & ~UINT64_C(4095))) { *b = {}; return; }
    b->memory->complete(kIODirectionInOut);
    b->memory->release();
    tb710fu_video_stats[17] = tb710fu_video_stats[17] - 1;
    *b = {};
}

int QcomIrisDeviceSend(const void *message, uint32_t size) { return qcom_iris_core_send(&v.core, message, size); }
bool QcomIrisDeviceWait(struct qcom_iris_session *s, unsigned ms)
{
    uint64_t deadline;
    clock_interval_to_deadline(ms, kMillisecondScale, &deadline);
    while (!s->responded && s->state != QcomIrisError && mach_absolute_time() < deadline)
        IOLockSleepDeadline(v.lock, s, deadline, THREAD_UNINT);
    return s->responded;
}
void QcomIrisDeviceSignal(struct qcom_iris_session *s) { IOLockWakeup(v.lock, s, false); }
int QcomIrisDeviceAllocateInternal(uint32_t bytes, uint64_t *device_addr, void **handle)
{
    QcomIrisBuffer *b = IOMallocType(QcomIrisBuffer);
    const int rc = QcomIrisDeviceAllocate(bytes, b);
    if (rc) { IOFreeType(b, QcomIrisBuffer); return rc; }
    *device_addr = b->iova;
    *handle = b;
    return 0;
}
void QcomIrisDeviceReleaseInternal(void *handle)
{
    auto *b = static_cast<QcomIrisBuffer *>(handle);
    if (!b) return;
    QcomIrisDeviceRelease(b);
    IOFreeType(b, QcomIrisBuffer);
}

extern "C" unsigned tb710fu_iris33_report(char *dst, size_t size)
{
    const uint32_t p = __atomic_load_n(&startPhase, __ATOMIC_ACQUIRE);
    const uint32_t bank = (uint32_t)tb710fu_video_stats[2] & 0xffu;
    const uint32_t asid = ((uint32_t)tb710fu_video_stats[2] >> 8) & 0xffu;
    const uint32_t oas  = ((uint32_t)tb710fu_video_stats[2] >> 24) & 0xffu;
    int n = snprintf(dst, size,
        "TB710FU iris33-video: phase=%u stage=%d err=%d cb=%u asid=%u oas=%u fault=%#x irqs=%d passes=%d core=%d sys_err=%#x susp=%d res=%d fw_rc=%d addon=%d/%d cc=%#x scm=(%d,%d) rpmh=%d bufs=%d pages=%d vtpv_rc=%d\n",
        p, tb710fu_video_stats[0], tb710fu_video_stats[1], bank, asid, oas,
        tb710fu_video_smmu_fault, tb710fu_video_stats[3], tb710fu_video_stats[4],
        tb710fu_video_stats[5], tb710fu_video_stats[6], tb710fu_video_stats[8],
        tb710fu_video_stats[9], tb710fu_video_stats[10],
        tb710fu_iris_has_addon_firmware(), tb710fu_video_stats[18],
        tb710fu_video_stats[11], tb710fu_video_stats[12], tb710fu_video_stats[13],
        tb710fu_video_stats[14], tb710fu_video_stats[17], tb710fu_video_stats[16],
        tb710fu_vtpv_attach_rc);
    if (n <= 0 || static_cast<size_t>(n) >= size) return 0;
    if (&vt_paravirt_stage && &vt_host_sessions) {
        const size_t used = static_cast<size_t>(n);
        int m = snprintf(dst + used, size - used,
            "TB710FU iris33-vtpv: stage=%u opens=%u msgs=%u sent=%u drop=%u ref=%u sessions=%u in=%u out=%u err=%u err_stage=%u err_val=%d media=(open=%u close=%u src=%u fail=%u fail_err=%#x in_q=%u out_q=%u pic=%u ioc_err=%#x) log=\"%s\" fw=\"%s\"\n",
            vt_paravirt_stage, vt_paravirt_opens, vt_paravirt_messages, vt_paravirt_sent,
            vt_paravirt_dropped, vt_paravirt_refused, vt_host_sessions, vt_host_frames_in,
            vt_host_frames_out, vt_host_errors, vt_host_error_stage, vt_host_error_value,
            &iris_media_stats ? iris_media_stats[0] : 0u,
            &iris_media_stats ? iris_media_stats[1] : 0u,
            &iris_media_stats ? iris_media_stats[2] : 0u,
            &iris_media_stats ? iris_media_stats[4] : 0u,
            &iris_media_stats ? iris_media_stats[5] : 0u,
            &iris_media_stats ? iris_media_stats[9] : 0u,
            &iris_media_stats ? iris_media_stats[10] : 0u,
            &iris_media_stats ? iris_media_stats[11] : 0u,
            &iris_media_stats ? iris_media_stats[13] : 0u,
            tb710fu_video_last_log,
            v.core.version[0] ? v.core.version : tb710fu_video_text);
        if (m > 0 && static_cast<size_t>(m) < size - used) n += m;
    }
    return static_cast<unsigned>(n);
}

extern "C" int tb710fu_iris33_trigger(int start)
{
    if (!start) return __atomic_load_n(&iris33StartFlag, __ATOMIC_ACQUIRE);
    if (!__atomic_exchange_n(&iris33StartFlag, 1, __ATOMIC_ACQ_REL)) {
        __atomic_store_n(&startPhase, 1u, __ATOMIC_RELEASE);
        thread_t worker = THREAD_NULL;
        if (kernel_thread_start(probeWorker, nullptr, &worker) == KERN_SUCCESS)
            thread_deallocate(worker);
        else {
            fail(0, -EAGAIN);
            __atomic_store_n(&startPhase, 2u, __ATOMIC_RELEASE);
        }
    }
    return 1;
}

extern "C" void tb710fu_iris33_start(void)
{
    unsigned enable = 1;
    PE_parse_boot_argn("tb710fu-iris33", &enable, sizeof enable);
    if (enable) {
        /* Synchronously pre-inflate and SHA-256 verify vpu33_4v.mbn from the
         * NGPUADD2 RAM addon BEFORE native_gpu_addon_release() runs on launchd
         * execve, keeping a persistent kernel copy across suspend/resume cycles. */
        tb710fu_video_stats[18] = tb710fu_iris_prepare_addon_firmware();
        (void)tb710fu_iris33_trigger(1);
    }
}
