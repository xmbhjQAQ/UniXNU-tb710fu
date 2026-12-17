/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Tb710fuWifi stage machine (wifi=0..5).
 *
 * 0  off (default): nothing is mapped, no thread is started.
 * 1  board power, PCIe0 root complex and PHY, link training, endpoint ID, BAR0, WCN chip power-up.
 * 2  firmware images (m3.bin through BHI, amss.bin through BHIe), MHI contexts, mission mode.
 * 3  QRTR/QMI scaffolding: the mission-mode check plus the QRTR/QMI encoders this subsystem carries; the MHI pipe
 *    mapping is not wired yet, so this level reports that instead of pretending a QMI exchange happened.
 * 4  HTC/WMI ready: same gate as 3 (HTC needs the WMI pipe assignment the firmware publishes).
 * 5  attaches the dormant Tb710fuWifiNet IOEthernetController (link stays down until 3/4 are real).
 *
 * A failure records the stage it reached and a negative code in native_tb710fu_wifi_stats; the thread never spins: while
 * the module reports work it is called straight back, and while idle it sleeps in graded steps (1 ms before READY, 10 ms
 * unassociated, 5 ms associated) that sheng_wifi_wake() and the control channel's wake hook cut short.
 * Provenance: stage ordering, boot-arg style and stats/log layout follow package/Tb710fuAdsp/Tb710fuAdsp.cpp; the chip
 * power-up recipe is WifiProbe.cpp's chipPowerUp (ath12k_pci_power_up). */

#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOPlatformExpert.h>
#include <kern/task.h>
#include <kern/thread.h>
#include <libkern/c++/OSData.h>
#include <mach/mach_time.h>
#include <libkern/libkern.h>
#include <pexpert/pexpert.h>
#include <ptrauth.h>
#include <stdarg.h>
#include <string.h>
#include <sys/errno.h>
#include <sys/kern_control.h>
#include <sys/kpi_mbuf.h>

#include "Tb710fuWifiBoard.h"
#include "Tb710fuWifiFirmware.h"
#include "Tb710fuWifiMhi.h"
#include "Tb710fuWifiManifest.h"
#include "Tb710fuWifiPcie.h"
#include "Tb710fuWifiRegs.h"
#include "nw_abi.h"
#include "nw_control_endpoint.h"

extern "C" void tb710fu_wifi_net_start(void);
extern "C" void tb710fu_wifi_net_start_mac(const uint8_t mac[6]);
extern "C" void tb710fu_wifi_net_set_link(int up, uint64_t baud);
extern "C" void tb710fu_wifi_net_rx(const uint8_t *eth, size_t len);
extern "C" void sheng_wifi_net_start(const uint8_t mac[6]);
extern "C" void _disable_preemption(void);
extern "C" void _enable_preemption(void);
extern "C" vm_offset_t tb710fu_cdc_smmu_va(void) __attribute__((weak_import));
extern "C" int tb710fu_cdc_smmu_settled(void) __attribute__((weak_import));
extern "C" IOLock *tb710fu_apps_smmu_lock(void) __attribute__((weak_import));
extern "C" vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);

/* Same public layout as the other TB710FU drivers, so the merge only adds a weak call. */
extern "C" volatile int32_t native_tb710fu_wifi_stats[16];
extern "C" char native_tb710fu_wifi_text[256];

/* [0] last completed stage, [1] negative error code, [2] LTSSM register, [3] endpoint vendor|device, [4] BAR0 size,
 * [5] MHI phase | failed phase << 8, [6] execution environment, [7] MHI state, [8] BHI status, [9] BHIe status,
 * [10] firmware bytes, [11] apps-SMMU bank (0 = not programmed), [12] milliseconds, [13] port_debug0,
 * [14] port_debug1, [15] net interface attached. */
volatile int32_t native_tb710fu_wifi_stats[16];
char native_tb710fu_wifi_text[256];

namespace {

constexpr uint32_t kStageMax = 5;
constexpr uint32_t kMhiWaitMs = 20000;

enum {
    WIFI_ERR_ARG = -1,
    WIFI_ERR_STAGE1 = -0x100,
    WIFI_ERR_FW = -3,
    WIFI_ERR_SMMU = -4,
    WIFI_ERR_DMA = -5,
    WIFI_ERR_MHI = -6,
    WIFI_ERR_MISSION = -7,
    WIFI_ERR_PROTO = -8,
    WIFI_ERR_NET = -9,
};

struct WifiDriver {
    Tb710fuWifiPcie pci;
    Tb710fuWifiMhi mhi;
    uint32_t window;
    uint8_t started;
};

WifiDriver gWifi;

void logText(const char *text)
{
    if (!text) {
        return;
    }
    strlcpy(native_tb710fu_wifi_text, text, sizeof(native_tb710fu_wifi_text));
    /* Mirror to the console: v34 showed only "worker started" and nothing else, because success text was kept in
     * native_tb710fu_wifi_text alone and could not be told apart from a stall inside stage1. */
    printf("TB710FU Wifi: %s\n", text);
}

/* ---- chip register window (ath12k_pci_select_window): 0x310c takes 0x40000000 | offset[24:19]; the register then
 * lives at BAR + 0x80000 + offset[18:0], except the MHI block which appears at BAR + 0. ---- */
uint32_t chipRead(volatile uint32_t *bar, uint32_t offset)
{
    if (offset < TB710FU_WIFI_CHIP_WINDOW_BASE) {
        return bar[offset >> 2];
    }
    const uint32_t window = (offset >> 19) & 0x3fu;
    if (window != gWifi.window) {
        bar[TB710FU_WIFI_CHIP_WINDOW_REG >> 2] = 0x40000000u | window;
        (void)bar[TB710FU_WIFI_CHIP_WINDOW_REG >> 2];
        gWifi.window = window;
    }
    if (offset >= TB710FU_WIFI_CHIP_MHI_BASE && offset <= 0x1e0effcu) {
        return bar[((offset - TB710FU_WIFI_CHIP_MHI_BASE) & 0x7ffffu) >> 2];
    }
    return bar[(TB710FU_WIFI_CHIP_WINDOW_BASE + (offset & 0x7ffffu)) >> 2];
}

void chipWrite(volatile uint32_t *bar, uint32_t offset, uint32_t value)
{
    if (offset < TB710FU_WIFI_CHIP_WINDOW_BASE) {
        bar[offset >> 2] = value;
        __asm__ volatile("dsb sy" ::: "memory");
        return;
    }
    const uint32_t window = (offset >> 19) & 0x3fu;
    if (window != gWifi.window) {
        bar[TB710FU_WIFI_CHIP_WINDOW_REG >> 2] = 0x40000000u | window;
        (void)bar[TB710FU_WIFI_CHIP_WINDOW_REG >> 2];
        gWifi.window = window;
    }
    if (offset >= TB710FU_WIFI_CHIP_MHI_BASE && offset <= 0x1e0effcu) {
        bar[((offset - TB710FU_WIFI_CHIP_MHI_BASE) & 0x7ffffu) >> 2] = value;
    } else {
        bar[(TB710FU_WIFI_CHIP_WINDOW_BASE + (offset & 0x7ffffu)) >> 2] = value;
    }
    __asm__ volatile("dsb sy" ::: "memory");
}

/* ath12k_pci_sw_reset(power on): LTSSM reset word, hot reset, stale interrupts, warm-boot marker, reset cause. */
void chipPowerUp(volatile uint32_t *bar)
{
    gWifi.window = 0xffffffffu;
    uint32_t v = chipRead(bar, TB710FU_WIFI_CHIP_LTSSM_RESET);
    for (unsigned i = 0; v != TB710FU_WIFI_CHIP_LTSSM_VALUE && i < 5; ++i) {
        if (v == 0xffffffffu) {
            IOSleep(5);
        }
        chipWrite(bar, TB710FU_WIFI_CHIP_LTSSM_RESET, TB710FU_WIFI_CHIP_LTSSM_VALUE);
        v = chipRead(bar, TB710FU_WIFI_CHIP_LTSSM_RESET);
    }
    native_tb710fu_wifi_stats[2] = (int32_t)v;
    v = chipRead(bar, TB710FU_WIFI_CHIP_HOT_RESET);
    chipWrite(bar, TB710FU_WIFI_CHIP_HOT_RESET, v | 0x10u);
    IOSleep(5);
    chipWrite(bar, TB710FU_WIFI_CHIP_IRQ_CLR, 0xffffffffu);
    v = chipRead(bar, TB710FU_WIFI_CHIP_WARM_CTRL);
    chipWrite(bar, TB710FU_WIFI_CHIP_WARM_CTRL, v & ~4u);
    chipWrite(bar, 0x360u, 0);
    chipWrite(bar, 0x368u, 0);
    chipWrite(bar, 0x394u, 0);
    chipWrite(bar, 0x39cu, 0); /* BHIe doorbells and status left from a previous boot */
    IOSleep(10);
    chipWrite(bar, TB710FU_WIFI_CHIP_WARM_ENTRY, 0); /* keep the Q6 off the warm-boot path */
    IOSleep(10);
    (void)chipRead(bar, TB710FU_WIFI_CHIP_WARM_ENTRY);
    (void)chipRead(bar, TB710FU_WIFI_CHIP_RESET_CAUSE);
    v = chipRead(bar, TB710FU_WIFI_CHIP_GLOBAL_RESET);
    chipWrite(bar, TB710FU_WIFI_CHIP_GLOBAL_RESET, v | 1u);
    IOSleep(2);
    chipWrite(bar, TB710FU_WIFI_CHIP_GLOBAL_RESET, chipRead(bar, TB710FU_WIFI_CHIP_GLOBAL_RESET) & ~1u);
    IOSleep(2);
    logText("chip power-up complete");
}

/* ---- DMA ---- */
struct DmaBlock {
    IOBufferMemoryDescriptor *buffer;
    uint8_t *va;
    uint64_t pa;
    uint32_t bytes;
};

void cleanToPoc(const void *start, size_t length)
{
    uint64_t ctr;
    __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
    const uintptr_t line = (uintptr_t)4 << ((ctr >> 16) & 15);
    for (uintptr_t a = (uintptr_t)start & ~(line - 1); a < (uintptr_t)start + length; a += line) {
        __asm__ volatile("dc civac, %0" :: "r"(a) : "memory");
    }
    __asm__ volatile("dsb sy" ::: "memory");
}

bool dmaAlloc(uint32_t bytes, DmaBlock *block)
{
    if (!block) {
        return false;
    }
    *block = DmaBlock{};
    block->buffer = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
        kernel_task, (IOOptionBits)kIODirectionInOut | (IOOptionBits)kIOMemoryPhysicallyContiguous, bytes,
        0xfffffffffffff000ull);
    if (!block->buffer || block->buffer->prepare() != kIOReturnSuccess) {
        if (block->buffer) {
            block->buffer->release();
            block->buffer = nullptr;
        }
        return false;
    }
    block->va = static_cast<uint8_t *>(block->buffer->getBytesNoCopy());
    block->pa = block->buffer->getPhysicalSegment(0, nullptr, kIOMemoryMapperNone);
    block->bytes = bytes;
    return block->va && block->pa;
}

void dmaFree(DmaBlock *block)
{
    if (!block || !block->buffer) {
        return;
    }
    block->buffer->complete();
    block->buffer->release();
    *block = DmaBlock{};
}

/* ---- MHI register access directly through BAR0 ----
 * On WCN7850 (ath12k), MHI MMIO lives directly in BAR0 (either at offset 0x0 or 0x100),
 * not through the 0x80000 window. Auto-select 0x0 vs 0x100 from MHI_REGLEN in stage2(). */
uint32_t gMhiBarBase = 0u;

uint32_t mhiBarRead(void *ctx, uint32_t reg)
{
    volatile uint32_t *bar = (volatile uint32_t *)ctx;
    return bar[(gMhiBarBase + reg) >> 2];
}

void mhiBarWrite(void *ctx, uint32_t reg, uint32_t value)
{
    volatile uint32_t *bar = (volatile uint32_t *)ctx;
    bar[(gMhiBarBase + reg) >> 2] = value;
    __asm__ volatile("dsb sy" ::: "memory");
}

/* ---- apps-SMMU preflight ----
 * Force strict single 32-bit ldr/str instructions so clang -O2 can never pair SMR reads into
 * 64-bit ldp bursts (Qualcomm SM8650 apps_smmu rejects non-32-bit accesses with SLVERR / ESR 0x96000010). */
uint32_t smmuRead(void *ctx, uint32_t offset)
{
    uint32_t v = 0;
    const uintptr_t addr = reinterpret_cast<uintptr_t>(ctx) + offset;
    __asm__ volatile("ldr %w0, [%1]" : "=r"(v) : "r"(addr) : "memory");
    return v;
}

void smmuWrite(void *ctx, uint32_t offset, uint32_t value)
{
    const uintptr_t addr = reinterpret_cast<uintptr_t>(ctx) + offset;
    __asm__ volatile("str %w0, [%1]\n\tdsb sy" :: "r"(value), "r"(addr) : "memory");
}

void smmuBarrier(void *)
{
    __asm__ volatile("dsb sy" ::: "memory");
}

IOMemoryMap *mapPhys(uint64_t address, uint32_t bytes)
{
    IOMemoryDescriptor *desc = IOMemoryDescriptor::withPhysicalAddress(address, bytes, kIODirectionInOut);
    if (!desc) {
        return nullptr;
    }
    IOMemoryMap *map = desc->map(kIOMapAnywhere | kIOMapInhibitCache);
    desc->release();
    return map;
}

/* Returns 0 when the endpoint's DMA may use physical addresses; -1 when the SMMU is on and no bank was accepted. */
int smmuPreflight(uint32_t *bankOut)
{
    *bankOut = 0;
    IOMemoryMap *map = mapPhys(TB710FU_WIFI_SMMU_BASE, TB710FU_WIFI_SMMU_BYTES);
    if (!map) {
        return -1;
    }
    volatile uint32_t *base = (volatile uint32_t *)map->getVirtualAddress();
    printf("TB710FU Wifi: smmu map=%p base=%p\n", (void *)map, (void *)base);
    IOSleep(30);
    const uint32_t scr0 = base[0];
    printf("TB710FU Wifi: smmu scr0=%08x\n", scr0);
    IOSleep(30);
    /* ARM SMMUv2 SCR0 bit 0 is CLIENTPD: 1 = bypass/off, 0 = translation enabled.
     * Previously inverted as !(scr0 & 1u), which skipped SMR/S2CR setup when scr0=0x002a0406
     * (translation ON) and caused an immediate SMMU fault / bootloop on the first BHI DMA read (v43). */
    if (scr0 & 1u) { /* CLIENTPD=1: translation off, aperture passes through */
        map->release();
        return 0;
    }
    struct tb710fu_wifi_smmu_io io = { (void *)base, smmuRead, smmuWrite, smmuBarrier };
    struct tb710fu_wifi_smmu_plan plan = {};
    uint32_t bank = 0;
    if (PE_parse_boot_argn("wifi-smmu-bank", &bank, sizeof bank) && bank) {
        const enum tb710fu_wifi_smmu_result result = tb710fu_wifi_smmu_plan(&io, TB710FU_WIFI_ENDPOINT_SID, bank, &plan);
        if (result != TB710FU_WIFI_SMMU_OK) {
            logText(plan.error ? plan.error : "apps-SMMU plan rejected");
            map->release();
            return -1;
        }
    } else {
        /* Auto-select an unused identity-bypass context bank (scanning downward from banks-1,
         * avoiding any bank already targeted by an active SMR/S2CR such as USB CDC's bank 62). */
        const uint32_t idr0 = smmuRead((void *)base, 0x020u);
        const uint32_t idr1 = smmuRead((void *)base, 0x024u);
        const unsigned groups = idr0 & 0xffu;
        const unsigned banks = idr1 & 0xffu;
        printf("TB710FU Wifi: smmu idr0=%08x idr1=%08x groups=%u banks=%u\n", idr0, idr1, groups, banks);
        IOSleep(30);
        bool picked = false;
        for (unsigned cand = (banks > 1u ? banks - 1u : 0u); cand >= 1u; --cand) {
            bool inUse = false;
            for (unsigned g = 0; g < groups && g < 128u; ++g) {
                const uint32_t smr = smmuRead((void *)base, 0x800u + 4u * g);
                if (!(smr & (1u << 31))) continue;
                const uint32_t s2cr = smmuRead((void *)base, 0xc00u + 4u * g);
                if (((s2cr >> 16) & 3u) == 0u && (s2cr & 0xffu) == cand) {
                    inUse = true;
                    break;
                }
            }
            if (inUse) continue;
            printf("TB710FU Wifi: smmu try plan cand=%u\n", cand);
            IOSleep(30);
            if (tb710fu_wifi_smmu_plan(&io, TB710FU_WIFI_ENDPOINT_SID, cand, &plan) == TB710FU_WIFI_SMMU_OK) {
                bank = cand;
                picked = true;
                break;
            }
        }
        if (!picked) {
            logText(plan.error ? plan.error : "apps-SMMU: no free context bank");
            map->release();
            return -1;
        }
    }
    printf("TB710FU Wifi: smmu apply group=%u bank=%u reuse=%u\n", plan.group, plan.bank, plan.reuse);
    IOSleep(30);
    if (!tb710fu_wifi_smmu_apply(&io, TB710FU_WIFI_ENDPOINT_SID, &plan)) {
        logText("apps-SMMU bypass write did not read back");
        map->release();
        return -1;
    }
    printf("TB710FU Wifi: apps-SMMU bypass sid=0x%04x group=%u bank=%u reuse=%u scr0=%08x\n",
           (unsigned)TB710FU_WIFI_ENDPOINT_SID, plan.group, plan.bank, plan.reuse, scr0);
    *bankOut = bank;
    map->release();
    return 0;
}

/* ---- stage 1 ---- */
int stage1(bool doChipPowerUp)
{
    const uint64_t start = mach_absolute_time();
    printf("TB710FU Wifi: stage1 step %s\n", "pcie-power");
    int rc = tb710fu_wifi_pcie_power(&gWifi.pci);
    if (rc) {
        return WIFI_ERR_STAGE1 + rc;
    }
    native_tb710fu_wifi_stats[2] = (int32_t)gWifi.pci.ltssm;
    native_tb710fu_wifi_stats[13] = (int32_t)gWifi.pci.port_debug0;
    native_tb710fu_wifi_stats[14] = (int32_t)gWifi.pci.port_debug1;
    printf("TB710FU Wifi: stage1 step %s\n", "config-window");
    rc = tb710fu_wifi_pcie_config_window(&gWifi.pci);
    if (rc) {
        return WIFI_ERR_STAGE1 + rc;
    }
    native_tb710fu_wifi_stats[3] = (int32_t)gWifi.pci.endpoint_id;
    printf("TB710FU Wifi: stage1 step %s\n", "claim-bar");
    rc = tb710fu_wifi_pcie_claim_bar(&gWifi.pci);
    if (rc) {
        return WIFI_ERR_STAGE1 + rc;
    }
    native_tb710fu_wifi_stats[4] = (int32_t)gWifi.pci.bar0_size;
    printf("TB710FU Wifi: stage1 step %s\n", "map-bar");
    rc = tb710fu_wifi_pcie_map_bar(&gWifi.pci);
    if (rc) {
        return WIFI_ERR_STAGE1 + rc;
    }
    if (!gWifi.pci.bar) {
        return WIFI_ERR_STAGE1;
    }
    if (doChipPowerUp) {
        printf("TB710FU Wifi: stage1 step %s\n", "chip-power-up");
        chipPowerUp(gWifi.pci.bar);
    }
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time() - start, &ns);
    native_tb710fu_wifi_stats[12] = (int32_t)(ns / 1000000ull);
    logText(doChipPowerUp
                ? "stage 1: PCIe link up, endpoint 17cb:1107, BAR0 mapped, chip powered"
                : "stage 1: PCIe link up, endpoint 17cb:1107, BAR0 mapped");
    return 0;
}

/* ---- stage 2 ---- */
int stage2(void)
{
    uint32_t smmuBank = 0;
    if (smmuPreflight(&smmuBank)) {
        return WIFI_ERR_SMMU;
    }
    native_tb710fu_wifi_stats[11] = (int32_t)smmuBank;

    struct tb710fu_wifi_fw amss, m3;
    int error = tb710fu_wifi_fw_load(nullptr, TB710FU_WIFI_FW_AMSS_NAME, TB710FU_WIFI_FW_AMSS_NAME,
                                     TB710FU_WIFI_FW_AMSS_BYTES / 2, TB710FU_WIFI_FW_AMSS_MAX, &amss);
    if (error) {
        logText("amss.bin not found or out of range");
        return WIFI_ERR_FW;
    }
    error = tb710fu_wifi_fw_load(nullptr, TB710FU_WIFI_FW_M3_NAME, TB710FU_WIFI_FW_M3_NAME,
                                 TB710FU_WIFI_FW_M3_BYTES / 2, TB710FU_WIFI_FW_M3_MAX, &m3);
    if (error) {
        tb710fu_wifi_fw_release(&amss);
        logText("m3.bin not found or out of range");
        return WIFI_ERR_FW;
    }
    tb710fu_wifi_fw_info amssInfo, m3Info;
    if (tb710fu_wifi_fw_check(TB710FU_WIFI_FW_AMSS_NAME, amss.bytes, amss.size, &amssInfo) != TB710FU_WIFI_FW_OK ||
        tb710fu_wifi_fw_check(TB710FU_WIFI_FW_M3_NAME, m3.bytes, m3.size, &m3Info) != TB710FU_WIFI_FW_OK) {
        tb710fu_wifi_fw_release(&amss);
        tb710fu_wifi_fw_release(&m3);
        logText("firmware header does not match the WCN7850 manifest");
        return WIFI_ERR_FW;
    }
    /* board-2.bin is not booted through MHI; it is the container QMI hands to the firmware later. Load and validate it
     * here so a wrong board file is refused before any protocol stage could use it. */
    struct tb710fu_wifi_fw board;
    error = tb710fu_wifi_fw_load(nullptr, TB710FU_WIFI_FW_BOARD_NAME, TB710FU_WIFI_FW_BOARD_NAME,
                                 64u << 10, TB710FU_WIFI_FW_BOARD_MAX, &board);
    tb710fu_wifi_fw_info boardInfo;
    if (error || tb710fu_wifi_fw_check(TB710FU_WIFI_FW_BOARD_NAME, board.bytes, board.size, &boardInfo) !=
                     TB710FU_WIFI_FW_OK) {
        tb710fu_wifi_fw_release(&amss);
        tb710fu_wifi_fw_release(&m3);
        tb710fu_wifi_fw_release(&board);
        logText("board-2.bin not found or not an ath12k board container");
        return WIFI_ERR_FW;
    }
    tb710fu_wifi_fw_release(&board);
    native_tb710fu_wifi_stats[10] = (int32_t)amss.size;

    const uint32_t segments = (uint32_t)((amss.size + TB710FU_WIFI_FW_SEGMENT - 1) / TB710FU_WIFI_FW_SEGMENT);
    if (!segments || segments > TB710FU_WIFI_FW_MAX_SEGMENTS) {
        tb710fu_wifi_fw_release(&amss);
        tb710fu_wifi_fw_release(&m3);
        return WIFI_ERR_FW;
    }
    Tb710fuWifiMhiPlan plan = {};
    if (!tb710fu_wifi_mhi_plan_make(0, &plan)) {
        tb710fu_wifi_fw_release(&amss);
        tb710fu_wifi_fw_release(&m3);
        return WIFI_ERR_MHI;
    }
    /* ath12k WCN7850 (fbc_download=true): BHI SBL loads the first 512 KiB of amss.bin, then BHIe
     * loads the full amss.bin. m3.bin is NOT a BHI SBL image (it is handed over via QMI later). */
    const uint32_t sblBytes = amss.size < TB710FU_WIFI_FW_SEGMENT
                                  ? (uint32_t)amss.size
                                  : TB710FU_WIFI_FW_SEGMENT;
    DmaBlock mhiDma = {}, sblDma = {}, imageDma = {}, tableDma = {}, sinkDma = {};
    bool ok = dmaAlloc(plan.total_bytes, &mhiDma) && dmaAlloc(sblBytes, &sblDma) &&
              dmaAlloc((uint32_t)amss.size, &imageDma) &&
              dmaAlloc(segments * (uint32_t)sizeof(Tb710fuWifiBhieEntry), &tableDma) &&
              dmaAlloc(4096u, &sinkDma);
    if (!ok) {
        dmaFree(&mhiDma);
        dmaFree(&sblDma);
        dmaFree(&imageDma);
        dmaFree(&tableDma);
        dmaFree(&sinkDma);
        tb710fu_wifi_fw_release(&amss);
        tb710fu_wifi_fw_release(&m3);
        logText("firmware DMA allocation failed");
        return WIFI_ERR_DMA;
    }
    bzero(sinkDma.va, 4096u);
    cleanToPoc(sinkDma.va, 4096u);
    tb710fu_wifi_pcie_enable_msi(&gWifi.pci, sinkDma.pa);

    /* Device addresses: with the SMMU off (or an identity bank) these are the physical addresses. */
    const uint64_t iova = mhiDma.pa;
    memcpy(sblDma.va, amss.bytes, (size_t)sblBytes);
    memcpy(imageDma.va, amss.bytes, (size_t)amss.size);
    cleanToPoc(sblDma.va, (size_t)sblBytes);
    cleanToPoc(imageDma.va, (size_t)amss.size);
    printf("TB710FU Wifi: DMA mhi=%llx sbl=%llx(%u) img=%llx(%llu) tbl=%llx\n",
           (unsigned long long)mhiDma.pa, (unsigned long long)sblDma.pa, (unsigned)sblBytes,
           (unsigned long long)imageDma.pa, (unsigned long long)amss.size, (unsigned long long)tableDma.pa);

    if (!tb710fu_wifi_mhi_plan_make(iova, &plan) ||
        !tb710fu_wifi_mhi_contexts(mhiDma.va, plan.total_bytes, iova, 0, &plan)) {
        dmaFree(&mhiDma);
        dmaFree(&sblDma);
        dmaFree(&imageDma);
        dmaFree(&tableDma);
        tb710fu_wifi_fw_release(&amss);
        tb710fu_wifi_fw_release(&m3);
        return WIFI_ERR_MHI;
    }
    cleanToPoc(mhiDma.va, plan.total_bytes);

    /* MHI context records are 44 bytes inside a host buffer; the device-visible addresses are the DMA ones. */
    uint64_t segmentAddresses[TB710FU_WIFI_FW_MAX_SEGMENTS];
    for (uint32_t i = 0; i < segments; ++i) {
        segmentAddresses[i] = imageDma.pa + (uint64_t)i * TB710FU_WIFI_FW_SEGMENT;
    }
    uint32_t entries = tb710fu_wifi_bhie_table((Tb710fuWifiBhieEntry *)tableDma.va, segments, segmentAddresses,
                                               (uint32_t)amss.size, TB710FU_WIFI_FW_SEGMENT);
    if (!entries) {
        dmaFree(&mhiDma);
        dmaFree(&sblDma);
        dmaFree(&imageDma);
        dmaFree(&tableDma);
        tb710fu_wifi_fw_release(&amss);
        tb710fu_wifi_fw_release(&m3);
        return WIFI_ERR_MHI;
    }
    cleanToPoc(tableDma.va, entries * (uint32_t)sizeof(Tb710fuWifiBhieEntry));

    volatile uint32_t *mhiBar = gWifi.pci.bar;
    const uint32_t len0 = mhiBar[0x00u >> 2], bhi0 = mhiBar[0x28u >> 2], bhie0 = mhiBar[0x2cu >> 2];
    const uint32_t len1 = mhiBar[0x100u >> 2], bhi1 = mhiBar[0x128u >> 2], bhie1 = mhiBar[0x12cu >> 2];
    const uint32_t len2 = mhiBar[0x1000u >> 2], bhi2 = mhiBar[0x1028u >> 2], bhie2 = mhiBar[0x102cu >> 2];
    printf("TB710FU Wifi: MHI bar probe @0=(%08x,%08x,%08x) @100=(%08x,%08x,%08x) @1000=(%08x,%08x,%08x)\n",
           len0, bhi0, bhie0, len1, bhi1, bhie1, len2, bhi2, bhie2);
    if (len0 >= 0x100u && len0 <= 0x100000u && bhi0 >= 0x100u && bhie0 >= 0x100u) {
        gMhiBarBase = 0x0u;
    } else if (len1 >= 0x100u && len1 <= 0x100000u && bhi1 >= 0x100u && bhie1 >= 0x100u) {
        gMhiBarBase = 0x100u;
    } else if (len2 >= 0x100u && len2 <= 0x100000u && bhi2 >= 0x100u && bhie2 >= 0x100u) {
        gMhiBarBase = 0x1000u;
    } else {
        gMhiBarBase = 0x0u;
    }
    Tb710fuWifiMhiIo io = { (void *)gWifi.pci.bar, mhiBarRead, mhiBarWrite };
    if (tb710fu_wifi_mhi_open(&gWifi.mhi, &io)) {
        printf("TB710FU Wifi: MHI open failed base=0x%x reglen=%08x bhi=%08x bhie=%08x\n",
               gMhiBarBase, gWifi.mhi.reglen, gWifi.mhi.bhi, gWifi.mhi.bhie);
        native_tb710fu_wifi_stats[5] = (int32_t)(gWifi.mhi.phase | gWifi.mhi.error << 8);
        dmaFree(&mhiDma);
        dmaFree(&sblDma);
        dmaFree(&imageDma);
        dmaFree(&tableDma);
        tb710fu_wifi_fw_release(&amss);
        tb710fu_wifi_fw_release(&m3);
        logText("MHI register layout unusable");
        return WIFI_ERR_MHI;
    }
    /* Clear any stale SYSERR left by GLOBAL_RESET before starting BHI (WifiProbe.cpp:599). */
    mhiBarWrite((void *)gWifi.pci.bar, TB710FU_WIFI_MHI_CTRL, TB710FU_WIFI_MHI_CTRL_RESET);
    IOSleep(10);
    uint32_t phase = tb710fu_wifi_mhi_begin(&gWifi.mhi, 0, sblDma.pa, sblBytes,
                                            tableDma.pa, entries * (uint32_t)sizeof(Tb710fuWifiBhieEntry), 1);
    const uint64_t start = mach_absolute_time();
    for (unsigned elapsed = 0; elapsed < kMhiWaitMs; ++elapsed) {
        phase = tb710fu_wifi_mhi_step(&gWifi.mhi);
        if (phase == TB710FU_WIFI_MHI_NEED_CONTEXTS) {
            Tb710fuWifiMhiMmio mmio = {};
            if (!tb710fu_wifi_mhi_mmio(&plan, iova, &mmio)) {
                phase = tb710fu_wifi_mhi_timeout(&gWifi.mhi);
                break;
            }
            const uint32_t cfg = mhiBarRead((void *)gWifi.pci.bar, TB710FU_WIFI_MHI_CFG);
            mhiBarWrite((void *)gWifi.pci.bar, TB710FU_WIFI_MHI_CFG,
                        (cfg & ~mmio.cfg_mask) | mmio.cfg_value);
            /* Write full 64-bit context bases and 36-bit (64 GiB) control/data limits so
             * 0x8_xxxx_xxxx physical addresses on SM8650 are not truncated to 32 bits. */
            const uint64_t chAddr = iova + plan.ch_off;
            const uint64_t evAddr = iova + plan.ev_off;
            const uint64_t cmdAddr = iova + plan.cmd_off;
            mhiBarWrite((void *)gWifi.pci.bar, TB710FU_WIFI_MHI_CTX_CH_BASE, (uint32_t)chAddr);
            mhiBarWrite((void *)gWifi.pci.bar, TB710FU_WIFI_MHI_CTX_CH_BASE + 4u, (uint32_t)(chAddr >> 32));
            mhiBarWrite((void *)gWifi.pci.bar, TB710FU_WIFI_MHI_CTX_EV_BASE, (uint32_t)evAddr);
            mhiBarWrite((void *)gWifi.pci.bar, TB710FU_WIFI_MHI_CTX_EV_BASE + 4u, (uint32_t)(evAddr >> 32));
            mhiBarWrite((void *)gWifi.pci.bar, TB710FU_WIFI_MHI_CTX_CMD_BASE, (uint32_t)cmdAddr);
            mhiBarWrite((void *)gWifi.pci.bar, TB710FU_WIFI_MHI_CTX_CMD_BASE + 4u, (uint32_t)(cmdAddr >> 32));
            mhiBarWrite((void *)gWifi.pci.bar, TB710FU_WIFI_MHI_CTRL_BASE, 0u);
            mhiBarWrite((void *)gWifi.pci.bar, TB710FU_WIFI_MHI_CTRL_BASE + 4u, 0u);
            mhiBarWrite((void *)gWifi.pci.bar, TB710FU_WIFI_MHI_CTRL_LIMIT, 0xffffffffu);
            mhiBarWrite((void *)gWifi.pci.bar, TB710FU_WIFI_MHI_CTRL_LIMIT + 4u, 0xfu);
            mhiBarWrite((void *)gWifi.pci.bar, TB710FU_WIFI_MHI_DATA_BASE, 0u);
            mhiBarWrite((void *)gWifi.pci.bar, TB710FU_WIFI_MHI_DATA_BASE + 4u, 0u);
            mhiBarWrite((void *)gWifi.pci.bar, TB710FU_WIFI_MHI_DATA_LIMIT, 0xffffffffu);
            mhiBarWrite((void *)gWifi.pci.bar, TB710FU_WIFI_MHI_DATA_LIMIT + 4u, 0xfu);
            const uint32_t erdb = mhiBarRead((void *)gWifi.pci.bar, TB710FU_WIFI_MHI_ERDB);
            if (erdb >= 0x100u && erdb < 0x10000u) {
                const uint64_t wp0 = plan.ev_base[0] + plan.ev_bytes[0] - TB710FU_WIFI_MHI_ELEM_BYTES;
                const uint64_t wp1 = plan.ev_base[1] + plan.ev_bytes[1] - TB710FU_WIFI_MHI_ELEM_BYTES;
                mhiBarWrite((void *)gWifi.pci.bar, erdb, (uint32_t)wp0);
                mhiBarWrite((void *)gWifi.pci.bar, erdb + 4u, (uint32_t)(wp0 >> 32));
                mhiBarWrite((void *)gWifi.pci.bar, erdb + 8u, (uint32_t)wp1);
                mhiBarWrite((void *)gWifi.pci.bar, erdb + 12u, (uint32_t)(wp1 >> 32));
            }
            phase = tb710fu_wifi_mhi_contexts_done(&gWifi.mhi);
        }
        if (phase == TB710FU_WIFI_MHI_DONE || phase == TB710FU_WIFI_MHI_FAILED) {
            break;
        }
        IOSleep(1);
    }
    if (phase != TB710FU_WIFI_MHI_DONE) {
        tb710fu_wifi_mhi_timeout(&gWifi.mhi);
    }
    native_tb710fu_wifi_stats[5] = (int32_t)(gWifi.mhi.phase | gWifi.mhi.failed_phase << 8);
    native_tb710fu_wifi_stats[6] = (int32_t)gWifi.mhi.ee;
    native_tb710fu_wifi_stats[7] = (int32_t)gWifi.mhi.state;
    native_tb710fu_wifi_stats[8] = (int32_t)gWifi.mhi.last_status;
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time() - start, &ns);
    native_tb710fu_wifi_stats[12] = (int32_t)(ns / 1000000ull);
    tb710fu_wifi_fw_release(&amss);
    tb710fu_wifi_fw_release(&m3);
    if (phase != TB710FU_WIFI_MHI_DONE ||
        (gWifi.mhi.ee != TB710FU_WIFI_EE_AMSS && gWifi.mhi.ee != TB710FU_WIFI_EE_WFW)) {
        const uint32_t bhiStat = mhiBarRead((void *)gWifi.pci.bar, gWifi.mhi.bhi + TB710FU_WIFI_MHI_BHI_STATUS);
        const uint32_t bhiErr = mhiBarRead((void *)gWifi.pci.bar, gWifi.mhi.bhi + TB710FU_WIFI_MHI_BHI_ERRCODE);
        const uint32_t bhiEe = mhiBarRead((void *)gWifi.pci.bar, gWifi.mhi.bhi + TB710FU_WIFI_MHI_BHI_EXECENV);
        const uint32_t mhiSt = mhiBarRead((void *)gWifi.pci.bar, TB710FU_WIFI_MHI_STATUS);
        printf("TB710FU Wifi: MHI diag phase=%u failed=%u err=%u ee=%u/%08x state=%u status=%08x/%08x bhi_st=%08x bhi_err=%08x bank=%u\n",
               (unsigned)gWifi.mhi.phase, (unsigned)gWifi.mhi.failed_phase, (unsigned)gWifi.mhi.error,
               (unsigned)gWifi.mhi.ee, bhiEe, (unsigned)gWifi.mhi.state,
               (unsigned)gWifi.mhi.last_status, mhiSt, bhiStat, bhiErr, (unsigned)smmuBank);
        dmaFree(&mhiDma);
        dmaFree(&sblDma);
        dmaFree(&imageDma);
        dmaFree(&tableDma);
        logText("MHI mission mode not reached");
        return WIFI_ERR_MISSION;
    }
    /* Mission mode means the device owns the MHI rings; freeing those DMA pages while it could still post an event
     * would leave the MHI channel pointing at released memory, so the buffers stay allocated for this boot. Only the
     * host-side firmware copies (already copied into DMA) are released above. */
    logText("stage 2: m3.bin via BHI and amss.bin via BHIe loaded, MHI mission mode");
    return 0;
}

/* ---- stage 3-5: Ath12kWifi (MHI + QRTR/QMI + HTC/WMI + mac80211/cfg80211 + Tb710fuWifiNet) ---- */
constexpr unsigned kArenaBlocks = 16384;
constexpr uint32_t kDbiMsiAddrLo = 0x820u;
constexpr uint32_t kDbiMsiAddrHi = 0x824u;
constexpr uint32_t kDbiMsiEnable0 = 0x828u;
constexpr uint32_t kDbiMsiMask0 = 0x82cu;
constexpr uint32_t kDbiMsiStatus0 = 0x830u;

struct WifiArena {
    IOBufferMemoryDescriptor *buffer;
    IOMemoryMap *wcMap;
    uint8_t *va;
    uint64_t iova;
    size_t bytes;
    struct Block {
        uint32_t off;
        uint32_t size;
        bool used;
    } *blocks;
    unsigned count;
    size_t used;
    size_t peak;
    unsigned failures;
};

WifiArena gArena;
uint32_t gPcieCap;
uint32_t gMsiCap;
volatile uint32_t gMsiCount;
volatile uint32_t gMsiBits;
volatile bool gAth12kActive;

void *arenaAlloc(size_t n, uint64_t *bus)
{
    if (!gArena.va || !n) {
        return nullptr;
    }
    n = (n + 63u) & ~(size_t)63u;
    if (n >= 4096u) {
        n = (n + 4095u) & ~(size_t)4095u;
    }
    uint64_t align = 64u;
    if (n >= 4096u) {
        align = 4096u;
        while (align < n && align < (16u << 20)) {
            align <<= 1;
        }
    }
    for (unsigned i = 0; i < gArena.count; ++i) {
        WifiArena::Block &b = gArena.blocks[i];
        if (b.used) {
            continue;
        }
        const uint64_t curPa = gArena.iova + b.off;
        const uint64_t alignedPa = (curPa + align - 1u) & ~(align - 1u);
        const uint64_t pad64 = alignedPa - curPa;
        if (pad64 > b.size || (uint64_t)b.size - pad64 < n) {
            continue;
        }
        const uint32_t pad = (uint32_t)pad64;
        const uint32_t start = b.off + pad;
        const bool tail = (uint64_t)b.size > (uint64_t)pad + n;
        const unsigned extra = (pad ? 1u : 0u) + (tail ? 1u : 0u);
        if (gArena.count + extra > kArenaBlocks) {
            continue;
        }
        const WifiArena::Block whole = b;
        if (extra) {
            memmove(&gArena.blocks[i + extra], &gArena.blocks[i],
                    (gArena.count - i) * sizeof(WifiArena::Block));
            gArena.count += extra;
        }
        unsigned at = i;
        if (pad) {
            gArena.blocks[at] = { whole.off, pad, false };
            ++at;
        }
        gArena.blocks[at] = { start, (uint32_t)n, true };
        if (tail) {
            gArena.blocks[at + 1] = { start + (uint32_t)n, whole.size - pad - (uint32_t)n, false };
        }
        uint8_t *p = gArena.va + start;
        gArena.used += n;
        if (gArena.used > gArena.peak) {
            gArena.peak = gArena.used;
        }
        /* Avoid bzero/dc zva on Normal-NC (kIOMapWriteCombineCache) memory. */
        volatile uint64_t *z = reinterpret_cast<volatile uint64_t *>(p);
        for (size_t k = 0; k < n / 8u; ++k) {
            z[k] = 0;
        }
        __asm__ volatile("dsb sy" ::: "memory");
        if (bus) {
            *bus = gArena.iova + start;
        }
        return p;
    }
    ++gArena.failures;
    printf("TB710FU Wifi: DMA arena full want=%zu used=%zu/%zu blocks=%u\n",
           n, gArena.used, gArena.bytes, gArena.count);
    return nullptr;
}

void arenaFree(void *p)
{
    if (!p || !gArena.va || (uint8_t *)p < gArena.va || (uint8_t *)p >= gArena.va + gArena.bytes) {
        return;
    }
    const uint32_t off = (uint32_t)((uint8_t *)p - gArena.va);
    for (unsigned i = 0; i < gArena.count; ++i) {
        if (gArena.blocks[i].off != off || !gArena.blocks[i].used) {
            continue;
        }
        gArena.used -= gArena.blocks[i].size;
        gArena.blocks[i].used = false;
        if (i + 1 < gArena.count && !gArena.blocks[i + 1].used) {
            gArena.blocks[i].size += gArena.blocks[i + 1].size;
            memmove(&gArena.blocks[i + 1], &gArena.blocks[i + 2],
                    (gArena.count - i - 2) * sizeof(WifiArena::Block));
            --gArena.count;
        }
        if (i > 0 && !gArena.blocks[i - 1].used) {
            gArena.blocks[i - 1].size += gArena.blocks[i].size;
            memmove(&gArena.blocks[i], &gArena.blocks[i + 1],
                    (gArena.count - i - 1) * sizeof(WifiArena::Block));
            --gArena.count;
        }
        return;
    }
}

uint64_t pNowNs(void)
{
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns;
}

uint64_t pBootNs(void)
{
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_continuous_time(), &ns);
    return ns;
}

uint64_t pNow(void) { return pNowNs() / 1000000ull; }
void pSleep(unsigned int ms) { IOSleep(ms); }
void pBusyDelayUs(unsigned int us) { IODelay(us); }
void pHalt(void) { for (;;) IOSleep(1000); }

void pPoll(void)
{
    if (gWifi.pci.dbi) {
        const uint32_t status = gWifi.pci.dbi[kDbiMsiStatus0 >> 2];
        if (status) {
            gWifi.pci.dbi[kDbiMsiStatus0 >> 2] = status;
            __asm__ volatile("dsb sy" ::: "memory");
            gMsiCount = gMsiCount + 1;
            gMsiBits = gMsiBits | status;
            nw_wifi_irq_pending(status);
        }
    }
    nw_wifi_poll();
}

void pLog(int level, const char *line)
{
    if (!line || level > 6) {
        return;
    }
    static uint32_t recent[16];
    uint32_t h = 2166136261u;
    for (const char *c = line; *c; ++c) {
        h = (h ^ (uint8_t)*c) * 16777619u;
    }
    h ^= (uint32_t)level;
    for (unsigned i = 0; i < 16; ++i) {
        if (recent[i] == h) {
            return;
        }
    }
    memmove(&recent[1], &recent[0], sizeof(recent) - sizeof(recent[0]));
    recent[0] = h;
    printf("TB710FU Wifi[nw:%d]: %.120s\n", level, line);
}

void *hAlloc(size_t n)
{
    uint8_t *p = static_cast<uint8_t *>(IOMallocData(n + 16));
    if (!p) {
        return nullptr;
    }
    *reinterpret_cast<size_t *>(p) = n + 16;
    return p + 16;
}

void hFree(void *q)
{
    if (!q) {
        return;
    }
    uint8_t *p = static_cast<uint8_t *>(q) - 16;
    IOFreeData(p, *reinterpret_cast<size_t *>(p));
}

void *pDmaAlloc(size_t n, uint64_t *bus) { return arenaAlloc(n, bus); }
void pDmaFree(size_t, void *p, uint64_t) { arenaFree(p); }
uint64_t pDmaMap(void *p, size_t, int)
{
    if (!gArena.va || (uint8_t *)p < gArena.va || (uint8_t *)p >= gArena.va + gArena.bytes) {
        return 0;
    }
    return gArena.iova + (uint64_t)((uint8_t *)p - gArena.va);
}
void pDmaSync(uint64_t bus, size_t n, int)
{
    if (gArena.va && n && bus >= gArena.iova && bus + n <= gArena.iova + gArena.bytes) {
        cleanToPoc(gArena.va + (bus - gArena.iova), n);
    } else {
        __asm__ volatile("dsb sy" ::: "memory");
    }
}

struct FwCacheSlot {
    char name[32];
    struct tb710fu_wifi_fw fw;
    bool tried;
};
FwCacheSlot gFwCache[8];

bool deriveMacFile(const uint8_t **data, size_t *size)
{
    static char text[40];
    static size_t len;
    if (!len) {
        uint64_t seed = 0x5442373130465700ull;
        IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane);
        if (chosen) {
            OSData *id = OSDynamicCast(OSData, chosen->getProperty("unique-chip-id"));
            if (id && id->getLength() >= sizeof(seed)) {
                uint64_t chip = 0;
                memcpy(&chip, id->getBytesNoCopy(), sizeof(chip));
                if (chip) {
                    seed = chip ^ 0x5749464930313130ull;
                }
            }
            chosen->release();
        }
        uint64_t h = 0xcbf29ce484222325ull;
        for (unsigned i = 0; i < 8; ++i) {
            h = (h ^ ((seed >> (8 * i)) & 0xffu)) * 0x100000001b3ull;
        }
        uint8_t m[6];
        for (unsigned i = 0; i < 6; ++i) {
            m[i] = (uint8_t)(h >> (8 * i));
        }
        m[0] = (uint8_t)((m[0] & 0xfeu) | 0x02u);
        len = (size_t)snprintf(text, sizeof(text), "address=%02x%02x%02x%02x%02x%02x\n",
                               m[0], m[1], m[2], m[3], m[4], m[5]);
    }
    *data = reinterpret_cast<const uint8_t *>(text);
    *size = len;
    return true;
}

int pFwGet(const char *path, const uint8_t **data, size_t *size)
{
    if (!path || !data || !size) {
        return -1;
    }
    const char *base = path;
    for (const char *c = path; *c; ++c) {
        if (*c == '/') {
            base = c + 1;
        }
    }
    if (strcmp(base, "wlan_mac.bin") == 0) {
        return deriveMacFile(data, size) ? 0 : -1;
    }
    FwCacheSlot *slot = nullptr;
    for (unsigned i = 0; i < 8; ++i) {
        if (gFwCache[i].tried && strcmp(gFwCache[i].name, base) == 0) {
            slot = &gFwCache[i];
            break;
        }
    }
    if (!slot) {
        for (unsigned i = 0; i < 8; ++i) {
            if (!gFwCache[i].tried) {
                slot = &gFwCache[i];
                strlcpy(slot->name, base, sizeof(slot->name));
                slot->tried = true;
                break;
            }
        }
    }
    if (!slot) {
        return -1;
    }
    if (!slot->fw.bytes) {
        const int err = tb710fu_wifi_fw_load(nullptr, base, base, 64u, 16u << 20, &slot->fw);
        if (err) {
            printf("TB710FU Wifi: fw_get(%s) missing (err=%d)\n", base, err);
            return -1;
        }
        printf("TB710FU Wifi: fw_get(%s) loaded %llu bytes\n", base, (unsigned long long)slot->fw.size);
    }
    *data = slot->fw.bytes;
    *size = (size_t)slot->fw.size;
    return 0;
}

bool findPciCaps(void)
{
    gPcieCap = 0;
    gMsiCap = 0;
    uint8_t cap = (uint8_t)(gWifi.pci.cfg[0x34 >> 2] & 0xffu);
    for (unsigned guard = 0; cap >= 0x40u && guard < 48u; ++guard) {
        const uint32_t w = gWifi.pci.cfg[cap >> 2];
        if ((w & 0xffu) == 0x10u) {
            gPcieCap = cap;
        }
        if ((w & 0xffu) == 0x05u) {
            gMsiCap = cap;
        }
        cap = (uint8_t)(w >> 8);
    }
    return gPcieCap != 0 && gMsiCap != 0;
}

int pCfgRead(int off, int size, uint32_t *v)
{
    uint32_t o = (uint32_t)off;
    if (o & 0x80000000u) {
        o = gPcieCap + (o & 0x7fffffffu);
    }
    const uint32_t w = gWifi.pci.cfg[(o & ~3u) >> 2];
    *v = (size == 4) ? w : (size == 2) ? ((w >> ((o & 2u) * 8u)) & 0xffffu)
                                       : ((w >> ((o & 3u) * 8u)) & 0xffu);
    return 0;
}

int pCfgWrite(int off, int size, uint32_t v)
{
    uint32_t o = (uint32_t)off;
    if (o & 0x80000000u) {
        o = gPcieCap + (o & 0x7fffffffu);
    }
    if (size == 4) {
        gWifi.pci.cfg[o >> 2] = v;
        __asm__ volatile("dsb sy" ::: "memory");
        return 0;
    }
    const unsigned shift = (size == 2 ? (o & 2u) : (o & 3u)) * 8u;
    const uint32_t mask = (size == 2 ? 0xffffu : 0xffu) << shift;
    gWifi.pci.cfg[(o & ~3u) >> 2] = (gWifi.pci.cfg[(o & ~3u) >> 2] & ~mask) | ((v << shift) & mask);
    __asm__ volatile("dsb sy" ::: "memory");
    return 0;
}

int pMsiTarget(uint32_t *lo, uint32_t *hi, uint32_t *data)
{
    *lo = (uint32_t)gArena.iova;
    *hi = (uint32_t)(gArena.iova >> 32);
    *data = 0;
    return 0;
}

void onScanDone(void)
{
    const int n = nw_wifi_bss_count();
    printf("TB710FU Wifi: scan complete, %d AP(s) found\n", n);
    for (int i = 0; i < n && i < 12; ++i) {
        struct nw_bss_info b = {};
        if (nw_wifi_bss_get(i, &b) != 0) {
            continue;
        }
        char ssid[33];
        const size_t slen = b.ssid_len < 32 ? b.ssid_len : 32;
        memcpy(ssid, b.ssid, slen);
        ssid[slen] = '\0';
        printf("  AP[%d]: ssid=\"%s\" freq=%uMHz rssi=%ddBm bssid=%02x:%02x:%02x:%02x:%02x:%02x\n",
               i, ssid, b.freq_mhz, (int)b.signal_dbm,
               b.bssid[0], b.bssid[1], b.bssid[2], b.bssid[3], b.bssid[4], b.bssid[5]);
    }
}

/* Defined further down, next to the idle-pacing state they share (gWifiIdleEvent
 * and the gScanRetry* fields are declared with the control-channel globals, so
 * these bodies have to live below that block). Declared here because
 * onConnectDone() is defined above them and resets the scan ladder. */
void wifiIdleWake(void);
void wifiScanBackoffReset(void);
static void wifiScanBackoffArm(uint64_t now);
int sendCtrlRequest(unsigned op);

void onConnectDone(int result)
{
    printf("TB710FU Wifi: connect_done result=%d\n", result);
    if (result == NW_RES_OK) {
        tb710fu_wifi_net_set_link(1, 300000000ULL);
        /* Associated: stop the unassociated scan retry from drifting upward, so
         * a later disconnect starts again at the 2 s floor. */
        wifiScanBackoffReset();
    } else {
        tb710fu_wifi_net_set_link(0, 0);
    }
}

void onLinkLost(int reason)
{
    printf("TB710FU Wifi: link_lost reason=%d\n", reason);
    tb710fu_wifi_net_set_link(0, 0);
    /* The station is unassociated again, so the scan ladder has to restart at
     * its floor. Without this the module keeps whatever window it had drifted
     * to (up to 30 s) and a reconnect after a drop waits that long for the
     * first scan that could find the AP. */
    wifiScanBackoffReset();
}

void onRx(const uint8_t *eth, size_t len)
{
    tb710fu_wifi_net_rx(eth, len);
}

constexpr uint32_t kWifiIovaBase = 0x98000000u;
constexpr size_t kWifiArenaBytes = 64u << 20;

bool setupSmmuArena32(uint32_t *bankOut)
{
    *bankOut = 0;
    uintptr_t smmuVa = (tb710fu_cdc_smmu_va) ? (uintptr_t)tb710fu_cdc_smmu_va() : 0;
    if (!smmuVa) {
        smmuVa = (uintptr_t)ml_io_map(TB710FU_WIFI_SMMU_BASE, TB710FU_WIFI_SMMU_BYTES);
    }
    if (!smmuVa) {
        printf("TB710FU Wifi: smmu map failed\n");
        return false;
    }
    void *ctx = reinterpret_cast<void *>(smmuVa);
    const uint32_t scr0 = smmuRead(ctx, 0x000u);
    const uint32_t idr0 = smmuRead(ctx, 0x020u);
    const uint32_t idr1 = smmuRead(ctx, 0x024u);
    const uint32_t idr2 = smmuRead(ctx, 0x028u);
    const unsigned groups = (idr0 & 0xffu) < 128u ? (idr0 & 0xffu) : 128u;
    const unsigned banks = idr1 & 0xffu;
    const unsigned pages = 1u << (((idr1 >> 28) & 7u) + 1u);
    const uint32_t ps = (idr2 >> 4) & 0xfu;
    printf("TB710FU Wifi: smmu va=%p scr0=%08x groups=%u banks=%u pages=%u ps=%u\n",
           ctx, scr0, groups, banks, pages, ps);
    if ((scr0 & 1u) || !groups || !banks || ps > 5u || (pages + banks) * 4096u > TB710FU_WIFI_SMMU_BYTES) {
        return false;
    }

    /* Allocate 3-level ARMv8 4 KiB page tables + 64 MiB Normal-NC (non-contiguous) DMA arena
     * mapped at 32-bit IOVA 0x98000000..0x9bffffff (matching SM8650 caihong PadWifiDma.inc).
     * Do this before taking apps_smmu_lock so memory allocation never stalls other SMMU clients. */
    constexpr unsigned kLeaves = (unsigned)(kWifiArenaBytes >> 21);
    constexpr size_t kTableBytes = (2u + kLeaves) * 4096u;
    const IOOptionBits baseOpts = (IOOptionBits)kIODirectionInOut | (IOOptionBits)kIOMemoryMapperNone;
    IOBufferMemoryDescriptor *tables = nullptr;
    IOBufferMemoryDescriptor *arena = nullptr;
    for (unsigned attempt = 0; attempt < 4u; ++attempt) {
        if (!tables) {
            tables = IOBufferMemoryDescriptor::inTaskWithOptions(
                kernel_task, baseOpts, kTableBytes, 4096u);
            if (tables && tables->prepare() != kIOReturnSuccess) {
                tables->release();
                tables = nullptr;
            }
        }
        if (tables && !arena) {
            arena = IOBufferMemoryDescriptor::inTaskWithOptions(
                kernel_task, baseOpts | (IOOptionBits)kIOMapWriteCombineCache, kWifiArenaBytes, 4096u);
            if (arena && arena->prepare() != kIOReturnSuccess) {
                arena->release();
                arena = nullptr;
            }
        }
        if (tables && arena) break;
        if (attempt + 1u < 4u) IOSleep(250u);
    }
    if (!tables || !arena) {
        printf("TB710FU Wifi: smmu tables/arena alloc failed (tables=%d arena=%d)\n",
               tables != nullptr, arena != nullptr);
        if (tables) { tables->complete(); tables->release(); }
        if (arena) { arena->complete(); arena->release(); }
        return false;
    }
    auto *words = static_cast<uint64_t *>(tables->getBytesNoCopy());
    uint8_t *arenaVa = static_cast<uint8_t *>(arena->getBytesNoCopy());
    if (!words || !arenaVa) {
        return false;
    }
    bzero(words, kTableBytes);
    uint64_t root = 0;
    for (unsigned i = 0; i < 2u + kLeaves; ++i) {
        IOByteCount len = 0;
        const uint64_t pa = tables->getPhysicalSegment(i * 4096u, &len, kIOMemoryMapperNone);
        if (!pa || pa >= (1ull << 36) || (pa & 4095u) || len < 4096u) {
            printf("TB710FU Wifi: smmu table page %u invalid pa=%llx len=%llu\n",
                   i, (unsigned long long)pa, (unsigned long long)len);
            return false;
        }
        if (i == 0u) {
            root = pa;
        } else if (i == 1u) {
            words[kWifiIovaBase >> 30] = pa | 3ull;
        } else {
            words[512u + ((kWifiIovaBase >> 21) & 511u) + (i - 2u)] = pa | 3ull;
        }
    }
    for (size_t at = 0; at < kWifiArenaBytes;) {
        IOByteCount len = 0;
        const uint64_t pa = arena->getPhysicalSegment(at, &len, kIOMemoryMapperNone);
        if (!pa || pa >= (1ull << 36) || (pa & 4095u) || !len || (len & 4095u) ||
            len > kWifiArenaBytes - at) {
            printf("TB710FU Wifi: smmu arena page off=%zx invalid pa=%llx len=%llu\n",
                   at, (unsigned long long)pa, (unsigned long long)len);
            return false;
        }
        for (size_t j = 0; j < (size_t)len; j += 4096u) {
            words[1024u + ((at + j) >> 12)] = (pa + j) | (3ull << 53) | (1ull << 10) | (1ull << 6) | 3ull;
        }
        at += (size_t)len;
    }
    volatile uint64_t *z0 = reinterpret_cast<volatile uint64_t *>(arenaVa);
    for (size_t k = 0; k < 4096u / 8u; ++k) {
        z0[k] = 0;
    }
    cleanToPoc(words, kTableBytes);

    /* Atomically pick an unused SMR group + context bank and bind SID 0x1401 under apps_smmu_lock
     * so concurrent Audio/Iris/Sensors/Camera probes cannot claim the same bank. */
    IOLock *smmuLock = tb710fu_apps_smmu_lock ? tb710fu_apps_smmu_lock() : nullptr;
    if (smmuLock) IOLockLock(smmuLock);

    unsigned freeGroup = groups;
    bool reuseGroup = false;
    bool bankUsed[128] = {};
    for (unsigned g = 0; g < groups; ++g) {
        const uint32_t smr = smmuRead(ctx, 0x800u + 4u * g);
        if (!(smr & (1u << 31))) {
            if (freeGroup == groups) {
                freeGroup = g;
            }
            continue;
        }
        const uint32_t s2cr = smmuRead(ctx, 0xc00u + 4u * g);
        if (((s2cr >> 16) & 3u) == 0u && (s2cr & 0xffu) < 128u) {
            bankUsed[s2cr & 0xffu] = true;
        }
        if ((smr & 0x7fffffffu) == TB710FU_WIFI_ENDPOINT_SID) {
            freeGroup = g;
            reuseGroup = true;
        }
    }
    if (freeGroup >= groups) {
        if (smmuLock) IOLockUnlock(smmuLock);
        printf("TB710FU Wifi: smmu no free SMR group\n");
        return false;
    }
    unsigned bank = 0;
    for (unsigned cand = (banks > 1u ? banks - 1u : 0u); cand >= 1u; --cand) {
        if (cand == 4u || bankUsed[cand]) {
            continue;
        }
        const uint32_t sctlr = smmuRead(ctx, (pages + cand) * 4096u);
        if (sctlr & 1u) {
            continue;
        }
        bank = cand;
        break;
    }
    if (!bank) {
        if (smmuLock) IOLockUnlock(smmuLock);
        printf("TB710FU Wifi: smmu no free context bank\n");
        return false;
    }

    /* Program Stage-1 4 KiB context bank and bind SID 0x1401. */
    const uint32_t cb = (pages + bank) * 4096u;
    smmuWrite(ctx, cb + 0x00u, 0u);
    smmuWrite(ctx, 0x1800u + 4u * bank, 1u);       /* CBA2R: VA64 */
    smmuWrite(ctx, 0x1000u + 4u * bank, 0x10000u); /* CBAR: Stage-1 with Stage-2 bypass */
    smmuWrite(ctx, cb + 0x10u, ps | (7u << 15));   /* TCR2 */
    smmuWrite(ctx, cb + 0x20u, (uint32_t)root);
    smmuWrite(ctx, cb + 0x24u, (uint32_t)(root >> 32));
    smmuWrite(ctx, cb + 0x30u, 32u | (1u << 23));  /* TCR: T0SZ=32 (4 GiB), EPD1=1 */
    smmuWrite(ctx, cb + 0x38u, 0x44u);             /* MAIR0: Attr0 = Normal-NC */
    smmuWrite(ctx, cb + 0x618u, 0u);               /* TLBIALL */
    smmuWrite(ctx, cb + 0x7f0u, 0u);               /* TLBSYNC */
    for (unsigned i = 0; i < 1000u && (smmuRead(ctx, cb + 0x7f4u) & 1u); ++i) {
        IODelay(1);
    }
    smmuWrite(ctx, cb + 0x00u, 0x61u);             /* SCTLR: M=1 | CFIE=1 | CFRE=1 */
    __asm__ volatile("dsb sy\n\tisb" ::: "memory");
    smmuWrite(ctx, 0xc00u + 4u * freeGroup, bank); /* S2CR: translate via bank */
    smmuWrite(ctx, 0x800u + 4u * freeGroup, (1u << 31) | TB710FU_WIFI_ENDPOINT_SID);
    const uint32_t sctlrRead = smmuRead(ctx, cb + 0x00u);
    if (smmuLock) IOLockUnlock(smmuLock);

    auto *blocks = static_cast<WifiArena::Block *>(IOMallocData(kArenaBlocks * sizeof(WifiArena::Block)));
    if (!blocks) {
        return false;
    }
    gArena.buffer = arena;
    gArena.wcMap = nullptr;
    gArena.va = arenaVa;
    gArena.iova = kWifiIovaBase;
    gArena.bytes = kWifiArenaBytes;
    gArena.blocks = blocks;
    gArena.blocks[0] = { 4096u, (uint32_t)(kWifiArenaBytes - 4096u), false };
    gArena.count = 1;
    gArena.used = 4096u;
    gArena.peak = 4096u;
    gArena.failures = 0;
    *bankOut = bank;
    printf("TB710FU Wifi: SMMU Stage-1 64 MiB OK group=%u(reuse=%u) bank=%u iova=0x%08x root=%llx sctlr=%08x\n",
           freeGroup, (unsigned)reuseGroup, bank, kWifiIovaBase,
           (unsigned long long)root, sctlrRead);
    return true;
}

struct ControlClient {
    uint64_t session;
    uint32_t unit;
};

kern_ctl_ref gControlRef = nullptr;
IOLock *gControlLock = nullptr;
ControlClient *gControlClient = nullptr;

uint64_t gCtrlSession = 0;
uint64_t gCtrlGen = 0;
uint32_t gCtrlSeq = 1;
bool gCtrlScanQueued = false;

/* Idle pacing. The work loop below used to call IOSleep(1) whenever the module
 * reported nothing pending, which is ~1000 wakeups/s on an idle radio for no
 * reason: pPoll() already runs at the top of every iteration and the DBI MSI
 * status word is sticky until it clears it, so a longer sleep cannot lose a
 * vector. This event word lets a waker (sheng_wifi_wake / ctrlWake) end the
 * sleep early so frame and control latency stay where they were. */
static uint64_t gWifiIdleEvent = 0;

/* Unassociated scan retry. Without a link there is nothing to poll for, so the
 * driver re-asks for a scan; the window doubles 2s -> 4s -> ... -> 30s so a
 * radio that cannot find an AP stops waking the module every couple of seconds.
 * Everything resets as soon as the station associates.
 *
 * Arming happens on the control work thread (ctrlSend -> INFO reply) while the
 * deadline is consumed on the work-loop thread, so the three fields are touched
 * with relaxed atomics: they are independent scalars, the worst a racy snapshot
 * can do is shift one retry by a window, and none of them is a lock. */
static uint32_t gScanRetryArmed = 0;
static uint64_t gScanRetryAtMs = 0;
static uint32_t gScanRetryMs = 0;
static const uint32_t kWifiScanBackoffMinMs = 2000;
static const uint32_t kWifiScanBackoffMaxMs = 30000;

/* Wake the work loop out of its bounded idle sleep. Safe from any context that
 * may call thread_wakeup (the control channel and Apple80211's tx path both do);
 * no lock is taken, the event word is only used as an address. */
void wifiIdleWake(void)
{
    __atomic_fetch_add(&gWifiIdleEvent, 1ull, __ATOMIC_RELEASE);
    thread_wakeup((event_t)&gWifiIdleEvent);
}

/* Bounded sleep for the work loop: block until woken or until `ms` elapses.
 * Replaces the unconditional IOSleep(1) so an idle radio stops waking ~1000
 * times per second. The timeout (not a wake) is the normal exit, so a missed
 * wakeup can only ever cost latency, never a stuck thread. */
static void wifiIdleWait(uint32_t ms)
{
    if (!ms) return;
    /* Take the ticket before asserting the wait so a waker that runs in between
     * leaves the counter changed and we fall through instead of sleeping. */
    const uint64_t ticket = __atomic_load_n(&gWifiIdleEvent, __ATOMIC_ACQUIRE);
    const wait_result_t asserted =
        assert_wait_timeout((event_t)&gWifiIdleEvent, THREAD_UNINT, ms, kMillisecondScale);
    if (asserted != THREAD_WAITING) return;
    if (__atomic_load_n(&gWifiIdleEvent, __ATOMIC_ACQUIRE) != ticket) {
        clear_wait(current_thread(), THREAD_AWAKENED);
        return;
    }
    thread_block(THREAD_CONTINUE_NULL);
}

void wifiScanBackoffReset(void)
{
    __atomic_store_n(&gScanRetryArmed, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gScanRetryAtMs, 0ull, __ATOMIC_RELEASE);
    __atomic_store_n(&gScanRetryMs, 0u, __ATOMIC_RELEASE);
}

/* Start the retry window for the scan that was just queued. `now` is the
 * caller's pNow() value; the first retry lands one minimum window later. */
static void wifiScanBackoffArm(uint64_t now)
{
    uint32_t window = __atomic_load_n(&gScanRetryMs, __ATOMIC_ACQUIRE);
    if (!window) window = kWifiScanBackoffMinMs;
    __atomic_store_n(&gScanRetryAtMs, now + window, __ATOMIC_RELEASE);
    __atomic_store_n(&gScanRetryArmed, 1u, __ATOMIC_RELEASE);
}

/* Retry the automatic scan once the backoff window has elapsed, but only while
 * the station is genuinely unassociated and the internal session still owns the
 * control channel. Once userspace takes the channel over, or the station
 * associates, the timer disarms and this costs nothing.
 *
 * The window only grows while the radio sees no networks at all. The test is
 * "does the current snapshot hold any BSS", read through nw_wifi_bss_count()
 * (nw_mainline.c:261, which takes boundary_lock) rather than by comparing sizes
 * across scans: scan_snapshot() rebuilds the list from scratch every time, so
 * the count can grow, shrink or drop to zero between two scans and a "larger
 * than last time" test keeps doubling the window on a radio that is plainly
 * finding networks. Seeing anything in range pins the ladder to its 2 s floor;
 * only an empty snapshot lets it climb to the 30 s cap. Nothing here writes the
 * cache. */
static int wifiScanRetryDue(uint64_t now)
{
    if (!__atomic_load_n(&gScanRetryArmed, __ATOMIC_ACQUIRE)) return 0;
    if (now < __atomic_load_n(&gScanRetryAtMs, __ATOMIC_ACQUIRE)) return 0;
    if (!__atomic_load_n(&gCtrlSession, __ATOMIC_ACQUIRE)) {
        /* unixnu-wpa_supplicant owns the channel and drives its own scans. */
        __atomic_store_n(&gScanRetryArmed, 0u, __ATOMIC_RELEASE);
        return 0;
    }
    struct nw_wifi_status st = {};
    nw_wifi_status_get(&st);
    if (st.state >= NW_STA_AUTH) {
        /* Associated (or mid-handshake): stop rescanning, the link handles it. */
        __atomic_store_n(&gScanRetryArmed, 0u, __ATOMIC_RELEASE);
        return 0;
    }
    uint32_t window = __atomic_load_n(&gScanRetryMs, __ATOMIC_ACQUIRE);
    if (!window) window = kWifiScanBackoffMinMs;
    if (st.state == NW_STA_SCANNING) {
        /* A scan is already running; pushing the deadline out (rather than
         * retrying every loop) keeps this from becoming a busy retry. */
        __atomic_store_n(&gScanRetryAtMs, now + window, __ATOMIC_RELEASE);
        return 0;
    }
    /* Once the initial boot scan has populated the BSS list, stop firing
     * unsolicited 2 s background scans: macOS airportd (via Apple80211) owns
     * subsequent scans and joins, and an unrequested full-channel scan here
     * blocks airportd's join for ~1 s while the radio is off-channel. */
    if (nw_wifi_bss_count() > 0) {
        __atomic_store_n(&gScanRetryArmed, 0u, __ATOMIC_RELEASE);
        return 0;
    }
    const int rc = sendCtrlRequest(NW_CONTROL_SCAN);
    if (rc != NW_CONTROL_OK) {
        /* Could not even queue the request: drop back to the floor so a
         * transient control-channel failure cannot stretch the window. */
        window = kWifiScanBackoffMinMs;
    } else {
        window = window * 2u;
        if (window > kWifiScanBackoffMaxMs) window = kWifiScanBackoffMaxMs;
    }
    __atomic_store_n(&gScanRetryMs, window, __ATOMIC_RELEASE);
    __atomic_store_n(&gScanRetryAtMs, now + window, __ATOMIC_RELEASE);
    printf("TB710FU Wifi: scan retry rc=%d next=%ums\n", rc, (unsigned)window);
    return rc == NW_CONTROL_OK;
}

errno_t controlError(int status)
{
    switch (status) {
        case NW_CONTROL_OK: return 0;
        case NW_CONTROL_INVALID: return EINVAL;
        case NW_CONTROL_BUSY: return EWOULDBLOCK;
        case NW_CONTROL_NOT_READY: return ENXIO;
        case NW_CONTROL_AUTH_FAILED: return EACCES;
        case NW_CONTROL_TIMED_OUT: return ETIMEDOUT;
        case NW_CONTROL_UNSUPPORTED: return EOPNOTSUPP;
        case NW_CONTROL_NO_MEMORY: return ENOBUFS;
        case NW_CONTROL_NOT_FOUND: return ENOENT;
        case NW_CONTROL_STALE: return ESTALE;
        default: return EIO;
    }
}

errno_t controlConnect(kern_ctl_ref, sockaddr_ctl *address, void **information)
{
    /* Hand off from internal scan-only session to userspace unixnu-wpa_supplicant. */
    const uint64_t internal = __atomic_exchange_n(&gCtrlSession, 0ull, __ATOMIC_ACQ_REL);
    if (internal) {
        nw_wifi_control_detach(internal);
    }
    auto *owner = static_cast<ControlClient *>(IOMallocData(sizeof(ControlClient)));
    if (!owner) return ENOMEM;
    const int status = nw_wifi_control_attach(&owner->session);
    if (status) {
        IOFreeData(owner, sizeof(*owner));
        return controlError(status);
    }
    owner->unit = address->sc_unit;
    IOLockLock(gControlLock);
    gControlClient = owner;
    IOLockUnlock(gControlLock);
    *information = owner;
    printf("TB710FU Wifi: kern_control client connected unit=%u sess=%llu\n",
           (unsigned)owner->unit, (unsigned long long)owner->session);
    return 0;
}

errno_t controlDisconnect(kern_ctl_ref, uint32_t, void *information)
{
    if (!information) return 0;
    auto *owner = static_cast<ControlClient *>(information);
    nw_wifi_control_detach(owner->session);
    IOLockLock(gControlLock);
    if (gControlClient == owner) gControlClient = nullptr;
    IOLockUnlock(gControlLock);
    printf("TB710FU Wifi: kern_control client disconnected sess=%llu\n",
           (unsigned long long)owner->session);
    IOFreeData(owner, sizeof(*owner));
    /* Take the control channel back. controlConnect() handed it to userspace and
     * cleared the internal session; if nothing re-attaches one, gCtrlSession stays
     * zero for the rest of the boot and the module never scans again - the
     * automatic scan is driven through the internal session, and every caller
     * guards on it. Re-attach, then clear the one-shot latch so the INFO reply
     * queues a fresh scan and re-arms the retry ladder. */
    uint64_t resumed = 0;
    const int status = nw_wifi_control_attach(&resumed);
    if (status == NW_CONTROL_OK) {
        __atomic_store_n(&gCtrlSession, resumed, __ATOMIC_RELEASE);
        gCtrlScanQueued = false;
        const int info = sendCtrlRequest(NW_CONTROL_INFO);
        printf("TB710FU Wifi: control channel reclaimed sess=%llu info rc=%d\n",
               (unsigned long long)resumed, info);
    } else {
        printf("TB710FU Wifi: control channel reclaim failed rc=%d\n", status);
    }
    return 0;
}

int controlReadMbuf(void *source, void *destination, size_t length)
{
    return mbuf_copydata(static_cast<mbuf_t>(source), 0, length, destination);
}

errno_t controlReceive(kern_ctl_ref, uint32_t, void *information, mbuf_t packet, int)
{
    auto *owner = static_cast<ControlClient *>(information);
    const int status = nw_wifi_control_receive(owner->session, mbuf_pkthdr_len(packet), controlReadMbuf, packet);
    mbuf_freem(packet);
    return controlError(status);
}

void controlReceived(kern_ctl_ref, uint32_t, void *information, int)
{
    nw_wifi_control_writable(static_cast<ControlClient *>(information)->session);
}

errno_t controlGetOption(kern_ctl_ref, uint32_t, void *information, int option, void *bytes, size_t *length)
{
    if (option != NW_CONTROL_GET_SESSION) return ENOPROTOOPT;
    if (!length) return EINVAL;
    if (!bytes || *length < sizeof(uint64_t)) {
        *length = sizeof(uint64_t);
        return EMSGSIZE;
    }
    const uint64_t session = static_cast<ControlClient *>(information)->session;
    memcpy(bytes, &session, sizeof(session));
    *length = sizeof(session);
    return 0;
}

int ctrlCopyReader(void *ctx, void *dst, size_t len)
{
    memcpy(dst, ctx, len);
    return 0;
}

int sendCtrlRequest(unsigned op)
{
    const uint64_t sess = __atomic_load_n(&gCtrlSession, __ATOMIC_ACQUIRE);
    if (!sess) return NW_CONTROL_NOT_READY;
    uint8_t buf[NW_CONTROL_HEADER_SIZE + 320];
    struct nw_control_builder b = {};
    const uint32_t seq = __atomic_fetch_add(&gCtrlSeq, 1u, __ATOMIC_RELAXED);
    const uint64_t gen = (op == NW_CONTROL_INFO) ? 0ull : __atomic_load_n(&gCtrlGen, __ATOMIC_ACQUIRE);
    if (nw_control_begin(&b, buf, sizeof(buf), NW_CONTROL_REQUEST, op, seq, sess, gen, 0)) {
        return NW_CONTROL_INVALID;
    }
    if (op == NW_CONTROL_SCAN) {
        /* 1 wildcard SSID (33-byte record: len=0) + 26 standard 2.4/5 GHz channels (including
         * 2.4 GHz ch 12/13 and 5 GHz UNII-2 5260..5320, staying well under ath12k's WMI cap). */
        uint8_t wildcard[33] = {};
        static const uint32_t freqs[] = {
            2412, 2417, 2422, 2427, 2432, 2437, 2442, 2447, 2452, 2457, 2462, 2467, 2472,
            5180, 5200, 5220, 5240, 5260, 5280, 5300, 5320, 5745, 5765, 5785, 5805, 5825
        };
        if (nw_control_put(&b, NW_CONTROL_ATTR_SCAN_SSIDS, wildcard, sizeof(wildcard)) ||
            nw_control_put(&b, NW_CONTROL_ATTR_SCAN_FREQUENCIES, freqs, sizeof(freqs))) {
            return NW_CONTROL_INVALID;
        }
    }
    return nw_wifi_control_receive(sess, b.length, ctrlCopyReader, b.bytes);
}

int ctrlSend(void *, uint64_t session, const void *bytes, size_t length)
{
    if (!session) return NW_CONTROL_SEND_CLOSED;
    if (gControlLock) {
        IOLockLock(gControlLock);
        const bool active = gControlClient && gControlClient->session == session;
        const uint32_t unit = active ? gControlClient->unit : 0;
        IOLockUnlock(gControlLock);
        if (active) {
            const errno_t result = ctl_enqueuedata(gControlRef, unit, const_cast<void *>(bytes), length, CTL_DATA_EOR);
            if (!result) return NW_CONTROL_SEND_OK;
            if (result == ENOBUFS || result == EWOULDBLOCK) return NW_CONTROL_SEND_AGAIN;
            return NW_CONTROL_SEND_CLOSED;
        }
    }
    if (session != __atomic_load_n(&gCtrlSession, __ATOMIC_ACQUIRE)) return NW_CONTROL_SEND_CLOSED;
    struct nw_control_view view = {};
    if (nw_control_decode(bytes, length, &view) == 0) {
        if (view.header.generation) {
            __atomic_store_n(&gCtrlGen, view.header.generation, __ATOMIC_RELEASE);
        }
        if (view.header.kind == NW_CONTROL_REPLY && view.header.operation == NW_CONTROL_INFO) {
            printf("TB710FU Wifi: ctrl INFO reply status=%d gen=%llu\n",
                   (int)view.header.status, (unsigned long long)view.header.generation);
            if (view.header.status == NW_CONTROL_OK && !gCtrlScanQueued) {
                gCtrlScanQueued = true;
                const int src = sendCtrlRequest(NW_CONTROL_SCAN);
                /* Arm the unassociated retry window. The first scan is immediate;
                 * if it finds nothing the work loop re-asks after 2 s, then 4 s,
                 * and so on up to 30 s, instead of the module being poked at the
                 * full polling rate forever. */
                if (src == NW_CONTROL_OK) wifiScanBackoffArm(pNow());
                printf("TB710FU Wifi: ctrl SCAN queued rc=%d\n", src);
            }
        } else if (view.header.kind == NW_CONTROL_REPLY && view.header.operation == NW_CONTROL_SCAN) {
            printf("TB710FU Wifi: ctrl SCAN reply status=%d\n", (int)view.header.status);
        } else if (view.header.kind == NW_CONTROL_EVENT &&
                   (view.header.operation == NW_CONTROL_SCAN_STARTED ||
                    view.header.operation == NW_CONTROL_SCAN_DONE)) {
            printf("TB710FU Wifi: ctrl event op=0x%x status=%d\n",
                   (unsigned)view.header.operation, (int)view.header.status);
        }
    }
    return NW_CONTROL_SEND_OK;
}
/* The control channel asks for attention (a reply arrived, or a send buffer
 * became writable). Previously this was a no-op and the loop only noticed on its
 * next 1 ms tick; now it ends the bounded idle sleep immediately. */
void ctrlWake(void *) { wifiIdleWake(); }

int controlStart(void)
{
    if (gControlRef) return 0;
    if (!gControlLock) gControlLock = IOLockAlloc();
    if (!gControlLock) return ENOMEM;
    struct kern_ctl_reg registration = {};
    snprintf(registration.ctl_name, sizeof(registration.ctl_name), "%s", NW_CONTROL_NAME);
    registration.ctl_flags = CTL_FLAG_PRIVILEGED | CTL_FLAG_REG_EXTENDED;
    registration.ctl_sendsize = 256u * 1024u;
    registration.ctl_recvsize = 512u * 1024u;
    registration.ctl_connect = controlConnect;
    registration.ctl_disconnect = controlDisconnect;
    registration.ctl_send = controlReceive;
    registration.ctl_getopt = controlGetOption;
    registration.ctl_rcvd = controlReceived;
    const errno_t result = ctl_register(&registration, &gControlRef);
    printf("TB710FU Wifi: kern_control register \"%s\" rc=%d\n", NW_CONTROL_NAME, (int)result);
    return result;
}

int stageAth12k(uint32_t mode)
{
    /* Wait only until USB CDC finishes claiming its SMMU bank (typically <200 ms) instead of a fixed 6 s stall. */
    if (tb710fu_cdc_smmu_settled) {
        for (unsigned waited = 0; !tb710fu_cdc_smmu_settled() && waited < 2000u; waited += 20u) {
            IOSleep(20);
        }
    }
    printf("TB710FU Wifi: stageAth12k step smmu+arena (bar=%p cfg=%p dbi=%p)\n",
           (void *)gWifi.pci.bar, (void *)gWifi.pci.cfg, (void *)gWifi.pci.dbi);
    /* Clear PCI Bus Master while programming apps_smmu (matching SM8650 caihong PadWifiDma.inc). */
    const uint32_t cmdBefore = tb710fu_wifi_pcie_cfg_read(&gWifi.pci, TB710FU_WIFI_PCI_COMMAND);
    tb710fu_wifi_pcie_cfg_write(&gWifi.pci, TB710FU_WIFI_PCI_COMMAND, cmdBefore & ~TB710FU_WIFI_PCI_COMMAND_BUS_MASTER);
    uint32_t smmuBank = 0;
    if (!setupSmmuArena32(&smmuBank)) {
        logText("SMMU Stage-1 64 MiB setup failed");
        return WIFI_ERR_SMMU;
    }
    native_tb710fu_wifi_stats[11] = (int32_t)smmuBank;
    tb710fu_wifi_pcie_cfg_write(&gWifi.pci, TB710FU_WIFI_PCI_COMMAND,
                                cmdBefore | TB710FU_WIFI_PCI_COMMAND_MEM_EN | TB710FU_WIFI_PCI_COMMAND_BUS_MASTER);
    if (!findPciCaps()) {
        logText("PCIe/MSI capabilities not found");
        return WIFI_ERR_MHI;
    }
    printf("TB710FU Wifi: stageAth12k step imsi pcieCap=0x%x msiCap=0x%x bar=%p size=0x%x\n",
           gPcieCap, gMsiCap, (void *)gWifi.pci.bar, (unsigned)gWifi.pci.bar0_size);
    /* Configure DesignWare iMSI receiver on PCIe0 root port to capture endpoint MSI writes to page 0. */
    if (gWifi.pci.dbi) {
        gWifi.pci.dbi[kDbiMsiAddrLo >> 2] = (uint32_t)gArena.iova;
        gWifi.pci.dbi[kDbiMsiAddrHi >> 2] = (uint32_t)(gArena.iova >> 32);
        gWifi.pci.dbi[kDbiMsiMask0 >> 2] = 0u;
        gWifi.pci.dbi[kDbiMsiEnable0 >> 2] = 0xffffffffu;
        __asm__ volatile("dsb sy" ::: "memory");
    }
    printf("TB710FU Wifi: stageAth12k step nw_wifi_start\n");

    static const struct lx_platform plat = {
        pNow, pSleep, pPoll, pLog, pHalt, hAlloc, hFree,
        pDmaAlloc, pDmaFree, pDmaMap, pDmaSync, pFwGet,
        pNowNs, pBootNs, pBusyDelayUs, _disable_preemption, _enable_preemption
    };
    static struct nw_board board = {};
    board.bar = const_cast<uint32_t *>(gWifi.pci.bar);
    board.bar_len = gWifi.pci.bar0_size < 0x200000u ? gWifi.pci.bar0_size : 0x200000u;
    board.device_id = (uint16_t)(gWifi.pci.endpoint_id >> 16);
    board.msi_cap = (uint16_t)gMsiCap;
    board.irq_base = 1000;
    board.cfg_read = pCfgRead;
    board.cfg_write = pCfgWrite;
    board.msi_target = pMsiTarget;
    board.map_phys = nullptr;
    board.diagnostics = 0;

    static const struct nw_wifi_events events = {
        onScanDone, onConnectDone, onLinkLost, onRx, nullptr, nullptr, nullptr
    };
    nw_wifi_set_platform(&plat);
    nw_wifi_set_events(&events);
    nw_wifi_irq_mode(0);
    /* cfg80211 binds its nl80211 dispatch during nw_wifi_start and requires a control transport
     * to be registered first (otherwise nw_mainline_init returns -EBUSY/-16). */
    (void)controlStart();
    static const struct nw_control_transport ctrlTransport = { nullptr, ctrlSend, ctrlWake };
    (void)nw_wifi_control_transport_set(&ctrlTransport);

    logText("stage 3: starting Ath12kWifi (MHI + QRTR/QMI + HTC/WMI + mac80211)");
    const int rc = nw_wifi_start(&plat, &board);
    if (rc) {
        printf("TB710FU Wifi: nw_wifi_start failed rc=%d\n", rc);
        native_tb710fu_wifi_stats[1] = rc;
        return WIFI_ERR_PROTO;
    }
    gAth12kActive = true;
    native_tb710fu_wifi_stats[0] = 3;

    bool readyLogged = false;
    uint64_t nextReport = pNow() + 15000ull;
    for (;;) {
        const int busy = nw_wifi_step();
        if (!readyLogged && nw_wifi_stats.stage >= 4) {
            readyLogged = true;
            struct nw_wifi_status st = {};
            nw_wifi_status_get(&st);
            native_tb710fu_wifi_stats[0] = 4;
            printf("TB710FU Wifi: stage 4 READY! mac=%02x:%02x:%02x:%02x:%02x:%02x channels=%u msis=%u(%08x)\n",
                   st.mac[0], st.mac[1], st.mac[2], st.mac[3], st.mac[4], st.mac[5],
                   st.channels, (unsigned)gMsiCount, (unsigned)gMsiBits);
            if (mode >= 4) {
                tb710fu_wifi_net_start_mac(st.mac);
                sheng_wifi_net_start(st.mac);
                native_tb710fu_wifi_stats[0] = 5;
            }
            const int arc = nw_wifi_control_attach(&gCtrlSession);
            const int irc = (arc == NW_CONTROL_OK) ? sendCtrlRequest(NW_CONTROL_INFO) : arc;
            printf("TB710FU Wifi: ctrl attach rc=%d sess=%llu info rc=%d\n",
                   arc, (unsigned long long)gCtrlSession, irc);
        }
        const uint64_t now = pNow();
        /* Unassociated scan retry, rate-limited by wifiScanRetryDue(). It is a
         * no-op until the first scan has been armed, and it disarms itself as
         * soon as the station associates or userspace takes the channel. */
        (void)wifiScanRetryDue(now);
        if (now >= nextReport) {
            nextReport = now + 30000ull;
            struct nw_wifi_status st = {};
            nw_wifi_status_get(&st);
            printf("TB710FU Wifi: heartbeat stage=%u sta=%u bss=%u scans=%u frames=%u msi=%u(%08x) dma=%zu/%zuK\n",
                   nw_wifi_stats.stage, st.state, nw_wifi_stats.bss_seen, nw_wifi_stats.scans,
                   nw_wifi_stats.frames, (unsigned)gMsiCount, (unsigned)gMsiBits,
                   gArena.used >> 10, gArena.bytes >> 10);
        }
        if (!busy) {
            /* Idle sleep instead of the old IOSleep(1). Nothing here depends on
             * the module being poked every millisecond: pPoll() harvests the DBI
             * MSI status word on every iteration and that word stays sticky until
             * pPoll() clears it, so a longer sleep cannot lose a vector - it only
             * delays noticing one, and wifiIdleWake() cuts the sleep short as soon
             * as a frame, a control reply, or Apple80211 asks for the thread. */
            uint32_t waitMs = 10;
            struct nw_wifi_status idle = {};
            nw_wifi_status_get(&idle);
            /* Associated: a frame can arrive at any moment and nothing else
             * wakes this thread, so keep the bound short enough to stay under a
             * display frame; unassociated there is nothing to receive and the
             * scan retry is measured in seconds. */
            if (idle.state >= NW_STA_AUTH) waitMs = 5;
            /* Before the module reports READY (stage 4) it is still loading
             * firmware and bringing up MHI, where the module's own timeouts are
             * measured in milliseconds. Keep that phase at the old 1 ms cadence
             * so this change cannot perturb bring-up at all; only a brought-up,
             * idle radio gets the longer sleeps.
             *
             * nw_wifi_wait_ms() is deliberately NOT consulted here. The board
             * starts the shim in polling mode (nw_wifi_irq_mode(0) above), and
             * lx_next_wait_ms() ends with `return g_irq_polling && maximum > 1 ?
             * 1 : maximum;` (drivers/Ath12kWifi/shim/src/lx_rt.c:350), so the
             * module's own hint is pinned at 1 ms for as long as polling mode is
             * on. Feeding it back in would silently restore the 1000 Hz tick this
             * change exists to remove. The tiers above are the bound instead; the
             * shim re-raises polling-mode IRQs on every millisecond tick of
             * lx_pump(), so a longer board sleep coalesces those raises rather
             * than losing them. */
            if (nw_wifi_stats.stage < 4) waitMs = 1;
            /* Never spin faster than the old IOSleep(1) cadence. */
            if (!waitMs) waitMs = 1;
            wifiIdleWait(waitMs);
        }
        /* busy: fall straight through to the next iteration, exactly as before -
         * the module asked to be called again without sleeping. */
    }
}

void wifiWorker(void *, wait_result_t)
{
    thread_set_thread_name(current_thread(), "tb710fu-wifi");
    uint32_t mode = 0;
    if (!PE_parse_boot_argn("wifi", &mode, sizeof mode) || mode == 0) {
        thread_terminate(current_thread());
        return;
    }
    gWifi.started = 1;
    int error = stage1(mode < 3);
    if (error) {
        native_tb710fu_wifi_stats[1] = (int32_t)error;
        printf("TB710FU Wifi: stage 1 failed (%d)\n", error);
        printf("TB710FU Wifi: link diag ltssm=%08x dbg0=%08x dbg1=%08x "
               "gdsc=%08x gdsc_phy=%08x halt=%02x linkctl=%08x\n",
               (unsigned)gWifi.pci.ltssm, (unsigned)gWifi.pci.port_debug0,
               (unsigned)gWifi.pci.port_debug1, (unsigned)gWifi.pci.gdsc_word,
               (unsigned)gWifi.pci.gdsc_phy_word, (unsigned)gWifi.pci.branch_halts,
               (unsigned)gWifi.pci.link_control);
        thread_terminate(current_thread());
        return;
    }
    native_tb710fu_wifi_stats[0] = 1;
    if (mode == 2) {
        error = stage2();
        if (error) {
            native_tb710fu_wifi_stats[1] = (int32_t)error;
            native_tb710fu_wifi_stats[0] = 2;
            printf("TB710FU Wifi: stage 2 failed (%d)\n", error);
            thread_terminate(current_thread());
            return;
        }
        native_tb710fu_wifi_stats[0] = 2;
    } else if (mode >= 3) {
        error = stageAth12k(mode);
        if (error) {
            native_tb710fu_wifi_stats[1] = (int32_t)error;
            printf("TB710FU Wifi: stageAth12k failed (%d)\n", error);
        }
    }
    thread_terminate(current_thread());
}

} /* namespace */

extern "C" void tb710fu_wifi_cdc_command(const char *arg)
{
    if (!gAth12kActive) {
        printf("TB710FU Wifi: not active (stage=%d err=%d)\n",
               (int)native_tb710fu_wifi_stats[0], (int)native_tb710fu_wifi_stats[1]);
        return;
    }
    while (arg && *arg == ' ') {
        ++arg;
    }
    if (!arg || !*arg || strcmp(arg, "status") == 0) {
        struct nw_wifi_status st = {};
        nw_wifi_status_get(&st);
        printf("TB710FU Wifi: nw_stage=%u sta=%u res=%d mac=%02x:%02x:%02x:%02x:%02x:%02x ch=%u bss=%u frames=%u msi=%u\n",
               nw_wifi_stats.stage, st.state, st.result,
               st.mac[0], st.mac[1], st.mac[2], st.mac[3], st.mac[4], st.mac[5],
               st.channels, nw_wifi_stats.bss_seen, nw_wifi_stats.frames, (unsigned)gMsiCount);
        onScanDone();
        return;
    }
    if (strcmp(arg, "scan") == 0) {
        /* A scan asked for by hand restarts the retry ladder at its floor, so the
         * console does not have to wait out a window that drifted to 30 s. */
        wifiScanBackoffReset();
        const int rc = gCtrlSession ? sendCtrlRequest(NW_CONTROL_SCAN) : nw_wifi_scan(nullptr, 0);
        if (rc == NW_CONTROL_OK && gCtrlSession) {
            wifiScanBackoffArm(pNow());
        }
        printf("TB710FU Wifi: scan queued rc=%d (sess=%llu gen=%llu)\n",
               rc, (unsigned long long)gCtrlSession, (unsigned long long)__atomic_load_n(&gCtrlGen, __ATOMIC_ACQUIRE));
        return;
    }
    if (strcmp(arg, "off") == 0 || strcmp(arg, "disconnect") == 0) {
        nw_wifi_disconnect();
        printf("TB710FU Wifi: disconnect queued\n");
        return;
    }
    if (strncmp(arg, "join ", 5) == 0) {
        const char *p = arg + 5;
        while (*p == ' ') ++p;
        const char *sp = strchr(p, ' ');
        char ssid[33] = {};
        const char *pass = nullptr;
        size_t slen = 0, plen = 0;
        if (sp) {
            slen = (size_t)(sp - p);
            if (slen > 32) slen = 32;
            memcpy(ssid, p, slen);
            pass = sp + 1;
            while (*pass == ' ') ++pass;
            plen = strlen(pass);
            if (!plen) pass = nullptr;
        } else {
            slen = strlen(p);
            if (slen > 32) slen = 32;
            memcpy(ssid, p, slen);
        }
        const int rc = nw_wifi_connect(reinterpret_cast<const uint8_t *>(ssid), slen, nullptr, pass, plen);
        printf("TB710FU Wifi: join \"%s\" (%s) rc=%d\n", ssid, pass ? "psk" : "open", rc);
        return;
    }
    printf("TB710FU Wifi: usage: wifi [status|scan|join <ssid> [pass]|disconnect]\n");
}

extern "C" void tb710fu_wifi_probe(void)
{
    uint32_t mode = 0;
    if (!PE_parse_boot_argn("wifi", &mode, sizeof mode) || mode == 0) {
        return; /* default: entirely absent, as every staged driver in this package */
    }
    if (mode > kStageMax) {
        mode = kStageMax;
    }
    if (native_tb710fu_wifi_stats[0] != 0 || gWifi.started) {
        return;
    }
    thread_t thread = nullptr;
    if (kernel_thread_start(wifiWorker, nullptr, &thread) != KERN_SUCCESS) {
        native_tb710fu_wifi_stats[1] = (int32_t)WIFI_ERR_ARG;
        printf("TB710FU Wifi: worker spawn failed\n");
        return;
    }
    thread_deallocate(thread);
    printf("TB710FU Wifi: worker started, wifi=%u\n", mode);
}

extern "C" void native_wifi_logf(int level, const char *fmt, ...)
{
    if (level > 6) return;
    char line[192];
    va_list args;
    va_start(args, fmt);
    vsnprintf(line, sizeof(line), fmt, args);
    va_end(args);
    printf("TB710FU Wifi[%d]: %s\n", level, line);
}

extern "C" int sheng_wifi_file(const char *name, const uint8_t **data, size_t *size)
{
    return pFwGet(name, data, size);
}

extern "C" void sheng_wifi_wake(void)
{
    /* Apple80211 calls this after queueing a frame (and on disconnect/associate).
     * The work loop no longer runs at 1 kHz, so it must be told to come back now
     * rather than after its idle timeout. Purely advisory: if the thread is
     * already running the extra wakeup is a no-op, and a missed wake can only
     * delay a frame by one idle period, never wedge the driver. */
    wifiIdleWake();
}

extern "C" void tb710fu_wifi_scan_retry_disarm(void)
{
    wifiScanBackoffReset();
}
