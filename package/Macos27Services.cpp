// SPDX-License-Identifier: BSD-2-Clause-Patent
// TB710FU macOS 27 OS services bootstrap: AppleKeyStoreState (aks=1 aks-sls=3)
// plus IOCryptoAcceleratorFamily/IOAESAccelerator ABI probe for pl18 SoftwareAES.
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/IONVRAM.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IORegistryEntry.h>
#include <IOKit/IOService.h>
#include <IOKit/nvram/IONVRAMController.h>
#include <libkern/libkern.h>
#include <libkern/OSKextLib.h>
#include <mach/kmod.h>
#include <pexpert/device_tree.h>
#include <pexpert/pexpert.h>

extern kmod_info_t g_kernel_kmod_info;
extern "C" void tb710fu_aks_meta_init(void) __asm__("__GLOBAL__sub_I_NativeKeyStoreEvents.cpp");
extern "C" void tb710fu_aes_meta_init(void) __asm__("__GLOBAL__sub_I_NativeAES.cpp");
extern "C" void tb710fu_battery_meta_init(void) __asm__("__GLOBAL__sub_I_Tb710fuBattery.cpp") __attribute__((weak_import));
extern "C" void tb710fu_battery_start(void) __attribute__((weak_import));
extern "C" void tb710fu_otg_meta_init(void) __asm__("__GLOBAL__sub_I_Tb710fuOtg.cpp") __attribute__((weak_import));
extern "C" void tb710fu_otg_start(void) __attribute__((weak_import));
extern "C" void tb710fu_sensors_start(void) __attribute__((weak_import));
extern "C" void tb710fu_camera_start(void) __attribute__((weak_import));
extern "C" void tb710fu_adsp_probe(void) __attribute__((weak_import));
extern "C" int tb710fu_iris_validate_boot_firmware(void) __attribute__((weak_import));
extern "C" void tb710fu_iris_query_pas(void);
extern "C" void tb710fu_iris_check_hfi_bootstrap(void);
extern "C" int tb710fu_iris_prepare_rails(void);
extern "C" int tb710fu_iris_exercise_clocks(void);
extern "C" void tb710fu_iris33_start(void) __attribute__((weak_import));
extern "C" void tb710fu_audio_meta_init(void) __asm__("__GLOBAL__sub_I_Tb710fuAudioService.cpp") __attribute__((weak_import));
extern "C" void tb710fu_audio_start(void) __attribute__((weak_import));
extern "C" void tb710fu_cpufreq_start(void) __attribute__((weak_import));
extern "C" void tb710fu_ethernet_probe(void) __attribute__((weak_import));
extern "C" void tb710fu_wifi_probe(void) __attribute__((weak_import));
extern "C" void tb710fu_bluetooth_probe(void) __attribute__((weak_import));
extern "C" IOService *native_keyevents_allocate(void);
extern "C" IOService *native_aes_allocate(void);
extern "C" void native_tb710fu_gop_display_start(void);
/* Answered by CdcXnu.c: 1 when a CDC worker was queued for this boot and will
 * start the display itself once its platform is live. Weak, so a build without
 * that archive keeps the unconditional start below. */
extern "C" int tb710fu_cdc_owns_display(void) __attribute__((weak_import));
extern "C" int tb710fu_input_start(void) __attribute__((weak_import));
extern "C" void tb710fu_a750_prepare_firmware(void) __attribute__((weak_import));
extern "C" void tb710fu_a750_start(void) __attribute__((weak_import));
extern "C" volatile uint32_t native_aes_kat_status;
extern "C" volatile uint32_t native_aes_registered;
extern "C" volatile uint32_t native_aes_interface_status;

class Tb710fuRamNVRAMController : public IONVRAMController
{
    OSDeclareDefaultStructors(Tb710fuRamNVRAMController);

    uint8_t *fBuf = nullptr;
    size_t fSize = 0;

public:
    bool initWithBuffer(const void *initialData, size_t initialLen, size_t bankSize)
    {
        if (!IONVRAMController::init() || bankSize == 0) {
            return false;
        }
        fBuf = static_cast<uint8_t *>(IOMallocData(bankSize));
        if (!fBuf) {
            return false;
        }
        memset(fBuf, 0, bankSize);
        if (initialData && initialLen) {
            const size_t n = initialLen < bankSize ? initialLen : bankSize;
            memcpy(fBuf, initialData, n);
        }
        fSize = bankSize;
        return true;
    }

    void free() override
    {
        if (fBuf) {
            IOFreeData(fBuf, fSize);
            fBuf = nullptr;
            fSize = 0;
        }
        IONVRAMController::free();
    }

    IOReturn select(uint32_t bank) override
    {
        return bank == 0 ? kIOReturnSuccess : kIOReturnBadArgument;
    }

    IOReturn eraseBank() override
    {
        if (!fBuf) {
            return kIOReturnNotReady;
        }
        memset(fBuf, 0, fSize);
        return kIOReturnSuccess;
    }

    void sync() override {}

    IOReturn read(IOByteCount offset, UInt8 *buffer, IOByteCount length) override
    {
        if (!fBuf || !buffer || offset > fSize || length > fSize - offset) {
            return kIOReturnBadArgument;
        }
        memcpy(buffer, fBuf + offset, length);
        return kIOReturnSuccess;
    }

    IOReturn write(IOByteCount offset, UInt8 *buffer, IOByteCount length) override
    {
        if (!fBuf || !buffer || offset > fSize || length > fSize - offset) {
            return kIOReturnBadArgument;
        }
        memcpy(fBuf + offset, buffer, length);
        return kIOReturnSuccess;
    }
};

OSDefineMetaClassAndStructors(Tb710fuRamNVRAMController, IONVRAMController);

namespace {
uint32_t gServicesStarted = 0;
const OSMetaClass *gAesParent = nullptr;

void installRamNvram(IOService *resources)
{
    IORegistryEntry *dtRoot = IORegistryEntry::fromPath("/", gIODTPlane);
    IORegistryEntry *dtOptions = IORegistryEntry::fromPath("/options", gIODTPlane);
    OSDictionary *nvramMatch = IOService::serviceMatching("IODTNVRAM");
    IOService *nvramSvc = nvramMatch ? IOService::waitForMatchingService(nvramMatch, 1000000000ULL) : nullptr;
    if (nvramMatch) {
        nvramMatch->release();
    }
    IODTNVRAM *nvram = OSDynamicCast(IODTNVRAM, nvramSvc);

    /* ArmDTPlatform leaves excludeList() empty ("()"), so IODTPlatformExpert::processTopLevel()
     * wraps /options in a plain IOPlatformDevice nub and evicts IODTNVRAM from gIODTPlane.
     * Userspace (nvram, Installer Progress / IASUtilities, airportd) opens IODeviceTree:/options
     * and gets kIOReturnUnsupported (0xE00002C7). Restore the real IODTNVRAM to /options here
     * before launchd starts. */
    if (dtRoot && nvram) {
        bool replaced = false;
        if (dtOptions && dtOptions != nvram) {
            dtOptions->detachFromParent(dtRoot, gIODTPlane);
            replaced = true;
        }
        if (!nvram->inPlane(gIODTPlane)) {
            nvram->attachToParent(dtRoot, gIODTPlane);
            nvram->setName("options", gIODTPlane);
        }
        printf("TB710FU Services: IODeviceTree:/options restored to IODTNVRAM (%p, replaced=%d)\n",
               nvram, replaced ? 1 : 0);
    } else {
        printf("TB710FU Services: IODTNVRAM restore skipped (dtRoot=%p nvram=%p)\n", dtRoot, nvram);
    }

    if (nvram && resources) {
        size_t bankSize = 8192;
        const void *proxyBytes = nullptr;
        size_t proxyLen = 0;
        IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane);
        if (chosen) {
            if (OSData *sz = OSDynamicCast(OSData, chosen->getProperty("nvram-bank-size"))) {
                if (sz->getLength() == sizeof(uint32_t)) {
                    uint32_t v = 0;
                    memcpy(&v, sz->getBytesNoCopy(), sizeof(v));
                    if (v >= 4096 && v <= 1048576) {
                        bankSize = v;
                    }
                }
            }
            if (OSData *px = OSDynamicCast(OSData, chosen->getProperty("nvram-proxy-data"))) {
                proxyBytes = px->getBytesNoCopy();
                proxyLen = px->getLength();
            }
        }
        Tb710fuRamNVRAMController *ctrl = new Tb710fuRamNVRAMController;
        if (ctrl && ctrl->initWithBuffer(proxyBytes, proxyLen, bankSize)) {
            ctrl->setName("Tb710fuRamNVRAMController");
            if (ctrl->attach(resources) && ctrl->start(resources)) {
                ctrl->registerService();
                printf("TB710FU Services: RAM NVRAM controller registered (%zu bytes, proxy=%zu)\n",
                       bankSize, proxyLen);
            } else {
                printf("TB710FU Services: RAM NVRAM controller attach/start failed\n");
            }
        }
        if (ctrl) {
            ctrl->release();
        }
        if (chosen) {
            chosen->release();
        }
    }

    if (nvramSvc) {
        nvramSvc->release();
    }
    if (dtOptions) {
        dtOptions->release();
    }
    if (dtRoot) {
        dtRoot->release();
    }
}

int boardHaltRestart(unsigned int type)
{
    if (type != kPEHaltCPU && type != kPERestartCPU) {
        return -1;
    }

    const bool shuttingDown = type == kPEHaltCPU;
    printf("TB710FU Platform: PSCI %s\n", shuttingDown ? "SYSTEM_OFF" : "SYSTEM_RESET");
    register uint64_t x0 __asm__("x0") = shuttingDown ? 0x84000008u : 0x84000009u;
    register uint64_t x1 __asm__("x1") = 0;
    register uint64_t x2 __asm__("x2") = 0;
    register uint64_t x3 __asm__("x3") = 0;
    __asm__ volatile("smc #0" : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3)
        : : "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11", "x12", "x13", "x14",
            "x15", "x16", "x17", "memory");
    printf("TB710FU Platform: PSCI returned %d\n", static_cast<int32_t>(x0));
    return static_cast<int32_t>(x0);
}

void installBoardHaltRestart()
{
    DTEntry node = nullptr;
    const void *method = nullptr;
    unsigned size = 0;
    if (PE_halt_restart || SecureDTLookupEntry(nullptr, "/psci", &node) != kSuccess || !node ||
        SecureDTGetProperty(node, "method", &method, &size) != kSuccess ||
        !method || size != sizeof("smc") || memcmp(method, "smc", sizeof("smc")) != 0) {
        return;
    }

    PE_halt_restart = boardHaltRestart;
    printf("TB710FU Platform: orderly PSCI halt/restart registered\n");
}
}

extern "C" const OSMetaClass *native_tb710fu_aes_parent(void)
{
    if (!gAesParent) {
        panic("TB710FU Services: IOAESAccelerator parent not resolved before NativeAES metaclass init");
    }
    return gAesParent;
}

extern "C" void native_tb710fu_services_start(void)
{
    if (__atomic_exchange_n(&gServicesStarted, 1u, __ATOMIC_ACQ_REL)) {
        return;
    }

    installBoardHaltRestart();

    /* SM8650 4-domain CPU EPSS + L3 DVFS: lift A720-high / X4 out of the 480/499 MHz
     * boot floor as early as possible (idempotent if already started in tb710fu_cdc_start). */
    if (tb710fu_cpufreq_start) {
        tb710fu_cpufreq_start();
    }

    /* Load IOCryptoAcceleratorFamily first so IOAESAccelerator metaclass is live. */
    OSReturn aesLoad = OSKextLoadKextWithIdentifier("com.apple.iokit.IOCryptoAcceleratorFamily");
    const OSSymbol *aesName = OSSymbol::withCString("IOAESAccelerator");
    const OSMetaClass *aesMeta = aesName ? OSMetaClass::getMetaClassWithName(aesName) : nullptr;
    if (aesName) {
        aesName->release();
    }
    uint32_t aesSize = aesMeta ? aesMeta->getClassSize() : 0u;
    printf("TB710FU Services: IOAESAccelerator load=%x meta=%p size=0x%x\n",
           aesLoad, aesMeta, aesSize);
    bool aesParentOk = (aesMeta != nullptr && aesSize == 0x120u);
    if (aesParentOk) {
        gAesParent = aesMeta;
    }

    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        printf("TB710FU Services: preModLoad failed\n");
        return;
    }
    tb710fu_aks_meta_init();
    if (aesParentOk) {
        tb710fu_aes_meta_init();
    }
    if (tb710fu_battery_meta_init) {
        tb710fu_battery_meta_init();
    }
    if (tb710fu_otg_meta_init) {
        tb710fu_otg_meta_init();
    }
    /* Tb710fuAudioService's metaclass constructor is deferred by the archive
     * recipe, so the AudioDevice user client can only be registered here, ahead
     * of postModLoad: a class whose metaclass is missing cannot be matched. */
    if (tb710fu_audio_meta_init) {
        tb710fu_audio_meta_init();
    }
    OSReturn status = OSMetaClass::postModLoad(handle);
    if (status != kOSReturnSuccess) {
        printf("TB710FU Services: postModLoad failed %x\n", status);
        return;
    }

    OSDictionary *matching = IOService::serviceMatching("IOResources");
    IOService *resources = matching ? IOService::waitForMatchingService(matching, 5000000000ULL) : nullptr;
    if (matching) {
        matching->release();
    }
    if (!resources) {
        printf("TB710FU Services: IOResources unavailable\n");
        return;
    }

    installRamNvram(resources);

    if (IOService *aks = native_keyevents_allocate()) {
        const char *step = !aks->init() ? "init" : !aks->attach(resources) ? "attach" :
                           !aks->start(resources) ? "start" : nullptr;
        /* The sandbox names no AppleKeyStore user client class, so every task that opens one is
         * refused by MACF with kIOReturnNotPermitted before this service ever sees it. Without it
         * no process can reach AKS, contextstored cannot build the keychain, and airportd and
         * bluetoothd have nowhere to keep a remembered network or a pairing - which is why both
         * still need a manual connect after every boot. NativeSandboxGrantProcess stands in for
         * the sandbox's verdict on the names listed here; the kernel grants it per service, and
         * Tb710fuWifiNet.cpp already uses the same property for the interface it publishes.
         * The names are what proc_selfname() reports, so long ones are their first 16 characters. */
        if (step == nullptr) {
            aks->setProperty("NativeSandboxGrantProcess",
                             "contextstored,ContextStoreAgen,linkd,securityd,trustd,airportd,"
                             "bluetoothd,wifip2pd,audiomxd,pboard,LockScreen");
        }
        printf("TB710FU Services: AppleKeyStore %s\n", step ? step : "started");
    } else {
        printf("TB710FU Services: AppleKeyStore alloc failed\n");
    }

    if (aesParentOk) {
        if (IOService *aes = native_aes_allocate()) {
            const char *step = !aes->init() ? "init" : !aes->attach(resources) ? "attach" :
                               !aes->start(resources) ? "start" : nullptr;
            printf("TB710FU Services: SoftwareAES %s kat=%u reg=%u iface=%u\n",
                   step ? step : "started",
                   native_aes_kat_status, native_aes_registered, native_aes_interface_status);
        } else {
            printf("TB710FU Services: SoftwareAES alloc failed\n");
        }
    }

    /* Ethernet (en0): macOS IOTimeSyncFamily derives the TimeSync clock ID from an
     * IOEthernetInterface MAC; without en0, clocksyncd never publishes a clock and
     * WindowServer waits indefinitely on clocksyncd. Runs on its own worker thread. */
    if (tb710fu_ethernet_probe) {
        tb710fu_ethernet_probe();
    }

    /* WCN7850 Wi-Fi (wifi=1..5, default off): stage 1 powers the module, brings
     * up PCIe0 link/PHY and reads 17cb:1107; stage 2 loads m3/amss through
     * BHI/BHIe and enters MHI mission mode. Every stage fails closed, so an
     * unset boot argument leaves the radio untouched. */
    if (tb710fu_wifi_probe) {
        tb710fu_wifi_probe();
    }

    /* WCN7850 Bluetooth (bt=1..4, default off): GENI HSUART on QUP2 SE6,
     * QCA firmware download and a byte-level HCI service. bt=4 publishes the
     * IOService only; no IOBluetoothHostController is attached. */
    if (tb710fu_bluetooth_probe) {
        tb710fu_bluetooth_probe();
    }

    if (tb710fu_input_start) {
        tb710fu_input_start();
    }

    /* Extract and SHA-256 verify local A750 firmware from the NGPUADD2 RAM
     * addon synchronously here in bsd_init(), BEFORE kern_exec.c calls
     * native_gpu_addon_release() on first launchd execve. Hardware bring-up
     * runs later in cdc_display_thread once COM5 is live and root has settled. */
    if (tb710fu_a750_prepare_firmware) {
        tb710fu_a750_prepare_firmware();
    }

    unsigned video = 0;
    const bool videoRequested = PE_parse_boot_argn("vpu", &video, sizeof(video));
    if (videoRequested && video == 3) {
        tb710fu_iris_query_pas();
        tb710fu_iris_check_hfi_bootstrap();
    }

    /* Optional VPU firmware was staged separately. Validate its MDT layout
     * while the boot addon is still accessible. */
    if (tb710fu_iris_validate_boot_firmware) {
        const int firmware = tb710fu_iris_validate_boot_firmware();
        if (videoRequested && (video == 1 || video == 2)) {
            const int result = firmware ? firmware : tb710fu_iris_prepare_rails();
            printf("TB710FU Iris: rail bring-up result=%d\n", result);
            if (!result && video == 2) {
                const int clocks = tb710fu_iris_exercise_clocks();
                if (clocks) printf("TB710FU Iris: VideoCC cycle failed, rc=%d\n", clocks);
            }
        }
    }

    /* ADSP: reads adsp=1/2 boot-arg, pre-inflates adsp.mbn/adsp_dtb.mbn from the
     * NGPUADD2 RAM addon before launchd exec releases it, and starts GLINK. Runs
     * ahead of the battery so the PMIC GLINK channel can register before open. */
    if (tb710fu_adsp_probe) {
        tb710fu_adsp_probe();
    }

    /* Audio loads the AW88461 profiles before the boot addon is released.
     * Streaming starts on a separate thread after the CDC SMMU takeover. */
    if (tb710fu_audio_start) {
        tb710fu_audio_start();
    }

    /* SM8650 IRIS33 hardware video decoder/encoder + VideoToolbox paravirtualization. */
    if (tb710fu_iris33_start) {
        tb710fu_iris33_start();
    }

    /* Battery: reads battery=1 boot-arg and registers Tb710fuBattery (IOPMPowerSource)
     * over the ADSP PMIC GLINK transport for lock-screen / menu-bar charge state. */
    if (tb710fu_battery_start) {
        tb710fu_battery_start();
    }

    /* Sensors / ALS (tb710fu-als=1): pre-inflates sensors.pack from NGPUADD2 BEFORE
     * native_gpu_addon_release() and registers FastRPC + IPCRTR GLINK channels ahead
     * of ADSP boot so STK6B9X ambient light feeds smooth auto-brightness. */
    if (tb710fu_sensors_start) {
        tb710fu_sensors_start();
    }

    if (tb710fu_otg_start) {
        tb710fu_otg_start();
    }

    /* Camera / Virtual UVC (tb710fu-cam=1): Rear OV13B10 + Front GC13A2 via SM8650
     * CamSS + pure-kernel Virtual UVC 1.1 matched natively by UVCAssistant. */
    if (tb710fu_camera_start) {
        tb710fu_camera_start();
    }

    /* Display bring-up used to run here unconditionally, about 1.5 s before the
     * CDC worker reached platform-up: native-source-storage defers that worker by
     * 1500 ms, and this function runs right after bsd_init's storage hook. A panic
     * inside display bring-up then had no COM5 to report to - the panic loop
     * returns immediately when the controller was never started - so the boot
     * looked like a silent hang. The CDC worker now owns the call and runs it on
     * its own display thread only after the DWC3 poll loop answers EP0, which is
     * still far ahead of WindowServer. Nothing on a boot thread may start it. */
    if (tb710fu_cdc_owns_display == NULL || tb710fu_cdc_owns_display() == 0) {
        if (tb710fu_a750_start) {
            tb710fu_a750_start();
        }
        native_tb710fu_gop_display_start();
    } else {
        printf("TB710FU Services: GopDisplay deferred to the CDC worker\n");
    }

    resources->release();
}

/* ---------------------------------------------------------------------------
 * COM5 debug shell: ioreg <text>.
 *
 * Lives here because the registry plane is an IOKit symbol and this file is the
 * one C++ translation unit in the boot set that already links IOKit. CdcXnu.c
 * declares it weak, so a build without this archive answers "unavailable"
 * instead of failing to link.
 *
 * Recursive iteration over gIOServicePlane, one line per matching service, in
 * the same shape ioreg(8) prints: name, class, busy count, registration state.
 * The output is deliberately capped: the ring that carries it to COM5 holds
 * 64 KiB, and an unbounded dump would evict the transcripts around it.
 * ------------------------------------------------------------------------- */
namespace {

bool ioreg_contains(const char *text, const char *needle)
{
    if (!text || !needle || !needle[0]) {
        return false;
    }
    for (const char *start = text; *start; ++start) {
        const char *t = start;
        const char *n = needle;
        while (*t && *n && *t == *n) {
            ++t;
            ++n;
        }
        if (!*n) {
            return true;
        }
    }
    return false;
}

}

extern "C" void tb710fu_ioreg_dump(const char *filter)
{
    const unsigned limit = 64u;
    unsigned visited = 0u, shown = 0u, skipped = 0u;
    auto iterator = IORegistryIterator::iterateOver(gIOServicePlane,
                                                   kIORegistryIterateRecursively);
    if (!iterator) {
        printf("TB710FU IOREG: iterator unavailable\n");
        return;
    }
    printf("TB710FU IOREG: begin plane=IOService filter=%s\n",
           filter && filter[0] ? filter : "*");
    while (IORegistryEntry *entry = iterator->getNextObject()) {
        ++visited;
        const char *name = entry->getName();
        const OSMetaClass *meta = entry->getMetaClass();
        const char *className = meta ? meta->getClassName() : "?";
        if (filter && filter[0] && !ioreg_contains(name, filter) &&
            !ioreg_contains(className, filter)) {
            continue;
        }
        if (shown >= limit) {
            ++skipped;
            continue;
        }
        IOService *service = OSDynamicCast(IOService, entry);
        const IOOptionBits state = service ? service->getState() : 0u;
        printf("TB710FU IOREG: %s class=%s busy=%u registered=%u state=%x\n",
               name ? name : "?", className,
               service ? (unsigned)service->getBusyState() : 0u,
               (unsigned)((state & kIOServiceRegisteredState) != 0), (unsigned)state);
        ++shown;
    }
    printf("TB710FU IOREG: end visited=%u shown=%u skipped=%u\n", visited, shown, skipped);
#if !defined(IOKIT_ENABLE_SHARED_PTR)
    /* Without shared pointers OSPtr is a raw pointer and the created iterator is
     * owned by the caller; with them the local wrapper releases it. */
    iterator->release();
#endif
}
