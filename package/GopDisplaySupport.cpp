// SPDX-License-Identifier: BSD-2-Clause-Patent
// TB710FU macOS 27 GopFramebuffer observation and surface hooks (pl21).
//
// NativeLegacyDisplay.cpp calls these as plain C hooks. On iPadOS they came from
// the reference device's probe unit and from the family's own helpers; the macOS 27
// family helpers are prelinked kext functions this board cannot bind by address, so
// the IOSurface accessors are decoded from the reviewed 26C5035r stubs (six leaf
// loads: descriptor 0x30, width 0x58, height 0x60, stride 0x68, format 0x80,
// planes 0x98).
//
// pl47 turns the IOAV, vsync, refresh and swap-info hooks from no-ops into calls
// into the *live* IOAVFamily / IOMobileFramebufferLegacy code. Every target is
// derived from the runtime image itself (live metaclass minus the fixture VA) and
// checked before use, so a fileset that moves the code degrades to the pl46
// down-grade instead of trapping.
#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOMessage.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/pwr_mgt/IOPM.h>
#include <kern/clock.h>
#include <kern/thread_call.h>
#include <libkern/libkern.h>
#include <libkern/OSKextLib.h>
#include <vm/memory_types.h>
extern "C" void flush_dcache64(addr64_t addr, unsigned count, int phys);
extern "C" void clean_dcache64(addr64_t addr, unsigned count, int phys);
extern "C" vm_offset_t phystokv(uint64_t pa);
extern "C" boolean_t pmap_valid_address(uint64_t physical);
extern "C" unsigned int pmap_cache_attributes(ppnum_t pn);
#include <libkern/c++/OSArray.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSMetaClass.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSSet.h>
#include <libkern/c++/OSSymbol.h>
#include <pexpert/pexpert.h>
#include <sys/sysctl.h>
#include <ptrauth.h>
#include "GopDisplayTraits.h"
#include "Tb710fuInput/Tb710fuInput.h"
extern "C" {
#include "Tb710fuInput/Tb710fuBacklightCore.h"
}

namespace {
/* IOMobileFramebufferLegacy instance +0x2380 (26C5035r): the word
 * set_hotPlug_state_gated() stores and get_digital_out_state_gated() reads. */
constexpr unsigned kLegacyHotPlugState = 0x2380;

volatile uint64_t gFrames;
volatile uint64_t gTransfers;
volatile uint64_t gRetirements;
volatile uint64_t gVsyncSends;
volatile uint64_t gVsyncDelivered;
volatile uint64_t gVsyncObs[6];
volatile unsigned gVsyncObsHz;
volatile uint64_t gRelbufDelivered;
volatile uint64_t gHotplugSends;
volatile uint64_t gSwapInfoSends;
volatile uint64_t gSwapInfoDelivered;
volatile uint64_t gIoavRequests;
volatile uint64_t gIoavTimings;
volatile uint64_t gIoavColors;
volatile uint64_t gRejectedSurfaces;
volatile uint64_t gClientEntries;
volatile uint64_t gGuardHits;

/* pl52: one-shot latches. Every hook below fires hundreds of times per second
 * once the compositor is live, so each of the first occurrences prints once and
 * the totals are read back through the CDC "disp" verb instead. */
bool gClientLogged;
bool gClientObservedLogged;
bool gModeLogged[7];
bool gAcceptLogged;
bool gRejectLogged;
bool gSurfaceLogged;
bool gTransferOkLogged;
bool gTransferFailLogged;
bool gFrameLogged;
bool gRetireLogged;
uint32_t gSwapStagesSeen;

/* Relative positions in thousandths of the active image. Keep samples outside
 * the password field and report counts, never pixel values or addresses. */
struct PixelSampleRegion {
    const char *name;
    uint16_t left, right, top, bottom;
};
constexpr PixelSampleRegion kPixelSampleRegions[] = {
    {"upper-center", 420, 580, 70, 280},
    {"menu-right", 850, 985, 4, 19},
    {"center", 400, 600, 325, 420},
    {"background", 50, 180, 320, 820},
};
constexpr unsigned kPixelSampleGrid = 4;
constexpr unsigned kPixelSamplesPerRegion = kPixelSampleGrid * kPixelSampleGrid;
constexpr unsigned kPixelSampleRegionCount = sizeof(kPixelSampleRegions) / sizeof(*kPixelSampleRegions);
constexpr unsigned kPixelSampleCount = kPixelSampleRegionCount * kPixelSamplesPerRegion;
struct PixelSampleCounts {
    unsigned sourceBlack, scanoutBlack, sourceGreen, scanoutGreen;
    unsigned sourceChanged, scanoutMismatch;
};
struct PixelSampleResult {
    uint64_t frame, timeUs, sourceStride, sourceOffset, scanoutStride;
    uint32_t format, width, height;
    PixelSampleCounts counts[kPixelSampleRegionCount];
};
uint32_t gPixelSampleEnabled;
uint64_t gPixelSampleFrame;
uint32_t gPixelSampleLocked;
PixelSampleResult gPixelSampleResult;
uint64_t gPixelSampleReports;
uint64_t gPixelSampleChangedFrames;
uint64_t gPixelSampleMismatchFrames;

bool pixelSampleLayout(const volatile void *address, uint64_t length, uint64_t stride,
                       uint32_t width, uint32_t height)
{
    const uint64_t rowBytes = uint64_t(width) * sizeof(uint32_t);
    return address && width && height && rowBytes <= length && rowBytes <= stride &&
           height - 1 <= (length - rowBytes) / stride && length <= UINTPTR_MAX - uintptr_t(address);
}

void pixelSamplePoint(unsigned region, unsigned point, uint32_t width, uint32_t height,
                      uint64_t &x, uint64_t &y)
{
    const auto &r = kPixelSampleRegions[region];
    const unsigned column = point % kPixelSampleGrid;
    const unsigned row = point / kPixelSampleGrid;
    x = uint64_t(width) * (r.left + (r.right - r.left) * column / (kPixelSampleGrid - 1)) / 1000;
    y = uint64_t(height) * (r.top + (r.bottom - r.top) * row / (kPixelSampleGrid - 1)) / 1000;
}

bool pixelSampleBlack(uint32_t pixel)
{
    return (pixel & 0x00f8f8f8u) == 0;
}

bool pixelSampleGreen(uint32_t pixel)
{
    const unsigned red = (pixel >> 16) & 0xff;
    const unsigned green = (pixel >> 8) & 0xff;
    const unsigned blue = pixel & 0xff;
    return green >= 32 && green > red + 16 && green > blue + 16;
}

bool lockPixelSampleResult()
{
    return !__atomic_exchange_n(&gPixelSampleLocked, 1, __ATOMIC_ACQUIRE);
}

void unlockPixelSampleResult()
{
    __atomic_store_n(&gPixelSampleLocked, 0, __ATOMIC_RELEASE);
}

constexpr unsigned kFrameWidth = 120;
constexpr unsigned kFrameHeight = 75;
enum FrameState : uint32_t { kFrameIdle, kFrameArmed, kFrameCapturing, kFrameReady };
uint32_t gFrameState;
uint32_t gFrameCommandLock;
struct FrameCapture {
    uint64_t timeUs;
    uint32_t id, format, width, height;
    uint16_t source[kFrameHeight][kFrameWidth];
    uint16_t scanout[kFrameHeight][kFrameWidth];
};
// Owned by the kernel-lifetime GOP service, allocated only by the first arm.
FrameCapture *gFrameCapture;

bool frameCaptureRequested()
{
    uint32_t requested = 0;
    return PE_parse_boot_argn("tb710fu-gop-frame", &requested, sizeof(requested)) && requested == 1;
}

template <typename ReadPixel>
void frameThumbnail(uint16_t (&image)[kFrameHeight][kFrameWidth], uint32_t width, uint32_t height,
                    uint64_t stride, ReadPixel readPixel)
{
    for (unsigned y = 0; y < kFrameHeight; ++y) {
        const uint64_t rowOffset = ((2u * y + 1u) * uint64_t(height) / (2u * kFrameHeight)) * stride;
        for (unsigned x = 0; x < kFrameWidth; ++x) {
            const uint64_t offset = rowOffset + ((2u * x + 1u) * uint64_t(width) / (2u * kFrameWidth)) * 4u;
            const uint32_t pixel = readPixel(offset);
            image[y][x] = uint16_t(((pixel >> 8) & 0xf800u) | ((pixel >> 5) & 0x07e0u) | ((pixel >> 3) & 0x001fu));
        }
    }
}

bool frameReadNumber(const char *&arg, uint32_t &value)
{
    if (*arg < '0' || *arg > '9') return false;
    value = 0;
    do {
        const uint32_t digit = *arg++ - '0';
        if (value > (UINT32_MAX - digit) / 10u) return false;
        value = value * 10u + digit;
    } while (*arg >= '0' && *arg <= '9');
    return true;
}

bool frameReadArgs(const char *arg, uint32_t &id, bool &scanout, uint32_t &row)
{
    if (strncmp(arg, "read ", 5) != 0) return false;
    arg += 5;
    if (!frameReadNumber(arg, id) || *arg++ != ' ') return false;
    scanout = strncmp(arg, "dst ", 4) == 0;
    if (!scanout && strncmp(arg, "src ", 4) != 0) return false;
    arg += 4;
    return frameReadNumber(arg, row) && *arg == '\0' && row < kFrameHeight;
}

void frameCommandError(void (*emit)(const char *, size_t), const char *reason)
{
    char line[80];
    const int bytes = snprintf(line, sizeof(line), "TB710FU FRAME error reason=%s\n", reason);
    if (bytes > 0 && size_t(bytes) < sizeof(line)) emit(line, size_t(bytes));
}

/* The swap lifecycle counters live in the generated NativeLegacyDisplay
 * translation unit (extern "C" globals, so the same link unit resolves them):
 *   native_legacy_swapstat[0..15]  validated, kicks, in-flight, not-ready,
 *                                  no-head, latch-busy, fence waits, copies,
 *                                  blank frames, flips, latches, retires,
 *                                  slow (us), longest (us), total (us), depth
 *   native_legacy_formats[0..9]    'BGRA', '&BGA', 'RGhA', refused, last refused
 *                                  format, direct flips, GPU 8-bit, GPU half,
 *                                  CPU 8-bit, CPU half
 *   native_legacy_direct[0..13]    flips, mapped, map failures, slow latches,
 *                                  longest (us), total (us), released, copies,
 *                                  boot flips, GPU waits, wait total (us),
 *                                  longest wait (us), waits >= 250 ms, >= 8 ms
 *   native_legacy_surfaces[0..13]  distinct surfaces, swaps checked, then
 *                                  allocation/segments/largest for the first four
 * The definitions live in the generated NativeLegacyDisplay translation unit and
 * are declared at file scope below, outside this unnamed namespace: an extern
 * declaration inside an unnamed namespace would acquire internal linkage. */

uintptr_t surfaceField(OSObject *surface, unsigned offset, unsigned width)
{
    uintptr_t value = 0;
    if (!surface) {
        return 0;
    }
    memcpy(&value, (const unsigned char *)surface + offset, width);
    return value;
}

/* ---- pl47: live IOAVFamily element construction ----------------------------
 *
 * NativeLegacyDisplay::publishDisplayAttributes() builds the timing and colour
 * elements macOS reads the display mode from, and publishes "DisplayAttributes"
 * only when both exist. pl46 left both hooks returning nullptr, which is exactly
 * the "display attributes not published" line on COM5.
 *
 * 26C5035r evidence (prelinked IOAVFamily, disassembled from the pl45b image;
 * the fixture addresses below are that image minus its 0xf00000000 image-base
 * difference from the reviewed ABI fixture):
 *
 *   IOAVVideoTimingElement::withData (0xfffffe000a7e8d68) allocates through
 *   gMetaClass.alloc and then calls initWithData through the *live* vtable:
 *     ldr x16,[x0]            ; object vptr, pacda/0xcda1
 *     add x16,x16,#0x170      ; address-point offset
 *     ldr x8,[x16]
 *     blraa x8,x16(0xf722)
 *   i.e. initWithData is virtual at address-point offset 0x170 with slot
 *   diversity 0xf722, so the live table of the allocated object is authoritative.
 *   setColorElements is virtual at address-point offset 0x1a0 with diversity
 *   0x828c (it retains the array into +0x70 and prunes the element IDs).
 *
 *   IOAVVideoColorElement::withCapabilities (0xfffffe000a7e80c0) is NOT virtual:
 *   the 61-word colour vtable (__ZTV21IOAVVideoColorElement .. +0x1e8) contains
 *   neither it nor its initWithData, and the function itself builds an
 *   IOAVVideoColorData on the stack and calls withData/initWithData directly.
 *   It is therefore called at its live text address, after checking the arm64e
 *   prologue, and the returned object's vptr is checked against the live colour
 *   table before it is handed to the display.
 *
 * The slide comes from the two IOAV metaclasses (their fixture addresses are in
 * __DATA, which XnuPrelink does not move): live - fixture must agree for both
 * classes and be page aligned. Nothing here is called unless that holds. */
constexpr uintptr_t kIoavTimingMetaClassFixture = 0xfffffe000cc1c3d8ull;
constexpr uintptr_t kIoavColorMetaClassFixture = 0xfffffe000cc1c3b0ull;
constexpr uintptr_t kIoavTimingVtableFixture = 0xfffffe00084fd1c0ull;
constexpr uintptr_t kIoavColorVtableFixture = 0xfffffe00084fcec0ull;
constexpr uintptr_t kIoavColorFactoryFixture = 0xfffffe000a7e80c0ull;
constexpr uintptr_t kIoavTimingInitWithDataSlot = 0x170;
constexpr uint16_t kIoavTimingInitWithDataDiversity = 0xf722;
constexpr uintptr_t kIoavTimingSetColorElementsSlot = 0x1a0;
constexpr uint16_t kIoavTimingSetColorElementsDiversity = 0x828c;
constexpr uint16_t kMetaClassBaseDiversity = 0xcda1; /* "_ZTV15OSMetaClassBase" */

/* IOMobileFramebufferLegacy 26C5035r senders, same fixture base:
 *   swap_notify_dispatch_gated(self, timestamp, continuous host time, interval)
 *     sends the six-word display-refresh message to the clients queued at +0x2078;
 *     without it the render server never sees a vblank.
 *   setDisplayRefreshProperties(self) publishes IOMFBDisplayRefresh; without it
 *     WindowServer falls back to its own 1/60 s heartbeat.
 *   swap_info_notify_dispatch(self, SwapInfoBlob *) forwards swap statistics. */
constexpr uintptr_t kLegacySwapNotifyDispatchFixture = 0xfffffe000ac2e678ull;
constexpr uintptr_t kLegacyRefreshPropertiesFixture = 0xfffffe000ac329d0ull;
constexpr uintptr_t kLegacySwapInfoDispatchFixture = 0xfffffe000ac2e844ull;
constexpr unsigned kLegacyNotifyObjectOffset = 0x2108;

bool gIoavProbed;
bool gIoavReady;
bool gIoavSlideValid;
uintptr_t gIoavSlide;
bool gVsyncLogged;
bool gRefreshLogged;
bool gSwapInfoLogged;

const OSMetaClass *ioavMetaClass(const char *className)
{
    const OSSymbol *symbol = OSSymbol::withCString(className);
    if (!symbol) {
        return nullptr;
    }
    const OSMetaClass *meta = OSMetaClass::getMetaClassWithName(symbol);
    symbol->release();
    return meta;
}

/* A PAC-stripped or plain live address of this image: canonical kernel VA. */
bool ioavCanonical(uintptr_t address)
{
    return (address >> 48) == 0xffffull && (address & 1u) == 0;
}

/* Every target below starts with `bti c` (0xd503245f) in 26C5035r. Requiring it
 * proves the computed address is a function entry and not a data word. */
bool ioavTextLooksLive(uintptr_t address)
{
    if (!ioavCanonical(address) || (address & 3u) != 0) {
        return false;
    }
    uint32_t word = 0;
    memcpy(&word, (const void *)address, sizeof(word));
    return word == 0xd503245fu;
}

bool ioavPrepare(void)
{
    if (gIoavProbed) {
        return gIoavReady;
    }
    gIoavProbed = true;
    OSReturn loaded = OSKextLoadKextWithIdentifier("com.apple.iokit.IOAVFamily");
    const OSMetaClass *timing = ioavMetaClass("IOAVVideoTimingElement");
    const OSMetaClass *color = ioavMetaClass("IOAVVideoColorElement");
    printf("TB710FU GopDisplay: IOAV load=%x meta timing=%p color=%p\n",
           loaded, (void *)timing, (void *)color);
    if (!timing || !color) {
        return false;
    }
    uintptr_t timingAddress = (uintptr_t)timing;
    uintptr_t colorAddress = (uintptr_t)color;
    if (!ioavCanonical(timingAddress) || !ioavCanonical(colorAddress)) {
        printf("TB710FU GopDisplay: IOAV bad metaclass\n");
        return false;
    }
    uintptr_t timingSlide = timingAddress - kIoavTimingMetaClassFixture;
    uintptr_t colorSlide = colorAddress - kIoavColorMetaClassFixture;
    if (timingSlide != colorSlide || (timingSlide & 0x3fffull) != 0 ||
        timingSlide > 0x100000000000ull) {
        printf("TB710FU GopDisplay: IOAV slide mismatch %llx/%llx\n",
               (unsigned long long)timingSlide, (unsigned long long)colorSlide);
        return false;
    }
    gIoavSlide = timingSlide;
    gIoavSlideValid = true;
    gIoavReady = true;
    printf("TB710FU GopDisplay: IOAV slide=%llx\n", (unsigned long long)gIoavSlide);
    return true;
}

/* Authenticate the object's vptr exactly as the family does: ASDA key, address
 * discrimination on `this`, root discriminator 0xcda1. The strip first rejects a
 * word that is not a kernel pointer without authenticating it. */
uintptr_t ioavObjectVtable(OSObject *object)
{
    uintptr_t raw = 0;
    memcpy(&raw, (const void *)object, sizeof(raw));
    uintptr_t stripped = (uintptr_t)ptrauth_strip((void *)raw, ptrauth_key_cxx_vtable_pointer);
    if (!ioavCanonical(stripped) || (stripped & 7u) != 0) {
        return 0;
    }
    uintptr_t vtable = (uintptr_t)ptrauth_auth_data((void *)raw, ptrauth_key_cxx_vtable_pointer,
                                                    ptrauth_blend_discriminator(object, kMetaClassBaseDiversity));
    /* AUTDA of a word signed with another modifier returns a corrupted pointer
     * rather than trapping; the authenticated value must equal the stripped one. */
    if (vtable != stripped) {
        return 0;
    }
    return vtable;
}

/* One live virtual entry: signed with the slot's own address + diversity, then
 * re-signed for this call (the pattern proven in pl45b). */
template <typename Fn>
Fn ioavEntry(uintptr_t vtable, uintptr_t offset, uint16_t diversity)
{
    const volatile uint64_t *slot = (const volatile uint64_t *)(vtable + offset);
    uintptr_t signedEntry = (uintptr_t)slot[0];
    uintptr_t target = (uintptr_t)ptrauth_strip((void *)signedEntry, ptrauth_key_function_pointer);
    if (!ioavCanonical(target) || (target & 3u) != 0) {
        return nullptr;
    }
    void *entry = ptrauth_auth_and_resign((void *)signedEntry, ptrauth_key_function_pointer,
                                          ptrauth_blend_discriminator((void *)(uintptr_t)slot, diversity),
                                          ptrauth_key_function_pointer, 0);
    if ((uintptr_t)ptrauth_strip(entry, ptrauth_key_function_pointer) != target) {
        return nullptr;
    }
    return (Fn)(uintptr_t)entry;
}

template <typename Fn>
Fn legacyFamilyFunction(uintptr_t fixtureAddress)
{
    if (!ioavPrepare() || !gIoavSlideValid) {
        return nullptr;
    }
    uintptr_t address = fixtureAddress + gIoavSlide;
    if (!ioavTextLooksLive(address)) {
        return nullptr;
    }
    return reinterpret_cast<Fn>(
        ptrauth_sign_unauthenticated(reinterpret_cast<void *>(address),
                                     ptrauth_key_function_pointer, 0));
}
}  // namespace

/* Swap lifecycle counters owned by the generated NativeLegacyDisplay object.
 * extern "C" at file scope, because the definitions are extern "C" globals in
 * that translation unit. */
extern "C" {
extern volatile uint32_t native_legacy_swapstat[16];
extern volatile uint32_t native_legacy_formats[10];
extern volatile uint32_t native_legacy_direct[14];
extern volatile uint32_t native_legacy_surfaces[14];
extern volatile uint64_t native_legacy_c2_stats[8];
extern volatile uint32_t native_legacy_scan_return[3];
extern volatile uint32_t native_legacy_frame_lag[8];
extern volatile uint64_t native_legacy_pipe_stats[8];
extern volatile uint64_t native_legacy_e1_stats[8];
}

extern "C" bool native_legacy_pages_uncached(const uint64_t *pages4k, unsigned count)
{
    if (!pages4k || !count) return false;
    for (unsigned i = 0; i < count; ++i) {
        const uint64_t page = pages4k[i] & ~0xfffull;
        if (!pmap_valid_address(page)) continue;
        if (!(pmap_cache_attributes(static_cast<ppnum_t>(page >> 12)) & VM_MEM_NOT_CACHEABLE)) {
            return false;
        }
    }
    return true;
}

extern "C" void native_legacy_clean_direct_descriptor(IOMemoryDescriptor *memory, uint64_t offset, uint64_t bytes)
{
    if (!memory || !bytes) return;
    const uint64_t total = memory->getLength();
    if (offset >= total) return;
    uint64_t end = offset + bytes;
    if (end < offset || end > total) end = total;
    __asm__ volatile("dsb sy" ::: "memory");
    for (uint64_t at = offset; at < end;) {
        IOByteCount segLen = 0;
        const addr64_t pa = memory->getPhysicalSegment(at, &segLen, kIOMemoryMapperNone);
        if (!pa || !segLen) break;
        uint64_t take = segLen;
        if (take > end - at) take = end - at;
        if (pmap_valid_address(pa)) {
            uint64_t done = 0;
            while (done < take) {
                const unsigned chunk = (take - done > 0x100000u) ? 0x100000u : static_cast<unsigned>(take - done);
                const vm_offset_t kv = phystokv(pa + done);
                if (kv) clean_dcache64(static_cast<addr64_t>(kv), chunk, 0);
                done += chunk;
            }
        }
        at += take;
    }
    __asm__ volatile("dsb sy" ::: "memory");
}

extern "C" __attribute__((noreturn)) void native_legacy_backend_guard(unsigned slot, void *object, void *returnAddress)
{
    gGuardHits = gGuardHits + 1;
    panic("TB710FU GopDisplay: unowned IOMobileFramebufferLegacy slot %u entered (object %p, caller %p); "
          "the live vtable was not adopted", slot, object, returnAddress);
}

extern "C" IOMemoryDescriptor *native_legacy_surface_descriptor(OSObject *surface)
{
    return (IOMemoryDescriptor *)surfaceField(surface, TB710FU_GOP_SURFACE_DESCRIPTOR,
                                              TB710FU_GOP_SURFACE_DESCRIPTOR_WIDTH);
}

extern "C" uint64_t native_legacy_surface_width(OSObject *surface)
{
    return surfaceField(surface, TB710FU_GOP_SURFACE_WIDTH, TB710FU_GOP_SURFACE_WIDTH_WIDTH);
}

extern "C" uint64_t native_legacy_surface_height(OSObject *surface)
{
    return surfaceField(surface, TB710FU_GOP_SURFACE_HEIGHT, TB710FU_GOP_SURFACE_HEIGHT_WIDTH);
}

extern "C" uint64_t native_legacy_surface_stride(OSObject *surface)
{
    uint64_t stride = surfaceField(surface, TB710FU_GOP_SURFACE_STRIDE, TB710FU_GOP_SURFACE_STRIDE_WIDTH);
    uint32_t planeCount = (uint32_t)surfaceField(surface, TB710FU_GOP_SURFACE_PLANES, TB710FU_GOP_SURFACE_PLANES_WIDTH);
    if (surface && planeCount >= 1) {
        /* 26C5035r IOSurface plane table at +0x180 (count at +0x188), 56-byte
         * entries. The entry layout was resolved symbol-for-symbol from the
         * pl92 prelinked kernel's IOSurface accessors (each loads one entry
         * word and falls back to the legacy surface field for plane 0):
         *   +0x00 getPlaneWidth        +0x08 getPlaneHeight
         *   +0x10 getPlaneBase         <- kIOSurfacePlaneBase, the baseOffset
         *   +0x18 getPlaneOffset       <- kIOSurfacePlaneOffset (secondary)
         *   +0x20 getPlaneBytesPerRow  <- the real row stride (12800)
         *   +0x28 getPlaneSize         <- kIOSurfacePlaneSize, planeAllocSize
         *   +0x30 getPlaneBytesPerElement (u16)
         * pl93-5g-srgb logged plane0_offset=26279936 because +0x28 was read as
         * the offset; that word is getPlaneSize (the allocation size), NOT the
         * baseOffset. The baseOffset is +0x10 (getPlaneBase). +0x68 on the
         * surface itself holds the pixel width (3200), so the plane table's
         * +0x20 (12800) is the stride scanout must use. */
        uintptr_t planes = surfaceField(surface, 0x180u, 8u);
        uint32_t allocCount = (uint32_t)surfaceField(surface, 0x188u, 4u);
        if (planes && (planes >> 48) == 0xffffull && allocCount >= 1) {
            const unsigned char *plane0 = (const unsigned char *)planes;
            uint64_t planeStride = 0;   /* +0x20 getPlaneBytesPerRow */
            uint64_t planeBase = 0;     /* +0x10 getPlaneBase == baseOffset */
            memcpy(&planeStride, plane0 + 0x20u, sizeof(planeStride));
            memcpy(&planeBase, plane0 + 0x10u, sizeof(planeBase));
            static bool logged = false;
            if (!logged) {
                logged = true;
                /* One-shot dump of every 64-bit word of plane[0] so the exact
                 * baseOffset is confirmed on hardware, not inferred. */
                uint64_t w[7] = {};
                for (unsigned i = 0; i < 7; ++i) {
                    memcpy(&w[i], plane0 + i * 8u, sizeof(w[i]));
                }
                printf("TB710FU GopDisplay: plane0 words +00=%llu +08=%llu +10=%llu "
                       "+18=%llu +20=%llu +28=%llu +30=%llu\n",
                       (unsigned long long)w[0], (unsigned long long)w[1],
                       (unsigned long long)w[2], (unsigned long long)w[3],
                       (unsigned long long)w[4], (unsigned long long)w[5],
                       (unsigned long long)w[6]);
                printf("TB710FU GopDisplay: planar stride raw=%llu plane0_stride=%llu "
                       "plane0_baseOffset=%llu plane0_size=%llu\n",
                       (unsigned long long)stride, (unsigned long long)planeStride,
                       (unsigned long long)planeBase, (unsigned long long)w[5]);
            }
            if (planeStride > stride) {
                stride = planeStride;
            }
        }
    }
    return stride;
}

extern "C" uint64_t native_legacy_surface_base_offset(OSObject *surface)
{
    const uint32_t planeCount = (uint32_t)surfaceField(
        surface, TB710FU_GOP_SURFACE_PLANES, TB710FU_GOP_SURFACE_PLANES_WIDTH);

    if (!surface || planeCount == 0u) return 0;
    const uintptr_t planes = surfaceField(surface, 0x180u, 8u);
    const uint32_t allocCount = (uint32_t)surfaceField(surface, 0x188u, 4u);
    if (!planes || (planes >> 48) != 0xffffull || allocCount == 0u) return UINT64_MAX;

    uint64_t baseOffset = 0;
    memcpy(&baseOffset, (const unsigned char *)planes + 0x10u, sizeof(baseOffset));
    return baseOffset;
}

extern "C" uint64_t native_legacy_surface_allocation(OSObject *surface)
{
    IOMemoryDescriptor *memory = native_legacy_surface_descriptor(surface);
    return memory ? (uint64_t)memory->getLength() : 0;
}

extern "C" uint32_t native_legacy_surface_format(OSObject *surface)
{
    return (uint32_t)surfaceField(surface, TB710FU_GOP_SURFACE_FORMAT, TB710FU_GOP_SURFACE_FORMAT_WIDTH);
}

extern "C" uint32_t native_legacy_surface_planes(OSObject *surface)
{
    return (uint32_t)surfaceField(surface, TB710FU_GOP_SURFACE_PLANES, TB710FU_GOP_SURFACE_PLANES_WIDTH);
}

static bool add_brightness_range(OSDictionary *parameters, const char *name,
                                 uint32_t min, uint32_t max, uint32_t value)
{
    OSDictionary *range = OSDictionary::withCapacity(3);
    if (!range) return false;
    OSNumber *minimum = OSNumber::withNumber(min, 32);
    OSNumber *maximum = OSNumber::withNumber(max, 32);
    OSNumber *initial = OSNumber::withNumber(value, 32);
    const bool ok = minimum && maximum && initial &&
                    range->setObject("min", minimum) && range->setObject("max", maximum) &&
                    range->setObject("value", initial) && parameters->setObject(name, range);
    OSSafeReleaseNULL(minimum);
    OSSafeReleaseNULL(maximum);
    OSSafeReleaseNULL(initial);
    range->release();
    return ok;
}

extern "C" bool native_legacy_publish_brightness(IOService *display)
{
    int percent = 0;
    if (!tb710fu_backlight_start_native(&percent)) return false;
    OSDictionary *parameters = OSDictionary::withCapacity(2);
    if (!parameters) return false;
    const unsigned level = tb710fu_backlight_level_for_percent(static_cast<unsigned>(percent));
    const unsigned ceiling = TB710FU_BACKLIGHT_MAX_NITS * 1000u;
    const unsigned initial = tb710fu_backlight_milli_nits_for_level(level, TB710FU_BACKLIGHT_MAX_NITS);
    const bool ok = add_brightness_range(parameters, "brightness", 1u, TB710FU_SY7758_MAX_LEVEL, level) &&
                    add_brightness_range(parameters, "BrightnessMilliNits", 1u, ceiling, initial) &&
                    display->setProperty("IODisplayParameters", parameters) &&
                    display->setProperty("external", false) &&
                    display->setProperty("backlight-control", true);
    parameters->release();
    return ok;
}

static uint64_t gApiPowerOff;
static uint64_t gApiPowerOn;
static uint64_t gApiPowerFailed;
static uint64_t gApiPowerSkipped;

namespace {
uint32_t gWranglerObservationStarted;
uint32_t gWranglerAttached;
int gWranglerDesired;
bool gWranglerOwnsOff;
thread_call_t gWranglerBacklightCall;

void applyWranglerBacklight(thread_call_param_t, thread_call_param_t)
{
    const bool on = __atomic_load_n(&gWranglerDesired, __ATOMIC_ACQUIRE) != 0;
    if (on) {
        if (gWranglerOwnsOff && tb710fu_backlight_power(true)) gWranglerOwnsOff = false;
    } else if (!tb710fu_backlight_is_off() && tb710fu_backlight_power(false)) {
        gWranglerOwnsOff = true;
    }
}

IOReturn wranglerPowerChanged(void *, void *, UInt32 message, IOService *, void *argument, vm_size_t size)
{
    if (message != kIOMessageDeviceWillPowerOff && message != kIOMessageDeviceHasPoweredOn) {
        return kIOReturnUnsupported;
    }
    if (!argument || size < sizeof(IOPowerStateChangeNotification)) return kIOReturnBadArgument;
    const auto *notification = static_cast<const IOPowerStateChangeNotification *>(argument);
    const auto state = notification->stateNumber;
    const bool on = message == kIOMessageDeviceHasPoweredOn;
    printf("TB710FU GopDisplay: wrangler power %s state=%lu apply=%u\n",
           on ? "up" : "down", static_cast<unsigned long>(state), gWranglerBacklightCall ? 1u : 0u);
    // Match the display sleep and wake ordinals used by IOPMrootDomain. Leave dim alone.
    if (gWranglerBacklightCall && ((on && state == 4) || (!on && state <= 2))) {
        __atomic_store_n(&gWranglerDesired, on ? 1 : 0, __ATOMIC_RELEASE);
        thread_call_enter(gWranglerBacklightCall);
    }
    return kIOReturnSuccess;
}

bool wranglerMatched(void *, void *, IOService *wrangler, IONotifier *)
{
    if (__atomic_exchange_n(&gWranglerAttached, 1u, __ATOMIC_ACQ_REL)) return true;
    if (!wrangler->registerInterest(gIOGeneralInterest, wranglerPowerChanged, nullptr)) {
        __atomic_store_n(&gWranglerAttached, 0u, __ATOMIC_RELEASE);
        return false;
    }
    printf("TB710FU GopDisplay: IODisplayWrangler power observer registered\n");
    return true;
}

void startWranglerObservation()
{
    if (__atomic_exchange_n(&gWranglerObservationStarted, 1u, __ATOMIC_ACQ_REL)) return;
    unsigned mode = 1;
    PE_parse_boot_argn("tb710fu-backlight", &mode, sizeof(mode));
    if (mode == 2) {
        gWranglerBacklightCall = thread_call_allocate_with_options(applyWranglerBacklight, nullptr,
            THREAD_CALL_PRIORITY_KERNEL, THREAD_CALL_OPTIONS_ONCE);
    }
    OSDictionary *matching = IOService::serviceMatching("IODisplayWrangler");
    if (matching) {
        (void)IOService::addMatchingNotification(gIOFirstMatchNotification, matching, wranglerMatched, nullptr);
        matching->release();
    }
}
} // namespace

extern "C" void native_legacy_api_power_observed(uint32_t skip, uint32_t powered, int status)
{
    uint64_t *counter = powered ? &gApiPowerOn : &gApiPowerOff;
    if (status) counter = &gApiPowerFailed;
    else if (skip) counter = &gApiPowerSkipped;
    __atomic_fetch_add(counter, 1u, __ATOMIC_RELAXED);
}

namespace {
volatile uintptr_t gBootScanoutVa = 0;
uint64_t gBootScanoutBytes = 0;
}

extern "C" bool native_legacy_gop_mapping_observed(IOService *display, IOMemoryMap *mapping,
                                                   uint32_t width, uint32_t height)
{
    if (!display || !mapping || !width || !height) {
        return false;
    }
    uint32_t sample = 0;
    PE_parse_boot_argn("tb710fu-gop-sample", &sample, sizeof(sample));
    __atomic_store_n(&gPixelSampleEnabled, sample == 1, __ATOMIC_RELAXED);
    gBootScanoutBytes = (uint64_t)mapping->getLength();
    __atomic_store_n(&gBootScanoutVa, (uintptr_t)mapping->getVirtualAddress(), __ATOMIC_RELEASE);
    return mapping->getVirtualAddress() != 0 && mapping->getLength() != 0;
}

extern "C" void tb710fu_gop_blank_now(void)
{
    const uintptr_t va = __atomic_load_n(&gBootScanoutVa, __ATOMIC_ACQUIRE);
    const uint64_t bytes = gBootScanoutBytes;
    if (!va || !bytes || (bytes & 3u) != 0) {
        return;
    }
    volatile uint32_t *pixels = reinterpret_cast<volatile uint32_t *>(va);
    const uint64_t count = bytes / 4u;
    for (uint64_t i = 0; i < count; ++i) {
        pixels[i] = 0xff000000u;
    }
    flush_dcache64((addr64_t)va, (unsigned)bytes, false);
    __asm__ volatile("dsb sy" ::: "memory");
}

namespace {
int gBlankPowerMode = -1;
int gBlankDesired = 1;
uint32_t gBlankOwnsOff = 0;
thread_call_t gBlankBacklightCall = nullptr;

void applyBlankBacklight(thread_call_param_t, thread_call_param_t)
{
    const bool on = __atomic_load_n(&gBlankDesired, __ATOMIC_ACQUIRE) != 0;
    if (on) {
        if (__atomic_load_n(&gBlankOwnsOff, __ATOMIC_ACQUIRE) && tb710fu_backlight_power(true)) {
            __atomic_store_n(&gBlankOwnsOff, 0u, __ATOMIC_RELEASE);
            printf("TB710FU GopDisplay: blank wake -> backlight ON\n");
        }
    } else if (!tb710fu_backlight_is_off() && tb710fu_backlight_power(false)) {
        __atomic_store_n(&gBlankOwnsOff, 1u, __ATOMIC_RELEASE);
        printf("TB710FU GopDisplay: blank sleep -> backlight OFF\n");
    }
}
} // namespace

extern "C" void native_legacy_blank_power(bool off)
{
    if (gBlankPowerMode < 0) {
        unsigned mode = 1;
        PE_parse_boot_argn("tb710fu-backlight", &mode, sizeof(mode));
        gBlankPowerMode = (int)mode;
        if (gBlankPowerMode >= 1 && !gBlankBacklightCall) {
            gBlankBacklightCall = thread_call_allocate_with_options(
                applyBlankBacklight, nullptr, THREAD_CALL_PRIORITY_KERNEL, THREAD_CALL_OPTIONS_ONCE);
        }
    }
    if (gBlankPowerMode < 1 || !gBlankBacklightCall) return;
    // A frame can arrive before the OFF call runs, or during its I2C
    // transfer. Publish both edges even before the worker owns the blank.
    // THREAD_CALL_OPTIONS_ONCE re-runs a busy call after the current pass.
    const int desired = off ? 0 : 1;
    if (__atomic_exchange_n(&gBlankDesired, desired, __ATOMIC_ACQ_REL) != desired ||
        (!off && __atomic_load_n(&gBlankOwnsOff, __ATOMIC_ACQUIRE))) {
        thread_call_enter(gBlankBacklightCall);
    }
}

extern "C" void native_legacy_power_transition(bool on)
{
    static int lastState = -1;
    const int next = on ? 1 : 0;
    if (on) {
        // Cancel older queued blank requests even when the panel still
        // appears on. Leave unrelated manual blanking to its owner.
        native_legacy_blank_power(false);
        if (gWranglerBacklightCall &&
            !__atomic_exchange_n(&gWranglerDesired, 1, __ATOMIC_ACQ_REL))
            thread_call_enter(gWranglerBacklightCall);
    }
    if (lastState == next && tb710fu_backlight_is_off() == !on) {
        return;
    }
    if (!on) {
        tb710fu_gop_blank_now();
    }
    const bool applied = tb710fu_backlight_power(on);
    if (applied) lastState = next;
    printf("TB710FU GopDisplay: pm transition -> %s applied=%u\n", on ? "ON" : "OFF", applied ? 1u : 0u);
}

extern "C" void native_legacy_registration_observed(IOService *display)
{
    if (display) {
        printf("TB710FU GopDisplay: registered %s\n", display->getName());
        startWranglerObservation();
    }
}

extern "C" void native_legacy_swap_stage(unsigned stage)
{
    /* pl52: the display raises stage 1 on the flip and further stages on later
     * paths; recording which ones were reached separates "the swap never got
     * here" from "the swap got here and the scanout did not follow". */
    if (stage < 32 && !(gSwapStagesSeen & (1u << stage))) {
        gSwapStagesSeen |= 1u << stage;
        printf("TB710FU GopDisplay: swap stage %u reached\n", stage);
    }
}

extern "C" void native_legacy_client_enter(task_t task, uint32_t type)
{
    gClientEntries = gClientEntries + 1;
    if (!gClientLogged) {
        gClientLogged = true;
        printf("TB710FU GopDisplay: first user client entry type=%u task=%p\n",
               (unsigned)type, (void *)task);
    }
}

extern "C" void native_legacy_client_observed(IOReturn status, IOUserClient *client)
{
    if (!gClientObservedLogged) {
        gClientObservedLogged = true;
        printf("TB710FU GopDisplay: first user client status=%x client=%p entries=%llu\n",
               (unsigned)status, (void *)client, (unsigned long long)gClientEntries);
    }
}

extern "C" void native_legacy_mode_observed(unsigned which, uint32_t first, uint32_t second,
                                            IOReturn status)
{
    /* The six macOS IOMFB display-client entry points, in the order
     * setDigitalOutMode, setDisplayDevice, setGammaTable, setColorRemapMode,
     * getColorRemapMode, swapSetColorMatrix. A first call that answers
     * kIOReturnUnsupported here is the reason WindowServer never presents. */
    if (which < 7 && !gModeLogged[which]) {
        gModeLogged[which] = true;
        printf("TB710FU GopDisplay: first mode call %u args=%08x/%08x status=%x\n",
               which, (unsigned)first, (unsigned)second, (unsigned)status);
    }
}

extern "C" void native_legacy_pm_observed(unsigned event, IOReturn status, unsigned long ordinal)
{
    if ((event == 4u || event == 5u) && status == kIOReturnSuccess) {
        native_legacy_power_transition(ordinal != 0);
    }
}

extern "C" void native_legacy_frame_observed(unsigned kind, uint64_t count, uint64_t minx,
                                             uint64_t miny, uint64_t maxx, uint64_t maxy)
{
    gFrames = gFrames + 1;
    if (!gFrameLogged) {
        gFrameLogged = true;
        printf("TB710FU GopDisplay: first frame kind=%u count=%llu rect=%llu,%llu-%llu,%llu\n",
               (unsigned)kind, (unsigned long long)count, (unsigned long long)minx,
               (unsigned long long)miny, (unsigned long long)maxx, (unsigned long long)maxy);
    }
}

extern "C" void native_legacy_frame_colors_observed(const uint32_t *colors, const uint64_t *counts, uint64_t other)
{
    (void)colors;
    (void)counts;
    (void)other;
}

extern "C" const unsigned native_legacy_request_layout[6];
static uint64_t gRejectSwapCount = 0;
static unsigned gLastRejectReason = 0;
static uint32_t gLastRejectRect0[4] = {};
static uint32_t gLastRejectRect1[4] = {};
static uint32_t gLastRejectMasks[3] = {};
static uint32_t gLastRejectOpts[3] = {};
static uint32_t gLastRejectDims[2] = {};
static uint64_t gLastRejectSurfW = 0, gLastRejectSurfH = 0;
static uint32_t gLastRejectSurfFmt = 0, gLastRejectSurfPlanes = 0;

extern "C" void native_legacy_swap_validation_observed(bool accepted, unsigned reason,
                                                       const void *request, const void *surface)
{
    /* Reasons: 1 gate off or no request, 2 no single surface, 3 layers/rects/
     * options/dimensions refused, 4 surface format/geometry/backing refused,
     * 5 accepted blank swap, 0 accepted. */
    if (accepted) {
        if (!gAcceptLogged) {
            gAcceptLogged = true;
            OSObject *object = (OSObject *)const_cast<void *>(surface);
            printf("TB710FU GopDisplay: first swap accepted reason=%u request=%p surface=%p "
                   "%llux%llu fmt=%08x planes=%u stride=%llu alloc=%llu\n",
                   reason, request, surface,
                   (unsigned long long)native_legacy_surface_width(object),
                   (unsigned long long)native_legacy_surface_height(object),
                   (unsigned)native_legacy_surface_format(object),
                   (unsigned)native_legacy_surface_planes(object),
                   (unsigned long long)native_legacy_surface_stride(object),
                   (unsigned long long)native_legacy_surface_allocation(object));
        }
    } else {
        gRejectSwapCount = gRejectSwapCount + 1;
        gLastRejectReason = reason;
        if (request) {
            const unsigned char *b = (const unsigned char *)request;
            memcpy(gLastRejectRect0, b + native_legacy_request_layout[0], sizeof(gLastRejectRect0));
            memcpy(gLastRejectRect1, b + native_legacy_request_layout[1], sizeof(gLastRejectRect1));
            memcpy(gLastRejectMasks, b + native_legacy_request_layout[2], sizeof(gLastRejectMasks));
            memcpy(gLastRejectOpts,  b + native_legacy_request_layout[3], sizeof(gLastRejectOpts));
            memcpy(gLastRejectDims,  b + native_legacy_request_layout[4], sizeof(gLastRejectDims));
        }
        if (surface) {
            OSObject *object = (OSObject *)const_cast<void *>(surface);
            gLastRejectSurfW = native_legacy_surface_width(object);
            gLastRejectSurfH = native_legacy_surface_height(object);
            gLastRejectSurfFmt = native_legacy_surface_format(object);
            gLastRejectSurfPlanes = native_legacy_surface_planes(object);
        }
        if (!gRejectLogged) {
            gRejectLogged = true;
            printf("TB710FU GopDisplay: first swap rejected reason=%u masks=(%x,%x,%x) "
                   "srect=(%u,%u,%u,%u) drect=(%u,%u,%u,%u) opt=(%x,%x,%x) dims=(%u,%u) surf=%llux%llu\n",
                   reason, gLastRejectMasks[0], gLastRejectMasks[1], gLastRejectMasks[2],
                   gLastRejectRect0[0], gLastRejectRect0[1], gLastRejectRect0[2], gLastRejectRect0[3],
                   gLastRejectRect1[0], gLastRejectRect1[1], gLastRejectRect1[2], gLastRejectRect1[3],
                   gLastRejectOpts[0], gLastRejectOpts[1], gLastRejectOpts[2],
                   gLastRejectDims[0], gLastRejectDims[1],
                   (unsigned long long)gLastRejectSurfW, (unsigned long long)gLastRejectSurfH);
        }
    }
}

extern "C" void native_legacy_surface_rejected(uint64_t width, uint64_t height, uint32_t format,
                                               uint32_t planes, uint64_t stride, uint64_t allocation,
                                               uint64_t length)
{
    gRejectedSurfaces = gRejectedSurfaces + 1;
    if (!gSurfaceLogged) {
        gSurfaceLogged = true;
        printf("TB710FU GopDisplay: first surface rejected %llux%llu fmt=%08x planes=%u "
               "stride=%llu alloc=%llu length=%llu\n",
               (unsigned long long)width, (unsigned long long)height, (unsigned)format,
               (unsigned)planes, (unsigned long long)stride,
               (unsigned long long)allocation, (unsigned long long)length);
    }
}

/* The scanout copy writes the same framebuffer the DPU reads, and the copy takes about 10 ms
 * at 3200x2000 - most of a 60 Hz frame. Starting it at an arbitrary point means the panel
 * fetches a surface that is part written, which is what the occasional flat-green tile in the
 * corner of the lock screen is: the composer's pixels never reached that region.
 *
 * Hardware direct scanout would remove the copy entirely, but on this board it is gated behind
 * native_ufs_dpu_state bit 31, and the driver that sets that bit (ShengUfs) refuses to start at
 * all when the Sheng-only SMMU boot arguments are present. Measured: sheng-dpu or
 * sheng-dpu-scanout makes NativeUfs::start() return false, which takes the root volume with it
 * and kills the kernel before the console exists. So the copy has to be scheduled instead.
 *
 * caihong's padLatch() solves the same problem the same way and is the reference here: read the
 * two INTF frame counters, and only commit when they have moved since the previous look. An
 * unchanged counter means the display is still fetching the frame that is already up, and a
 * changed one means a frame boundary has just gone by.
 *
 * Registers are read only. The MDP window is the same one startDirect() maps, but this does not
 * depend on startDirect() succeeding: it takes its own mapping so the wait still works while
 * direct scanout is unavailable. Offsets are relative to 0xae01000, i.e. caihong's (measured
 * from 0xae00000) minus 0x1000; the CTL flush word agrees at 0x15018 == 0x16018 - 0x1000. */
namespace {
constexpr uint64_t kScanoutCtlBase = 0x0ae01000ull;
constexpr uint32_t kScanoutCtlBytes = 0x8f000u;
/* INTF frame counters, one per DSI link. caihong reads these at 0x360ac / 0x370ac. */
constexpr uint32_t kIntfFrameCounter[2] = {0x350acu, 0x360acu};
/* CTL flush/status word. Bits 0..1 assert while a flush is pending. */
constexpr uint32_t kCtlFlushStatus = 0x15018u;

/* One frame of polling. A wait longer than this cannot help a copy that takes 10 ms anyway. */
constexpr unsigned kScanoutWaitPolls = 64;
constexpr unsigned kScanoutWaitPollUs = 250;

/* If the counters do not move for this many swaps in a row the display is not the one this
 * driver thinks it is (a different INTF layout, or scanning left off), and waiting 16 ms every
 * swap would halve the frame rate for nothing. Give up on the wait and copy straight through,
 * which is exactly the behaviour before this change. */
constexpr unsigned kScanoutGiveUpAfter = 8;

/* The DSI hosts are their own blocks, above the MDP window. From the SM8650 device tree:
 * mdss_dsi0 at 0xae94000 and mdss_dsi1 at 0xae96000, 0x2000 apart, 0x400 each. caihong reads the
 * same three words on the same SoC, so the offsets here are its offsets unchanged. */
constexpr uint64_t kDsiHostBase = 0x0ae94000ull;
constexpr uint32_t kDsiHostBytes = 0x4000u;
constexpr uint32_t kDsiHostStride = 0x2000u;
/* Host timing, double buffered: (lines - 1) in the high half, (hTotal - 1) in the low half. */
constexpr uint32_t kDsiVideoTiming = 0x2cu;
/* Both links read 0x3 here once the host is out of reset and driving its lanes. */
constexpr uint32_t kDsiLinkReady = 0x4u;
/* INTF frame size in pixels, written by the DPU when it latches a mode. caihong reads and writes
 * this same pair (0x3600c / 0x3700c from 0xae00000) as lines * hTotal when it changes the panel's
 * vertical period, which is why it is the word that tells us the latched mode rather than the
 * configured one. */
constexpr uint32_t kIntfFrameSize[2] = {0x3500cu, 0x3600cu};

volatile uint32_t *gScanoutCtl;
uint32_t gScanoutCounter[2];
bool gScanoutCounterValid;
bool gScanoutMapTried;
bool gScanoutDisabled;
unsigned gScanoutMisses;

volatile uint32_t *scanoutCtl(void)
{
    if (gScanoutMapTried) return gScanoutCtl;
    gScanoutMapTried = true;
    IOMemoryDescriptor *desc = IOMemoryDescriptor::withPhysicalAddress(
        kScanoutCtlBase, kScanoutCtlBytes, kIODirectionInOut);
    if (!desc) return nullptr;
    IOMemoryMap *map = desc->map(kIOMapAnywhere | kIOMapInhibitCache);
    desc->release();
    if (!map) return nullptr;
    /* Deliberately leaked for the life of the kernel: the window is small, the display keeps it
     * for as long as it scans, and there is no unambiguous place to tear it down from. */
    gScanoutCtl = reinterpret_cast<volatile uint32_t *>(map->getVirtualAddress());
    return gScanoutCtl;
}

uint32_t scanoutWord(volatile uint32_t *base, uint32_t offset)
{
    return base[offset / 4u];
}
} // namespace

extern "C" bool native_legacy_prepare_scanout(void)
{
    if (gScanoutDisabled) return true;
    volatile uint32_t *ctl = scanoutCtl();
    if (!ctl) return true;   /* no window: keep the previous behaviour rather than fail a swap */

    /* Wait for the frame boundary that follows a look at both counters, so the copy starts as
     * soon as the display has moved on instead of anywhere inside the frame it is scanning. */
    for (unsigned poll = 0; poll < kScanoutWaitPolls; ++poll) {
        const uint32_t left = scanoutWord(ctl, kIntfFrameCounter[0]);
        const uint32_t right = scanoutWord(ctl, kIntfFrameCounter[1]);
        if (gScanoutCounterValid &&
            (left != gScanoutCounter[0] || right != gScanoutCounter[1]) &&
            !(scanoutWord(ctl, kCtlFlushStatus) & 0x3u)) {
            gScanoutCounter[0] = left;
            gScanoutCounter[1] = right;
            gScanoutMisses = 0;
            return true;
        }
        if (!gScanoutCounterValid) {
            gScanoutCounter[0] = left;
            gScanoutCounter[1] = right;
            gScanoutCounterValid = true;
        }
        IODelay(kScanoutWaitPollUs);
    }
    /* The counters did not move. Take the frame anyway: a dropped swap shows up as a stutter,
     * while refusing here would stop the compositor entirely. If that keeps happening the wait
     * is not describing this display, so stop paying for it. */
    gScanoutCounter[0] = scanoutWord(ctl, kIntfFrameCounter[0]);
    gScanoutCounter[1] = scanoutWord(ctl, kIntfFrameCounter[1]);
    if (++gScanoutMisses >= kScanoutGiveUpAfter) gScanoutDisabled = true;
    return true;
}

/* Measure complete intervals between frame-counter edges. Counting whole frames in a fixed
 * 20 ms window returned either two or three at 120 Hz, depending on the phase of the first read.
 * This path runs when publishing the mode and on a diagnostic request, so yield between reads.
 */
static unsigned measureScanoutHz()
{
    volatile uint32_t *ctl = scanoutCtl();
    if (!ctl) return 0;
    constexpr uint32_t kIntervals = 8;
    constexpr unsigned kNominalRates[] = {60, 120, 144};
    uint64_t timeout = 0;
    nanoseconds_to_absolutetime(260000000ull, &timeout);
    uint32_t previousFrame = scanoutWord(ctl, kIntfFrameCounter[0]);
    uint64_t previousTime = mach_absolute_time();
    const uint64_t start = previousTime;
    uint32_t firstFrame = 0;
    uint64_t firstEdge = 0;
    uint64_t firstGap = 0;

    for (;;) {
        IOSleep(1);
        const uint32_t frame = scanoutWord(ctl, kIntfFrameCounter[0]);
        const uint64_t now = mach_absolute_time();
        if (now - start >= timeout) return 0;

        const uint64_t gap = now - previousTime;
        if (frame - previousFrame == 1) {
            const uint64_t edge = previousTime + gap / 2;
            if (!firstEdge) {
                firstFrame = frame;
                firstEdge = edge;
                firstGap = gap;
            } else if (frame - firstFrame >= kIntervals) {
                const uint32_t intervals = frame - firstFrame;
                uint64_t ns = 0, errorNs = 0;
                absolutetime_to_nanoseconds(edge - firstEdge, &ns);
                absolutetime_to_nanoseconds((firstGap + gap + 1) / 2, &errorNs);
                if (!ns || errorNs >= ns / 16) return 0;

                const uint64_t scaled = intervals * 1000000000ull;
                for (const unsigned nominal : kNominalRates) {
                    if (scaled >= nominal * (ns - errorNs) && scaled <= nominal * (ns + errorNs)) {
                        return nominal;
                    }
                }
                const uint64_t hz = (scaled + ns / 2) / ns;
                return hz <= 240 ? static_cast<unsigned>(hz) : 0;
            }
        }
        previousFrame = frame;
        previousTime = now;
    }
}

static uint32_t gScanoutNominalHz;
static bool gPanelBoot144Tried = false;
extern "C" int tb710fu_panel_switch_hz(unsigned targetHz);

extern "C" unsigned native_legacy_scanout_hz(void)
{
    if (!gPanelBoot144Tried) {
        gPanelBoot144Tried = true;
        unsigned want144 = 0u;
        const unsigned bootTarget =
            (PE_parse_boot_argn("tb710fu-144hz", &want144, sizeof(want144)) && want144 == 1u)
                ? 144u : 120u;
        /* Boot at safe native 120 Hz (or 144 Hz if tb710fu-144hz=1). Runtime
         * 120 <-> 144 Hz switches use SM8650 hardware DSI_DYN_REFRESH at VBLANK
         * while keeping vtotal=2260 constant so NT36532 TDDI touch stays 100% stable. */
        if (bootTarget != 120u) {
            (void)tb710fu_panel_switch_hz(bootTarget);
            return __atomic_load_n(&gScanoutNominalHz, __ATOMIC_RELAXED);
        }
    }
    // A 60 Hz request uses 120 Hz physical scanout. Preserve the logical rate on queries.
    const unsigned logical = __atomic_load_n(&gScanoutNominalHz, __ATOMIC_RELAXED);
    if (logical) return logical;
    const unsigned hz = measureScanoutHz();
    __atomic_store_n(&gScanoutNominalHz, (hz == 60 || hz == 120 || hz == 144) ? hz : 0u, __ATOMIC_RELAXED);
    return hz;
}

/* The DSI hosts sit just above the MDP window, so they need their own mapping. Both hosts and the
 * two interface blocks are read because the frame counters say what the panel is doing, while these
 * say what the controller was told to do: the difference between the two is the whole defect. */
static volatile uint32_t *dsiHostWindow(void)
{
    static volatile uint32_t *window = nullptr;
    static bool tried = false;
    if (tried) return window;
    tried = true;
    IOMemoryDescriptor *desc = IOMemoryDescriptor::withPhysicalAddress(
        kDsiHostBase, kDsiHostBytes, kIODirectionInOut);
    if (!desc) return nullptr;
    IOMemoryMap *map = desc->map(kIOMapAnywhere | kIOMapInhibitCache);
    desc->release();
    if (!map) return nullptr;
    /* Leaked with the scanout window, for the same reason. */
    window = reinterpret_cast<volatile uint32_t *>(map->getVirtualAddress());
    return window;
}

static unsigned dsiCmdBuffer(volatile uint8_t **outVa, uint32_t *outPa)
{
    static volatile uint8_t *sVa = nullptr;
    static uint32_t sPa = 0;
    static unsigned sErr = 0;
    static bool sTried = false;
    if (sTried) {
        *outVa = sVa;
        *outPa = sPa;
        return (sVa != nullptr && sPa != 0) ? 1u : sErr;
    }
    sTried = true;

    /* On SM8650, the display SMMU (Tb710fuDpuTables.inc) identity-maps only the
     * firmware splash reservation [0xd5100000, 0xd7c00000). General RAM pages from
     * IOBufferMemoryDescriptor (e.g. 0xe4d47000) are unmapped in the display SMMU
     * and stall DSI_TRIG_DMA. Use the first 4 KiB page right after the GOP splash
     * framebuffer (0xd696a000, well inside [0xd5100000, 0xd7c00000)). */
    PE_Video video = {};
    if (PE_current_console(&video) != 0 || !video.v_baseAddr || !video.v_rowBytes || !video.v_height) {
        sErr = 2u;
        return sErr;
    }
    const uint64_t fbBytes = static_cast<uint64_t>(video.v_rowBytes) * video.v_height;
    const uint64_t scratchPa = (static_cast<uint64_t>(video.v_baseAddr) + fbBytes + 4095ull) & ~4095ull;
    if (scratchPa < 0xd5100000ull || scratchPa >= 0xd7c00000ull) {
        sErr = 4u;
        return sErr;
    }
    IOMemoryDescriptor *fbDesc = IOMemoryDescriptor::withPhysicalAddress(
        static_cast<IOPhysicalAddress>(scratchPa), 4096u, kIODirectionInOut);
    if (!fbDesc) {
        sErr = 6u;
        return sErr;
    }
    IOMemoryMap *fbMap = fbDesc->map(kIOMapAnywhere | kIOMapInhibitCache);
    fbDesc->release();
    if (!fbMap) {
        sErr = 7u;
        return sErr;
    }
    sVa = reinterpret_cast<volatile uint8_t *>(fbMap->getVirtualAddress());
    sPa = static_cast<uint32_t>(scratchPa);
    *outVa = sVa;
    *outPa = sPa;
    return 1u;
}

static bool dsiSendRefreshBatch(volatile uint32_t *dsi0, volatile uint32_t *dsi1,
                                volatile uint8_t *buf, uint32_t pa,
                                uint8_t b2, uint8_t b3)
{
    // NT36532 DT fps-to-*-command: four DCS long writes, LAST only on B3.
    // The DMA word count excludes alignment padding. Commit both links once.
    volatile uint32_t *w = reinterpret_cast<volatile uint32_t *>(buf);
    w[0] = 0x40390002u;
    w[2] = 0x40390002u;
    w[4] = 0x40390002u;
    w[6] = 0xc0390002u;
    w[1] = 0xffff10ffu;
    w[3] = 0xffff01fbu;
    w[5] = 0xffff00b2u | (static_cast<uint32_t>(b2) << 8);
    w[7] = 0xffff00b3u | (static_cast<uint32_t>(b3) << 8);
    __asm__ volatile("dsb sy" ::: "memory");

    /* Linux 0713: commit DSI1 first, then trigger DSI0. */
    dsi1[0x0110u / 4u] = 3u;
    dsi0[0x0110u / 4u] = 3u;
    volatile uint32_t *const hosts[2] = {dsi1, dsi0};
    for (unsigned h = 0; h < 2u; ++h) {
        hosts[h][0x0048u / 4u] = pa;
        hosts[h][0x004cu / 4u] = 32u;
        hosts[h][0x01ccu / 4u] |= 0x07u;
        __asm__ volatile("dsb sy" ::: "memory");
        hosts[h][0x0090u / 4u] = 1u;
    }
    __asm__ volatile("dsb sy" ::: "memory");

    for (unsigned i = 0; i < 5000u; ++i) {
        if ((dsi0[0x0110u / 4u] & 1u) != 0u) {
            dsi0[0x0110u / 4u] = 3u;
            dsi1[0x0110u / 4u] = 3u;
            return true;
        }
        IODelay(10);
    }
    return false;
}

extern "C" IOReturn armcpu_spi_attach(uint32_t, bool, void (*)(void *), void *, uint32_t *, uint64_t *);
extern "C" IOReturn armcpu_spi_mask(uint32_t, bool);
static void tb710fu_vblank_switch_quiet(bool quiet);
static uint64_t gPhysicalEdge;
static uint64_t gPhysicalPeriod;

// Use two fresh hardware edges after unmasking. Jitter, an inactive IRQ or a
// missed edge falls back to the independent eight-frame INTF measurement.
static unsigned verifyPhysicalRate(unsigned target)
{
    for (unsigned i = 0; i < 22u; ++i) {
        const uint64_t period = __atomic_load_n(&gPhysicalPeriod, __ATOMIC_ACQUIRE);
        if (period) {
            uint64_t ns = 0;
            absolutetime_to_nanoseconds(period, &ns);
            if (ns && (1000000000ull + ns / 2) / ns == target) return target;
            break;
        }
        IOSleep(1);
    }
    return measureScanoutHz();
}

static unsigned dsiSendRefreshDcsPair(volatile uint32_t *dsi0, volatile uint32_t *dsi1,
                                      unsigned targetHz, bool inBlank = false)
{
    volatile uint8_t *buf = nullptr;
    uint32_t pa = 0;
    const unsigned bufRc = dsiCmdBuffer(&buf, &pa);
    if (bufRc != 1u) return bufRc;

    const uint32_t origCtrl0 = dsi0[0x0004u / 4u], origCtrl1 = dsi1[0x0004u / 4u];
    const uint32_t origDma0 = dsi0[0x003cu / 4u], origDma1 = dsi1[0x003cu / 4u];
    const uint32_t sched0 = dsi0[0x100u / 4u], sched1 = dsi1[0x100u / 4u];
    const uint32_t origTrig0 = dsi0[0x0084u / 4u], origTrig1 = dsi1[0x0084u / 4u];
    const uint32_t origIntr0 = dsi0[0x0110u / 4u], origIntr1 = dsi1[0x0110u / 4u];
    const uint32_t origClk0 = dsi0[0x011cu / 4u], origClk1 = dsi1[0x011cu / 4u];

    const uint8_t b2 = (targetHz == 144u) ? 0x80u : 0x91u;
    const uint8_t b3 = (targetHz == 144u) ? 0x00u : 0x40u;

    dsi0[0x011cu / 4u] = origClk0 | 0x23fu;
    dsi1[0x011cu / 4u] = origClk1 | 0x23fu;
    dsi0[0x0004u / 4u] = origCtrl0 | 7u;
    dsi1[0x0004u / 4u] = origCtrl1 | 7u;
    dsi0[0x003cu / 4u] = 0x90000000u; /* BROADCAST_EN | EMBEDDED_MODE | HS */
    dsi1[0x003cu / 4u] = 0x90000000u;
    // SM8650 dsi_ctrl_hw_22_schedule_dma_cmd: bit 28 enables line scheduling.
    // DYN_REFRESH_DONE was observed near VSYNC (lines 2-14). In that
    // case trigger directly instead of scheduling a line that already passed.
    // Manual recovery keeps the original line-1 scheduler.
    dsi1[0x100u / 4u] = inBlank ? 0u : ((sched1 & ~0xffffu) | 0x10000001u);
    dsi0[0x100u / 4u] = inBlank ? 0u : ((sched0 & ~0xffffu) | 0x10000001u);
    dsi0[0x0084u / 4u] = 4u;
    dsi1[0x0084u / 4u] = 4u;
    dsi0[0x0110u / 4u] = origIntr0 | 3u;
    dsi1[0x0110u / 4u] = origIntr1 | 3u;
    __asm__ volatile("dsb sy" ::: "memory");

    const bool ok = dsiSendRefreshBatch(dsi0, dsi1, buf, pa, b2, b3);

    dsi0[0x0110u / 4u] = (origIntr0 & ~3u) | 1u;
    dsi1[0x0110u / 4u] = (origIntr1 & ~3u) | 1u;
    dsi0[0x003cu / 4u] = origDma0;
    dsi1[0x003cu / 4u] = origDma1;
    dsi0[0x100u / 4u] = sched0;
    dsi1[0x100u / 4u] = sched1;
    dsi0[0x0084u / 4u] = origTrig0;
    dsi1[0x0084u / 4u] = origTrig1;
    dsi0[0x0004u / 4u] = origCtrl0;
    dsi1[0x0004u / 4u] = origCtrl1;
    dsi0[0x011cu / 4u] = origClk0;
    dsi1[0x011cu / 4u] = origClk1;
    __asm__ volatile("dsb sy" ::: "memory");
    return ok ? 1u : 5u;
}

/* Lenovo TB710FU NT36532 HFP-DFPS (verified in stock msm_drm.ko
 * dsi_display_get_dfps_timing + dsi_bridge_pre_enable): keeps the 120 Hz PLL
 * (1.198 GHz) and vtotal=2260 (VFP=26) untouched for zero-flash switching and
 * 100% stable NT36532 TDDI touch, adjusting only per-link HFP (138 -> 40,
 * htotal 589 -> 491 => 143.95 Hz) via double-buffered DSI + DPU INTF flush. */
static void dsiApplyHfpDfps(volatile uint32_t *dsi, volatile uint32_t *ctl,
                            uint32_t vtotal, uint32_t targetHtotal)
{
    const uint32_t newTiming = ((vtotal - 1u) << 16) | (targetHtotal - 1u);
    dsi[0x01e8u / 4u] = 1u; /* DSI_TIMING_DB_MODE */
    dsi[0x21e8u / 4u] = 1u;
    dsi[0x002cu / 4u] = newTiming; /* DSI_VIDEO_MODE_TOTAL */
    dsi[0x202cu / 4u] = newTiming;

    static constexpr uint32_t kIntfBase[2] = {0x35000u, 0x36000u};
    for (unsigned i = 0; i < 2u; ++i) {
        const uint32_t base = kIntfBase[i];
        const uint32_t hsyncCtl = ctl[(base + 0x008u) / 4u];
        const uint32_t oldH = hsyncCtl >> 16;
        if (!oldH) continue;
        const uint32_t skew = ctl[(base + 0x04cu) / 4u];
        const uint32_t vsaLines = ctl[(base + 0x014u) / 4u] / oldH;
        const uint32_t dispVStartLines = (ctl[(base + 0x01cu) / 4u] - skew) / oldH;
        const uint32_t dispVEndLines = (ctl[(base + 0x024u) / 4u] + 1u - skew) / oldH;
        const uint32_t actVStartLines = (ctl[(base + 0x02cu) / 4u] - skew) / oldH;
        const uint32_t actVEndLines = (ctl[(base + 0x034u) / 4u] + 1u - skew) / oldH;

        ctl[(base + 0x008u) / 4u] = (targetHtotal << 16) | (hsyncCtl & 0xffffu);
        ctl[(base + 0x00cu) / 4u] = vtotal * targetHtotal;
        ctl[(base + 0x014u) / 4u] = vsaLines * targetHtotal;
        ctl[(base + 0x01cu) / 4u] = dispVStartLines * targetHtotal + skew;
        ctl[(base + 0x024u) / 4u] = dispVEndLines * targetHtotal + skew - 1u;
        ctl[(base + 0x02cu) / 4u] = actVStartLines * targetHtotal + skew;
        ctl[(base + 0x034u) / 4u] = actVEndLines * targetHtotal + skew - 1u;
        if (ctl[(base + 0x004u) / 4u] & (1u << 31)) {
            const uint32_t curFetch = ctl[(base + 0x170u) / 4u];
            if (curFetch > 1u) {
                ctl[(base + 0x170u) / 4u] = ((curFetch - 1u) / oldH) * targetHtotal + 1u;
            }
        }
    }

    uint32_t intfMask = ctl[0x150f4u / 4u];
    if (!intfMask) intfMask = 0x6u;
    __asm__ volatile("dsb sy" ::: "memory");
    dsi[0x01e4u / 4u] = 1u; /* DSI_TIMING_FLUSH */
    dsi[0x21e4u / 4u] = 1u;
    ctl[0x15110u / 4u] = intfMask; /* CTL_INTF_FLUSH */
    __asm__ volatile("dsb sy" ::: "memory");
    ctl[0x15018u / 4u] = (1u << 31); /* CTL_FLUSH INTF_IDX */
    __asm__ volatile("dsb sy" ::: "memory");
}

static int tb710fu_panel_switch_hz_impl(unsigned targetHz, bool allowFallback)
{
    if (targetHz != 60u && targetHz != 120u && targetHz != 144u) return -1;
    volatile uint32_t *dsi = dsiHostWindow();
    volatile uint32_t *ctl = scanoutCtl();
    if (!dsi || !ctl) return -2;

    const uint32_t dsi0Ctrl = dsi[0x0004u / 4u];
    const uint32_t dsi1Ctrl = dsi[0x2004u / 4u];
    if ((dsi0Ctrl & 3u) != 3u || (dsi1Ctrl & 3u) != 3u) {
        printf("TB710FU GopDisplay: switch_hz refused ctrl=%08x/%08x\n", dsi0Ctrl, dsi1Ctrl);
        return -3;
    }

    /* Hardware scanout stays at native 120 Hz PLL + vtotal=2260 (VFP=26).
     * 144 Hz shrinks per-link HFP 138 -> 40 (htotal 589 -> 491, 143.95 Hz).
     * 60 Hz runs on 120 Hz hardware scanout with 2x vsync pacing. */
    const unsigned hwTargetHz = (targetHz == 144u) ? 144u : 120u;
    const uint32_t targetHtotal = (hwTargetHz == 144u) ? 491u : 589u;
    const uint32_t curTiming = dsi[kDsiVideoTiming / 4u];
    const uint32_t curHtotal = (curTiming & 0xffffu) + 1u;
    const uint32_t curVtotal = ((curTiming >> 16) & 0xffffu) + 1u;

    const unsigned previous = __atomic_load_n(&gScanoutNominalHz, __ATOMIC_RELAXED);
    const unsigned previousHw = previous == 60u ? 120u : previous;
    if (allowFallback && previousHw == hwTargetHz && curHtotal == targetHtotal && curVtotal == 2260u) {
        __atomic_store_n(&gScanoutNominalHz, targetHz, __ATOMIC_RELAXED);
        printf("TB710FU GopDisplay: switch_hz mode=noop target=%u hw=%u htotal=%u vtotal=%u\n",
               targetHz, hwTargetHz, curHtotal, curVtotal);
        return 0;
    }

    volatile uint8_t *prepared = nullptr;
    uint32_t preparedPa = 0;
    if (allowFallback && dsiCmdBuffer(&prepared, &preparedPa) != 1u) return -7;
    tb710fu_vblank_switch_quiet(true);

    /* Same-frame atomic HFP-DFPS + NT36532 B2/B3 switch (zero-frame desync):
     * 1) Wait for active video in Frame N, then stage double-buffered DSI + DPU
     *    INTF HFP timing so the host latches the new htotal at Frame N+1 VSYNC.
     * 2) Immediately (still in Frame N active video) schedule NT36532 B2/B3 DCS
     *    in HS mode at Frame N+1 line 1 (VBP, before active scan) so both host
     *    and panel TCON switch on Frame N+1 together without a 1-frame flash. */
    auto waitActiveVideo = [ctl]() {
        for (unsigned i = 0; i < 400u; ++i) {
            const uint32_t line = scanoutWord(ctl, kIntfFrameCounter[0] + 4u) & 0xffffu;
            if (line >= 300u && line < 1600u) break;
            IODelay(25);
        }
    };

    waitActiveVideo();
    const uint32_t frameBeforeFlush = scanoutWord(ctl, kIntfFrameCounter[0]);
    dsiApplyHfpDfps(dsi, ctl, curVtotal, targetHtotal);
    const unsigned dcsRc = dsiSendRefreshDcsPair(dsi, dsi + (0x2000u / 4u), hwTargetHz, false);
    for (unsigned i = 0; i < 400u; ++i) {
        if (scanoutWord(ctl, kIntfFrameCounter[0]) != frameBeforeFlush) break;
        IODelay(50);
    }
    dsi[0x01e8u / 4u] = 0u; /* Clear DSI_TIMING_DB_MODE after latch */
    dsi[0x21e8u / 4u] = 0u;
    __asm__ volatile("dsb sy" ::: "memory");
    tb710fu_vblank_switch_quiet(false);

    const unsigned measured = verifyPhysicalRate(hwTargetHz);
    printf("TB710FU GopDisplay: switch_hz mode=%s target=%u hw=%u htotal=%u->%u dcs=%u measured=%u\n",
           allowFallback ? "hfp_dfps" : "hfp_fallback", targetHz, hwTargetHz,
           curHtotal, targetHtotal, dcsRc, measured);
    if (dcsRc == 1u && measured == hwTargetHz) {
        __atomic_store_n(&gScanoutNominalHz, targetHz, __ATOMIC_RELAXED);
        return 0;
    }
    __atomic_store_n(&gScanoutNominalHz, 0u, __ATOMIC_RELAXED);
    if (allowFallback) {
        printf("TB710FU GopDisplay: switch_hz failed, reverting to native 120 Hz\n");
        return tb710fu_panel_switch_hz_impl(120u, false) == 0 ? -4 : -5;
    }
    return -5;
}

extern "C" int tb710fu_panel_switch_hz(unsigned targetHz)
{
    /* Both DSI hosts and the command buffer are shared by boot and CDC. */
    static bool switching;
    if (__atomic_test_and_set(&switching, __ATOMIC_ACQUIRE)) return -6;
    const int rc = tb710fu_panel_switch_hz_impl(targetHz, true);
    __atomic_clear(&switching, __ATOMIC_RELEASE);
    return rc;
}

/* Hardware vblank.
 *
 * The refresh tick in NativeLegacyDisplay is a work-loop timer that stands in for a vblank the
 * GOP scanout never had. It is armed only while a client has vsync notifications enabled, and
 * nothing arms it when no client registers, so the render server never sees a vblank at all and
 * paces itself from its own 1/60 s heartbeat.
 *
 * The DPU does raise one: the display subsystem's level summary (GIC SPI 83, INTID 115) carries
 * the left interface's vblank as bit 27 of its status word. breezeczz/UniXNU-caihong subscribes to
 * exactly that bit on the same SoC, so the layout is not inferred here.
 *
 * Register base: caihong maps the MDP block at 0x0ae00000 and uses 0x1010/0x1014/0x1018 for
 * enable/status/clear. This file already maps the same block at 0x0ae01000 (kScanoutCtlBase), so
 * the same three words sit at 0x10/0x14/0x18 in that window. Getting this wrong would write into
 * an unrelated register, so the offsets are expressed relative to the base this file actually maps.
 *
 * The handler runs in primary interrupt context: it only reads the status word, clears the bit it
 * owns and publishes a timestamp. It never calls into the family, never allocates, and never takes
 * a lock, because everything the tick needs is already done on the work loop. */
extern "C" IOReturn armcpu_spi_attach(uint32_t, bool, void (*)(void *), void *, uint32_t *, uint64_t *);
extern "C" IOReturn armcpu_spi_mask(uint32_t, bool);

namespace {
/* GIC SPI 83 is the display subsystem's level summary; INTIDs are SPI + 32. */
constexpr uint32_t kVblankIntid = 32u + 83u;
/* Left interface vblank, bit 27 of the interrupt status/enable pair. */
constexpr uint32_t kVblankBit = 1u << 27;
/* The three interrupt words, relative to kScanoutCtlBase (0x0ae01000). caihong's 0x1010/0x1014/
 * 0x1018 are the same registers seen from 0x0ae00000. */
constexpr uint32_t kVblankEnable = 0x10u;
constexpr uint32_t kVblankStatus = 0x14u;
constexpr uint32_t kVblankClear = 0x18u;
/* caihong decides "someone else owns the summary line" by reading 0xae00010, which is below this
 * file's window: 0x0ae01000 is the MDP block, and its first word is HW_VERSION (caihong's own
 * padQualify() requires 0xa0000000 there), so probing 0x0 here would report a foreign owner on
 * every single interrupt. The distinction is made by counting instead: an interrupt that does not
 * carry our bit is not ours to clear, and enough of them in a row means the line is being held by
 * another sub-controller and this handler must let go of it. */
constexpr uint32_t kForeignLimit = 64u;

volatile uint32_t gVblankCount;
volatile uint64_t gVblankLast;
volatile uint64_t gVblankInterval;
volatile uint32_t gVblankFailed;
volatile uint32_t gVblankRefused;
volatile uint32_t gVblankForeign;
bool gVblankRegistered;
volatile bool gVblankActive;
volatile bool gVblankSwitchQuiet;
volatile uint32_t *gVblankRegs;

void vblankIrq(void *)
{
    volatile uint32_t *regs = gVblankRegs;
    if (!regs || !gVblankActive) return;
    const uint32_t enabled = regs[kVblankEnable / 4u];
    if (!(regs[kVblankStatus / 4u] & enabled & kVblankBit)) {
        if (__atomic_load_n(&gVblankSwitchQuiet, __ATOMIC_ACQUIRE)) return;
        /* Not ours. Leave the status bit alone: acknowledging an interrupt this driver does not own
         * would clear a peer's condition. Give up only once the line has been held by someone else
         * for long enough that it cannot be a transient between our own vblanks. */
        const uint32_t foreign = gVblankForeign + 1u;
        gVblankForeign = foreign;
        if (foreign >= kForeignLimit) {
            gVblankFailed = 1;
            gVblankActive = false;
            armcpu_spi_mask(kVblankIntid, true);
        }
        return;
    }
    gVblankForeign = 0;
    const uint32_t count = gVblankCount + 1u;
    gVblankCount = count;
    const uint64_t edge = mach_absolute_time();
    const uint64_t last = __atomic_exchange_n(&gPhysicalEdge, edge, __ATOMIC_RELAXED);
    if (last) __atomic_store_n(&gPhysicalPeriod, edge - last, __ATOMIC_RELEASE);
    const uint32_t nomHz = __atomic_load_n(&gScanoutNominalHz, __ATOMIC_RELAXED);
    if (nomHz != 60u || (count & 1u) == 0u) {
        const uint64_t now = edge;
        const uint64_t previous = __atomic_load_n(&gVblankLast, __ATOMIC_RELAXED);
        if (previous) gVblankInterval = now - previous;
        __atomic_store_n(&gVblankLast, now, __ATOMIC_RELAXED);
    }
    regs[kVblankClear / 4u] = kVblankBit;
    __asm__ volatile("dsb sy" ::: "memory");
}

void vblankSetLocked(bool on)
{
    volatile uint32_t *regs = gVblankRegs;
    if (!regs || gVblankActive == on) return;
    const uint32_t mask = regs[kVblankEnable / 4u];
    if (!on) regs[kVblankEnable / 4u] = mask & ~kVblankBit;
    regs[kVblankClear / 4u] = kVblankBit;
    __asm__ volatile("dsb sy" ::: "memory");
    if (on) {
        __atomic_store_n(&gVblankLast, 0ull, __ATOMIC_RELAXED);
        regs[kVblankEnable / 4u] = mask | kVblankBit;
        __asm__ volatile("dsb sy" ::: "memory");
    }
    gVblankActive = on;
}
}  // namespace

static void tb710fu_vblank_switch_quiet(bool quiet)
{
    if (!gVblankRegistered || gVblankFailed) return;
    if (quiet) {
        __atomic_store_n(&gVblankSwitchQuiet, true, __ATOMIC_RELEASE);
        if (gVblankActive) armcpu_spi_mask(kVblankIntid, true);
    } else {
        volatile uint32_t *regs = gVblankRegs;
        if (regs) {
            regs[kVblankClear / 4u] = kVblankBit;
            __asm__ volatile("dsb sy" ::: "memory");
        }
        __atomic_store_n(&gVblankLast, 0ull, __ATOMIC_RELAXED);
        __atomic_store_n(&gPhysicalEdge, 0ull, __ATOMIC_RELAXED);
        __atomic_store_n(&gPhysicalPeriod, 0ull, __ATOMIC_RELEASE);
        gVblankForeign = 0;
        __atomic_store_n(&gVblankSwitchQuiet, false, __ATOMIC_RELEASE);
        if (gVblankActive) armcpu_spi_mask(kVblankIntid, false);
    }
}

/* Subscribe to the display subsystem's vblank. Idempotent, and safe to call before the panel is
 * scanning: the interrupt stays quiet until the DPU raises it. */
extern "C" bool native_legacy_vblank_start(void)
{
    if (gVblankRegistered) {
        /* Once the line was handed to another sub-controller the GIC mask stays set, so re-arming
         * the DPU bit alone would leave the interrupt half enabled and never delivered. */
        if (gVblankFailed) return false;
        vblankSetLocked(true);
        return gVblankActive;
    }
    volatile uint32_t *regs = scanoutCtl();
    if (!regs) {
        gVblankRefused = gVblankRefused + 1u;
        return false;
    }
    gVblankRegs = regs;
    uint32_t readback = 0;
    const IOReturn attached = armcpu_spi_attach(kVblankIntid, false, &vblankIrq, nullptr,
                                                &readback, nullptr);
    if (attached != kIOReturnSuccess) {
        /* kIOReturnExclusiveAccess means someone else already owns SPI 83; that is a legitimate
         * configuration, not a fault, so the tick keeps its software cadence. */
        gVblankRefused = gVblankRefused + 1u;
        printf("TB710FU GopDisplay: vblank unavailable intid=%u status=%d readback=%08x\n",
               kVblankIntid, (int)attached, readback);
        return false;
    }
    gVblankRegistered = true;
    vblankSetLocked(true);
    printf("TB710FU GopDisplay: vblank subscribed intid=%u readback=%08x active=%d\n",
           kVblankIntid, readback, gVblankActive ? 1 : 0);
    return gVblankActive;
}

extern "C" void native_legacy_vblank_stop(void)
{
    if (!gVblankRegistered) return;
    vblankSetLocked(false);
}

/* Whether the panel is currently raising its vblank. The refresh tick uses this as a second reason
 * to run: the original platform subclass called the family's vsync sender straight from the panel's
 * vblank, without asking whether a client had registered first, because that sender already walks
 * its own client list and does nothing when it is empty. The port kept the sender unchanged but lost
 * that caller, so the tick only ever ran when a client had registered - and the render server, which
 * needs the first vblank in order to decide it wants them, never registered. */
extern "C" bool native_legacy_vblank_active(void)
{
    return gVblankActive;
}

/* The INTF measurement spans eight frames. A single late or missed interrupt
 * changes the observed phase but must never change the advertised rate. */
extern "C" unsigned native_legacy_vblank_hz(void)
{
    return __atomic_load_n(&gScanoutNominalHz, __ATOMIC_RELAXED);
}

static struct sysctl_oid gPanelHzOid;
static bool gPanelHzRegistered = false;

static int panelHzRead(struct sysctl_oid *oid, void *, int, struct sysctl_req *req)
{
    int hz = static_cast<int>(native_legacy_vblank_hz());
    return sysctl_handle_int(oid, &hz, 0, req);
}

extern "C" void tb710fu_panel_register_sysctl(void)
{
    if (__atomic_exchange_n(&gPanelHzRegistered, true, __ATOMIC_ACQ_REL)) return;
    auto &oid = gPanelHzOid;
    oid.oid_parent = &sysctl__kern_children;
    oid.oid_number = OID_AUTO;
    oid.oid_kind = int(CTLTYPE_INT | CTLFLAG_RD | CTLFLAG_LOCKED | CTLFLAG_OID2);
    oid.oid_name = "tb710fu_panel_hz";
    oid.oid_handler = panelHzRead;
    oid.oid_fmt = "I";
    oid.oid_descr = "TB710FU active panel nominal refresh rate (Hz)";
    oid.oid_version = SYSCTL_OID_VERSION;
    sysctl_register_oid(&oid);
}

extern "C" uint64_t native_legacy_vblank_edge(void)
{
    return __atomic_load_n(&gVblankLast, __ATOMIC_RELAXED);
}

extern "C" void native_legacy_report_vblank(void)
{
    uint64_t ns = 0;
    const uint64_t interval = gVblankInterval;
    if (interval) absolutetime_to_nanoseconds(interval, &ns);
    printf("TB710FU GopDisplay: vblank registered=%u active=%u failed=%u refused=%u foreign=%u "
           "count=%u interval_ns=%llu hz=%llu\n",
           gVblankRegistered ? 1u : 0u, gVblankActive ? 1u : 0u,
           (unsigned)gVblankFailed, (unsigned)gVblankRefused, (unsigned)gVblankForeign,
           (unsigned)gVblankCount, (unsigned long long)ns,
           (unsigned long long)(ns ? (1000000000ull + ns / 2) / ns : 0ull));
}

extern "C" void native_legacy_report_panel_timing(void)
{
    const unsigned measured = measureScanoutHz();
    /* The boot argument is what the driver *asked* for; measured_hz is what the panel does. */
    unsigned requested = 0;
    PE_parse_boot_argn("vsync", &requested, sizeof(requested));
    printf("TB710FU GopDisplay: panel measured_hz=%u boot_vsync=%u\n", measured, requested);

    /* Reading an unpowered DSI block faults the interconnect, so probe only while the interface
     * frame counter is demonstrably advancing. */
    if (!measured) {
        printf("TB710FU GopDisplay: panel counter stopped\n");
        return;
    }
    volatile uint32_t *ctl = scanoutCtl();
    if (ctl) {
        /* Frame size in pixels per interface, as the DPU latched it. */
        const uint32_t leftPixels = scanoutWord(ctl, kIntfFrameSize[0]);
        const uint32_t rightPixels = scanoutWord(ctl, kIntfFrameSize[1]);
        printf("TB710FU GopDisplay: intf frame_pixels left=%u right=%u\n", leftPixels, rightPixels);
    }
    volatile uint32_t *dsi = dsiHostWindow();
    if (!dsi) {
        printf("TB710FU GopDisplay: panel DSI unmapped\n");
        return;
    }
    /* These are DSI link timing words, not display raster: the panel is DSC compressed, so the
     * host counts compressed lines and bytes, which do not equal the 3200x2000 pixel grid. They are
     * printed to identify the mode the bootloader latched, nothing more. */
    for (unsigned link = 0; link < 2; ++link) {
        const uint32_t base = kDsiHostStride * link;
        const uint32_t timing = scanoutWord(dsi, base + kDsiVideoTiming);
        const uint32_t ready = scanoutWord(dsi, base + kDsiLinkReady);
        printf("TB710FU GopDisplay: dsi%u link_timing=%08x link_lines=%u link_htotal=%u ready=%u\n",
               link, timing, (timing >> 16) + 1u, (timing & 0xffffu) + 1u, ready & 0x3u);
    }
    printf("TB710FU GopDisplay: dsi0_pll dec=%02x frac=%02x:%02x:%02x inv=%02x lock=%02x\n",
           scanoutWord(dsi, 0x15e0u) & 0xffu,
           scanoutWord(dsi, 0x15e4u) & 0xffu,
           scanoutWord(dsi, 0x15e8u) & 0xffu,
           scanoutWord(dsi, 0x15ecu) & 0xffu,
           scanoutWord(dsi, 0x1748u) & 0xffu,
           scanoutWord(dsi, 0x16b0u) & 0xffu);
}

extern "C" void native_legacy_transfer_observed(IOReturn status, const void *request, uint64_t bytes)
{
    if (status == kIOReturnSuccess) {
        gTransfers = gTransfers + 1;
        if (!gTransferOkLogged) {
            gTransferOkLogged = true;
            printf("TB710FU GopDisplay: first transfer ok bytes=%llu request=%p transfers=%llu\n",
                   (unsigned long long)bytes, request, (unsigned long long)gTransfers);
        }
    } else if (!gTransferFailLogged) {
        gTransferFailLogged = true;
        printf("TB710FU GopDisplay: first transfer failed status=%x request=%p\n",
               (unsigned)status, request);
    }
}

volatile uint64_t gCopyCount;
volatile uint64_t gCopyTicksLast;
volatile uint64_t gCopyTicksMax;
volatile uint64_t gCopyTicksSum;
volatile uint64_t gCopyBytesLast;

extern "C" void native_legacy_copy_timing_observed(uint64_t ticks, uint64_t bytes)
{
    gCopyCount = gCopyCount + 1;
    gCopyTicksLast = ticks;
    gCopyTicksSum = gCopyTicksSum + ticks;
    gCopyBytesLast = bytes;
    if (ticks > gCopyTicksMax) {
        gCopyTicksMax = ticks;
    }
}

extern "C" uint64_t native_legacy_gop_sample_begin(uint32_t *before, unsigned capacity,
    const void *source, uint64_t sourceBytes, uint64_t sourceStride,
    const volatile void *scanout, uint64_t scanoutBytes, uint64_t scanoutStride,
    uint32_t width, uint32_t height)
{
    if (!__atomic_load_n(&gPixelSampleEnabled, __ATOMIC_RELAXED)) return 0;
    const uint64_t frame = __atomic_add_fetch(&gPixelSampleFrame, 1, __ATOMIC_RELAXED);
    if (frame > 4 && frame % 16) return 0;
    if (!before || capacity < kPixelSampleCount || ((uintptr_t(scanout) | scanoutStride) & 3) != 0 ||
        !pixelSampleLayout(source, sourceBytes, sourceStride, width, height) ||
        !pixelSampleLayout(scanout, scanoutBytes, scanoutStride, width, height)) return 0;

    const auto *sourceBytesAt = static_cast<const uint8_t *>(source);
    for (unsigned region = 0; region < kPixelSampleRegionCount; ++region) {
        for (unsigned point = 0; point < kPixelSamplesPerRegion; ++point) {
            uint64_t x, y;
            pixelSamplePoint(region, point, width, height, x, y);
            memcpy(&before[region * kPixelSamplesPerRegion + point],
                   sourceBytesAt + y * sourceStride + x * sizeof(uint32_t), sizeof(uint32_t));
        }
    }
    return frame;
}

// Called after the scanout store barrier, before the swap retires and while both maps are live.
extern "C" void native_legacy_gop_sample_end(uint64_t frame, uint64_t timeUs, const uint32_t *before,
    const void *source, uint64_t sourceStride, uint64_t sourceOffset, uint32_t format,
    const volatile void *scanout, uint64_t scanoutStride, uint32_t width, uint32_t height)
{
    const auto *sourceBytesAt = static_cast<const uint8_t *>(source);
    const auto *scanoutBytesAt = static_cast<const volatile uint8_t *>(scanout);
    PixelSampleResult result = {frame, timeUs, sourceStride, sourceOffset, scanoutStride, format, width, height, {}};
    bool sourceChanged = false, scanoutMismatch = false;
    for (unsigned region = 0; region < kPixelSampleRegionCount; ++region) {
        auto &counts = result.counts[region];
        for (unsigned point = 0; point < kPixelSamplesPerRegion; ++point) {
            uint64_t x, y;
            pixelSamplePoint(region, point, width, height, x, y);
            const uint32_t first = before[region * kPixelSamplesPerRegion + point];
            uint32_t after;
            const uint64_t column = x * sizeof(uint32_t);
            memcpy(&after, sourceBytesAt + y * sourceStride + column, sizeof(after));
            const auto *target = reinterpret_cast<const volatile uint32_t *>(scanoutBytesAt + y * scanoutStride + column);
            const uint32_t scanned = *target;
            counts.sourceBlack += pixelSampleBlack(first);
            counts.scanoutBlack += pixelSampleBlack(scanned);
            counts.sourceGreen += pixelSampleGreen(first);
            counts.scanoutGreen += pixelSampleGreen(scanned);
            counts.sourceChanged += first != after;
            counts.scanoutMismatch += first == after && first != scanned;
        }
        sourceChanged |= counts.sourceChanged != 0;
        scanoutMismatch |= counts.scanoutMismatch != 0;
    }
    if (!lockPixelSampleResult()) return;
    gPixelSampleResult = result;
    ++gPixelSampleReports;
    gPixelSampleChangedFrames += sourceChanged;
    gPixelSampleMismatchFrames += scanoutMismatch;
    unlockPixelSampleResult();
}

extern "C" bool native_legacy_gop_frame_begin(const void *source, uint64_t sourceBytes, uint64_t sourceStride,
    const volatile void *scanout, uint64_t scanoutBytes, uint64_t scanoutStride, uint32_t width, uint32_t height)
{
    if (__atomic_load_n(&gFrameState, __ATOMIC_RELAXED) != kFrameArmed ||
        ((uintptr_t(scanout) | scanoutStride) & 3) != 0 ||
        !pixelSampleLayout(source, sourceBytes, sourceStride, width, height) ||
        !pixelSampleLayout(scanout, scanoutBytes, scanoutStride, width, height)) return false;

    uint32_t expected = kFrameArmed;
    if (!__atomic_compare_exchange_n(&gFrameState, &expected, kFrameCapturing, false,
                                     __ATOMIC_ACQUIRE, __ATOMIC_RELAXED)) return false;
    const auto *bytes = static_cast<const uint8_t *>(source);
    frameThumbnail(gFrameCapture->source, width, height, sourceStride, [bytes](uint64_t offset) {
        uint32_t pixel;
        memcpy(&pixel, bytes + offset, sizeof(pixel));
        return pixel;
    });
    return true;
}

// The CPU copy's error path leaves the explicit request armed for a later swap.
extern "C" void native_legacy_gop_frame_abort(void)
{
    __atomic_store_n(&gFrameState, kFrameArmed, __ATOMIC_RELEASE);
}

// Called after the scanout store barrier with the same validated mapping and geometry.
extern "C" void native_legacy_gop_frame_end(uint64_t timeUs, uint32_t format,
    const volatile void *scanout, uint64_t scanoutStride, uint32_t width, uint32_t height)
{
    const auto *bytes = static_cast<const volatile uint8_t *>(scanout);
    frameThumbnail(gFrameCapture->scanout, width, height, scanoutStride, [bytes](uint64_t offset) {
        return *reinterpret_cast<const volatile uint32_t *>(bytes + offset);
    });
    gFrameCapture->timeUs = timeUs;
    gFrameCapture->format = format;
    gFrameCapture->width = width;
    gFrameCapture->height = height;
    __atomic_store_n(&gFrameState, kFrameReady, __ATOMIC_RELEASE);
}

extern "C" void tb710fu_gop_frame_command(const char *arg, void (*emit)(const char *, size_t))
{
    if (!emit) return;
    if (!arg) arg = "";
    const bool arm = strcmp(arg, "arm") == 0;
    const bool status = *arg == '\0' || strcmp(arg, "status") == 0;
    uint32_t id = 0, row = 0;
    bool scanout = false;
    if (!arm && !status && !frameReadArgs(arg, id, scanout, row)) {
        frameCommandError(emit, "syntax");
        return;
    }
    const bool enabled = frameCaptureRequested();
    if (!enabled && !arm && !status) {
        frameCommandError(emit, "disabled");
        return;
    }
    // Capture writes without this lock. The display publishes immutable buffers
    // only when it sets Ready, and only the command path can rearm Ready.
    if (__atomic_exchange_n(&gFrameCommandLock, 1, __ATOMIC_ACQUIRE)) {
        frameCommandError(emit, "busy");
        return;
    }
    uint32_t state = __atomic_load_n(&gFrameState, __ATOMIC_ACQUIRE);
    char line[4 * kFrameWidth + 80];
    int bytes = 0;
    if (arm || status) {
        if (arm && enabled && (state == kFrameIdle || state == kFrameReady)) {
            if (!gFrameCapture) gFrameCapture = static_cast<FrameCapture *>(IOMallocZeroData(sizeof(FrameCapture)));
            if (!gFrameCapture) {
                __atomic_store_n(&gFrameCommandLock, 0, __ATOMIC_RELEASE);
                frameCommandError(emit, "no-memory");
                return;
            }
            if (++gFrameCapture->id == 0) ++gFrameCapture->id;
            state = kFrameArmed;
            __atomic_store_n(&gFrameState, state, __ATOMIC_RELEASE);
        }
        const char *name = !enabled ? "disabled" : state == kFrameIdle ? "idle" :
                           state == kFrameArmed ? "armed" : state == kFrameCapturing ? "capturing" : "ready";
        id = enabled && gFrameCapture ? gFrameCapture->id : 0;
        if (state == kFrameReady && enabled) {
            bytes = snprintf(line, sizeof(line), "TB710FU FRAME status state=%s id=%u w=%u h=%u "
                             "us=%llu format=%08x source_w=%u source_h=%u\n", name, id, kFrameWidth, kFrameHeight,
                             (unsigned long long)gFrameCapture->timeUs, gFrameCapture->format,
                             gFrameCapture->width, gFrameCapture->height);
        } else {
            bytes = snprintf(line, sizeof(line), "TB710FU FRAME status state=%s id=%u w=%u h=%u\n",
                             name, id, kFrameWidth, kFrameHeight);
        }
    } else if (state != kFrameReady || id != gFrameCapture->id) {
        __atomic_store_n(&gFrameCommandLock, 0, __ATOMIC_RELEASE);
        frameCommandError(emit, state != kFrameReady ? "not-ready" : "wrong-id");
        return;
    } else {
        bytes = snprintf(line, sizeof(line), "TB710FU FRAME row id=%u side=%s y=%u data=", id, scanout ? "dst" : "src", row);
        if (bytes > 0 && size_t(bytes) + kFrameWidth * 4 < sizeof(line)) {
            const auto &pixels = scanout ? gFrameCapture->scanout[row] : gFrameCapture->source[row];
            constexpr char hex[] = "0123456789abcdef";
            for (const uint16_t pixel : pixels) {
                line[bytes++] = hex[(pixel >> 12) & 15];
                line[bytes++] = hex[(pixel >> 8) & 15];
                line[bytes++] = hex[(pixel >> 4) & 15];
                line[bytes++] = hex[pixel & 15];
            }
            line[bytes++] = '\n';
        } else {
            bytes = 0;
        }
    }
    __atomic_store_n(&gFrameCommandLock, 0, __ATOMIC_RELEASE);
    if (bytes > 0 && size_t(bytes) < sizeof(line)) emit(line, size_t(bytes));
}

extern "C" void native_legacy_retirement_observed(IOService *display)
{
    gRetirements = gRetirements + 1;
    if (!gRetireLogged) {
        gRetireLogged = true;
        tb710fu_gop_blank_now();
        printf("TB710FU GopDisplay: first retirement display=%p retires=%llu\n",
               (void *)display, (unsigned long long)gRetirements);
    }
}

extern "C" void tb710fu_gop_display_report(void)
{
    /* pl52: the CDC "disp" verb. Everything the pl51 log could not show: how many
     * clients arrived, how many frames reached the scanout, and - the decisive
     * one - where each submitted swap stopped inside the lifecycle below. */
    printf("TB710FU GopDisplay: disp clients=%llu frames=%llu transfers=%llu retire=%llu "
           "vsync_send=%llu vsync_deliv=%llu rejected=%llu hotplug=%llu swapinfo=%llu/%llu "
           "relbuf=%llu guards=%llu vsync_obs=%u:%llu/%llu/%llu/%llu/%llu/%llu\n",
           (unsigned long long)gClientEntries, (unsigned long long)gFrames,
           (unsigned long long)gTransfers, (unsigned long long)gRetirements,
           (unsigned long long)gVsyncSends, (unsigned long long)gVsyncDelivered,
           (unsigned long long)gRejectedSurfaces, (unsigned long long)gHotplugSends,
           (unsigned long long)gSwapInfoSends, (unsigned long long)gSwapInfoDelivered,
           (unsigned long long)gRelbufDelivered,
           (unsigned long long)gGuardHits,
           (unsigned)gVsyncObsHz,
           (unsigned long long)gVsyncObs[0], (unsigned long long)gVsyncObs[1],
           (unsigned long long)gVsyncObs[2], (unsigned long long)gVsyncObs[3],
           (unsigned long long)gVsyncObs[4], (unsigned long long)gVsyncObs[5]);
    /* What the panel and the controller actually latch, next to what the driver reported above. */
    native_legacy_report_vblank();
    native_legacy_report_panel_timing();
    printf("TB710FU GopDisplay: api_power off=%llu on=%llu skipped=%llu failed=%llu\n",
           (unsigned long long)__atomic_load_n(&gApiPowerOff, __ATOMIC_RELAXED),
           (unsigned long long)__atomic_load_n(&gApiPowerOn, __ATOMIC_RELAXED),
           (unsigned long long)__atomic_load_n(&gApiPowerSkipped, __ATOMIC_RELAXED),
           (unsigned long long)__atomic_load_n(&gApiPowerFailed, __ATOMIC_RELAXED));
    printf("TB710FU GopDisplay: swap validated=%u kicks=%u inflight=%u notready=%u nohead=%u "
           "latchbusy=%u fence=%u copy=%u blank=%u flips=%u latches=%u retires=%u slow=%u "
           "maxus=%u totalus=%u depth=%u\n",
           native_legacy_swapstat[0], native_legacy_swapstat[1], native_legacy_swapstat[2],
           native_legacy_swapstat[3], native_legacy_swapstat[4], native_legacy_swapstat[5],
           native_legacy_swapstat[6], native_legacy_swapstat[7], native_legacy_swapstat[8],
           native_legacy_swapstat[9], native_legacy_swapstat[10], native_legacy_swapstat[11],
           native_legacy_swapstat[12], native_legacy_swapstat[13], native_legacy_swapstat[14],
           native_legacy_swapstat[15]);
    printf("TB710FU GopDisplay: formats bgra=%u abgr=%u half=%u refused=%u lastfmt=%08x "
           "direct=%u gpu8=%u gpu16=%u cpu8=%u cpu16=%u\n",
           native_legacy_formats[0], native_legacy_formats[1], native_legacy_formats[2],
           native_legacy_formats[3], native_legacy_formats[4], native_legacy_formats[5],
           native_legacy_formats[6], native_legacy_formats[7], native_legacy_formats[8],
           native_legacy_formats[9]);
    if (gRejectSwapCount) {
        printf("TB710FU GopDisplay: reject_swap n=%llu reason=%u masks=(%x,%x,%x) "
               "srect=(%u,%u,%u,%u) drect=(%u,%u,%u,%u) opt=(%x,%x,%x) dims=(%u,%u) "
               "surf=%llux%llu fmt=%08x p=%u\n",
               (unsigned long long)gRejectSwapCount, gLastRejectReason,
               gLastRejectMasks[0], gLastRejectMasks[1], gLastRejectMasks[2],
               gLastRejectRect0[0], gLastRejectRect0[1], gLastRejectRect0[2], gLastRejectRect0[3],
               gLastRejectRect1[0], gLastRejectRect1[1], gLastRejectRect1[2], gLastRejectRect1[3],
               gLastRejectOpts[0], gLastRejectOpts[1], gLastRejectOpts[2],
               gLastRejectDims[0], gLastRejectDims[1],
               (unsigned long long)gLastRejectSurfW, (unsigned long long)gLastRejectSurfH,
               gLastRejectSurfFmt, gLastRejectSurfPlanes);
    }
    printf("TB710FU GopDisplay: scanout flips=%u mapped=%u mapfail=%u released=%u copies=%u "
           "bootflips=%u gpuwait=%u waitus=%u maxwait=%u long250=%u miss8=%u "
           "surfaces=%u checked=%u\n",
           native_legacy_direct[0], native_legacy_direct[1], native_legacy_direct[2],
           native_legacy_direct[6], native_legacy_direct[7], native_legacy_direct[8],
           native_legacy_direct[9], native_legacy_direct[10], native_legacy_direct[11],
           native_legacy_direct[12], native_legacy_direct[13],
           native_legacy_surfaces[0], native_legacy_surfaces[1]);
    printf("TB710FU GopDisplay: c2 sfi=%llu mask=%llu/%llx col=%llu/%llu notify=%llu/%llu err=%llx "
           "scanret=%u/%u/%u lag=%u,%u,%u,%u,%u,%u,%u,%u\n",
           (unsigned long long)native_legacy_c2_stats[0], (unsigned long long)native_legacy_c2_stats[1],
           (unsigned long long)native_legacy_c2_stats[2], (unsigned long long)native_legacy_c2_stats[3],
           (unsigned long long)native_legacy_c2_stats[4], (unsigned long long)native_legacy_c2_stats[5],
           (unsigned long long)native_legacy_c2_stats[7], (unsigned long long)native_legacy_c2_stats[6],
           native_legacy_scan_return[0], native_legacy_scan_return[1], native_legacy_scan_return[2],
           native_legacy_frame_lag[0], native_legacy_frame_lag[1], native_legacy_frame_lag[2],
           native_legacy_frame_lag[3], native_legacy_frame_lag[4], native_legacy_frame_lag[5],
           native_legacy_frame_lag[6], native_legacy_frame_lag[7]);
    printf("TB710FU GopDisplay: pipe staged=%llu sflips=%llu irqwake=%llu tmrwake=%llu "
           "dpu_uncached=%llu dpu_clean=%llu dualwait=%llu timed=%llu\n",
           (unsigned long long)native_legacy_pipe_stats[0], (unsigned long long)native_legacy_pipe_stats[1],
           (unsigned long long)native_legacy_pipe_stats[2], (unsigned long long)native_legacy_pipe_stats[3],
           (unsigned long long)native_legacy_pipe_stats[4], (unsigned long long)native_legacy_pipe_stats[5],
           (unsigned long long)native_legacy_pipe_stats[6], (unsigned long long)native_legacy_pipe_stats[7]);
    printf("TB710FU GopDisplay: e1 q=%llu r0=%llu r1=%llu clean=%llu fb=%llu early=%llu saved=%llu max=%llu\n",
           (unsigned long long)native_legacy_e1_stats[0], (unsigned long long)native_legacy_e1_stats[1],
           (unsigned long long)native_legacy_e1_stats[2], (unsigned long long)native_legacy_e1_stats[3],
           (unsigned long long)native_legacy_e1_stats[4], (unsigned long long)native_legacy_e1_stats[5],
           (unsigned long long)native_legacy_e1_stats[6], (unsigned long long)native_legacy_e1_stats[7]);
    /* Whether prepare_scanout() is actually pacing the copy. counters holds the two INTF frame
     * values it last saw: if they never differ, the window it reads is not the one this display
     * advances, and the wait has switched itself off (disabled=1). */
    printf("TB710FU GopDisplay: scanoutwait counters=%u/%u valid=%u disabled=%u misses=%u\n",
           (unsigned)gScanoutCounter[0], (unsigned)gScanoutCounter[1],
           (unsigned)gScanoutCounterValid, (unsigned)gScanoutDisabled,
           (unsigned)gScanoutMisses);
    {
        uint64_t lastNs = 0, maxNs = 0, sumNs = 0;
        const uint64_t cnt = gCopyCount;
        absolutetime_to_nanoseconds(gCopyTicksLast, &lastNs);
        absolutetime_to_nanoseconds(gCopyTicksMax, &maxNs);
        absolutetime_to_nanoseconds(gCopyTicksSum, &sumNs);
        printf("TB710FU GopDisplay: copy n=%llu bytes=%llu last_us=%llu avg_us=%llu max_us=%llu\n",
               (unsigned long long)cnt, (unsigned long long)gCopyBytesLast,
               (unsigned long long)(lastNs / 1000ull),
               (unsigned long long)(cnt ? (sumNs / 1000ull) / cnt : 0ull),
               (unsigned long long)(maxNs / 1000ull));
    }

    if (!__atomic_load_n(&gPixelSampleEnabled, __ATOMIC_RELAXED) || !lockPixelSampleResult()) return;
    const auto sample = gPixelSampleResult;
    const uint64_t reports = gPixelSampleReports;
    const uint64_t sourceChanged = gPixelSampleChangedFrames;
    const uint64_t scanoutMismatch = gPixelSampleMismatchFrames;
    unlockPixelSampleResult();
    printf("TB710FU GopDisplay: sample reports=%llu changed_frames=%llu mismatch_frames=%llu "
           "cpu_frame=%llu us=%llu %ux%u format=%08x source_stride=%llu source_offset=%llu scanout_stride=%llu\n",
           (unsigned long long)reports, (unsigned long long)sourceChanged, (unsigned long long)scanoutMismatch,
           (unsigned long long)sample.frame, (unsigned long long)sample.timeUs, sample.width, sample.height, sample.format,
           (unsigned long long)sample.sourceStride, (unsigned long long)sample.sourceOffset, (unsigned long long)sample.scanoutStride);
    if (!reports) return;
    for (unsigned region = 0; region < kPixelSampleRegionCount; ++region) {
        const auto &counts = sample.counts[region];
        printf("TB710FU GopDisplay: sample %s points=%u black_src/dst=%u/%u green_src/dst=%u/%u changed=%u mismatch=%u\n",
               kPixelSampleRegions[region].name, kPixelSamplesPerRegion, counts.sourceBlack, counts.scanoutBlack,
               counts.sourceGreen, counts.scanoutGreen, counts.sourceChanged, counts.scanoutMismatch);
    }
}

extern "C" bool native_legacy_gpu_offer(void *display, IOMemoryDescriptor *memory, uint64_t stride,
                                        uint32_t width, uint32_t height, uint32_t format)
{
    // The Adreno presenter (NativeGOPPresenter) is not part of this archive: the
    // backend keeps the CPU copy path and never claims a GPU fence.
    (void)display;
    (void)memory;
    (void)stride;
    (void)width;
    (void)height;
    (void)format;
    return false;
}

extern "C" void native_legacy_gpu_fallback_observed(int status)
{
    (void)status;
}

extern "C" void native_legacy_vsync_notify(void *display, uint64_t timestamp, uint64_t continuousTime,
                                           uint64_t interval)
{
    /* The family's own display-refresh sender. The render server paces its
     * display timer by these messages; pl46's no-op left it without a vblank. */
    gVsyncSends = gVsyncSends + 1;
    typedef void (*Fn)(void *, uint64_t, uint64_t, uint64_t);
    Fn send = legacyFamilyFunction<Fn>(kLegacySwapNotifyDispatchFixture);
    if (!display || !send) {
        if (!gVsyncLogged) {
            gVsyncLogged = true;
            printf("TB710FU GopDisplay: vsync sender unavailable (display=%p slide=%llx), clients get no vblank\n",
                   (void *)display, (unsigned long long)gIoavSlide);
        }
        return;
    }
    if (!gVsyncLogged) {
        gVsyncLogged = true;
        printf("TB710FU GopDisplay: vsync sender live (fixture %llx + slide %llx)\n",
               (unsigned long long)kLegacySwapNotifyDispatchFixture, (unsigned long long)gIoavSlide);
    }
    send(display, timestamp, continuousTime, interval);
    gVsyncDelivered = gVsyncDelivered + 1;
}

extern "C" bool native_legacy_set_refresh_properties(void *display)
{
    /* Publishes IOMFBDisplayRefresh through slot-301 refresh words. Nothing in
     * the family calls it; without it the render server keeps its own 1/60 s
     * heartbeat, so this is pacing fidelity rather than a hard blocker. */
    typedef bool (*Fn)(void *);
    Fn publish = legacyFamilyFunction<Fn>(kLegacyRefreshPropertiesFixture);
    if (!display || !publish) {
        if (!gRefreshLogged) {
            gRefreshLogged = true;
            printf("TB710FU GopDisplay: no refresh publisher %p\n",
                   (void *)display);
        }
        return false;
    }
    bool ok = publish(display);
    if (!gRefreshLogged) {
        gRefreshLogged = true;
        printf("TB710FU GopDisplay: IOMFBDisplayRefresh published=%d\n", ok ? 1 : 0);
    }
    return ok;
}

extern "C" void native_legacy_vsync_observed(unsigned event, unsigned hz)
{
    if (event < 6u) gVsyncObs[event] = gVsyncObs[event] + 1u;
    if (hz) gVsyncObsHz = hz;
}

extern "C" void native_legacy_swap_info_dispatch(void *display, void *blob)
{
    /* The family's swap-statistics sender. It dereferences the notification
     * object at instance +0x2108 without a null check, so that pointer is tested
     * here first; a display that never started leaves it null and is skipped. */
    gSwapInfoSends = gSwapInfoSends + 1;
    typedef void (*Fn)(void *, void *);
    Fn dispatch = legacyFamilyFunction<Fn>(kLegacySwapInfoDispatchFixture);
    if (!display || !blob || !dispatch) {
        if (!gSwapInfoLogged) {
            gSwapInfoLogged = true;
            printf("TB710FU GopDisplay: swap-info sender unavailable (display=%p blob=%p)\n",
                   (void *)display, blob);
        }
        return;
    }
    uintptr_t notification = 0;
    memcpy(&notification, (const unsigned char *)display + kLegacyNotifyObjectOffset, sizeof(notification));
    if (!notification) {
        if (!gSwapInfoLogged) {
            gSwapInfoLogged = true;
            printf("TB710FU GopDisplay: swap-info no notify +%x\n",
                   kLegacyNotifyObjectOffset);
        }
        return;
    }
    if (!gSwapInfoLogged) {
        gSwapInfoLogged = true;
        printf("TB710FU GopDisplay: swap-info live %llx+%llx\n",
               (unsigned long long)kLegacySwapInfoDispatchFixture, (unsigned long long)gIoavSlide);
    }
    dispatch(display, blob);
    gSwapInfoDelivered = gSwapInfoDelivered + 1;
}

extern "C" IOReturn native_legacy_relbufinfo_notify_dispatch(void *display, uint32_t swapID,
                                                             uint64_t time1, uint64_t time2)
{
    /* Native 26C5035r IOMobileFramebufferLegacy::relbufinfo_notify_dispatch
     * (0xfffffe000ac2e780, client list at display+0x2098). */
    constexpr uint64_t kLegacyRelbufNotifyFixture = 0xfffffe000ac2e780ULL;
    constexpr unsigned kLegacyRelbufClientsOffset = 0x2098u;
    typedef IOReturn (*RelbufFn)(void *, uint32_t, uint64_t, uint64_t);
    RelbufFn relbuf = legacyFamilyFunction<RelbufFn>(kLegacyRelbufNotifyFixture);
    if (!display || !swapID || !relbuf) {
        return kIOReturnNotReady;
    }
    uintptr_t relbufClients = 0;
    memcpy(&relbufClients, (const unsigned char *)display + kLegacyRelbufClientsOffset, sizeof(relbufClients));
    if (!relbufClients) {
        static bool relbufDiagLogged = false;
        if (!relbufDiagLogged) {
            relbufDiagLogged = true;
            printf("TB710FU GopDisplay: relbuf waiting for client list swapID=%u\n", swapID);
        }
        return kIOReturnNotReady;
    }
    const IOReturn rc = relbuf(display, swapID, time1, time2);
    gRelbufDelivered = gRelbufDelivered + 1;
    return rc;
}

extern "C" void native_legacy_hotplug_notify(void *display, uint64_t state)
{
    /* The family's hotPlug_notify is non-virtual and has no adopted vtable slot;
     * this backend publishes the state directly instead. What the panel
     * connection carries is one word - the gated setter
     * (__ZN25IOMobileFramebufferLegacy23set_hotPlug_state_gatedEj, 26C5035r)
     * stores state at instance +0x2380 and get_digital_out_state_gated() reads
     * it back for the user client - so writing it here keeps the connected
     * answer WindowServer reads at boot. Only the workloop notification push
     * that hotPlug_notify's runAction performs is still missing. */
    gHotplugSends = gHotplugSends + 1;
    if (display) {
        uint32_t value = (uint32_t)state;
        memcpy((unsigned char *)display + kLegacyHotPlugState, &value, sizeof(value));
    }
    printf("TB710FU GopDisplay: hotplug state %llu published to the family\n",
           (unsigned long long)state);
}

extern "C" OSObject *native_legacy_ioav_timing(const void *data, uint32_t standardType, uint32_t timingStandard)
{
    gIoavRequests = gIoavRequests + 1;
    if (!data) {
        printf("TB710FU GopDisplay: IOAV no timing data\n");
        return nullptr;
    }
    if (!ioavPrepare()) {
        return nullptr;
    }
    /* withData's own sequence: allocate through the class, then initWithData
     * through the object's live vtable (slot 0x170, diversity 0xf722). */
    OSObject *timing = OSMetaClass::allocClassWithName("IOAVVideoTimingElement");
    if (!timing) {
        printf("TB710FU GopDisplay: IOAV timing allocation failed\n");
        return nullptr;
    }
    uintptr_t vtable = ioavObjectVtable(timing);
    uintptr_t expected = kIoavTimingVtableFixture + 16 + gIoavSlide;
    if (vtable != expected) {
        printf("TB710FU GopDisplay: IOAV bad timing vtable %p/%p\n",
               (void *)vtable, (void *)expected);
        timing->release();
        return nullptr;
    }
    typedef bool (*Fn)(void *, const void *, uint32_t, uint32_t);
    Fn initWithData = ioavEntry<Fn>(vtable, kIoavTimingInitWithDataSlot,
                                    kIoavTimingInitWithDataDiversity);
    bool built = initWithData ? initWithData(timing, data, standardType, timingStandard) : false;
    printf("TB710FU GopDisplay: IOAV timing=%p vtable=%p initWithData=%d%s\n",
           (void *)timing, (void *)vtable, built ? 1 : 0,
           initWithData ? "" : " (slot rejected)");
    if (!built) {
        timing->release();
        return nullptr;
    }
    gIoavTimings = gIoavTimings + 1;
    return timing;
}

extern "C" void native_legacy_ioav_timing_colors(OSObject *timing, OSArray *colors)
{
    if (!timing || !colors) {
        printf("TB710FU GopDisplay: IOAV setColorElements skipped (timing=%p colors=%p)\n",
               (void *)timing, (void *)colors);
        return;
    }
    uintptr_t vtable = ioavObjectVtable(timing);
    typedef void (*Fn)(void *, OSArray *);
    Fn setColorElements = vtable ? ioavEntry<Fn>(vtable, kIoavTimingSetColorElementsSlot,
                                                 kIoavTimingSetColorElementsDiversity) : nullptr;
    if (!setColorElements) {
        printf("TB710FU GopDisplay: IOAV setColorElements unavailable (vtable=%p)\n", (void *)vtable);
        return;
    }
    setColorElements(timing, colors);
    printf("TB710FU GopDisplay: IOAV setColorElements done\n");
}

extern "C" OSObject *native_legacy_ioav_color(uint32_t standardType, uint32_t depth, uint32_t encoding,
                                              uint32_t range, uint32_t eotf, uint32_t colorimetry, bool wide,
                                              const OSDictionary *primaries, const OSDictionary *gamma,
                                              const OSDictionary *matrix, const OSSet *capabilities)
{
    gIoavRequests = gIoavRequests + 1;
    if (!ioavPrepare()) {
        return nullptr;
    }
    if (!gIoavSlideValid) {
        printf("TB710FU GopDisplay: IOAV no color slide\n");
        return nullptr;
    }
    /* withCapabilities is not virtual: no colour-vtable entry exists for it, so
     * it is called at fixture + slide after the prologue check. */
    uintptr_t address = kIoavColorFactoryFixture + gIoavSlide;
    if (!ioavTextLooksLive(address)) {
        printf("TB710FU GopDisplay: IOAV bad color factory %p\n",
               (void *)address);
        return nullptr;
    }
    typedef OSObject *(*Fn)(uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, bool,
                            const OSDictionary *, const OSDictionary *, const OSDictionary *, const OSSet *);
    Fn withCapabilities = reinterpret_cast<Fn>(
        ptrauth_sign_unauthenticated(reinterpret_cast<void *>(address),
                                     ptrauth_key_function_pointer, 0));
    OSObject *color = withCapabilities(standardType, depth, encoding, range, eotf, colorimetry, wide,
                                       primaries, gamma, matrix, capabilities);
    uintptr_t vtable = color ? ioavObjectVtable(color) : 0;
    uintptr_t expected = kIoavColorVtableFixture + 16 + gIoavSlide;
    printf("TB710FU GopDisplay: IOAV color=%p vtable=%p expected=%p\n",
           (void *)color, (void *)vtable, (void *)expected);
    if (!color || vtable != expected) {
        if (color) {
            color->release();
        }
        return nullptr;
    }
    gIoavColors = gIoavColors + 1;
    return color;
}

// Optional GPU/DPU weak_import hooks from NativeLegacyDisplay.cpp.
//
// The two fence hooks are the display's only way to learn that the GPU has
// actually retired a frame: NativeLegacyDisplay's gpuWrote() asks them before
// it hands a surface to the DPU direct-scanout path, and returns "not yet" on
// false.  drivers/Adreno740/NativeAdrenoPublish.cpp defines the real pair, and
// libTb710fuA750.a is force-loaded into the same kernel, so a strong stub here
// would collide with it.  Both archives are -force_load'ed, which makes the
// duplicate a silent "first archive wins" rather than a link error: this
// archive is linked before the A750 one (board.toml lists gop-display ahead of
// a750), so the stub used to win and every frame fell back to the CPU copy
// (cpu8 growing, gpu8/direct/flips stuck at 0).  Guard the stubs on the same
// XNU_TB710FU_A750 switch the A750 build defines instead of on a build that
// never defined it.
//
// The trace hooks belong inside the same guard.  NativeGpuTrace.inc, which
// NativeAdrenoPublish.cpp includes, defines native_gpu_trace_enabled() and
// native_gpu_trace_record() as strong extern "C" symbols, so they end up in
// NativeAdrenoPublish.o.  Keeping the stubs outside the guard made the link
// fail outright with "2 duplicate symbols" once the fences stubs were
// switched off (run 46953618557), which is exactly the collision the guard
// exists to prevent.  All four symbols now have one owner: the A750 archive
// when XNU_TB710FU_A750 is set, this archive otherwise.
#if !defined(XNU_TB710FU_A750) || !XNU_TB710FU_A750
extern "C" bool native_adreno_fences(uint32_t *submitted, uint32_t *retired)
{
    (void)submitted;
    (void)retired;
    return false;
}

extern "C" bool native_adreno_fences_detail(uint32_t *a, uint32_t *b, uint32_t *c)
{
    (void)a;
    (void)b;
    (void)c;
    return false;
}

extern "C" int native_gpu_trace_enabled(void)
{
    return 0;
}

extern "C" void native_gpu_trace_record(uint32_t event, uint32_t pid, const uint64_t *values, uint32_t count)
{
    (void)event;
    (void)pid;
    (void)values;
    (void)count;
}

extern "C" bool native_adreno_surface_fence(uint64_t first_pa, uint64_t mid_pa, uint64_t last_pa, void *info)
{
    (void)first_pa;
    (void)mid_pa;
    (void)last_pa;
    (void)info;
    return false;
}

extern "C" void native_adreno_register_display_wake(void (*cb)(void *), void *ctx)
{
    (void)cb;
    (void)ctx;
}

extern "C" void native_adreno_arm_display_watch(uint32_t r0Target, uint32_t r1Target,
                                                uint32_t globalTarget, bool useSurface)
{
    (void)r0Target;
    (void)r1Target;
    (void)globalTarget;
    (void)useSurface;
}

extern "C" void native_adreno_disarm_display_watch(void)
{
}

extern "C" void native_adreno_display_fence_wait(void)
{
}
#endif /* !XNU_TB710FU_A750 */
