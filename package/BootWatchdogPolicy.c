// SPDX-License-Identifier: MIT
// Adapted from UniXNU/UniXNU-sheng@1108068537d5396edb2c63b2f8c6f5b97b0a4bbc,
// package/BootWatchdogPolicy.c. Runs after writable Data + firmlinks mount,
// before /sbin/launchd exec, to write disabled.plist when disable-watchdogd=1.
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/proc.h>
#include <sys/sysproto.h>
#include <sys/fcntl.h>
#include <sys/stat.h>
#include <sys/vnode.h>
#include <sys/vnode_if.h>
#include <sys/uio.h>
#include <sys/dirent.h>
#include <pexpert/pexpert.h>
/* Per-thread CPU accounting for the "threads" shell verb. bsd_kern.c already
 * serves fill_taskthreadlist()/fill_taskthreadinfo() to proc_info, and both run
 * under task_lock with no Z_WAITOK allocation, so they are safe from the CDC
 * worker. task_findtid()/thread_get_block_hint() are the same pair
 * kern_sysctl.c uses to report a block hint, and thread.h only exposes
 * struct thread itself under MACH_KERNEL_PRIVATE, which a BSD translation unit
 * does not define: the wait state has to come through the accessor. */
#include <sys/bsdtask_info.h>
#include <kern/task.h>
#include <kern/thread.h>
/* thread.h only pulls this in under MACH_KERNEL_PRIVATE (it needs the enum for
 * struct thread's block_hint field), but the enum itself has no such guard and
 * thread_get_block_hint() hands one back as a uint32_t. Including it directly is
 * what lets the wait column be spelled out instead of printed as a raw number. */
#include <kern/block_hint.h>

/* vnode_if.h keeps this behind XNU_KERNEL_PRIVATE, which MakeInc.def defines
 * for the kernel build. A second identical prototype costs nothing and keeps
 * this file compiling if the record ever drops the define. */
extern errno_t VNOP_READDIR(vnode_t, struct uio *, int, int *, int *,
                            vfs_context_t);

static const char policy_head[] =
    "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
    "<!DOCTYPE plist PUBLIC \"-//Apple//DTD PLIST 1.0//EN\" \"http://www.apple.com/DTDs/PropertyList-1.0.dtd\">\n"
    "<plist version=\"1.0\"><dict>";
static const char policy_watchdogd[] =
    "<key>com.apple.watchdogd</key><true/>"
    "<key>com.apple.lskdd</key><true/>"
    "<key>com.apple.CSCSupportd</key><true/>"
    "<key>com.apple.mdmclient.daemon.runatboot</key><true/>";
static const char policy_tail[] = "</dict></plist>\n";

static void
clean_stale_network_interfaces(proc_t p, user_addr_t scratch)
{
    unsigned wifi = 0;
    if (!PE_parse_boot_argn("wifi", &wifi, sizeof(wifi)) || wifi < 5u) {
        return;
    }
    const char *plist = "/Library/Preferences/SystemConfiguration/NetworkInterfaces.plist";
    int32_t result = 0;
    if (copyout(plist, scratch, strlen(plist) + 1) != 0) {
        return;
    }
    struct open_args op = { .path = scratch, .flags = O_RDONLY, .mode = 0 };
    if (open(p, &op, &result) != 0 || result < 0) {
        return;
    }
    int fd = result;
    char buf[2048];
    struct read_args rd = { .fd = fd, .cbuf = scratch + 0x200, .nbyte = sizeof(buf) - 1 };
    user_ssize_t nread = 0;
    int rerr = read(p, &rd, &nread);
    struct close_args cl = { .fd = fd };
    (void)sys_close(p, &cl, &result);
    if (rerr != 0 || nread <= 0) {
        return;
    }
    if ((size_t)nread >= sizeof(buf)) {
        nread = (user_ssize_t)(sizeof(buf) - 1);
    }
    if (copyin(scratch + 0x200, buf, (size_t)nread) != 0) {
        return;
    }
    buf[nread] = '\0';
    const char *needle = "Tb710fuEthernet";
    const size_t nlen = strlen(needle);
    int found = 0;
    for (size_t i = 0; i + nlen <= (size_t)nread; ++i) {
        if (memcmp(buf + i, needle, nlen) == 0) {
            found = 1;
            break;
        }
    }
    if (!found) {
        return;
    }
    if (copyout(plist, scratch, strlen(plist) + 1) != 0) {
        return;
    }
    struct unlink_args ua = { .path = scratch };
    int uerr = unlink(p, &ua, &result);
    printf("TB710FU boot-policy: removed stale NetworkInterfaces.plist (Tb710fuEthernet -> en0 WifiNet) status=%d\n", uerr);
}

/* -------------------------------------------------------------------------
 * Wi-Fi auto-join repair.
 *
 * Two separate defects keep the saved network from coming back by itself:
 *
 *  1. The Tb710fuEthernet -> Tb710fuWifiNet migration left the en0
 *     NetworkService typed as something configd does not accept. configd's
 *     _SCNetworkInterfaceCreateWithEntity() only descends into the AirPort
 *     branch when the stored Type value is "Ethernet"; anything else, including
 *     the "Wi-Fi" and "IEEE80211" this file wrote in earlier revisions, reaches
 *     the "if unknown interface" path and the service is dropped. The value
 *     configd itself writes for a Wi-Fi interface is therefore Type = Ethernet
 *     with Hardware = AirPort, and that is what this repair now restores. It
 *     has to run before launchd because configd rewrites the file from memory
 *     afterwards.
 *
 *  2. airportd auto-joins by walking PreferredOrder in
 *     com.apple.airport.preferences.plist. The list is empty here because every
 *     association so far was started by the kernel, never by the daemon itself,
 *     so the daemon has nothing to walk. Fill it from the saved networks.
 *
 * The saved-network store is a binary plist whose dictionary key is the literal
 * string "wifi.network.ssid." followed by the SSID. A bplist ASCII string of 15
 * or more bytes is encoded as 0x5F, an int marker 0x10, then the byte length, so
 * the SSID length is exactly length - 18 and no printable-run guessing is
 * needed. Anything else is treated as an unexpected layout and left alone.
 * ------------------------------------------------------------------------- */
#define TB710FU_BOOTP_FILE_MAX 16384
#define TB710FU_BOOTP_SSID_MARK "wifi.network.ssid."
#define TB710FU_BOOTP_SSID_SKIP (sizeof(TB710FU_BOOTP_SSID_MARK) - 1)

static char gBootPolicySource[TB710FU_BOOTP_FILE_MAX];
static char gBootPolicyTarget[TB710FU_BOOTP_FILE_MAX];

static const char *
boot_policy_find(const char *hay, size_t hay_len, const char *needle)
{
    const size_t nlen = strlen(needle);
    if (!nlen || hay_len < nlen) {
        return NULL;
    }
    for (size_t i = 0; i + nlen <= hay_len; ++i) {
        if (memcmp(hay + i, needle, nlen) == 0) {
            return hay + i;
        }
    }
    return NULL;
}

static size_t
boot_policy_read(proc_t p, user_addr_t scratch, const char *path, char *dst, size_t cap)
{
    if (copyout(path, scratch, strlen(path) + 1) != 0) {
        return 0;
    }
    int32_t result = 0;
    struct open_args op = { .path = scratch, .flags = O_RDONLY, .mode = 0 };
    if (open(p, &op, &result) != 0 || result < 0) {
        return 0;
    }
    int fd = result;
    size_t total = 0;
    while (total < cap) {
        size_t want = cap - total;
        if (want > 0x1f0) {
            want = 0x1f0;
        }
        struct read_args rd = { .fd = fd, .cbuf = scratch + 0x200, .nbyte = want };
        user_ssize_t nread = 0;
        if (read(p, &rd, &nread) != 0 || nread <= 0) {
            break;
        }
        if (copyin(scratch + 0x200, dst + total, (size_t)nread) != 0) {
            break;
        }
        total += (size_t)nread;
        if ((size_t)nread < want) {
            break;
        }
    }
    struct close_args cl = { .fd = fd };
    (void)sys_close(p, &cl, &result);
    return total;
}

static int
boot_policy_write(proc_t p, user_addr_t scratch, const char *path, const char *src, size_t len)
{
    if (copyout(path, scratch, strlen(path) + 1) != 0) {
        return -1;
    }
    int32_t result = 0;
    struct open_args op = {
        .path = scratch,
        .flags = O_WRONLY | O_CREAT | O_TRUNC | O_NOFOLLOW,
        .mode = 0644,
    };
    if (open(p, &op, &result) != 0 || result < 0) {
        return -1;
    }
    int fd = result;
    size_t sent = 0;
    while (sent < len) {
        size_t piece = len - sent;
        if (piece > 0x1f0) {
            piece = 0x1f0;
        }
        if (copyout(src + sent, scratch + 0x200, piece) != 0) {
            break;
        }
        struct write_args wr = { .fd = fd, .cbuf = scratch + 0x200, .nbyte = piece };
        user_ssize_t written = 0;
        if (write(p, &wr, &written) != 0 || written != (user_ssize_t)piece) {
            break;
        }
        sent += piece;
    }
    struct fchown_args owner = { .fd = fd, .uid = 0, .gid = 0 };
    (void)fchown(p, &owner, &result);
    struct fchmod_args mode = { .fd = fd, .mode = 0644 };
    (void)fchmod(p, &mode, &result);
    struct fsync_args sync = { .fd = fd };
    (void)fsync(p, &sync, &result);
    struct close_args cl = { .fd = fd };
    (void)sys_close(p, &cl, &result);
    return sent == len ? 0 : -1;
}

/* The saved SSID as the store spells it, or 0 when the layout is not the one
 * this repair understands. */
static size_t
boot_policy_saved_ssid(const char *data, size_t len, char *ssid, size_t cap)
{
    const size_t skip = TB710FU_BOOTP_SSID_SKIP;
    for (size_t i = 0; i + skip < len; ++i) {
        if (memcmp(data + i, TB710FU_BOOTP_SSID_MARK, skip) != 0) {
            continue;
        }
        if (i < 3 || (unsigned char)data[i - 3] != 0x5f ||
            (unsigned char)data[i - 2] != 0x10) {
            continue;
        }
        const size_t total = (unsigned char)data[i - 1];
        if (total <= skip || total - skip > cap || i + total > len) {
            continue;
        }
        const size_t name_len = total - skip;
        memcpy(ssid, data + i + skip, name_len);
        return name_len;
    }
    return 0;
}

/* The saved network service for en0 was created while the interface was still
 * Tb710fuEthernet, so its Interface dictionary says Type = Ethernet even though
 * Hardware is already AirPort and the user-visible name is already Wi-Fi.
 * configd treats preferences.plist as authoritative, so airportd looks at the
 * service, sees a wired one, and never auto-joins; the earlier attempt of
 * deleting the file did not help because configd rewrote the same stale shape
 * from its own cache.
 *
 * The stored value is the SCNetworkInterfaceType *key*, not the resolved type.
 * configd's _SCNetworkInterfaceCreateWithEntity() reads kSCPropNetInterfaceType
 * and only descends into the AirPort branch when that value is "Ethernet":
 *
 *     if (CFEqual(ifType, kSCValNetInterfaceTypeEthernet)) {
 *         ... entity_hardware == AirPort -> kSCNetworkInterfaceTypeIEEE80211
 *     }
 *
 * Any other value falls through to "if unknown interface" and the function
 * returns NULL, so the whole service is dropped. "IEEE80211" is only the
 * resolved SCNetworkInterfaceType that configd derives at run time; it is never
 * written to disk. Two earlier attempts got this wrong: deleting the file let
 * configd rebuild the same stale shape, and writing "IEEE80211" (or "Wi-Fi")
 * made configd discard the service entirely. The correct shape is the one
 * configd itself writes for a Wi-Fi interface: Type = Ethernet + Hardware =
 * AirPort, which is also what NetworkInterfaces.plist already agrees with.
 *
 * configd can leave more than one service for en0 (the stale one plus the one
 * it built later), so every AirPort service is repaired, not just the first.
 * The value is matched by walking from the Hardware key to its Type key rather
 * than by searching for a whole line, because the plist is rewritten by configd
 * with different indentation on different boots. */
#define TB710FU_BOOTP_MAX_EDITS 4

struct boot_policy_edit {
    size_t at;
    size_t old_len;
    const char *text;
    size_t text_len;
};

static const char *
boot_policy_skip_space(const char *cursor, const char *end)
{
    while (cursor < end && (*cursor == ' ' || *cursor == '\t' || *cursor == '\n' ||
                            *cursor == '\r')) {
        ++cursor;
    }
    return cursor;
}

static void
repair_wifi_service(proc_t p, user_addr_t scratch)
{
    unsigned wifi = 0;
    if (!PE_parse_boot_argn("wifi", &wifi, sizeof(wifi)) || wifi < 5u) {
        return;
    }
    const char *path = "/Library/Preferences/SystemConfiguration/preferences.plist";
    const size_t len = boot_policy_read(p, scratch, path, gBootPolicySource,
                                       sizeof(gBootPolicySource));
    if (!len) {
        printf("TB710FU boot-policy: preferences.plist absent, configd builds the Wi-Fi service\n");
        return;
    }
    if (len == sizeof(gBootPolicySource)) {
        printf("TB710FU boot-policy: preferences.plist larger than this repair reads, left alone\n");
        return;
    }
    const char *end = gBootPolicySource + len;
    /* Anchor on Hardware = AirPort so only Wi-Fi services are retyped, then take
     * the Type key that belongs to the same Interface dictionary. */
    static const char hardware_key[] = "<key>Hardware</key>";
    static const char airport_tag[] = "<string>AirPort</string>";
    static const char type_key[] = "<key>Type</key>";
    static const char ethernet_tag[] = "<string>Ethernet</string>";
    /* Values seen in the field: the "Wi-Fi" and "IEEE80211" this repair wrote
     * before the stored key was known. Both make configd drop the service. */
    static const char *const wrong_tags[] = {
        "<string>Wi-Fi</string>",
        "<string>IEEE80211</string>",
    };
    const size_t hardware_key_len = sizeof(hardware_key) - 1;
    const size_t airport_len = sizeof(airport_tag) - 1;
    const size_t type_key_len = sizeof(type_key) - 1;

    struct boot_policy_edit edits[TB710FU_BOOTP_MAX_EDITS];
    size_t edit_count = 0;
    const char *cursor = gBootPolicySource;
    while (cursor < end && edit_count < TB710FU_BOOTP_MAX_EDITS) {
        const char *hardware_at = boot_policy_find(cursor, (size_t)(end - cursor), hardware_key);
        if (!hardware_at) {
            break;
        }
        const char *hardware = boot_policy_skip_space(hardware_at + hardware_key_len, end);
        if ((size_t)(end - hardware) < airport_len ||
            memcmp(hardware, airport_tag, airport_len) != 0) {
            cursor = hardware_at + hardware_key_len;
            continue;
        }
        const char *after_airport = hardware + airport_len;
        const char *type_at = boot_policy_find(after_airport, (size_t)(end - after_airport), type_key);
        if (!type_at) {
            break;
        }
        const char *value = boot_policy_skip_space(type_at + type_key_len, end);
        size_t old_len = 0;
        for (size_t w = 0; w < sizeof(wrong_tags) / sizeof(wrong_tags[0]); ++w) {
            const size_t wrong_len = strlen(wrong_tags[w]);
            if ((size_t)(end - value) >= wrong_len && memcmp(value, wrong_tags[w], wrong_len) == 0) {
                old_len = wrong_len;
                break;
            }
        }
        if (!old_len) {
            cursor = after_airport;
            continue;
        }
        edits[edit_count].at = (size_t)(value - gBootPolicySource);
        edits[edit_count].old_len = old_len;
        edits[edit_count].text = ethernet_tag;
        edits[edit_count].text_len = sizeof(ethernet_tag) - 1;
        ++edit_count;
        cursor = value + old_len;
    }
    if (!edit_count) {
        printf("TB710FU boot-policy: every AirPort service already stores the Ethernet key\n");
        return;
    }
    size_t out_len = len;
    for (size_t e = 0; e < edit_count; ++e) {
        out_len += edits[e].text_len - edits[e].old_len;
    }
    if (out_len > sizeof(gBootPolicyTarget)) {
        printf("TB710FU boot-policy: preferences.plist too large to repair\n");
        return;
    }
    size_t src = 0;
    size_t dst = 0;
    for (size_t e = 0; e < edit_count; ++e) {
        const size_t keep = edits[e].at - src;
        memcpy(gBootPolicyTarget + dst, gBootPolicySource + src, keep);
        dst += keep;
        memcpy(gBootPolicyTarget + dst, edits[e].text, edits[e].text_len);
        dst += edits[e].text_len;
        src = edits[e].at + edits[e].old_len;
    }
    memcpy(gBootPolicyTarget + dst, gBootPolicySource + src, len - src);
    dst += len - src;
    /* Keep a copy so the previous configuration can be restored by hand if the
     * rewritten one turns out wrong. The write below only happens once that copy
     * is on disk, so a failed backup leaves the boot working as before. */
    const char *backup = "/Library/Preferences/SystemConfiguration/preferences.plist.tb710fu-eth";
    if (boot_policy_write(p, scratch, backup, gBootPolicySource, len) != 0) {
        printf("TB710FU boot-policy: preferences.plist backup failed, stale service kept\n");
        return;
    }
    if (boot_policy_write(p, scratch, path, gBootPolicyTarget, dst) != 0) {
        printf("TB710FU boot-policy: preferences.plist write failed, stale service kept\n");
        return;
    }
    printf("TB710FU boot-policy: restored the Ethernet key on %zu AirPort service(s) (%zu bytes)\n",
           edit_count, dst);
}

/* -------------------------------------------------------------------------
 * Duplicate AirPort service convergence.
 *
 * configd keeps one NetworkService per built-in interface, but a pass that
 * decides en0 is unserved mints a new service under a fresh UUID and leaves
 * the old one behind. Three properties of configd's own code make that
 * possible and, together, make it accumulate instead of self-correct:
 *
 *  1. SCNetworkServiceCreate() always calls SCPreferencesPathCreateUniqueChild()
 *     for NetworkServices, so a second call can never land on the existing
 *     NetworkServices/<uuid> node - it allocates a new UUID by construction.
 *
 *  2. The "this interface already has a service" guards
 *     (__SCNetworkServiceExistsForInterface(), and the
 *     CFDictionaryContainsKey() test in
 *     _SCNetworkConfigurationCollectMissingService()) work off
 *     __SCNetworkInterfaceCreateMappingUsingBSDName(), a dictionary keyed by
 *     BSD name. Several services on en0 collapse into that one key - last one
 *     wins - so the extra services are invisible to the guard.
 *
 *  3. The repair path that runs when the validity check fails removes
 *     services by CFEqual on the interface object (remove_service) but adds
 *     them unconditionally (add_service -> SCNetworkServiceCreate). When the
 *     rebuilt interface does not compare equal to the stored one the removal
 *     misses while the addition still happens.
 *
 * The observed history matches this: the two oldest services survived while
 * three newer ones appeared, and configd's own display names for them are
 * "Wi-Fi", "Wi-Fi 2" ... "Wi-Fi 5", i.e. SCNetworkServiceSetName() uniquified
 * each new service against the ones already present.
 *
 * The stored shape is not the problem: Type = Ethernet + Hardware = AirPort is
 * exactly what configd writes for a Wi-Fi interface and it does resolve to
 * IEEE80211 (see the comment above repair_wifi_service()). Retyping the
 * entity therefore cannot stop the growth, which is why this repair stops
 * treating the symptom and converges the file instead: before launchd starts
 * configd, collapse the duplicates to a single AirPort service, so every boot
 * begins from one en0 service and a pass that adds one is undone by the next
 * boot rather than accumulated.
 *
 * Every AirPort service seen in the field is identical apart from its UUID and
 * its display name - empty DNS dictionary, IPv4 DHCP, IPv6 Automatic, the
 * default proxies - so dropping the extras loses no user configuration. The
 * survivor keeps its whole dictionary: the one configd named "Wi-Fi" (the
 * unqualified name it gives the first service for an interface), falling back
 * to the first AirPort service in the file. ServiceOrder and the
 * Network.Service __LINK__ entries for the dropped services are pruned with
 * them, because a reference to a service that is no longer there is itself
 * something configd repairs by creating services.
 * ------------------------------------------------------------------------- */
#define TB710FU_BOOTP_MAX_SERVICES 8
#define TB710FU_BOOTP_MAX_RANGES 64

struct boot_policy_range {
    size_t at;
    size_t len;
    const char *text;
    size_t text_len;
};

struct boot_policy_entry {
    const char *key;
    size_t key_len;
    const char *value;
    const char *value_end;
    const char *entry_start;
    const char *entry_end;
};

static const char *
boot_policy_line_start(const char *base, const char *at)
{
    const char *p = at;
    while (p > base && p[-1] != '\n') {
        --p;
    }
    return p;
}

static const char *
boot_policy_line_end(const char *at, const char *end)
{
    const char *p = at;
    while (p < end && *p != '\n') {
        ++p;
    }
    return p < end ? p + 1 : end;
}

/* One past the matching close tag of the plist value starting at `open`. Only
 * the tag name is compared, so <dict>, <array> and <string> all take the same
 * path, and a self-closing <tag/> is its own end. */
static const char *
boot_policy_value_end(const char *open, const char *end)
{
    if (open >= end || *open != '<') {
        return NULL;
    }
    const char *gt = open;
    while (gt < end && *gt != '>') {
        ++gt;
    }
    if (gt >= end) {
        return NULL;
    }
    if (gt[-1] == '/') {
        return gt + 1;
    }
    const char *name = open + 1;
    size_t name_len = 0;
    while (name + name_len < gt && name[name_len] != ' ' && name[name_len] != '\t' &&
           name[name_len] != '\n' && name[name_len] != '\r') {
        ++name_len;
    }
    if (!name_len) {
        return NULL;
    }
    int depth = 1;
    const char *p = gt + 1;
    while (p < end) {
        const char *lt = memchr(p, '<', (size_t)(end - p));
        if (!lt) {
            return NULL;
        }
        const char *after_name = lt + 1;
        int closing = 0;
        if (after_name < end && *after_name == '/') {
            closing = 1;
            ++after_name;
        }
        if ((size_t)(end - after_name) >= name_len &&
            memcmp(after_name, name, name_len) == 0) {
            const char *tag_end = after_name + name_len;
            while (tag_end < end && (*tag_end == ' ' || *tag_end == '\t' ||
                                     *tag_end == '\n' || *tag_end == '\r')) {
                ++tag_end;
            }
            if (tag_end < end && *tag_end == '>') {
                if (closing) {
                    if (--depth == 0) {
                        return tag_end + 1;
                    }
                } else if (tag_end[-1] != '/') {
                    ++depth;
                }
                p = tag_end + 1;
                continue;
            }
        }
        const char *next_gt = memchr(lt, '>', (size_t)(end - lt));
        if (!next_gt) {
            return NULL;
        }
        p = next_gt + 1;
    }
    return NULL;
}

/* Walks one key/value pair of a plist <dict> body. `*cursor` must point just
 * past the opening <dict>. Returns 1 for an entry, 0 at the closing </dict>,
 * and -1 when the layout is not the tab-indented one configd writes. */
static int
boot_policy_dict_next(const char **cursor, const char *dict_end, const char *base,
                      struct boot_policy_entry *entry)
{
    static const char dict_close[] = "</dict>";
    static const char key_open[] = "<key>";
    static const char key_close[] = "</key>";
    const char *p = boot_policy_skip_space(*cursor, dict_end);
    if ((size_t)(dict_end - p) >= sizeof(dict_close) - 1 &&
        memcmp(p, dict_close, sizeof(dict_close) - 1) == 0) {
        return 0;
    }
    if ((size_t)(dict_end - p) < sizeof(key_open) - 1 ||
        memcmp(p, key_open, sizeof(key_open) - 1) != 0) {
        return -1;
    }
    const char *key = p + sizeof(key_open) - 1;
    const char *key_end = boot_policy_find(key, (size_t)(dict_end - key), key_close);
    if (!key_end) {
        return -1;
    }
    const char *value = boot_policy_skip_space(key_end + sizeof(key_close) - 1, dict_end);
    const char *value_end = boot_policy_value_end(value, dict_end);
    if (!value_end) {
        return -1;
    }
    entry->key = key;
    entry->key_len = (size_t)(key_end - key);
    entry->value = value;
    entry->value_end = value_end;
    entry->entry_start = boot_policy_line_start(base, p);
    entry->entry_end = boot_policy_line_end(value_end, dict_end);
    *cursor = value_end;
    return 1;
}

/* The text between <string> and </string>, or 0 when the value is not a string. */
static int
boot_policy_string_value(const char *value, const char *value_end,
                         const char **text, size_t *text_len)
{
    static const char open[] = "<string>";
    static const char close[] = "</string>";
    const size_t open_len = sizeof(open) - 1;
    const size_t close_len = sizeof(close) - 1;
    if ((size_t)(value_end - value) < open_len + close_len ||
        memcmp(value, open, open_len) != 0 ||
        memcmp(value_end - close_len, close, close_len) != 0) {
        return 0;
    }
    *text = value + open_len;
    *text_len = (size_t)(value_end - value) - open_len - close_len;
    return 1;
}

static void
dedup_wifi_services(proc_t p, user_addr_t scratch)
{
    unsigned wifi = 0;
    if (!PE_parse_boot_argn("wifi", &wifi, sizeof(wifi)) || wifi < 5u) {
        return;
    }
    const char *path = "/Library/Preferences/SystemConfiguration/preferences.plist";
    const size_t len = boot_policy_read(p, scratch, path, gBootPolicySource,
                                       sizeof(gBootPolicySource));
    if (!len || len == sizeof(gBootPolicySource)) {
        /* Absent or too large: repair_wifi_service() already reported it. */
        return;
    }
    const char *end = gBootPolicySource + len;
    static const char dict_open[] = "<dict>";
    const size_t dict_open_len = sizeof(dict_open) - 1;
    static const char ns_key[] = "<key>NetworkServices</key>";
    const char *ns_at = boot_policy_find(gBootPolicySource, len, ns_key);
    if (!ns_at) {
        return;
    }
    const char *ns_value = boot_policy_skip_space(ns_at + sizeof(ns_key) - 1, end);
    const char *ns_end = boot_policy_value_end(ns_value, end);
    if (!ns_end || (size_t)(ns_end - ns_value) < dict_open_len ||
        memcmp(ns_value, dict_open, dict_open_len) != 0) {
        return;
    }

    struct {
        const char *uuid;
        size_t uuid_len;
        const char *name;
        size_t name_len;
        const char *entry_start;
        const char *entry_end;
    } services[TB710FU_BOOTP_MAX_SERVICES];
    size_t service_count = 0;
    int layout_ok = 1;

    static const char hardware_key[] = "<key>Hardware</key>";
    static const char airport_tag[] = "<string>AirPort</string>";
    static const char name_key[] = "<key>UserDefinedName</key>";
    struct boot_policy_entry entry;
    const char *cursor = ns_value + dict_open_len;
    int rc;
    while ((rc = boot_policy_dict_next(&cursor, ns_end, gBootPolicySource, &entry)) == 1) {
        if ((size_t)(entry.value_end - entry.value) < dict_open_len ||
            memcmp(entry.value, dict_open, dict_open_len) != 0) {
            continue;
        }
        const char *hardware = boot_policy_find(entry.value,
                                                (size_t)(entry.value_end - entry.value),
                                                hardware_key);
        if (!hardware) {
            continue;
        }
        const char *hw_value = boot_policy_skip_space(hardware + sizeof(hardware_key) - 1,
                                                      entry.value_end);
        if ((size_t)(entry.value_end - hw_value) < sizeof(airport_tag) - 1 ||
            memcmp(hw_value, airport_tag, sizeof(airport_tag) - 1) != 0) {
            continue;
        }
        /* The service-level name is the last UserDefinedName in the block; the
         * Interface dictionary carries its own copy earlier. */
        const char *name = NULL;
        const char *scan = entry.value;
        for (;;) {
            const char *hit = boot_policy_find(scan, (size_t)(entry.value_end - scan), name_key);
            if (!hit) {
                break;
            }
            name = hit;
            scan = hit + sizeof(name_key) - 1;
        }
        const char *name_text = NULL;
        size_t name_len = 0;
        if (name) {
            const char *name_value = boot_policy_skip_space(name + sizeof(name_key) - 1,
                                                            entry.value_end);
            const char *name_end = boot_policy_value_end(name_value, entry.value_end);
            if (!name_end || !boot_policy_string_value(name_value, name_end, &name_text,
                                                       &name_len)) {
                name_text = NULL;
                name_len = 0;
            }
        }
        if (service_count == TB710FU_BOOTP_MAX_SERVICES) {
            layout_ok = 0;
            break;
        }
        services[service_count].uuid = entry.key;
        services[service_count].uuid_len = entry.key_len;
        services[service_count].name = name_text;
        services[service_count].name_len = name_len;
        services[service_count].entry_start = entry.entry_start;
        services[service_count].entry_end = entry.entry_end;
        ++service_count;
    }
    if (rc < 0) {
        layout_ok = 0;
    }
    if (!layout_ok) {
        printf("TB710FU boot-policy: preferences.plist layout not understood, duplicate AirPort services left alone\n");
        return;
    }
    if (service_count < 2) {
        if (service_count == 1) {
            printf("TB710FU boot-policy: a single AirPort service, nothing to converge\n");
        }
        return;
    }

    /* configd names the first service for an interface without a suffix, and
     * uniquifies later ones ("Wi-Fi 2", "Wi-Fi 3", ...). That unqualified name
     * identifies the original service, so it is the one to keep. */
    static const char wifi_name[] = "Wi-Fi";
    const size_t wifi_name_len = sizeof(wifi_name) - 1;
    size_t keep = 0;
    for (size_t i = 0; i < service_count; ++i) {
        if (services[i].name_len == wifi_name_len &&
            memcmp(services[i].name, wifi_name, wifi_name_len) == 0) {
            keep = i;
            break;
        }
    }

    struct boot_policy_range ranges[TB710FU_BOOTP_MAX_RANGES];
    size_t range_count = 0;
    for (size_t i = 0; i < service_count; ++i) {
        if (i == keep) {
            continue;
        }
        if (range_count == TB710FU_BOOTP_MAX_RANGES) {
            layout_ok = 0;
            break;
        }
        ranges[range_count].at = (size_t)(services[i].entry_start - gBootPolicySource);
        ranges[range_count].len = (size_t)(services[i].entry_end - services[i].entry_start);
        ranges[range_count].text = NULL;
        ranges[range_count].text_len = 0;
        ++range_count;
    }

    /* ServiceOrder: drop the dropped services' slots so the surviving one is
     * the only en0 entry the set orders. */
    static const char order_key[] = "<key>ServiceOrder</key>";
    if (layout_ok) {
        const char *order_at = boot_policy_find(ns_end, (size_t)(end - ns_end), order_key);
        if (order_at) {
            const char *order = boot_policy_skip_space(order_at + sizeof(order_key) - 1, end);
            const char *order_end = boot_policy_value_end(order, end);
            if (!order_end) {
                layout_ok = 0;
            }
            /* Start inside the <array>, not on it: boot_policy_value_end() on
             * the <array> tag itself would return past </array> and end the
             * walk without ever looking at a slot. */
            static const char array_open[] = "<array>";
            static const char array_close[] = "</array>";
            const char *slot = order;
            if ((size_t)(order_end - order) >= sizeof(array_open) - 1 &&
                memcmp(order, array_open, sizeof(array_open) - 1) == 0) {
                slot = order + sizeof(array_open) - 1;
            }
            for (; layout_ok && slot < order_end;) {
                const char *lt = memchr(slot, '<', (size_t)(order_end - slot));
                if (!lt) {
                    break;
                }
                if ((size_t)(order_end - lt) >= sizeof(array_close) - 1 &&
                    memcmp(lt, array_close, sizeof(array_close) - 1) == 0) {
                    break;
                }
                const char *slot_end = boot_policy_value_end(lt, order_end);
                if (!slot_end) {
                    layout_ok = 0;
                    break;
                }
                const char *text = NULL;
                size_t text_len = 0;
                if (boot_policy_string_value(lt, slot_end, &text, &text_len)) {
                    for (size_t i = 0; i < service_count; ++i) {
                        if (i == keep || text_len != services[i].uuid_len ||
                            memcmp(text, services[i].uuid, text_len) != 0) {
                            continue;
                        }
                        if (range_count == TB710FU_BOOTP_MAX_RANGES) {
                            layout_ok = 0;
                            break;
                        }
                        const char *slot_start = boot_policy_line_start(gBootPolicySource, lt);
                        const char *slot_stop = boot_policy_line_end(slot_end, end);
                        ranges[range_count].at = (size_t)(slot_start - gBootPolicySource);
                        ranges[range_count].len = (size_t)(slot_stop - slot_start);
                        ranges[range_count].text = NULL;
                        ranges[range_count].text_len = 0;
                        ++range_count;
                    }
                }
                slot = slot_end;
            }
        }
    }

    /* Network.Service: a __LINK__ to a service that no longer exists is itself
     * a defect configd repairs by creating services, so remove the whole
     * entry, not just its link. */
    static const char service_key[] = "<key>Service</key>";
    if (layout_ok) {
        const char *svc_at = boot_policy_find(ns_end, (size_t)(end - ns_end), service_key);
        if (svc_at) {
            const char *svc = boot_policy_skip_space(svc_at + sizeof(service_key) - 1, end);
            const char *svc_end = boot_policy_value_end(svc, end);
            if (!svc_end || (size_t)(svc_end - svc) < dict_open_len ||
                memcmp(svc, dict_open, dict_open_len) != 0) {
                layout_ok = 0;
            }
            const char *svc_cursor = svc + dict_open_len;
            struct boot_policy_entry link;
            int lrc = 0;
            while (layout_ok &&
                   (lrc = boot_policy_dict_next(&svc_cursor, svc_end, gBootPolicySource,
                                                &link)) == 1) {
                for (size_t i = 0; i < service_count; ++i) {
                    if (i == keep || link.key_len != services[i].uuid_len ||
                        memcmp(link.key, services[i].uuid, link.key_len) != 0) {
                        continue;
                    }
                    if (range_count == TB710FU_BOOTP_MAX_RANGES) {
                        layout_ok = 0;
                        break;
                    }
                    ranges[range_count].at = (size_t)(link.entry_start - gBootPolicySource);
                    ranges[range_count].len = (size_t)(link.entry_end - link.entry_start);
                    ranges[range_count].text = NULL;
                    ranges[range_count].text_len = 0;
                    ++range_count;
                }
            }
            if (layout_ok && lrc < 0) {
                layout_ok = 0;
            }
        }
    }
    if (!layout_ok) {
        printf("TB710FU boot-policy: preferences.plist layout not understood, duplicate AirPort services left alone\n");
        return;
    }

    /* Keep the survivor's display name at the unqualified one configd uses for
     * a single service, so nothing downstream has to cope with a "Wi-Fi N". */
    if (services[keep].name_len != wifi_name_len ||
        memcmp(services[keep].name, wifi_name, wifi_name_len) != 0) {
        if (services[keep].name && range_count < TB710FU_BOOTP_MAX_RANGES) {
            ranges[range_count].at = (size_t)(services[keep].name - gBootPolicySource);
            ranges[range_count].len = services[keep].name_len;
            ranges[range_count].text = wifi_name;
            ranges[range_count].text_len = wifi_name_len;
            ++range_count;
        }
    }

    for (size_t i = 1; i < range_count; ++i) {
        struct boot_policy_range move = ranges[i];
        size_t j = i;
        while (j > 0 && ranges[j - 1].at > move.at) {
            ranges[j] = ranges[j - 1];
            --j;
        }
        ranges[j] = move;
    }
    size_t covered = 0;
    for (size_t r = 0; r < range_count; ++r) {
        if (ranges[r].at < covered) {
            printf("TB710FU boot-policy: overlapping service ranges, preferences.plist left alone\n");
            return;
        }
        covered = ranges[r].at + ranges[r].len;
    }

    size_t out_len = 0;
    size_t src = 0;
    for (size_t r = 0; r < range_count; ++r) {
        out_len += ranges[r].at - src + ranges[r].text_len;
        src = ranges[r].at + ranges[r].len;
    }
    out_len += len - src;
    if (out_len >= len || out_len > sizeof(gBootPolicyTarget)) {
        printf("TB710FU boot-policy: converged preferences.plist would not shrink, left alone\n");
        return;
    }
    size_t dst = 0;
    src = 0;
    for (size_t r = 0; r < range_count; ++r) {
        const size_t keep_bytes = ranges[r].at - src;
        memcpy(gBootPolicyTarget + dst, gBootPolicySource + src, keep_bytes);
        dst += keep_bytes;
        if (ranges[r].text_len) {
            memcpy(gBootPolicyTarget + dst, ranges[r].text, ranges[r].text_len);
            dst += ranges[r].text_len;
        }
        src = ranges[r].at + ranges[r].len;
    }
    memcpy(gBootPolicyTarget + dst, gBootPolicySource + src, len - src);
    dst += len - src;
    /* A plist written by configd ends with "</plist>" and a newline, so compare
     * against the last non-space byte, not against the last byte. */
    static const char plist_close[] = "</plist>";
    const size_t plist_close_len = sizeof(plist_close) - 1;
    size_t tail = dst;
    while (tail > 0 && (gBootPolicyTarget[tail - 1] == '\n' ||
                        gBootPolicyTarget[tail - 1] == '\r' ||
                        gBootPolicyTarget[tail - 1] == ' ' ||
                        gBootPolicyTarget[tail - 1] == '\t')) {
        --tail;
    }
    if (tail < plist_close_len ||
        memcmp(gBootPolicyTarget + tail - plist_close_len, plist_close,
               plist_close_len) != 0) {
        printf("TB710FU boot-policy: converged preferences.plist is truncated, left alone\n");
        return;
    }
    /* A separate backup from repair_wifi_service(): that one keeps the
     * pre-retype file, this one keeps the pre-dedup file, and either can be
     * put back by hand. Only write once the copy is on disk. */
    const char *backup = "/Library/Preferences/SystemConfiguration/preferences.plist.tb710fu-dedup";
    if (boot_policy_write(p, scratch, backup, gBootPolicySource, len) != 0) {
        printf("TB710FU boot-policy: preferences.plist backup failed, duplicate services kept\n");
        return;
    }
    if (boot_policy_write(p, scratch, path, gBootPolicyTarget, dst) != 0) {
        printf("TB710FU boot-policy: preferences.plist write failed, duplicate services kept\n");
        return;
    }
    printf("TB710FU boot-policy: converged %zu duplicate AirPort service(s) into one (%zu -> %zu bytes)\n",
           service_count - 1, len, dst);
}

static void
seed_preferred_order(proc_t p, user_addr_t scratch)
{
    unsigned wifi = 0;
    if (!PE_parse_boot_argn("wifi", &wifi, sizeof(wifi)) || wifi < 5u) {
        return;
    }
    const char *known = "/Library/Preferences/com.apple.wifi.known-networks.plist";
    const size_t known_len = boot_policy_read(p, scratch, known, gBootPolicySource,
                                              sizeof(gBootPolicySource));
    if (!known_len) {
        printf("TB710FU boot-policy: no saved Wi-Fi network, preferred order left empty\n");
        return;
    }
    if (known_len == sizeof(gBootPolicySource)) {
        printf("TB710FU boot-policy: saved network store larger than this repair reads\n");
        return;
    }
    char ssid[33] = { 0 };
    const size_t ssid_len = boot_policy_saved_ssid(gBootPolicySource, known_len, ssid, 32);
    if (!ssid_len) {
        printf("TB710FU boot-policy: saved network store has no ssid key this build reads\n");
        return;
    }
    const char *prefs = "/Library/Preferences/SystemConfiguration/com.apple.airport.preferences.plist";
    const size_t prefs_len = boot_policy_read(p, scratch, prefs, gBootPolicySource,
                                              sizeof(gBootPolicySource));
    if (!prefs_len) {
        printf("TB710FU boot-policy: airport preferences unreadable, preferred order left empty\n");
        return;
    }
    if (prefs_len == sizeof(gBootPolicySource)) {
        printf("TB710FU boot-policy: airport preferences larger than this repair reads\n");
        return;
    }
    const char *key = "<key>PreferredOrder</key>";
    const char *at = boot_policy_find(gBootPolicySource, prefs_len, key);
    if (!at) {
        printf("TB710FU boot-policy: airport preferences carry no PreferredOrder key\n");
        return;
    }
    const char *end = gBootPolicySource + prefs_len;
    const char *empty = at + strlen(key);
    while (empty < end && (*empty == ' ' || *empty == '\t' || *empty == '\n' || *empty == '\r')) {
        ++empty;
    }
    const char *empty_tag = "<array/>";
    const size_t empty_len = strlen(empty_tag);
    if ((size_t)(end - empty) < empty_len || memcmp(empty, empty_tag, empty_len) != 0) {
        printf("TB710FU boot-policy: preferred order has no empty array to seed\n");
        return;
    }
    const char *open_tag = "<array><string>";
    const char *close_tag = "</string></array>";
    // Each byte of the ASCII bplist key expands to at most five XML bytes.
    char insert[sizeof("<array><string></string></array>") + (sizeof(ssid) - 1) * 5];
    size_t used = strlen(open_tag);
    memcpy(insert, open_tag, used);
    for (size_t i = 0; i < ssid_len; ++i) {
        const unsigned char c = (unsigned char)ssid[i];
        if (c < ' ' || c > '~') {
            printf("TB710FU boot-policy: saved Wi-Fi name is outside the supported ASCII range\n");
            return;
        }
        const char *entity = c == '&' ? "&amp;" : c == '<' ? "&lt;" : c == '>' ? "&gt;" : NULL;
        if (entity) {
            const size_t entity_len = strlen(entity);
            memcpy(insert + used, entity, entity_len);
            used += entity_len;
        } else {
            insert[used++] = (char)c;
        }
    }
    memcpy(insert + used, close_tag, strlen(close_tag));
    used += strlen(close_tag);

    const size_t head = (size_t)(empty - gBootPolicySource);
    const size_t tail_at = head + empty_len;
    if (tail_at > prefs_len || head + used + (prefs_len - tail_at) > sizeof(gBootPolicyTarget)) {
        printf("TB710FU boot-policy: airport preferences too large to repair\n");
        return;
    }
    memcpy(gBootPolicyTarget, gBootPolicySource, head);
    memcpy(gBootPolicyTarget + head, insert, used);
    memcpy(gBootPolicyTarget + head + used, gBootPolicySource + tail_at, prefs_len - tail_at);
    const size_t out_len = head + used + (prefs_len - tail_at);
    if (boot_policy_write(p, scratch, prefs, gBootPolicyTarget, out_len) != 0) {
        printf("TB710FU boot-policy: airport preferences write failed\n");
        return;
    }
    printf("TB710FU boot-policy: preferred Wi-Fi network \"%s\" added to the airport order\n", ssid);
}

// LoginWindow only powers the controller. In the user's session give bluetoothd
// time to restore its paired list, then page paired Classic HID keyboards and
// pointers (both at login and after mid-session keyboard sleep/power-cycle).
// When all paired Classic HID devices are already connected, sleep 12 s with
// zero HCI traffic. Never initiate pairing from here.
static const char bt_power_agent_plist[] =
    "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
    "<!DOCTYPE plist PUBLIC \"-//Apple//DTD PLIST 1.0//EN\" \"http://www.apple.com/DTDs/PropertyList-1.0.dtd\">\n"
    "<plist version=\"1.0\"><dict>\n"
    "<key>Label</key><string>org.unixnu.tb710fu.bt-power</string>\n"
    "<key>LimitLoadToSessionType</key><array><string>LoginWindow</string><string>Aqua</string></array>\n"
    "<key>ProgramArguments</key><array>\n"
    "<string>/bin/sh</string><string>-c</string>\n"
    "<string>i=0; while [ ! -c /dev/cu.BLTH ] &amp;&amp; [ $i -lt 40 ]; do /bin/sleep 1; i=$((i+1)); done; "
    "[ -c /dev/cu.BLTH ] || exit 0\n"
    "/usr/bin/osascript -l JavaScript -e "
    "'ObjC.import(\"IOBluetooth\"); ObjC.bindFunction(\"IOBluetoothPreferenceSetControllerPowerState\",[\"void\",[\"int\"]]); $.IOBluetoothPreferenceSetControllerPowerState(1);'\n"
    "[ \"$(/usr/bin/id -u)\" != 0 ] || exit 0\n"
    "exec /usr/bin/osascript -l JavaScript -e '\n"
    "ObjC.import(\"IOBluetooth\");\n"
    "var waits = [2, 5, 10], pass = 0, waitSec = waits[0];\n"
    "for (;;) {\n"
    "  delay(waitSec);\n"
    "  var host = $.IOBluetoothHostController.defaultController;\n"
    "  if (!host || host.powerState !== 1) {\n"
    "    waitSec = pass &lt; waits.length - 1 ? waits[++pass] : 15;\n"
    "    continue;\n"
    "  }\n"
    "  var paired = $.IOBluetoothDevice.pairedDevices;\n"
    "  var anyMissing = false;\n"
    "  if (paired) {\n"
    "    var timeout = pass &lt; waits.length ? 0x2000 : 0x1000;\n"
    "    for (var i = 0; i &lt; paired.count; ++i) {\n"
    "      var dev = paired.objectAtIndex(i), cod = dev.classOfDevice;\n"
    "      if ((cod &amp; 0x1f00) !== 0x0500 || !(cod &amp; 0xc0)) continue;\n"
    "      var addr = ObjC.unwrap(dev.addressString);\n"
    "      if (!addr || !dev.isPaired) continue;\n"
    "      if (host.powerState !== 1) break;\n"
    "      if (dev.isConnected) continue;\n"
    "      anyMissing = true;\n"
    "      dev.openConnectionWithPageTimeoutAuthenticationRequired($(), timeout, true);\n"
    "    }\n"
    "  }\n"
    "  waitSec = pass &lt; waits.length - 1 ? waits[++pass] : (anyMissing ? 6 : 12);\n"
    "}'</string>\n"
    "</array>\n"
    "<key>RunAtLoad</key><true/>\n"
    "</dict></plist>\n";

static void
install_bt_power_agent(proc_t p, user_addr_t scratch)
{
    unsigned bt = 0;
    if (!PE_parse_boot_argn("bt", &bt, sizeof(bt)) || bt < 4u) {
        return;
    }
    int32_t result = 0;
    const char *dir = "/Library/LaunchAgents";
    const char *path = "/Library/LaunchAgents/org.unixnu.tb710fu.bt-power.plist";
    if (copyout(dir, scratch, strlen(dir) + 1) == 0) {
        struct mkdir_args md = { .path = scratch, .mode = 0755 };
        (void)mkdir(p, &md, &result);
    }
    const size_t total = sizeof(bt_power_agent_plist) - 1;
    if (boot_policy_write(p, scratch, path, bt_power_agent_plist, total) != 0) {
        printf("TB710FU boot-policy: bt-power agent write failed\n");
        return;
    }
    printf("TB710FU boot-policy: installed bt-power LaunchAgent (%zu bytes)\n", total);
}

volatile int tb710fu_watchdog_policy_status = -1;
extern void tb710fu_cdc_notify_root_ready(void) __attribute__((weak_import));

static int
append_job(char *policy, size_t cap, const char **cursor)
{
    const char *p = *cursor;
    while (*p == ',') {
        ++p;
    }
    if (!*p) {
        *cursor = p;
        return 0;
    }
    const char *start = p;
    while (*p && *p != ',') {
        char ch = *p;
        if (!((ch >= 'a' && ch <= 'z') || (ch >= 'A' && ch <= 'Z') ||
              (ch >= '0' && ch <= '9') || ch == '.' || ch == '-' || ch == '_')) {
            return EINVAL;
        }
        ++p;
    }
    size_t len = (size_t)(p - start);
    if (!len || len > 120) {
        return EINVAL;
    }
    char label[128];
    memcpy(label, start, len);
    label[len] = '\0';
    if (strlcat(policy, "<key>", cap) >= cap ||
        strlcat(policy, label, cap) >= cap ||
        strlcat(policy, "</key><true/>", cap) >= cap) {
        return ENAMETOOLONG;
    }
    *cursor = p;
    return 0;
}

static void
probe_path(proc_t p, user_addr_t scratch, const char *path)
{
    int32_t result = 0;
    if (copyout(path, scratch, strlen(path) + 1) != 0) {
        return;
    }
    struct open_args op = { .path = scratch, .flags = O_RDONLY, .mode = 0 };
    int err = open(p, &op, &result);
    if (err == 0 && result >= 0) {
        struct close_args cl = { .fd = result };
        (void)sys_close(p, &cl, &result);
    }
    printf("TB710FU boot-policy: open %s -> %d\n", path, err);
}

int
native_boot_watchdog_policy_apply(proc_t p, user_addr_t scratch)
{
    unsigned enabled = 0;
    char jobs[256] = { 0 };
    PE_parse_boot_argn("disable-watchdogd", &enabled, sizeof(enabled));
    PE_parse_boot_arg_str("disable-jobs", jobs, sizeof(jobs));

    /* Non-fatal P0-5 diagnostic: verify Preboot & Cryptexes/OS visibility before launchd. */
    probe_path(p, scratch, "/System/Volumes/Preboot/Cryptexes/OS");
    probe_path(p, scratch, "/System/Volumes/Preboot/84581E99-85BE-4957-AC53-2947E887B3E4");
    clean_stale_network_interfaces(p, scratch);
    repair_wifi_service(p, scratch);
    /* After the retype, so the duplicate scan sees the shape configd accepts. */
    dedup_wifi_services(p, scratch);
    seed_preferred_order(p, scratch);
    install_bt_power_agent(p, scratch);

    if (!enabled && !jobs[0]) {
        tb710fu_watchdog_policy_status = 0;
        if (tb710fu_cdc_notify_root_ready) {
            tb710fu_cdc_notify_root_ready();
        }
        return 0;
    }

    char policy[2048];
    policy[0] = '\0';
    strlcat(policy, policy_head, sizeof(policy));
    if (enabled) {
        strlcat(policy, policy_watchdogd, sizeof(policy));
    }
    int error = 0;
    for (const char *c = jobs; *c;) {
        if ((error = append_job(policy, sizeof(policy), &c)) != 0) {
            tb710fu_watchdog_policy_status = error;
            printf("TB710FU boot-policy: invalid disable-jobs (%d)\n", error);
            return error;
        }
    }
    strlcat(policy, policy_tail, sizeof(policy));

    int32_t result = 0;
    int fd = -1;
    const char *directory = "/private/var/db/com.apple.xpc.launchd";
    const char *path = "/private/var/db/com.apple.xpc.launchd/disabled.plist";
    if ((error = copyout(directory, scratch, strlen(directory) + 1)) != 0) {
        goto done;
    }
    struct mkdir_args md = { .path = scratch, .mode = 0755 };
    error = mkdir(p, &md, &result);
    if (error && error != EEXIST) {
        goto done;
    }
    if ((error = copyout(path, scratch, strlen(path) + 1)) != 0) {
        goto done;
    }
    struct open_args op = {
        .path = scratch,
        .flags = O_WRONLY | O_CREAT | O_TRUNC | O_NOFOLLOW,
        .mode = 0644,
    };
    if ((error = open(p, &op, &result)) != 0) {
        goto done;
    }
    fd = result;
    for (size_t sent = 0, policy_len = strlen(policy); sent < policy_len;) {
        size_t piece = policy_len - sent < 0x1f0 ? policy_len - sent : 0x1f0;
        if ((error = copyout(policy + sent, scratch + 0x200, piece)) != 0) {
            goto done;
        }
        struct write_args wr = { .fd = fd, .cbuf = scratch + 0x200, .nbyte = piece };
        user_ssize_t written = 0;
        if ((error = write(p, &wr, &written)) != 0) {
            goto done;
        }
        if (written != (user_ssize_t)piece) {
            error = EIO;
            goto done;
        }
        sent += piece;
    }
    struct fchown_args owner = { .fd = fd, .uid = 0, .gid = 0 };
    if ((error = fchown(p, &owner, &result)) != 0) {
        goto done;
    }
    struct fchmod_args mode = { .fd = fd, .mode = 0644 };
    if ((error = fchmod(p, &mode, &result)) != 0) {
        goto done;
    }
    struct fsync_args sync = { .fd = fd };
    if ((error = fsync(p, &sync, &result)) != 0) {
        goto done;
    }
    struct fstat64_args sa = { .fd = fd, .ub = scratch + 0x800 };
    struct stat64 st = { 0 };
    if ((error = sys_fstat64(p, &sa, &result)) != 0 ||
        (error = copyin(sa.ub, &st, sizeof(st))) != 0) {
        goto done;
    }
    if (st.st_uid != 0 || st.st_gid != 0 || !S_ISREG(st.st_mode) ||
        (st.st_mode & 0777) != 0644 || st.st_size != (off_t)strlen(policy)) {
        error = EINVAL;
    }
done:
    if (fd >= 0) {
        struct close_args cl = { .fd = fd };
        int e = sys_close(p, &cl, &result);
        if (!error) {
            error = e;
        }
    }
    if (!error) {
        const char *marker = "/private/var/db/com.apple.xpc.launchd/disabled.migrated";
        error = copyout(marker, scratch, strlen(marker) + 1);
        if (!error) {
            struct open_args mark = {
                .path = scratch,
                .flags = O_WRONLY | O_CREAT | O_EXCL | O_NOFOLLOW,
                .mode = 0644,
            };
            error = open(p, &mark, &result);
            if (!error) {
                struct close_args cl = { .fd = result };
                error = sys_close(p, &cl, &result);
            } else if (error == EEXIST) {
                error = 0;
            }
        }
    }
    tb710fu_watchdog_policy_status = error;
    printf("TB710FU boot-policy: disable-watchdogd=%u status=%d\n", enabled, error);
    if (!error && enabled == 1u) {
        /* The plist only gates launchd's job import; pl45b showed the job still ran
         * (exec pid 84/239 watchdogd) and its brk #1 exit panicked the kernel. The
         * kernel side of the same boot argument (patch 0050) is what keeps that exit
         * from becoming a panic, so report both halves in one place. */
        printf("TB710FU boot-policy: launchd override written; kernel watchdogd exit guard armed\n");
    }
    if (tb710fu_cdc_notify_root_ready) {
        tb710fu_cdc_notify_root_ready();
    }
    return error;
}

extern task_t proc_task(proc_t);
extern int get_task_numacts(task_t);
extern uint64_t get_task_phys_footprint(task_t);
extern volatile uint32_t native_aes_kat_status __attribute__((weak_import));
extern volatile uint32_t native_aes_registered __attribute__((weak_import));
extern volatile uint32_t native_aes_completed __attribute__((weak_import));
extern volatile uint32_t native_aes_nonce_key_uses __attribute__((weak_import));

void
tb710fu_dump_procs(void)
{
    unsigned count = 0;
    printf("TB710FU PS: begin watchdog_policy=%d aes_kat=%u aes_reg=%u aes_done=%u aes_nonce=%u\n",
           tb710fu_watchdog_policy_status,
           &native_aes_kat_status ? native_aes_kat_status : 0u,
           &native_aes_registered ? native_aes_registered : 0u,
           &native_aes_completed ? native_aes_completed : 0u,
           &native_aes_nonce_key_uses ? native_aes_nonce_key_uses : 0u);
    for (int pid = 1; pid <= 256; ++pid) {
        proc_t p = proc_find(pid);
        if (p != PROC_NULL) {
            char name[32] = { 0 };
            proc_name(pid, name, (int)sizeof(name));
            task_t t = proc_task(p);
            int threads = t ? get_task_numacts(t) : -1;
            uint64_t fp = t ? get_task_phys_footprint(t) : 0;
            printf("TB710FU PS: pid=%d ppid=%d name=%s thr=%d fp=%llu\n",
                   pid, proc_ppid(p), name, threads,
                   (unsigned long long)fp);
            proc_rele(p);
            ++count;
        }
    }
    printf("TB710FU PS: end count=%u\n", count);
}

/* ---------------------------------------------------------------------------
 * COM5 debug shell: read-only VFS verbs.
 *
 * These run inside cdc_worker, a kernel thread created by
 * kernel_thread_start_priority whose current_proc() is kernproc. There is no
 * uthread behind it, so vfs_context_current() can resolve to a NULL BSD thread
 * info; every call here therefore passes vfs_context_kernel() explicitly, which
 * is the same context bsd_init.c uses for its own kernel-thread vnode lookup.
 *
 * Only one worker calls these, so the transfer buffers are plain file static
 * arrays instead of kalloc_data: fewer symbols to depend on, and no failure path
 * that could leave a page behind.
 * ------------------------------------------------------------------------- */
#define TB710FU_SHELL_PATH_MAX 256
#define TB710FU_SHELL_LS_BYTES 5120
#define TB710FU_SHELL_LS_ENTRIES 96
#define TB710FU_SHELL_CAT_BYTES 4096
#define TB710FU_SHELL_TAIL_BYTES 8192

static uint8_t gShellLsBuf[TB710FU_SHELL_LS_BYTES];
/* cat and tail share one buffer: the same single worker drives both verbs and
 * neither is re-entrant, so a separate array would only add BSS. The extra 512
 * bytes are the read window tail can overshoot by after it aligns its offset
 * down to a sector; without them the newest sector would be left unread. */
static char gShellCatBuf[TB710FU_SHELL_TAIL_BYTES + 512];

static const char
*shell_type(enum vtype type)
{
    switch (type) {
    case VREG: return "reg";
    case VDIR: return "dir";
    case VLNK: return "lnk";
    case VBLK: return "blk";
    case VCHR: return "chr";
    case VSOCK: return "sock";
    case VFIFO: return "fifo";
    case VSTR: return "str";
    case VCPLX: return "cplx";
    case VBAD: return "bad";
    default: return "non";
    }
}

/* Resolves an absolute path to a vnode with an iocount held. The caller owns
 * vnode_put() on success and nothing on failure. */
static int
shell_lookup(const char *path, vnode_t *vpp, vfs_context_t *ctxp)
{
    *vpp = NULL;
    if (path == NULL || path[0] != '/') {
        printf("TB710FU SHELL: an absolute path is required\n");
        return EINVAL;
    }
    if (strlen(path) >= TB710FU_SHELL_PATH_MAX) {
        printf("TB710FU SHELL: path too long (max %d)\n", TB710FU_SHELL_PATH_MAX - 1);
        return ENAMETOOLONG;
    }
    *ctxp = vfs_context_kernel();
    errno_t error = vnode_lookup(path, 0, vpp, *ctxp);
    if (error != 0 || *vpp == NULL) {
        *vpp = NULL;
        printf("TB710FU SHELL: lookup %s -> %d\n", path, (int)error);
        return error != 0 ? (int)error : ENOENT;
    }
    return 0;
}

/* VNOP_READDIR into one bounded transfer buffer. A directory with more entries
 * than fit (or than the display cap) reports itself truncated instead of
 * looping: the shell is a diagnostic, not a filesystem browser. */
int
tb710fu_shell_ls(const char *path)
{
    vnode_t vp = NULL;
    vfs_context_t ctx = NULL;
    int error = shell_lookup(path, &vp, &ctx);
    if (error) {
        return error;
    }
    if (!vnode_isdir(vp)) {
        printf("TB710FU LS: %s is not a directory (%s)\n", path, shell_type(vnode_vtype(vp)));
        vnode_put(vp);
        return ENOTDIR;
    }
    uio_t uio = uio_create(1, 0, UIO_SYSSPACE, UIO_READ);
    if (uio == NULL) {
        vnode_put(vp);
        printf("TB710FU LS: %s uio_create failed\n", path);
        return ENOMEM;
    }
    (void)uio_addiov(uio, (user_addr_t)(uintptr_t)gShellLsBuf, sizeof(gShellLsBuf));
    int eofflag = 0, numdirent = 0;
    error = (int)VNOP_READDIR(vp, uio, 0, &eofflag, &numdirent, ctx);
    user_ssize_t resid = uio_resid(uio);
    uio_free(uio);
    vnode_put(vp);
    if (error != 0 || resid < 0) {
        printf("TB710FU LS: %s readdir -> %d\n", path, error);
        return error != 0 ? error : EIO;
    }
    /* d_reclen/d_namlen are the only authority here: the FS packs records of
     * whatever size it likes into the buffer, and a zero-length record would
     * otherwise spin forever. */
    const unsigned header = (unsigned)(sizeof(struct dirent) -
                                       sizeof(((struct dirent *)0)->d_name));
    const unsigned used = (unsigned)(sizeof(gShellLsBuf) - (size_t)resid);
    unsigned offset = 0, count = 0;
    while (offset + header + 1u <= used) {
        struct dirent *entry = (struct dirent *)(void *)(gShellLsBuf + offset);
        if (entry->d_reclen < header + 1u || entry->d_reclen > used - offset ||
            entry->d_namlen + 1u > entry->d_reclen - header) {
            printf("TB710FU LS: %s malformed entry at %u (reclen=%u namlen=%u)\n",
                   path, offset, (unsigned)entry->d_reclen, (unsigned)entry->d_namlen);
            break;
        }
        if (count >= TB710FU_SHELL_LS_ENTRIES) {
            printf("TB710FU LS: %s truncated after %u entries\n", path,
                   (unsigned)TB710FU_SHELL_LS_ENTRIES);
            break;
        }
        char name[sizeof(((struct dirent *)0)->d_name)];
        memcpy(name, entry->d_name, entry->d_namlen);
        name[entry->d_namlen] = '\0';
        printf("TB710FU LS: %c %s\n",
               entry->d_type == DT_DIR ? 'd' :
               entry->d_type == DT_REG ? '-' :
               entry->d_type == DT_LNK ? 'l' : '?', name);
        ++count;
        offset += entry->d_reclen;
    }
    if (!eofflag && count < TB710FU_SHELL_LS_ENTRIES) {
        printf("TB710FU LS: %s more entries not shown\n", path);
    }
    printf("TB710FU LS: %s entries=%u eof=%d\n", path, count, eofflag);
    return 0;
}

/* First 4096 bytes of a regular file. Printable bytes are passed through,
 * newlines/tabs are literal, everything else becomes \xNN so a binary or a
 * lossy console encoding cannot swallow the transcript. */
int
tb710fu_shell_cat(const char *path)
{
    static const char hex[] = "0123456789abcdef";
    vnode_t vp = NULL;
    vfs_context_t ctx = NULL;
    int error = shell_lookup(path, &vp, &ctx);
    if (error) {
        return error;
    }
    if (!vnode_isreg(vp)) {
        printf("TB710FU CAT: %s is not a regular file (%s)\n", path,
               shell_type(vnode_vtype(vp)));
        vnode_put(vp);
        return EINVAL;
    }
    int resid = 0;
    error = vn_rdwr(UIO_READ, vp, (caddr_t)gShellCatBuf, TB710FU_SHELL_CAT_BYTES, 0,
                    UIO_SYSSPACE, IO_NODELOCKED, vfs_context_ucred(ctx), &resid,
                    kernproc);
    vnode_put(vp);
    if (error != 0 || resid < 0) {
        printf("TB710FU CAT: %s read -> %d\n", path, error);
        return error != 0 ? error : EIO;
    }
    const int bytes = (int)TB710FU_SHELL_CAT_BYTES - resid;
    char text[128];
    unsigned used = 0;
    printf("TB710FU CAT: begin %s\n", path);
    for (int i = 0; i < bytes; ++i) {
        char piece[4];
        unsigned count = 0;
        const char ch = gShellCatBuf[i];
        if (ch == '\n' || ch == '\t') {
            piece[count++] = ch;
        } else if (ch == '\\') {
            piece[count++] = '\\';
            piece[count++] = '\\';
        } else if (ch >= 0x20 && ch < 0x7f) {
            piece[count++] = ch;
        } else {
            piece[count++] = '\\';
            piece[count++] = 'x';
            piece[count++] = hex[((unsigned)ch >> 4) & 0xfu];
            piece[count++] = hex[(unsigned)ch & 0xfu];
        }
        if (used + count >= sizeof(text)) {
            text[used] = '\0';
            printf("%s", text);
            used = 0;
        }
        memcpy(text + used, piece, count);
        used += count;
    }
    if (used) {
        text[used] = '\0';
        printf("%s", text);
    }
    if (bytes > 0 && gShellCatBuf[bytes - 1] == '\n') {
        printf("\n");
    }
    printf("TB710FU CAT: %s bytes=%d resid=%d\n", path, bytes, (int)resid);
    return bytes;
}

/* Last TB710FU_SHELL_TAIL_BYTES bytes of a regular file, or the last <bytes>
 * when the argument is a plain decimal count. The logs that matter here
 * (wifi.log, system.log) are append-only and run to megabytes, and the reason a
 * daemon took a decision is always the newest part of them. Offsets are aligned
 * down to 512 bytes so one read is enough: APFS serves a single vn_rdwr of
 * 8 KiB without a scatter-gather chain. */
int
tb710fu_shell_tail(const char *args)
{
    char path[TB710FU_SHELL_PATH_MAX];
    size_t want = TB710FU_SHELL_TAIL_BYTES;
    /* Trailing form: "<path> <count>", so a token made only of digits at the
     * end is the count and everything before it is the path. */
    size_t length = args ? strlen(args) : 0u;
    while (length > 0u && args[length - 1u] == ' ') --length;
    size_t digits = 0u;
    while (digits < length && args[length - 1u - digits] >= '0' &&
           args[length - 1u - digits] <= '9') {
        ++digits;
    }
    if (digits > 0u && digits < length && args[length - 1u - digits] == ' ') {
        size_t path_length = length - 1u - digits;
        while (path_length > 0u && args[path_length - 1u] == ' ') --path_length;
        unsigned long long count = 0;
        for (size_t i = length - digits; i < length; ++i) {
            if (count > 1024u) break;
            count = count * 10u + (unsigned long long)(args[i] - '0');
        }
        if (count >= 256u && count <= TB710FU_SHELL_TAIL_BYTES) want = (size_t)count;
        if (path_length == 0u || length - 1u - digits >= sizeof(path)) {
            printf("TB710FU TAIL: needs an absolute path\n");
            return EINVAL;
        }
        memcpy(path, args, path_length);
        path[path_length] = '\0';
    } else {
        if (length == 0u) {
            printf("TB710FU TAIL: needs an absolute path\n");
            return EINVAL;
        }
        if (length >= sizeof(path)) {
            printf("TB710FU TAIL: path too long (max %d)\n", (int)sizeof(path) - 1);
            return ENAMETOOLONG;
        }
        memcpy(path, args, length);
        path[length] = '\0';
    }
    vnode_t vp = NULL;
    vfs_context_t ctx = NULL;
    int error = shell_lookup(path, &vp, &ctx);
    if (error) {
        return error;
    }
    if (!vnode_isreg(vp)) {
        printf("TB710FU TAIL: %s is not a regular file (%s)\n", path,
               shell_type(vnode_vtype(vp)));
        vnode_put(vp);
        return EINVAL;
    }
    struct vnode_attr va;
    VATTR_INIT(&va);
    VATTR_WANTED(&va, va_data_size);
    error = vnode_getattr(vp, &va, ctx);
    if (error != 0) {
        printf("TB710FU TAIL: %s getattr -> %d\n", path, (int)error);
        vnode_put(vp);
        return error;
    }
    const off_t size = (off_t)va.va_data_size;
    off_t offset = size > (off_t)want ? size - (off_t)want : 0;
    offset &= ~(off_t)511;
    const size_t span = (size_t)(size - offset) < sizeof(gShellCatBuf) ?
        (size_t)(size - offset) : sizeof(gShellCatBuf);
    int resid = 0;
    error = vn_rdwr(UIO_READ, vp, (caddr_t)gShellCatBuf, (int)span, offset,
                    UIO_SYSSPACE, IO_NODELOCKED, vfs_context_ucred(ctx), &resid,
                    kernproc);
    vnode_put(vp);
    if (error != 0 || resid < 0) {
        printf("TB710FU TAIL: %s read -> %d\n", path, error);
        return error != 0 ? error : EIO;
    }
    const int bytes = (int)span - resid;
    char text[192];
    unsigned used = 0;
    unsigned lines = 0;
    printf("TB710FU TAIL: begin %s size=%lld offset=%lld span=%d\n", path,
           (long long)size, (long long)offset, bytes);
    for (int i = 0; i < bytes; ++i) {
        const char ch = gShellCatBuf[i];
        char piece[4];
        unsigned count = 0;
        if (ch == '\n' || ch == '\t') {
            piece[count++] = ch;
        } else if (ch == '\\') {
            piece[count++] = '\\';
            piece[count++] = '\\';
        } else if (ch >= 0x20 && ch < 0x7f) {
            piece[count++] = ch;
        } else {
            static const char hex[] = "0123456789abcdef";
            piece[count++] = '\\';
            piece[count++] = 'x';
            piece[count++] = hex[((unsigned)ch >> 4) & 0xfu];
            piece[count++] = hex[(unsigned)ch & 0xfu];
        }
        if (used + count >= sizeof(text)) {
            text[used] = '\0';
            printf("%s", text);
            used = 0;
        }
        memcpy(text + used, piece, count);
        used += count;
        if (ch == '\n') ++lines;
    }
    if (used) {
        text[used] = '\0';
        printf("%s", text);
    }
    if (bytes > 0 && gShellCatBuf[bytes - 1] != '\n') {
        printf("\n");
    }
    printf("TB710FU TAIL: %s bytes=%d lines=%u\n", path, bytes, lines);
    return bytes;
}

/* size/mode/uid/gid/type without opening the file: VNOP_GETATTR is allowed to
 * come without a preceding open, which keeps this usable on directories and on
 * paths the caller may not write. */int
tb710fu_shell_stat(const char *path)
{
    vnode_t vp = NULL;
    vfs_context_t ctx = NULL;
    int error = shell_lookup(path, &vp, &ctx);
    if (error) {
        return error;
    }
    struct vnode_attr va;
    VATTR_INIT(&va);
    VATTR_WANTED(&va, va_type);
    VATTR_WANTED(&va, va_mode);
    VATTR_WANTED(&va, va_uid);
    VATTR_WANTED(&va, va_gid);
    VATTR_WANTED(&va, va_data_size);
    VATTR_WANTED(&va, va_nlink);
    VATTR_WANTED(&va, va_fsid);
    VATTR_WANTED(&va, va_fileid);
    error = vnode_getattr(vp, &va, ctx);
    vnode_put(vp);
    if (error != 0) {
        printf("TB710FU STAT: %s getattr -> %d\n", path, (int)error);
        return error;
    }
    printf("TB710FU STAT: %s type=%s mode=%04o uid=%u gid=%u size=%llu "
           "nlink=%llu fsid=%08x fileid=%llu\n",
           path, shell_type(va.va_type), (unsigned)(va.va_mode & 07777u),
           (unsigned)va.va_uid, (unsigned)va.va_gid,
           (unsigned long long)va.va_data_size, (unsigned long long)va.va_nlink,
           (unsigned)va.va_fsid, (unsigned long long)va.va_fileid);
    return 0;
}

/* Per-thread CPU accounting, the one thing "ps" cannot answer: it prints a
 * thread count but never says which thread burned the time, so a stalled
 * launchd or a spinning kext thread is indistinguishable from an idle one.
 *
 * Everything here is the pair of helpers bsd/kern/bsd_kern.c already exports
 * to proc_info. fill_taskthreadlist() walks task->threads under task_lock and
 * hands back the system-wide thread ids; fill_taskthreadinfo() walks the same
 * list again to fill one proc_threadinfo_internal, which is where the
 * user_time/system_time pairs from THREAD_BASIC_INFO land. Neither allocates,
 * so the CDC worker can call them.
 *
 * The wait state needs one extra hop: struct thread is only defined under
 * MACH_KERNEL_PRIVATE (thread.h), which this translation unit does not set, so
 * thread->wait_event is not reachable by name. kern_sysctl.c solves the same
 * problem with task_findtid() + thread_get_block_hint(), which is what this
 * does; task_findtid() returns a referenced thread that must be released.
 *
 * The id array is file static for the same reason the ls/cat buffers are: one
 * worker calls this at a time, and a fixed 512-byte array has no failure path
 * that could leak a page. */
#define TB710FU_SHELL_THREAD_MAX 64

static uint64_t gShellThreadIds[TB710FU_SHELL_THREAD_MAX];

static const char *
shell_thread_state(int run_state)
{
    switch (run_state) {
    case TH_STATE_RUNNING:
        return "running";
    case TH_STATE_STOPPED:
        return "stopped";
    case TH_STATE_WAITING:
        return "waiting";
    case TH_STATE_UNINTERRUPTIBLE:
        return "uninterruptible";
    case TH_STATE_HALTED:
        return "halted";
    default:
        return "unknown";
    }
}

/* Short names for block_hint_t (osfmk/kern/block_hint.h). Only the hints that
 * show up in a boot log are spelled out; the paging and exclave tails are
 * collapsed because a 192-byte console line cannot hold them and they never
 * point at a userspace stall. */
static const char *
shell_thread_wait(uint32_t hint)
{
    switch (hint) {
    case kThreadWaitNone:
        return "-";
    case kThreadWaitKernelMutex:
        return "kernel-mutex";
    case kThreadWaitPortReceive:
        return "port-receive";
    case kThreadWaitPortSetReceive:
        return "portset-receive";
    case kThreadWaitPortSend:
        return "port-send";
    case kThreadWaitPortSendInTransit:
        return "port-send-in-transit";
    case kThreadWaitSemaphore:
        return "semaphore";
    case kThreadWaitKernelRWLockRead:
        return "kernel-rwlock-read";
    case kThreadWaitKernelRWLockWrite:
        return "kernel-rwlock-write";
    case kThreadWaitKernelRWLockUpgrade:
        return "kernel-rwlock-upgrade";
    case kThreadWaitUserLock:
        return "user-lock";
    case kThreadWaitPThreadMutex:
        return "pthread-mutex";
    case kThreadWaitPThreadRWLockRead:
        return "pthread-rwlock-read";
    case kThreadWaitPThreadRWLockWrite:
        return "pthread-rwlock-write";
    case kThreadWaitPThreadCondVar:
        return "pthread-condvar";
    case kThreadWaitParkedWorkQueue:
        return "parked-workqueue";
    case kThreadWaitWorkloopSyncWait:
        return "workloop-sync";
    case kThreadWaitOnProcess:
        return "on-process";
    case kThreadWaitSleepWithInheritor:
        return "sleep-with-inheritor";
    case kThreadWaitEventlink:
        return "eventlink";
    case kThreadWaitCompressor:
        return "compressor";
    case kThreadWaitParkedBoundWorkQueue:
        return "parked-bound-workqueue";
    case kThreadWaitPageBusy:
    case kThreadWaitPLReqInProgress:
    case kThreadWaitPagerReady:
    case kThreadWaitPagingActivity:
    case kThreadWaitMappingInProgress:
    case kThreadWaitMemoryBlocked:
    case kThreadWaitPagingInProgress:
    case kThreadWaitPageInThrottle:
        return "paging";
    case kThreadWaitExclaveCore:
    case kThreadWaitExclaveKit:
    case kThreadWaitVMEntryExclEvent:
    case kThreadWaitVMEntrySharedEvent:
    case kThreadWaitVMEntryKUnwireEvent:
        return "exclave";
    default:
        return "other";
    }
}

/* "threads <pid>" -> one line per thread. Times are milliseconds: the raw
 * nanosecond values from fill_taskthreadinfo() do not fit the console line
 * alongside the tid and the name, and millisecond resolution is what makes a
 * CPU hog obvious. */
int
tb710fu_shell_threads(const char *args)
{
    int pid = 0;
    if (args == NULL || args[0] == '\0') {
        printf("TB710FU THREADS: needs a pid\n");
        return EINVAL;
    }
    const char *cursor = args;
    while (*cursor == ' ') ++cursor;
    if (*cursor < '0' || *cursor > '9') {
        printf("TB710FU THREADS: needs a numeric pid\n");
        return EINVAL;
    }
    while (*cursor >= '0' && *cursor <= '9') {
        if (pid > 100000) {
            printf("TB710FU THREADS: pid out of range\n");
            return EINVAL;
        }
        pid = pid * 10 + (int)(*cursor - '0');
        ++cursor;
    }
    if (pid <= 0) {
        printf("TB710FU THREADS: needs a pid\n");
        return EINVAL;
    }
    proc_t p = proc_find(pid);
    if (p == PROC_NULL) {
        printf("TB710FU THREADS: pid %d not found\n", pid);
        return ESRCH;
    }
    task_t task = proc_task(p);
    if (task == TASK_NULL) {
        printf("TB710FU THREADS: pid %d has no task\n", pid);
        proc_rele(p);
        return ESRCH;
    }
    char name[32];
    name[0] = '\0';
    proc_name(pid, name, (int)sizeof(name));
    const int total = get_numthreads(task);
    const int bytes = fill_taskthreadlist(task, gShellThreadIds,
                                          TB710FU_SHELL_THREAD_MAX, TRUE);
    int listed = bytes > 0 ? bytes / (int)sizeof(uint64_t) : 0;
    if (listed > TB710FU_SHELL_THREAD_MAX) {
        listed = TB710FU_SHELL_THREAD_MAX;
    }
    printf("TB710FU THREADS: pid=%d name=%s thr=%d listed=%d\n", pid, name,
           total, listed);
    for (int i = 0; i < listed; ++i) {
        struct proc_threadinfo_internal info;
        memset(&info, 0, sizeof(info));
        if (fill_taskthreadinfo(task, gShellThreadIds[i], TRUE, &info, NULL,
                                NULL) != 0) {
            printf("TB710FU THREADS: tid=%llu gone\n",
                   (unsigned long long)gShellThreadIds[i]);
            continue;
        }
        uint32_t hint = kThreadWaitNone;
        thread_t thread = task_findtid(task, gShellThreadIds[i]);
        if (thread != THREAD_NULL) {
            hint = thread_get_block_hint(thread);
            thread_deallocate(thread);
        }
        char thread_name[MAXTHREADNAMESIZE];
        memcpy(thread_name, info.pth_name, sizeof(thread_name));
        thread_name[sizeof(thread_name) - 1] = '\0';
        printf("TB710FU THREADS: tid=%llu ut=%llums st=%llums state=%s "
               "wait=%s pri=%d name=%s\n",
               (unsigned long long)gShellThreadIds[i],
               (unsigned long long)(info.pth_user_time / 1000000ull),
               (unsigned long long)(info.pth_system_time / 1000000ull),
               shell_thread_state(info.pth_run_state),
               shell_thread_wait(hint), (int)info.pth_curpri,
               thread_name[0] != '\0' ? thread_name : "-");
    }
    if (total > listed) {
        printf("TB710FU THREADS: omitted=%d (cap %d)\n", total - listed,
               TB710FU_SHELL_THREAD_MAX);
    }
    printf("TB710FU THREADS: end\n");
    proc_rele(p);
    return 0;
}

