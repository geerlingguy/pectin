/* Persistent EAN / xART key store (`PectinNVStoreEAN`) for Raspberry Pi 5.
 *
 * On-disk layout of the keystore partition (all offsets in 4 KiB pages from the partition start):
 *   page 0, 1      metadata copies A and B (MetaPage below, CRC32-protected)
 *   page 2 + 36*s  data slot s (s = 0..5), 144 KiB each (xART save() caps an image at 140 KiB)
 *   rest           spare
 *
 * Commit protocol (every eanWrite / eanSwap / eanErase):
 *   1. eanWrite only: write the image to a slot that NEITHER metadata copy references, then
 *      SYNCHRONIZE CACHE. A crash here leaves both metadata copies (and their data) intact.
 *   2. Write the new metadata (generation = newest + 1) over the OLDER metadata copy, then
 *      SYNCHRONIZE CACHE. A torn metadata page fails its CRC and the other copy is used.
 *   3. Only after both steps succeeded is the RAM state updated; on any I/O error the caller gets
 *      kIOReturnIOError, the RAM state stays at the last committed state and the store stops
 *      writing for the rest of the boot (it never guesses what landed on the disk).
 * At load, the newest metadata copy whose images all pass their CRC32 wins; otherwise the other.
 */

#include "nvstore_ean.hpp"
// Domain separators belong to the existing disk format. Changing them loses access to saved keys.
#include "keystore_v1.hpp"

#include "boot_device.hpp"
#include "eth_rp1_macb.hpp"
#include "platform.hpp"
#include "apple_block_raw.hpp"
#include "nvme_bcm2712.hpp"
#include "sdhci_bcm2712.hpp"
#include "vc_mailbox.hpp"

/* Kernelcache addresses resolved from the reference kernelcache by kernel/interfaces/build.py
 * (nvstore_kpi_addrs.ld). */
extern "C" {
extern uint8_t kpi_nv_xart_entropy[32];              /* AppleVirtualPlatformXART's static _entropy */
extern const uint8_t kpi_nv_gMetaClass_AppleNVMeEAN[]; /* AppleNVMeEAN::gMetaClass */
}

namespace pectin::nvstore {

namespace {

using storage::RawDiskRef;

// Bind the operations once, only after matching the physical provider of root.
struct StartupDisk : RawDiskRef {
    const char *name;
    bool (*read)(const RawDiskRef &, uint64_t, uint32_t, void *) noexcept;
    bool (*write)(const RawDiskRef &, uint64_t, uint32_t, const void *) noexcept;
    bool (*sync)(const RawDiskRef &) noexcept;
};

inline constexpr uint32_t kPageSize = 4096u;
inline constexpr uint32_t kMetaPages = 2u;
inline constexpr uint32_t kSlotPages = 36u;
inline constexpr uint32_t kSlotCount = 6u;
inline constexpr uint32_t kMinPartPages = kMetaPages + kSlotPages * kSlotCount; /* 218 */
inline constexpr uint32_t kMaxImages = 8u;
inline constexpr uint32_t kImageMaxBytes = kSlotPages * kPageSize;
inline constexpr uint32_t kFormatVersion = 1u;
inline constexpr uint32_t kEanInstanceSize = 0x100u; /* >= sizeof(AppleNVMeEAN) (200) */

inline constexpr uint64_t kEntryWaitUs = 30ULL * 1000000ULL;
inline constexpr uint32_t kDefaultStoreWaitSec = 45u;
inline constexpr uint32_t kPollMs = 20u;

/* GPT partition type of the keystore partition, F89ABB7A-0FAE-4FDF-8BE8-25943763B01B, in on-disk
 * (mixed-endian) byte order. */
inline constexpr uint8_t kNvTypeGuid[16] = {0x7au, 0xbbu, 0x9au, 0xf8u, 0xaeu, 0x0fu, 0xdfu, 0x4fu,
                                            0x8bu, 0xe8u, 0x25u, 0x94u, 0x37u, 0x63u, 0xb0u, 0x1bu};
/* Apple APFS partition type, in GPT byte order. */
inline constexpr uint8_t kApfsTypeGuid[16] = {0xefu, 0x57u, 0x34u, 0x7cu, 0x00u, 0x00u, 0xaau, 0x11u,
                                              0xaau, 0x11u, 0x00u, 0x30u, 0x65u, 0x43u, 0xecu, 0xacu};
inline constexpr auto &kMagic = pectin::store_v1::magic;

struct MetaEntry {
    uint32_t key;
    uint32_t slot;
    uint32_t length;
    uint32_t update_count;
    uint32_t data_crc;
    uint32_t reserved[3];
};
static_assert(sizeof(MetaEntry) == 32u);

struct MetaPage {
    char magic[8];
    uint32_t version;
    uint32_t page_size;
    uint64_t generation;
    uint32_t slot_pages;
    uint32_t slot_count;
    uint32_t image_count;
    uint32_t flags;
    uint8_t key_check[16];
    uint8_t reserved0[16];
    MetaEntry entries[kMaxImages];
    uint8_t reserved1[kPageSize - 72u - sizeof(MetaEntry) * kMaxImages - 4u];
    uint32_t crc;
};
static_assert(sizeof(MetaPage) == kPageSize);

struct Image {
    uint32_t key;
    uint32_t slot;
    uint32_t length;
    uint32_t update_count;
    uint32_t data_crc;
    uint8_t *data; /* IOMallocData(length) */
};

struct ImageSet {
    uint32_t count;
    Image img[kMaxImages];
};

enum class Mode : uint32_t { Undecided = 0, Persistent = 1, Volatile = 2 };

struct State {
    uint32_t mode; /* Mode, accessed atomically */
    bool entry_seen;
    bool identity_ok;
    bool failed; /* persistent store hit an I/O error: no more disk writes this boot */
    bool key_installed;
    bool service_registered;
    bool rebind;
    bool disabled;
    uint32_t store_wait_sec;
    uint64_t entry_usec;
    uint8_t identity[32];
    uint8_t key_check[16];
    /* persistent backend */
    StartupDisk disk;
    uint64_t part_lba;
    uint32_t blocks_per_page;
    uint64_t page_gen[2]; /* 0 = copy invalid */
    uint64_t gen_floor;   /* highest generation ever seen on the disk */
    uint32_t page_slots[2]; /* bitmask of data slots each metadata copy references */
    bool bound;           /* key_check already on disk */
    uint64_t root_media_id; /* registry ID of the startup IOMedia the store was verified on */
    char root_label[64];    /* how that IOMedia was selected (rd= name or PARTUUID=...) */
    ImageSet images;
};

State g_st;
IOLock *g_lock_storage = nullptr;
bool g_probe_started = false;

/* ---------------------------------------------------------------------------------------- */
/* Small helpers: CRC32 (IEEE 802.3, as used by GPT) and SHA-256.                            */

uint32_t crc32_update(uint32_t crc, const uint8_t *p, size_t len) noexcept {
    crc = ~crc;
    for (size_t i = 0; i < len; ++i) {
        crc ^= p[i];
        for (uint32_t b = 0; b < 8u; ++b) crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
    }
    return ~crc;
}
inline uint32_t crc32(const void *p, size_t len) noexcept {
    return crc32_update(0u, static_cast<const uint8_t *>(p), len);
}

struct Sha256 {
    uint32_t h[8];
    uint8_t buf[64];
    uint64_t total;
    uint32_t fill;
};

inline uint32_t ror32(uint32_t x, uint32_t n) noexcept { return (x >> n) | (x << (32u - n)); }

const uint32_t kSha256K[64] = {
    0x428a2f98u, 0x71374491u, 0xb5c0fbcfu, 0xe9b5dba5u, 0x3956c25bu, 0x59f111f1u, 0x923f82a4u, 0xab1c5ed5u,
    0xd807aa98u, 0x12835b01u, 0x243185beu, 0x550c7dc3u, 0x72be5d74u, 0x80deb1feu, 0x9bdc06a7u, 0xc19bf174u,
    0xe49b69c1u, 0xefbe4786u, 0x0fc19dc6u, 0x240ca1ccu, 0x2de92c6fu, 0x4a7484aau, 0x5cb0a9dcu, 0x76f988dau,
    0x983e5152u, 0xa831c66du, 0xb00327c8u, 0xbf597fc7u, 0xc6e00bf3u, 0xd5a79147u, 0x06ca6351u, 0x14292967u,
    0x27b70a85u, 0x2e1b2138u, 0x4d2c6dfcu, 0x53380d13u, 0x650a7354u, 0x766a0abbu, 0x81c2c92eu, 0x92722c85u,
    0xa2bfe8a1u, 0xa81a664bu, 0xc24b8b70u, 0xc76c51a3u, 0xd192e819u, 0xd6990624u, 0xf40e3585u, 0x106aa070u,
    0x19a4c116u, 0x1e376c08u, 0x2748774cu, 0x34b0bcb5u, 0x391c0cb3u, 0x4ed8aa4au, 0x5b9cca4fu, 0x682e6ff3u,
    0x748f82eeu, 0x78a5636fu, 0x84c87814u, 0x8cc70208u, 0x90befffau, 0xa4506cebu, 0xbef9a3f7u, 0xc67178f2u,
};

void sha256_block(Sha256 &s, const uint8_t *p) noexcept {
    uint32_t w[64];
    for (uint32_t i = 0; i < 16u; ++i) {
        w[i] = (static_cast<uint32_t>(p[4u * i]) << 24) | (static_cast<uint32_t>(p[4u * i + 1u]) << 16) |
               (static_cast<uint32_t>(p[4u * i + 2u]) << 8) | static_cast<uint32_t>(p[4u * i + 3u]);
    }
    for (uint32_t i = 16; i < 64u; ++i) {
        const uint32_t s0 = ror32(w[i - 15u], 7) ^ ror32(w[i - 15u], 18) ^ (w[i - 15u] >> 3);
        const uint32_t s1 = ror32(w[i - 2u], 17) ^ ror32(w[i - 2u], 19) ^ (w[i - 2u] >> 10);
        w[i] = w[i - 16u] + s0 + w[i - 7u] + s1;
    }
    uint32_t a = s.h[0], b = s.h[1], c = s.h[2], d = s.h[3], e = s.h[4], f = s.h[5], g = s.h[6], h = s.h[7];
    for (uint32_t i = 0; i < 64u; ++i) {
        const uint32_t t1 = h + (ror32(e, 6) ^ ror32(e, 11) ^ ror32(e, 25)) + ((e & f) ^ (~e & g)) + kSha256K[i] + w[i];
        const uint32_t t2 = (ror32(a, 2) ^ ror32(a, 13) ^ ror32(a, 22)) + ((a & b) ^ (a & c) ^ (b & c));
        h = g;
        g = f;
        f = e;
        e = d + t1;
        d = c;
        c = b;
        b = a;
        a = t1 + t2;
    }
    s.h[0] += a;
    s.h[1] += b;
    s.h[2] += c;
    s.h[3] += d;
    s.h[4] += e;
    s.h[5] += f;
    s.h[6] += g;
    s.h[7] += h;
}

void sha256_init(Sha256 &s) noexcept {
    static const uint32_t kInit[8] = {0x6a09e667u, 0xbb67ae85u, 0x3c6ef372u, 0xa54ff53au,
                                      0x510e527fu, 0x9b05688cu, 0x1f83d9abu, 0x5be0cd19u};
    for (uint32_t i = 0; i < 8u; ++i) s.h[i] = kInit[i];
    s.total = 0u;
    s.fill = 0u;
}

void sha256_update(Sha256 &s, const void *data, size_t len) noexcept {
    const auto *p = static_cast<const uint8_t *>(data);
    s.total += len;
    while (len > 0u) {
        s.buf[s.fill++] = *p++;
        --len;
        if (s.fill == 64u) {
            sha256_block(s, s.buf);
            s.fill = 0u;
        }
    }
}

void sha256_final(Sha256 &s, uint8_t out[32]) noexcept {
    const uint64_t bits = s.total * 8u;
    const uint8_t pad = 0x80u;
    sha256_update(s, &pad, 1u);
    const uint8_t zero = 0u;
    while (s.fill != 56u) sha256_update(s, &zero, 1u);
    uint8_t len_be[8];
    for (uint32_t i = 0; i < 8u; ++i) len_be[i] = static_cast<uint8_t>(bits >> (56u - 8u * i));
    sha256_update(s, len_be, 8u);
    for (uint32_t i = 0; i < 8u; ++i) {
        out[4u * i] = static_cast<uint8_t>(s.h[i] >> 24);
        out[4u * i + 1u] = static_cast<uint8_t>(s.h[i] >> 16);
        out[4u * i + 2u] = static_cast<uint8_t>(s.h[i] >> 8);
        out[4u * i + 3u] = static_cast<uint8_t>(s.h[i]);
    }
}

void sha256_tagged(const char *tag, const void *a, size_t alen, const void *b, size_t blen,
                   uint8_t out[32]) noexcept {
    Sha256 s;
    sha256_init(s);
    size_t tlen = 0;
    while (tag[tlen] != '\0') ++tlen;
    sha256_update(s, tag, tlen);
    if (a && alen) sha256_update(s, a, alen);
    if (b && blen) sha256_update(s, b, blen);
    sha256_final(s, out);
}

inline bool bytes_equal(const void *a, const void *b, size_t len) noexcept {
    const auto *x = static_cast<const uint8_t *>(a);
    const auto *y = static_cast<const uint8_t *>(b);
    uint8_t diff = 0u;
    for (size_t i = 0; i < len; ++i) diff |= static_cast<uint8_t>(x[i] ^ y[i]);
    return diff == 0u;
}

inline bool all_zero(const void *a, size_t len) noexcept {
    const auto *x = static_cast<const uint8_t *>(a);
    for (size_t i = 0; i < len; ++i) {
        if (x[i] != 0u) return false;
    }
    return true;
}

inline uint32_t rd32(const uint8_t *p) noexcept {
    return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) | (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}
inline uint64_t rd64(const uint8_t *p) noexcept {
    return static_cast<uint64_t>(rd32(p)) | (static_cast<uint64_t>(rd32(p + 4)) << 32);
}

/* Four-character EAN keys ('xrtC') for log lines. */
struct KeyName {
    char s[5];
    explicit KeyName(uint32_t k) noexcept {
        for (uint32_t i = 0; i < 4u; ++i) {
            const char c = static_cast<char>((k >> (24u - 8u * i)) & 0xFFu);
            s[i] = (c >= 0x20 && c < 0x7f) ? c : '?';
        }
        s[4] = '\0';
    }
};

/* ---------------------------------------------------------------------------------------- */
/* Locking and mode decisions.                                                               */

IOLock *store_lock() noexcept {
    IOLock *lk = __atomic_load_n(&g_lock_storage, __ATOMIC_ACQUIRE);
    if (lk) return lk;
    IOLock *fresh = kpi_IOLockAlloc();
    if (!fresh) return nullptr;
    IOLock *expected = nullptr;
    if (!__atomic_compare_exchange_n(&g_lock_storage, &expected, fresh, false, __ATOMIC_ACQ_REL,
                                     __ATOMIC_ACQUIRE)) {
        kpi_IOLockFree(fresh);
        return expected;
    }
    return fresh;
}

inline Mode mode_now() noexcept { return static_cast<Mode>(__atomic_load_n(&g_st.mode, __ATOMIC_ACQUIRE)); }

/* Caller holds the store lock. Only the first decision counts. */
void decide_locked(Mode m, const char *why) noexcept {
    if (mode_now() != Mode::Undecided) return;
    __atomic_store_n(&g_st.mode, static_cast<uint32_t>(m), __ATOMIC_RELEASE);
    klog("[pectin:nv] store mode: %s (%s)\n", m == Mode::Persistent ? "PERSISTENT" : "VOLATILE (RAM only)", why);
}

void free_images(ImageSet &set) noexcept {
    for (uint32_t i = 0; i < set.count; ++i) {
        if (set.img[i].data) kpi_IOFreeData(set.img[i].data, set.img[i].length);
        set.img[i].data = nullptr;
    }
    set.count = 0u;
}

/* Explicit copy: the freestanding kext has no memcpy for the compiler to call. */
inline void copy_set(ImageSet &dst, const ImageSet &src) noexcept { mem_copy(&dst, &src, sizeof(ImageSet)); }

int find_image(const ImageSet &set, uint32_t key) noexcept {
    for (uint32_t i = 0; i < set.count; ++i) {
        if (set.img[i].key == key) return static_cast<int>(i);
    }
    return -1;
}

/* ---------------------------------------------------------------------------------------- */
/* Disk access (persistent mode only, caller holds the store lock).                          */

bool read_pages(uint32_t first_page, uint32_t npages, void *buf) noexcept {
    const uint64_t lba = g_st.part_lba + static_cast<uint64_t>(first_page) * g_st.blocks_per_page;
    return g_st.disk.read(g_st.disk, lba, npages * g_st.blocks_per_page, buf);
}

bool write_pages(uint32_t first_page, uint32_t npages, const void *buf) noexcept {
    const uint64_t lba = g_st.part_lba + static_cast<uint64_t>(first_page) * g_st.blocks_per_page;
    return g_st.disk.write(g_st.disk, lba, npages * g_st.blocks_per_page, buf);
}

inline uint32_t slot_first_page(uint32_t slot) noexcept { return kMetaPages + slot * kSlotPages; }

void build_meta(MetaPage &m, uint64_t generation, const ImageSet &set) noexcept {
    mem_zero(&m, sizeof(m));
    mem_copy(m.magic, kMagic, sizeof(kMagic));
    m.version = kFormatVersion;
    m.page_size = kPageSize;
    m.generation = generation;
    m.slot_pages = kSlotPages;
    m.slot_count = kSlotCount;
    m.image_count = set.count;
    mem_copy(m.key_check, g_st.key_check, sizeof(m.key_check));
    for (uint32_t i = 0; i < set.count; ++i) {
        m.entries[i].key = set.img[i].key;
        m.entries[i].slot = set.img[i].slot;
        m.entries[i].length = set.img[i].length;
        m.entries[i].update_count = set.img[i].update_count;
        m.entries[i].data_crc = set.img[i].data_crc;
    }
    m.crc = crc32(&m, sizeof(m) - sizeof(uint32_t));
}

uint32_t slot_mask(const ImageSet &set) noexcept {
    uint32_t mask = 0u;
    for (uint32_t i = 0; i < set.count; ++i) mask |= 1u << set.img[i].slot;
    return mask;
}

bool meta_valid(const MetaPage &m) noexcept {
    if (!bytes_equal(m.magic, kMagic, sizeof(kMagic)) || m.version != kFormatVersion || m.page_size != kPageSize ||
        m.slot_pages != kSlotPages || m.slot_count != kSlotCount || m.image_count > kMaxImages ||
        m.generation == 0u) {
        return false;
    }
    if (crc32(&m, sizeof(m) - sizeof(uint32_t)) != m.crc) return false;
    uint32_t slots = 0u;
    for (uint32_t i = 0; i < m.image_count; ++i) {
        const MetaEntry &e = m.entries[i];
        if (e.slot >= kSlotCount || (slots & (1u << e.slot)) || e.length == 0u || e.length > kImageMaxBytes ||
            (e.length % kPageSize) != 0u) {
            return false;
        }
        slots |= 1u << e.slot;
        for (uint32_t j = 0; j < i; ++j) {
            if (m.entries[j].key == e.key) return false;
        }
    }
    return true;
}

/* Persistent-mode commit of a complete new image set. `new_data_index` >= 0 names the image whose
 * data must be written to its (fresh) slot first. On success the store's metadata bookkeeping is
 * updated; the caller then swaps the RAM image set. */
IOReturn commit_locked(const ImageSet &next, int new_data_index) noexcept {
    if (mode_now() == Mode::Volatile) return kIOReturnSuccess;
    if (mode_now() != Mode::Persistent || g_st.failed) return kIOReturnIOError;

    if (new_data_index >= 0) {
        const Image &im = next.img[new_data_index];
        if (!write_pages(slot_first_page(im.slot), im.length / kPageSize, im.data) ||
            !g_st.disk.sync(g_st.disk)) {
            g_st.failed = true;
            klog("[pectin:nv] ERROR: data write to slot %u failed; store is read-only for this boot\n", im.slot);
            return kIOReturnIOError;
        }
    }

    auto *meta = static_cast<MetaPage *>(kpi_IOMallocData(sizeof(MetaPage)));
    if (!meta) return kIOReturnNoMemory;
    const uint32_t target = (g_st.page_gen[0] <= g_st.page_gen[1]) ? 0u : 1u;
    /* Generations only ever grow, also across copies that were found corrupt. */
    uint64_t newest = g_st.page_gen[0] > g_st.page_gen[1] ? g_st.page_gen[0] : g_st.page_gen[1];
    if (g_st.gen_floor > newest) newest = g_st.gen_floor;
    build_meta(*meta, newest + 1u, next);
    const bool ok = write_pages(target, 1u, meta) && g_st.disk.sync(g_st.disk);
    kpi_IOFreeData(meta, sizeof(MetaPage));
    if (!ok) {
        g_st.failed = true;
        klog("[pectin:nv] ERROR: metadata write (copy %u, gen %llu) failed; store is read-only for this boot\n",
             target, newest + 1u);
        return kIOReturnIOError;
    }
    g_st.page_gen[target] = newest + 1u;
    g_st.gen_floor = newest + 1u;
    g_st.page_slots[target] = slot_mask(next);
    g_st.bound = true;
    return kIOReturnSuccess;
}

/* Loads the image set described by one metadata copy. Returns the number of images that failed
 * their CRC32; with `partial` those are skipped (and logged), otherwise the load stops at the
 * first one. `io_error` is set (and nothing loaded) if the disk could not be read. */
uint32_t load_images(const MetaPage &m, ImageSet &out, bool partial, bool &io_error) noexcept {
    mem_zero(&out, sizeof(out));
    uint32_t bad = 0u;
    for (uint32_t i = 0; i < m.image_count; ++i) {
        const MetaEntry &e = m.entries[i];
        auto *data = static_cast<uint8_t *>(kpi_IOMallocData(e.length));
        if (!data || !read_pages(slot_first_page(e.slot), e.length / kPageSize, data)) {
            if (data) kpi_IOFreeData(data, e.length);
            free_images(out);
            io_error = true;
            return 0u;
        }
        if (crc32(data, e.length) != e.data_crc) {
            kpi_IOFreeData(data, e.length);
            ++bad;
            if (partial) {
                klog("[pectin:nv] WARNING: image '%s' (slot %u) is corrupt and was dropped\n", KeyName(e.key).s, e.slot);
                continue;
            }
            free_images(out);
            return bad;
        }
        Image &im = out.img[out.count++];
        im.key = e.key;
        im.slot = e.slot;
        im.length = e.length;
        im.update_count = e.update_count;
        im.data_crc = e.data_crc;
        im.data = data;
    }
    return bad;
}

/* Reads both metadata copies and picks the image set to use: the newest copy whose images are all
 * intact, else the older one, else the newest copy minus its corrupt images (xART itself falls back
 * from 'xrtC' to 'xrtP'). Caller holds the store lock and has filled g_st.disk / part_lba /
 * blocks_per_page. Returns a log reason and sets `persistent`. Never writes to the disk. */
const char *open_store_locked(bool &persistent) noexcept {
    persistent = false;
    auto *meta = static_cast<MetaPage *>(kpi_IOMallocData(2u * sizeof(MetaPage)));
    if (!meta) return "out of memory";
    const char *why = nullptr;
    bool valid[2] = {false, false};
    if (!read_pages(0u, 2u, meta) && !read_pages(0u, 2u, meta)) {
        why = "metadata read failed (store left untouched)";
    } else {
        for (uint32_t c = 0; c < 2u; ++c) {
            valid[c] = meta_valid(meta[c]);
            g_st.page_gen[c] = valid[c] ? meta[c].generation : 0u;
            g_st.page_slots[c] = 0u;
            if (!valid[c]) continue;
            if (meta[c].generation > g_st.gen_floor) g_st.gen_floor = meta[c].generation;
            for (uint32_t i = 0; i < meta[c].image_count; ++i) g_st.page_slots[c] |= 1u << meta[c].entries[i].slot;
        }
    }
    int used = -1;
    if (!why) {
        uint32_t order[2] = {0u, 1u};
        if (g_st.page_gen[1] > g_st.page_gen[0]) {
            order[0] = 1u;
            order[1] = 0u;
        }
        ImageSet loaded;
        for (uint32_t pass = 0; pass < 2u && used < 0 && !why; ++pass) {
            const bool partial = (pass == 1u);
            for (uint32_t k = 0; k < 2u && used < 0 && !why; ++k) {
                const uint32_t c = order[k];
                if (!valid[c]) continue;
                bool io_error = false;
                const uint32_t bad = load_images(meta[c], loaded, partial, io_error);
                if (io_error) {
                    why = "data read failed (store left untouched)";
                } else if (bad == 0u || partial) {
                    copy_set(g_st.images, loaded);
                    used = static_cast<int>(c);
                } else {
                    klog("[pectin:nv] metadata copy %u (gen %llu) has a corrupt image, trying the other copy\n", c,
                         meta[c].generation);
                }
            }
        }
    }
    if (!why && used >= 0) {
        const MetaPage &m = meta[used];
        /* The next commit overwrites the copy that was not used, never the one in use. */
        const uint32_t other = static_cast<uint32_t>(used) ^ 1u;
        if (g_st.page_gen[other] > g_st.page_gen[used]) g_st.page_gen[other] = 0u;
        g_st.bound = !all_zero(m.key_check, sizeof(m.key_check));
        if (g_st.bound && !bytes_equal(m.key_check, g_st.key_check, sizeof(g_st.key_check))) {
            free_images(g_st.images);
            if (g_st.rebind) {
                klog("[pectin:nv] identity changed and pectin_nv_rebind=1: the stored keys are dropped\n");
                g_st.bound = false;
            } else {
                why = "store belongs to a different board identity; boot once with pectin_nv_rebind=1 to "
                      "re-bind it (its keys are lost either way)";
            }
        }
        if (!why) {
            klog("[pectin:nv] loaded gen %llu (copy %d): %u image(s)\n", m.generation, used, g_st.images.count);
            for (uint32_t i = 0; i < g_st.images.count; ++i) {
                const Image &im = g_st.images.img[i];
                klog("[pectin:nv]   '%s' %u bytes slot %u updates %u\n", KeyName(im.key).s, im.length, im.slot,
                     im.update_count);
            }
        }
    } else if (!why) {
        klog("[pectin:nv] empty store (first use)\n");
    }
    if (!why) persistent = true;
    kpi_IOFreeData(meta, 2u * sizeof(MetaPage));
    return why ? why : "keystore partition opened";
}

/* ---------------------------------------------------------------------------------------- */
/* GPT probe of the startup disk.                                                             */

void release_registry_object(const void *obj) noexcept {
    if (obj) kpi_OSObject_release(static_cast<const OSObject *>(obj));
}

bool is_disk_partition(const char *name) noexcept {
    if (!bytes_equal(name, "disk", 4u)) return false;
    const char *unit = name + 4;
    const char *end = unit;
    while (*end >= '0' && *end <= '9') ++end;
    if (end == unit || (*unit == '0' && end != unit + 1) || *end != 's') return false;
    const char *part = ++end;
    if (*part < '1' || *part > '9') return false;
    while (*end >= '0' && *end <= '9') ++end;
    return *end == '\0';
}

/* Match exactly what IOFindBSDRoot will root on: the /chosen "root-matching" dictionary that
 * boot_device.cpp installed for the partition recorded on the boot partition, else the explicit
 * rd= BSD name. Any other Apple DT selector (root-matching / boot-uuid from elsewhere) takes
 * precedence over rd= in IOFindBSDRoot and is not followed here. */
const char *resolve_root_disk(StartupDisk &ref, uint8_t (&uuid)[16]) noexcept {
    char name[128]{};
    OSDictionary *matching = bootdev::copy_root_media_matching(name, sizeof(name));
    if (!matching) {
        if (!kpi_PE_parse_boot_argn("rd", name, sizeof(name)) || name[sizeof(name) - 1] ||
            !is_disk_partition(name)) {
            return "startup selector is not a complete disk partition name";
        }
        IORegistryEntry *chosen = kpi_IOBSDRegistryEntryForDeviceTree("/chosen");
        if (!chosen) return "startup device tree is unavailable";
        OSObject *root_matching = kpi_IORegistryEntry_copyProperty(chosen, "root-matching");
        OSObject *boot_uuid = kpi_IORegistryEntry_copyProperty(chosen, "boot-uuid");
        const bool overridden = root_matching || boot_uuid;
        release_registry_object(root_matching);
        release_registry_object(boot_uuid);
        release_registry_object(chosen);
        if (overridden) return "device tree overrides the explicit startup partition";

        matching = kpi_IOBSDNameMatching(name);
        if (!matching) return "could not build BSD startup media match";
    }
    IORegistryEntry *media = nullptr;
    const uint64_t deadline = g_st.entry_usec + static_cast<uint64_t>(g_st.store_wait_sec) * 1000000ULL;
    while (mode_now() == Mode::Undecided && now_usec() < deadline) {
        OSObject *iterator = kpi_IOService_getMatchingServices(matching);
        if (iterator) {
            void *collection = kpi_OSMetaClassBase_metaCast(iterator, "OSCollectionIterator");
            if (!collection) {
                release_registry_object(iterator);
                release_registry_object(matching);
                return "unexpected BSD media matching iterator";
            }
            OSObject *entry = kpi_OSCollectionIterator_getNextObject(collection);
            if (entry && kpi_OSCollectionIterator_getNextObject(collection)) {
                release_registry_object(iterator);
                release_registry_object(matching);
                return "ambiguous startup media match";
            }
            if (entry) {
                kpi_OSObject_retain(entry);
                media = reinterpret_cast<IORegistryEntry *>(entry);
            }
            release_registry_object(iterator);
            if (media) break;
        }
        kpi_IOSleep(kPollMs);
    }
    release_registry_object(matching);
    if (!media) return "startup media was not published in time";

    if (!kpi_OSMetaClassBase_metaCast(media, "IOMedia")) {
        release_registry_object(media);
        return "startup match is not IOMedia";
    }
    const uint64_t media_id = kpi_IORegistryEntry_getRegistryEntryID(media);
    OSObject *property = kpi_IORegistryEntry_copyProperty(media, "UUID");
    void *string = property ? kpi_OSMetaClassBase_metaCast(property, "OSString") : nullptr;
    const char *text = string ? kpi_OSString_getCStringNoCopy(string) : nullptr;
    uint8_t canonical[16];
    const bool uuid_ok = text && kpi_uuid_parse(text, canonical) == 0 && !all_zero(canonical, sizeof(canonical));
    release_registry_object(property);
    if (!uuid_ok) {
        release_registry_object(media);
        return "startup media has no valid GPT UUID";
    }
    constexpr uint8_t kGptByteOrder[] = {3, 2, 1, 0, 5, 4, 7, 6, 8, 9, 10, 11, 12, 13, 14, 15};
    for (size_t i = 0; i < sizeof(uuid); ++i) uuid[i] = canonical[kGptByteOrder[i]];

    // Every link from the GPT partition to its physical provider must be unique.
    constexpr const char *kProviderClasses[] = {"IOGUIDPartitionScheme", "IOMedia", "IOBlockStorageDriver"};
    IORegistryEntry *entry = media;
    IORegistryEntry *whole = nullptr;  // the whole-disk IOMedia, for Apple-driven disks
    for (const char *expected : kProviderClasses) {
        IORegistryEntry *parent = kpi_IORegistryEntry_copyParentEntry(entry, kpi_gIOServicePlane);
        const bool ok = parent && kpi_IORegistryEntry_isParent(entry, parent, kpi_gIOServicePlane, true) &&
                        kpi_OSMetaClassBase_metaCast(parent, expected);
        if (ok && expected == kProviderClasses[2]) {
            kpi_OSObject_retain(reinterpret_cast<OSObject *>(entry));
            whole = entry;
        }
        release_registry_object(entry);
        if (!ok) {
            release_registry_object(parent);
            release_registry_object(whole);
            return "startup media has an unexpected or ambiguous provider chain";
        }
        entry = parent;
    }
    IORegistryEntry *provider = kpi_IORegistryEntry_copyParentEntry(entry, kpi_gIOServicePlane);
    const bool sole_parent = provider && kpi_IORegistryEntry_isParent(entry, provider, kpi_gIOServicePlane, true);
    if (sole_parent) {
        if (nvme::raw_disk_for_provider(provider, ref)) {
            ref.name = "NVMe";
            ref.read = nvme::raw_read;
            ref.write = nvme::raw_write;
            ref.sync = nvme::raw_sync_cache;
        } else if (sdhci::raw_disk_for_provider(provider, ref)) {
            ref.name = "SD";
            ref.read = sdhci::raw_read;
            ref.write = sdhci::raw_write;
            ref.sync = sdhci::raw_sync_cache;
        } else if (apple_block::raw_disk_for_driver(entry, whole, ref)) {
            ref.name = "USB";
            ref.read = apple_block::raw_read;
            ref.write = apple_block::raw_write;
            ref.sync = apple_block::raw_sync_cache;
        }
    }
    release_registry_object(provider);
    release_registry_object(whole);
    release_registry_object(entry);
    if (!ref.name) return "no live startup storage provider";
    g_st.root_media_id = media_id;
    mem_copy(g_st.root_label, name, sizeof(g_st.root_label) - 1u);
    g_st.root_label[sizeof(g_st.root_label) - 1u] = '\0';
    klog("[pectin:nv] matched startup IOMedia %s to %s attachment %u\n", name, ref.name,
         ref.attach_gen);
    return nullptr;
}

const char *find_store_partition(const StartupDisk &ref, const uint8_t (&root_uuid)[16],
                                 uint64_t &nv_first, uint64_t &nv_last) noexcept {
    const uint32_t bs = ref.block_size;
    if ((bs != 512u && bs != kPageSize) || ref.total_blocks < 3u) return "unsupported startup disk geometry";
    auto *hdr = static_cast<uint8_t *>(kpi_IOMallocData(bs));
    if (!hdr) return "out of memory reading startup GPT";
    const char *failure = "startup disk GPT is unreadable or invalid";
    uint8_t *ents = nullptr;
    size_t ents_alloc = 0u;
    do {
        if (!ref.read(ref, 1u, 1u, hdr) || !bytes_equal(hdr, "EFI PART", 8u)) break;
        const uint32_t hsize = rd32(hdr + 12);
        if (hsize < 92u || hsize > bs) break;
        const uint32_t hcrc = rd32(hdr + 16);
        mem_zero(hdr + 16u, 4u);
        if (crc32(hdr, hsize) != hcrc || rd64(hdr + 24u) != 1u) break;
        const uint64_t usable_first = rd64(hdr + 40u);
        const uint64_t usable_last = rd64(hdr + 48u);
        const uint64_t ent_lba = rd64(hdr + 72u);
        const uint32_t nents = rd32(hdr + 80u);
        const uint32_t esize = rd32(hdr + 84u);
        if (nents == 0u || nents > 1024u || esize < 128u || esize > 1024u || (esize % 8u) != 0u) break;
        const size_t ents_bytes = static_cast<size_t>(nents) * esize;
        const uint32_t eblks = static_cast<uint32_t>((ents_bytes + bs - 1u) / bs);
        if (usable_last < usable_first || usable_last >= ref.total_blocks - 1u ||
            ent_lba < 2u || ent_lba >= usable_first || eblks > usable_first - ent_lba) break;
        ents_alloc = static_cast<size_t>(eblks) * bs;
        ents = static_cast<uint8_t *>(kpi_IOMallocData(ents_alloc));
        if (!ents || !ref.read(ref, ent_lba, eblks, ents) ||
            crc32(ents, ents_bytes) != rd32(hdr + 88u)) break;

        const uint8_t *root = nullptr;
        const uint8_t *nv = nullptr;
        failure = nullptr;
        for (uint32_t i = 0; i < nents; ++i) {
            const uint8_t *e = ents + static_cast<size_t>(i) * esize;
            if (all_zero(e, 16u)) continue;
            const uint64_t first = rd64(e + 32u);
            const uint64_t last = rd64(e + 40u);
            if (first < usable_first || last < first || last > usable_last) {
                failure = "startup GPT contains an invalid partition extent";
                break;
            }
            if (bytes_equal(e + 16u, root_uuid, sizeof(root_uuid))) {
                if (root || !bytes_equal(e, kApfsTypeGuid, 16u)) {
                    failure = "startup media UUID does not identify a unique APFS GPT entry";
                    break;
                }
                root = e;
            }
            if (bytes_equal(e, kNvTypeGuid, 16u)) {
                if (nv || all_zero(e + 16u, 16u)) {
                    failure = "startup GPT does not contain a unique valid keystore partition";
                    break;
                }
                nv = e;
                nv_first = first;
                nv_last = last;
            }
        }
        if (failure) break;
        if (!root || !nv) {
            failure = !root ? "startup media UUID is missing from its GPT" : "startup disk has no keystore partition";
            break;
        }
        const uint32_t bpp = kPageSize / bs;
        if (nv_first % bpp != 0u || (nv_last - nv_first + 1u) / bpp < kMinPartPages) {
            failure = "keystore partition is misaligned or too small";
            break;
        }
        for (uint32_t i = 0; i < nents; ++i) {
            const uint8_t *e = ents + static_cast<size_t>(i) * esize;
            if (e == nv || all_zero(e, 16u)) continue;
            if (bytes_equal(e + 16u, nv + 16u, 16u) || (rd64(e + 32u) <= nv_last && rd64(e + 40u) >= nv_first)) {
                failure = "keystore GPT entry overlaps another partition or shares its UUID";
                break;
            }
        }
    } while (false);
    if (ents) kpi_IOFreeData(ents, ents_alloc);
    kpi_IOFreeData(hdr, bs);
    return failure;
}

void probe_thread(void *) noexcept {
    StartupDisk ref{};
    uint8_t root_uuid[16];
    uint64_t nv_first = 0u, nv_last = 0u;
    const char *why = resolve_root_disk(ref, root_uuid);
    if (!why) why = find_store_partition(ref, root_uuid, nv_first, nv_last);
    IOLock *lk = store_lock();
    if (!lk) return;
    platform::ScopedIoLock guard(lk);
    if (mode_now() != Mode::Undecided) return;
    if (why || !g_st.identity_ok) {
        decide_locked(Mode::Volatile, why ? why : "board identity unavailable (mailbox); not binding the store");
        return;
    }
    g_st.disk = ref;
    g_st.part_lba = nv_first;
    g_st.blocks_per_page = kPageSize / ref.block_size;
    bool persistent = false;
    why = open_store_locked(persistent);
    klog("[pectin:nv] startup keystore @ LBA %llu..%llu on %s %04x:%04x\n", nv_first, nv_last,
         ref.name, ref.vid, ref.pid);
    decide_locked(persistent ? Mode::Persistent : Mode::Volatile, why);
}

void start_probe_once() noexcept {
    if (mode_now() != Mode::Undecided || __atomic_exchange_n(&g_probe_started, true, __ATOMIC_ACQ_REL)) return;
    if (!kpi_IOCreateThread(probe_thread, nullptr)) {
        __atomic_store_n(&g_probe_started, false, __ATOMIC_RELEASE);
        klog("[pectin:nv] could not start the startup media probe thread\n");
    }
}

/* Blocks the calling (keystore) thread until the store mode is decided; bounded. */
void wait_decided() noexcept {
    if (mode_now() != Mode::Undecided) return;
    IOLock *lk = store_lock();
    const uint64_t start = now_usec();
    bool logged = false;
    for (;;) {
        if (mode_now() != Mode::Undecided) return;
        const uint64_t now = now_usec();
        const bool entry = __atomic_load_n(&g_st.entry_seen, __ATOMIC_ACQUIRE);
        const char *why = nullptr;
        if (!entry && now - start > kEntryWaitUs) {
            why = "kext entry not reached in 30 s (keystore blocks bsd_init?)";
        } else if (entry && now > g_st.entry_usec &&
                   now - g_st.entry_usec > static_cast<uint64_t>(g_st.store_wait_sec) * 1000000ULL) {
            why = "no verified startup keystore appeared in time";
        }
        if (why && lk) {
            platform::ScopedIoLock guard(lk);
            decide_locked(Mode::Volatile, why);
            return;
        }
        if (!logged) {
            logged = true;
            klog("[pectin:nv] keystore waiting for the keystore...\n");
        }
        kpi_IOSleep(kPollMs);
    }
}

/* ---------------------------------------------------------------------------------------- */
/* The AppleNVMeEAN service object.                                                          */

CustomMetaClass g_ean_meta;
uint64_t *g_ean_vptr = nullptr;
void *g_ean_obj = nullptr;

const OSMetaClass *ean_getMetaClass(const void *) noexcept { return g_ean_meta.as_meta(); }
OSObject *ean_alloc(const OSMetaClass *) noexcept { return nullptr; }
void ean_noop(void *) noexcept {}

bool g_ean_meta_ready = false;

/* The OSMetaClass must be registered inside a preModLoad/postModLoad window, during the early
 * single-threaded driver bring-up (Stage 1), like every other CustomMetaClass in this kext.
 * Registering it later (e.g. from xART's initialize_key) skips postModLoad's className ->
 * OSSymbol conversion; the raw C string is then dereferenced as an OSSymbol by later
 * OSMetaClass walkers (sandbox) and the kernel panics. */
bool ensure_ean_meta() noexcept {
    if (g_ean_meta_ready) return true;
    void *mod = kpi_OSMetaClass_preModLoad("com.apple.driver.FairPlayIOKit");
    const bool ok = g_ean_meta.init("PectinNVStoreEAN",
                                    reinterpret_cast<const OSMetaClass *>(kpi_nv_gMetaClass_AppleNVMeEAN),
                                    kEanInstanceSize, ean_alloc);
    if (mod) kpi_OSMetaClass_postModLoad(mod);
    g_ean_meta_ready = ok;
    return ok;
}

bool register_ean_service_locked() noexcept {
    if (g_st.service_registered) return true;
    if (!g_ean_meta_ready) {
        klog("[pectin:nv] ERROR: PectinNVStoreEAN metaclass was not registered at init\n");
        return false;
    }
    g_ean_vptr = clone_vtable(kpi_vtable_IOService, kpi::kVtableSlotsIOService);
    g_ean_obj = kpi_IOMallocData(kEanInstanceSize);
    IOService *resources = kpi_IOService_getResourceService();
    if (!g_ean_vptr || !g_ean_obj || !resources) return false;
    set_vslot(g_ean_vptr, kpi::kSlotDtorD1, ean_noop);
    set_vslot(g_ean_vptr, kpi::kSlotDtorD0, ean_noop);
    set_vslot(g_ean_vptr, kpi::kSlotFree, ean_noop);
    set_vslot(g_ean_vptr, kpi::kSlotGetMetaClass, ean_getMetaClass);
    mem_zero(g_ean_obj, kEanInstanceSize);
    auto *svc = static_cast<IOService *>(g_ean_obj);
    kpi_IOService_ctor(svc, g_ean_meta.as_meta());
    install_vptr(svc, g_ean_vptr);
    kpi_OSMetaClass_instanceConstructed(g_ean_meta.as_meta());
    if (!kpi_IOService_init(svc, nullptr)) return false;
    kpi_IORegistryEntry_setName(svc, "PectinNVStoreEAN", nullptr);
    kpi_IORegistryEntry_setPropStr(svc, "IOClass", "PectinNVStoreEAN");
    kpi_IORegistryEntry_setPropStr(svc, "PectinNVMode", mode_now() == Mode::Persistent ? "persistent" : "volatile");
    if (!kpi_IOService_attach(svc, resources)) return false;
    kpi_IOService_start(svc, resources);
    kpi_IOService_registerService(svc, 0u);
    g_st.service_registered = true;
    return true;
}

/* ---------------------------------------------------------------------------------------- */
/* EAN operations (all under the store lock).                                                 */

IOReturn ean_write_locked(uint32_t key, const uint8_t *src, IOMemoryDescriptor *md, uint32_t len) noexcept {
    if (len == 0u || (len % kPageSize) != 0u) return kIOReturnBadArgument;
    if (len > kImageMaxBytes) {
        klog("[pectin:nv] eanWrite '%s' %u bytes exceeds the %u byte slot\n", KeyName(key).s, len, kImageMaxBytes);
        return kIOReturnNoResources;
    }
    ImageSet next; /* shallow copy: data pointers are shared until commit */
    copy_set(next, g_st.images);
    const int idx = find_image(next, key);
    if (idx < 0 && next.count >= kMaxImages) return kIOReturnNoResources;
    const uint32_t busy = g_st.page_slots[0] | g_st.page_slots[1] | slot_mask(g_st.images);
    uint32_t slot = kSlotCount;
    for (uint32_t s = 0; s < kSlotCount; ++s) {
        if (!(busy & (1u << s))) {
            slot = s;
            break;
        }
    }
    if (slot == kSlotCount) return kIOReturnNoResources;
    auto *data = static_cast<uint8_t *>(kpi_IOMallocData(len));
    if (!data) return kIOReturnNoMemory;
    if (src) {
        mem_copy(data, src, len);
    } else if (kpi_IOMemoryDescriptor_readBytes(md, 0u, data, len) != len) {
        kpi_IOFreeData(data, len);
        return kIOReturnBadArgument;
    }
    const uint32_t pos = idx >= 0 ? static_cast<uint32_t>(idx) : next.count++;
    Image &im = next.img[pos];
    const uint32_t updates = idx >= 0 ? im.update_count + 1u : 1u;
    im.key = key;
    im.slot = slot;
    im.length = len;
    im.update_count = updates;
    im.data_crc = crc32(data, len);
    im.data = data;
    const IOReturn rc = commit_locked(next, static_cast<int>(pos));
    if (rc != kIOReturnSuccess) {
        kpi_IOFreeData(data, len);
        return rc;
    }
    if (idx >= 0) kpi_IOFreeData(g_st.images.img[idx].data, g_st.images.img[idx].length);
    copy_set(g_st.images, next);
    return kIOReturnSuccess;
}

IOReturn ean_read_locked(uint32_t key, uint8_t *dst, IOMemoryDescriptor *md, uint32_t len) noexcept {
    if (len == 0u || (len % kPageSize) != 0u) return kIOReturnBadArgument;
    const int idx = find_image(g_st.images, key);
    if (idx < 0) return kIOReturnNotFound;
    const Image &im = g_st.images.img[idx];
    const uint32_t n = len < im.length ? len : im.length;
    if (dst) {
        mem_copy(dst, im.data, n);
        if (len > n) mem_zero(dst + n, len - n);
        return kIOReturnSuccess;
    }
    if (kpi_IOMemoryDescriptor_writeBytes(md, 0u, im.data, n) != n) return kIOReturnBadArgument;
    return kIOReturnSuccess;
}

IOReturn ean_swap_locked(uint32_t a, uint32_t b) noexcept {
    if (a == b) return kIOReturnSuccess;
    ImageSet next;
    copy_set(next, g_st.images);
    const int ia = find_image(next, a);
    const int ib = find_image(next, b);
    if (ia < 0 && ib < 0) return kIOReturnNotFound;
    if (ia >= 0) next.img[ia].key = b;
    if (ib >= 0) next.img[ib].key = a;
    const IOReturn rc = commit_locked(next, -1);
    if (rc == kIOReturnSuccess) copy_set(g_st.images, next);
    return rc;
}

IOReturn ean_erase_locked(uint32_t key) noexcept {
    ImageSet next;
    copy_set(next, g_st.images);
    const int idx = find_image(next, key);
    if (idx < 0) return kIOReturnSuccess;
    uint8_t *old = next.img[idx].data;
    const uint32_t old_len = next.img[idx].length;
    next.img[idx] = next.img[next.count - 1u];
    --next.count;
    const IOReturn rc = commit_locked(next, -1);
    if (rc != kIOReturnSuccess) return rc;
    kpi_IOFreeData(old, old_len);
    copy_set(g_st.images, next);
    return kIOReturnSuccess;
}

}  // namespace

void init() noexcept {
    IOLock *lk = store_lock();
    if (!lk) {
        klog("[pectin:nv] no lock; store disabled\n");
        return;
    }
    /* Register the service class now, inside the early preModLoad window (see ensure_ean_meta). */
    if (!ensure_ean_meta()) {
        klog("[pectin:nv] ERROR: could not register the PectinNVStoreEAN metaclass\n");
    }
    int disabled = 1;
    const bool have_flag = kpi_PE_parse_boot_argn("pectin_nv", &disabled, sizeof(disabled));
    int rebind = 0;
    (void)kpi_PE_parse_boot_argn("pectin_nv_rebind", &rebind, sizeof(rebind));
    int wait_sec = static_cast<int>(kDefaultStoreWaitSec);
    (void)kpi_PE_parse_boot_argn("pectin_nv_wait", &wait_sec, sizeof(wait_sec));
    if (wait_sec < 5) wait_sec = 5;
    if (wait_sec > 600) wait_sec = 600;

    uint8_t mac[6] = {};
    mbox::Telemetry tel;
    mem_zero(&tel, sizeof(tel));
    bool mac_ok = mbox::is_ready() && mbox::get_board_mac(mac) && !all_zero(mac, sizeof(mac));
    if (!mac_ok) {
        mac_ok = eth::get_mac_address(mac) && !all_zero(mac, sizeof(mac));
    }
    if (mbox::is_ready()) mbox::query_telemetry(tel);
    uint8_t id_input[10];
    mem_copy(id_input, mac, 6u);
    for (uint32_t i = 0; i < 4u; ++i) id_input[6u + i] = static_cast<uint8_t>(tel.board_rev >> (8u * i));

    {
        platform::ScopedIoLock guard(lk);
        g_st.rebind = (rebind == 1);
        g_st.store_wait_sec = static_cast<uint32_t>(wait_sec);
        g_st.disabled = have_flag && disabled == 0;
        if (mac_ok) {
            sha256_tagged(pectin::store_v1::identity, id_input, sizeof(id_input), nullptr, 0u, g_st.identity);
            /* Stored in the metadata so a drive moved to another board is detected (not a secret:
             * it is a hash of the identity, which itself is derived from public board data). */
            uint8_t check[32];
            sha256_tagged(pectin::store_v1::keycheck, g_st.identity, sizeof(g_st.identity), nullptr, 0u, check);
            mem_copy(g_st.key_check, check, sizeof(g_st.key_check));
            g_st.identity_ok = true;
        }
        g_st.entry_usec = now_usec();
        __atomic_store_n(&g_st.entry_seen, true, __ATOMIC_RELEASE);
        klog("[pectin:nv] init: identity %s (board rev %08x), wait %us%s%s\n", mac_ok ? "ok" : "UNAVAILABLE",
             tel.board_rev, g_st.store_wait_sec, g_st.rebind ? ", rebind" : "", g_st.disabled ? ", disabled" : "");
        if (g_st.disabled) {
            decide_locked(Mode::Volatile, "pectin_nv=0");
            return;
        }
    }
    // Apple's USB stack signals no attachment here, so watch for the startup media instead.
    if (bootdev::booted_from_usb()) start_probe_once();
}

void on_startup_disk_attached() noexcept { start_probe_once(); }

void verify_root(uint64_t root_media_id, const char *root_name) noexcept {
    if (mode_now() != Mode::Persistent) return;
    if (root_media_id != 0u && root_media_id == g_st.root_media_id) {
        klog("[pectin:nv] keystore is on the startup disk of BSD root %s (%s)\n", root_name, g_st.root_label);
    } else {
        klog("[pectin:nv] ERROR: keystore was bound to the IOMedia selected by %s, but BSD root %s is a "
             "different IOMedia\n",
             g_st.root_label, root_name);
    }
}

}  // namespace pectin::nvstore

/* ------------------------------------------------------------------------------------------ */
/* Entry points branched to from the kernelcache.                                              */

using namespace pectin;
using namespace pectin::nvstore;

extern "C" void pectin_nv_xart_initialize_key(void *) noexcept {
    wait_decided();
    IOLock *lk = store_lock();
    if (!lk) return;
    platform::ScopedIoLock guard(lk);
    if (!g_st.key_installed) {
        /* Stable per-board xART key: SHA-256 over Apple's built-in entropy constant and the board
         * identity (OTP-derived MAC + board revision). It is stable, NOT secret: anyone who can
         * read this source and the board's MAC can recompute it. */
        uint8_t orig[32];
        mem_copy(orig, kpi_nv_xart_entropy, sizeof(orig));
        uint8_t derived[32];
        if (g_st.identity_ok) {
            sha256_tagged(pectin::store_v1::xart, orig, sizeof(orig), g_st.identity, sizeof(g_st.identity), derived);
        } else {
            sha256_tagged(pectin::store_v1::xart_noid, orig, sizeof(orig), nullptr, 0u, derived);
        }
        mem_copy(kpi_nv_xart_entropy, derived, sizeof(derived));
        g_st.key_installed = true;
        klog("[pectin:nv] xART key installed (%s)\n", g_st.identity_ok ? "board-bound" : "fallback, volatile");
    }
    if (!register_ean_service_locked()) {
        klog("[pectin:nv] ERROR: could not register the AppleNVMeEAN service\n");
    }
}

namespace {
IOLock *ean_enter() noexcept {
    wait_decided();
    return store_lock();
}
}  // namespace

extern "C" uint32_t pectin_nv_ean_get_size(void *, uint32_t key) noexcept {
    IOLock *lk = ean_enter();
    if (!lk) return 0u;
    platform::ScopedIoLock guard(lk);
    const int idx = find_image(g_st.images, key);
    return idx < 0 ? 0u : g_st.images.img[idx].length;
}

extern "C" uint32_t pectin_nv_ean_get_update_count(void *, uint32_t key) noexcept {
    IOLock *lk = ean_enter();
    if (!lk) return 0u;
    platform::ScopedIoLock guard(lk);
    const int idx = find_image(g_st.images, key);
    return idx < 0 ? 0u : g_st.images.img[idx].update_count;
}

extern "C" IOReturn pectin_nv_ean_read(void *, uint32_t key, void *buf, uint32_t len) noexcept {
    if (!buf) return kIOReturnBadArgument;
    IOLock *lk = ean_enter();
    if (!lk) return kIOReturnNoResources;
    platform::ScopedIoLock guard(lk);
    return ean_read_locked(key, static_cast<uint8_t *>(buf), nullptr, len);
}

extern "C" IOReturn pectin_nv_ean_read_md(void *, uint32_t key, IOMemoryDescriptor *md, uint32_t len) noexcept {
    if (!md || kpi_IOMemoryDescriptor_getLength(md) < len) return kIOReturnBadArgument;
    IOLock *lk = ean_enter();
    if (!lk) return kIOReturnNoResources;
    platform::ScopedIoLock guard(lk);
    return ean_read_locked(key, nullptr, md, len);
}

extern "C" IOReturn pectin_nv_ean_write(void *, uint32_t key, void *buf, uint32_t len) noexcept {
    if (!buf) return kIOReturnBadArgument;
    IOLock *lk = ean_enter();
    if (!lk) return kIOReturnNoResources;
    platform::ScopedIoLock guard(lk);
    return ean_write_locked(key, static_cast<const uint8_t *>(buf), nullptr, len);
}

extern "C" IOReturn pectin_nv_ean_write_md(void *, uint32_t key, IOMemoryDescriptor *md, uint32_t len) noexcept {
    if (!md || kpi_IOMemoryDescriptor_getLength(md) < len) return kIOReturnBadArgument;
    IOLock *lk = ean_enter();
    if (!lk) return kIOReturnNoResources;
    platform::ScopedIoLock guard(lk);
    return ean_write_locked(key, nullptr, md, len);
}

extern "C" IOReturn pectin_nv_ean_swap(void *, uint32_t key_a, uint32_t key_b) noexcept {
    IOLock *lk = ean_enter();
    if (!lk) return kIOReturnNoResources;
    platform::ScopedIoLock guard(lk);
    return ean_swap_locked(key_a, key_b);
}

extern "C" IOReturn pectin_nv_ean_erase(void *, uint32_t key) noexcept {
    IOLock *lk = ean_enter();
    if (!lk) return kIOReturnNoResources;
    platform::ScopedIoLock guard(lk);
    return ean_erase_locked(key);
}
