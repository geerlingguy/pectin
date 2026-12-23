#pragma once
#include <stddef.h>
#include <stdint.h>
#include <string.h>

// The fixed Metal argument record stores addresses, opaque resource IDs
// and sampler presence in eight-byte fields. Client offsets may be unaligned.
enum { PECTIN_ARGUMENT_BYTES = 512, PECTIN_ARGUMENT_ALIGN = 8 };

static inline size_t pectin_argument_offset(size_t offset, size_t element) {
    if (element > (SIZE_MAX - offset) / PECTIN_ARGUMENT_BYTES) return SIZE_MAX;
    return offset + element * PECTIN_ARGUMENT_BYTES;
}

static inline uint8_t *pectin_argument_slot(void *bytes, size_t length, size_t offset, size_t index) {
    if (!bytes || length < offset || index >= (length - offset) / sizeof(uint64_t)) return NULL;
    return (uint8_t *)bytes + offset + index * sizeof(uint64_t);
}

// A field of a record that a shader's struct describes
static inline uint8_t *pectin_argument_at(void *bytes, size_t length, size_t offset, size_t field, size_t size) {
    if (!bytes || length < offset || length - offset < field || length - offset - field < size) return NULL;
    return (uint8_t *)bytes + offset + field;
}

static inline void pectin_encode(uint8_t *field, uint64_t value) {
    memcpy(field, &value, sizeof value);
}

// A sampler's ID is its state, so nothing has to keep a table of them. The clamps are in 1/256, V3D's precision.
typedef struct {
    uint8_t normalized, min_linear, mag_linear, mip, addr_s, addr_t, addr_r, border, compare, aniso;
    float lod_min, lod_max;
} PectinSampler;

enum { PECTIN_SAMPLER_TAG = 0x534d };

static inline uint64_t pectin_sampler_lod(float lod) {
    return lod >= 4095 / 256.0f ? 4095 : lod > 0 ? (uint64_t)(lod * 256 + 0.5f) : 0;
}

static inline uint64_t pectin_sampler_id(const PectinSampler *s) {
    return (uint64_t)PECTIN_SAMPLER_TAG << 48 | (uint64_t)(s->normalized & 1) | (uint64_t)(s->min_linear & 1) << 1 |
           (uint64_t)(s->mag_linear & 1) << 2 | (uint64_t)(s->mip & 3) << 3 | (uint64_t)(s->addr_s & 7) << 5 |
           (uint64_t)(s->addr_t & 7) << 8 | (uint64_t)(s->addr_r & 7) << 11 | (uint64_t)(s->border & 3) << 14 |
           (uint64_t)(s->compare & 7) << 16 | (uint64_t)(s->aniso & 31) << 19 | pectin_sampler_lod(s->lod_min) << 24 |
           pectin_sampler_lod(s->lod_max) << 36;
}

static inline int pectin_find_sampler(uint64_t id, PectinSampler *s) {
    if (id >> 48 != PECTIN_SAMPLER_TAG) return 0;
    *s = (PectinSampler){
        .normalized = id & 1, .min_linear = id >> 1 & 1, .mag_linear = id >> 2 & 1, .mip = id >> 3 & 3,
        .addr_s = id >> 5 & 7, .addr_t = id >> 8 & 7, .addr_r = id >> 11 & 7, .border = id >> 14 & 3,
        .compare = id >> 16 & 7, .aniso = id >> 19 & 31,
        .lod_min = (float)(id >> 24 & 4095) / 256, .lod_max = (float)(id >> 36 & 4095) / 256,
    };
    return 1;
}

// IDs cross the boundary between the argument encoder and compositor.
// The low word contains 20 generation bits and 12 slot bits. The tag and
// the treatment of zero in either field are part of the existing ABI.
enum { PECTIN_TEXTURE_SLOTS = 4096 };
static const uint64_t pectin_texture_tag = 0x5241565900000000ULL;

typedef struct {
    uint64_t id;
    void *object;
} PectinTextureEntry;

typedef struct {
    uint32_t issued;
    PectinTextureEntry slots[PECTIN_TEXTURE_SLOTS];
} PectinTextureTable;

static inline unsigned pectin_texture_slot(uint64_t id) {
    return id & (PECTIN_TEXTURE_SLOTS - 1);
}

// The device holds its lock until lookup has also retained the result.
// Entries themselves do not own a retain on textures.
static inline uint64_t pectin_publish_texture(PectinTextureTable *table, void *object) {
    const uint32_t number = 1u + ++table->issued; // first token is 2
    const unsigned slot = pectin_texture_slot(number);
    const uint32_t generation = number / PECTIN_TEXTURE_SLOTS;
    const unsigned index = slot ? slot : 1;
    const uint64_t id = pectin_texture_tag | (generation ? generation : 1) * PECTIN_TEXTURE_SLOTS | index;
    table->slots[index] = (PectinTextureEntry){id, object};
    return id;
}

static inline void *pectin_find_texture(const PectinTextureTable *table, uint64_t id) {
    const PectinTextureEntry *entry = &table->slots[pectin_texture_slot(id)];
    return entry->id == id ? entry->object : NULL;
}

static inline void pectin_retire_texture(PectinTextureTable *table, uint64_t id, const void *object) {
    PectinTextureEntry *entry = &table->slots[pectin_texture_slot(id)];
    if (entry->object == object) *entry = (PectinTextureEntry){0};
}
