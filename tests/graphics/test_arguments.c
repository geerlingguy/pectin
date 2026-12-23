#include <assert.h>
#include <stdio.h>
#include "arguments.h"

static void records(void) {
    uint8_t bytes[1024] = {0};
    assert(pectin_argument_offset(7, 1) == 519);
    assert(pectin_argument_offset(7, SIZE_MAX) == SIZE_MAX);
    assert(pectin_argument_offset(SIZE_MAX - 100, 1) == SIZE_MAX);
    assert(!pectin_argument_slot(NULL, 1024, 0, 0));
    assert(!pectin_argument_slot(bytes, sizeof bytes, SIZE_MAX, 0));
    assert(!pectin_argument_slot(bytes, sizeof bytes, 0, SIZE_MAX));
    assert(pectin_argument_at(bytes, sizeof bytes, 24, 992, 8) == bytes + 1016);
    assert(!pectin_argument_at(bytes, sizeof bytes, 24, 993, 8));
    assert(!pectin_argument_at(bytes, sizeof bytes, 24, SIZE_MAX, 8));
    assert(!pectin_argument_at(bytes, sizeof bytes, 1025, 0, 0));
    assert(!pectin_argument_at(NULL, sizeof bytes, 0, 0, 8));
    for (size_t base = 0; base < sizeof bytes; ++base) {
        size_t count = (sizeof bytes - base) / 8;
        assert(!pectin_argument_slot(bytes, sizeof bytes, base, count));
        for (size_t i = 0; i < count; ++i) {
            uint8_t *field = pectin_argument_slot(bytes, sizeof bytes, base, i);
            assert(field == bytes + base + i * 8);
            uint64_t value = 0x1122334455667788ULL + i, copy;
            pectin_encode(field, value);
            memcpy(&copy, bytes + base + 8*i, 8);
            assert(copy == value);
        }
    }
}

static void tokens(void) {
    static PectinTextureTable table;
    static unsigned objects[65536];
    uint64_t previous = 0;
    for (uint32_t n = 2; n < 65536; ++n) {
        uint64_t token = pectin_publish_texture(&table, &objects[n]);
        unsigned slot = n % 4096;
        unsigned gen = n / 4096;
        const uint64_t expected = 0x5241565900000000ULL + (gen ? gen : 1) * 4096 + (slot ? slot : 1);
        assert(token == expected && pectin_find_texture(&table, token) == &objects[n]);
        assert(!pectin_find_texture(&table, token ^ (1ULL << 42)));
        if (n >= 8192) assert(!pectin_find_texture(&table, token - 4096));
        if (slot == 1) {
            // Sequence values ending in 0 and 1 address the same slot.
            assert(previous == token);
            pectin_retire_texture(&table, previous, &objects[n-1]);
            assert(pectin_find_texture(&table, token) == &objects[n]);
        }
        previous = token;
    }
    pectin_retire_texture(&table, previous, &objects[65535]);
    assert(!pectin_find_texture(&table, previous));
    table.issued = UINT32_MAX - 2;
    assert(pectin_publish_texture(&table, objects) == 0x52415659ffffffffULL);
    assert(pectin_publish_texture(&table, objects) == 0x5241565900001001ULL);
}

static void samplers(void) {
    const PectinSampler s = {1, 1, 0, 2, 5, 4, 3, 2, 7, 16, 1.5f, 1e9f};
    PectinSampler t;
    assert(pectin_find_sampler(pectin_sampler_id(&s), &t));
    assert(t.normalized == 1 && t.min_linear == 1 && !t.mag_linear && t.mip == 2 && t.addr_s == 5 && t.addr_t == 4);
    assert(t.addr_r == 3 && t.border == 2 && t.compare == 7 && t.aniso == 16);
    assert(t.lod_min == 1.5f && t.lod_max == 4095 / 256.0f);
    assert(!pectin_find_sampler(0, &t) && !pectin_find_sampler(1, &t));
    assert(!pectin_find_sampler(pectin_texture_tag | 4097, &t));
}

int main(void) {
    records();
    samplers();
    tokens();
    puts("PASS unaligned argument records, sampler states, texture identifiers, slot reuse and retirement");
}
