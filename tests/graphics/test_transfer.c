#include "transfer.h"
#include <assert.h>
#include <stdio.h>

int main(void) {
    PectinLevel compressed = {192, 0, 64, 16, 17, 19, 1};
    PectinBox edge = {8, 16, 0, 9, 3, 1};
    PectinTransfer blocks;
    assert(!pectin_block_range(1, 16, 17, 8));
    assert(!pectin_block_range(8, 7, 17, 8));
    assert(!pectin_block_range(8, 10, 17, 8));
    assert(pectin_block_region(&compressed, &edge, pectin_block(194)));
    assert(pectin_transfer_plan(compressed, edge, (PectinStrides){32, 0}, &blocks));
    assert(blocks.offset == 144 && blocks.rows == 1 && blocks.bytes == 32);

    // 6x5 blocks: 13x11 texels are 3x3 blocks, and the last ones are partial.
    PectinLevel oblong = {192, 0, 64, 16, 13, 11, 1};
    PectinBox corner = {6, 5, 0, 7, 6, 1};
    assert(pectin_block(189).width == 6 && pectin_block(189).height == 5);
    assert(pectin_block_region(&oblong, &corner, pectin_block(189)));
    assert(pectin_transfer_plan(oblong, corner, (PectinStrides){32, 0}, &blocks));
    assert(blocks.offset == 80 && blocks.rows == 2 && blocks.bytes == 32);
    assert(!pectin_compressed(191) && !pectin_compressed(209) && !pectin_compressed(80));
    assert(pectin_same_block(186, 204) && !pectin_same_block(189, 187));

    // All nonempty boxes in a three-plane view starting partway into a BO.
    // Derive expectations per pixel, independently of the copy loop.
    const PectinLevel level = {199, 9, 16, 2, 7, 4, 3};
    uint8_t input[199], output[199], host[256];
    for (size_t i = 0; i < sizeof input; ++i) input[i] = i + 1;
    PectinTransfer p;
    unsigned cases = 0;
    for (size_t z = 0; z < 3; ++z)
    for (size_t y = 0; y < 4; ++y)
    for (size_t x = 0; x < 7; ++x)
    for (size_t d = 1; d <= 3 - z; ++d)
    for (size_t h = 1; h <= 4 - y; ++h)
    for (size_t w = 1; w <= 7 - x; ++w)
    for (size_t pad = 0; pad <= 2; pad += 2) {
        const PectinBox box = {x, y, z, w, h, d};
        const size_t row = w * 2 + pad, plane = row * h + pad;
        const PectinStrides stride = pad ? (PectinStrides){row, plane} : (PectinStrides){0};
        assert(pectin_transfer_plan(level, box, stride, &p));
        memset(host, 0, sizeof host);
        pectin_copy_rows(p, host, p.host, input + p.offset, p.texture);
        for (size_t i = 0; i < sizeof host; ++i) {
            const size_t a = i / plane, b = (i % plane) / row, c = i % plane % row;
            const size_t src = 9 + (z + a) * 64 + (y + b) * 16 + 2 * x + c;
            assert(host[i] == (a < d && b < h && c < 2 * w ? input[src] : 0));
        }
        memset(output, 0, sizeof output);
        pectin_copy_rows(p, output + p.offset, p.texture, host, p.host);
        for (size_t i = 0; i < sizeof output; ++i) {
            const size_t a = (i - 9) / 64 - z, b = (i - 9) % 64 / 16 - y, c = (i - 9) % 16 - x * 2;
            assert(output[i] == (a < d && b < h && c < 2 * w ? input[i] : 0));
        }
        ++cases;
    }
    const PectinBox all = {0, 0, 0, 7, 4, 3};
    const PectinStrides packed = {0};
    PectinLevel l = level;
    --l.capacity;
    assert(!pectin_transfer_plan(l, all, packed, &p));
    l = level;
    l.offset = SIZE_MAX - 100;
    assert(!pectin_transfer_plan(l, all, packed, &p));
    l = level;
    l.pitch = SIZE_MAX;
    assert(!pectin_transfer_plan(l, all, packed, &p));
    assert(!pectin_transfer_plan(level, (PectinBox){0,0,1,7,4,SIZE_MAX}, packed, &p));
    assert(!pectin_transfer_plan(level, all, (PectinStrides){SIZE_MAX,0}, &p));
    assert(!pectin_transfer_plan(level, all, (PectinStrides){14,SIZE_MAX}, &p));
    assert(!pectin_transfer_plan(level, all, (PectinStrides){14,55}, &p));
    assert(!pectin_transfer_plan(level, all, (PectinStrides){13,0}, &p));
    l = level;
    l.pitch = 14;
    assert(pectin_transfer_plan(l, all, packed, &p));
    pectin_copy_rows(p, host, p.host, input + p.offset, p.texture);
    assert(!memcmp(host, input + 9, 168));
    printf("PASS %u texture boxes and stride, overflow and contiguous checks\n", cases);
}
