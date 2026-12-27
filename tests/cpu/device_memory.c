// LDAPUR and STLUR of a program that has mapped a device, for example a graphics card's memory. phystokv panics for an
// address outside of RAM, so the shim must not ask it. The MMU is off, and AT returns the address it was given.
#include <stdint.h>
static uint64_t test_phystokv(uint64_t pa);
#define VMA2_PHYSTOKV_VA ((uintptr_t)test_phystokv)
#include "el1_shim.c"

#define RAM   0x40000000ull
#define BYTES 0x08000000ull  // the size of RAM on this machine
const volatile uint64_t gphys_base = RAM, real_phys_size = BYTES;
uint64_t *volatile pectin_kept_sites;
char test_stack[0x4000] __attribute__((aligned(16)));

static unsigned panics;
static uint64_t test_phystokv(uint64_t pa) {
    static uint64_t nowhere[2];
    if (pa - RAM < BYTES) return pa;
    ++panics;
    return (uintptr_t)nowhere;
}

static uint32_t code[1] __attribute__((aligned(16384)));
static uint64_t thread[0x280 / 8], memory[2] = {0x1122334455667788, 0x99aabbccddeeff00};

static int emulate(arm_saved_state64_t *state, uint32_t instruction, uint64_t address) {
    code[0] = instruction | 1 << 5 | 2;  // x2, [x1]
    *state = (arm_saved_state64_t){.flavor = 0x15, .pc = (uintptr_t)code};
    state->x[1] = address;
    state->x[2] = 0x0102030405060708;
    return pectin_arm64e_el1_shim(state, 0);
}

static const char *test(void) {
    static arm_saved_state64_t state;
    static const uint64_t devices[] = {0x09000000, RAM - 8, RAM + BYTES, 0xa80c3010, 0x1b80000000};
    for (unsigned size = 0; size < 4; ++size) {
        const uint32_t store = 0x19000000 | size << 30, load = store | 1 << 22;
        if (emulate(&state, load, (uintptr_t)memory) != SHIM_HANDLED || state.pc != (uintptr_t)code + 4) return "load";
        if (emulate(&state, store, (uintptr_t)&memory[1]) != SHIM_HANDLED) return "store";
        for (unsigned i = 0; i < sizeof devices / sizeof *devices; ++i) {
            for (unsigned w = 0; w < 2; ++w) {
                if (emulate(&state, w ? load : store, devices[i]) != SHIM_UNHANDLED) return "device";
                if (state.pc != (uintptr_t)code || state.x[2] != 0x0102030405060708) return "registers";
            }
        }
        // The last byte of RAM, then a device
        if (size && emulate(&state, load, RAM + BYTES - 1) != SHIM_UNHANDLED) return "end of RAM";
    }
    if (memory[1] != 0x0102030405060708) return "stored value";
    // Code in a device's memory
    state.pc = devices[0];
    if (pectin_arm64e_el1_shim(&state, 0) != SHIM_UNHANDLED) return "code";
    return panics ? "phystokv" : 0;
}

static void print(const char *text) {
    while (*text) *(volatile uint32_t *)0x09000000 = (uint8_t)*text++;
}
void *memcpy(void *to, const void *from, unsigned long size) {
    for (unsigned long i = 0; i < size; ++i) ((volatile char *)to)[i] = ((const char *)from)[i];
    return to;
}
void *memset(void *to, int value, unsigned long size) {
    for (unsigned long i = 0; i < size; ++i) ((volatile char *)to)[i] = (char)value;
    return to;
}
void test_main(void) {
    __asm__ volatile("msr tpidr_el1, %0\nisb" :: "r"(thread));
    const char *failure = test();
    print(failure ? "FAIL " : "PASS emulated access to device memory");
    if (failure) print(failure);
    print("\n");
    for (;;) __asm__ volatile("wfe");
}
__asm__(".global test_entry\ntest_entry: ldr x0, =test_stack + 0x4000\nmov sp, x0\nb test_main\n");
