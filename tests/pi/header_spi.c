// Turns GPIO19 to 21 into SPI1, with GPIO18 and 16 as chip select. Leave the pins empty.
// A wire from GPIO20 to 19 returns the data. Without one, the pull resistor of GPIO19 supplies it.
// xcrun clang -O2 tests/pi/header_spi.c -framework IOKit -o header_spi && ./header_spi
#include "../../drivers/gpio/RP1IO.h"
#include <IOKit/IOKitLib.h>
#include <mach/mach_time.h>
#include <stdio.h>
#include <string.h>

static io_connect_t port;
static RP1Reply reply;
static unsigned bad;
static IOReturn call(uint32_t op, RP1Request r) {
    r.version = RP1Version;
    size_t size = sizeof reply;
    return IOConnectCallStructMethod(port, op, &r, sizeof r, &reply, &size);
}
static IOReturn transfer(uint32_t chip, uint32_t hz, uint32_t mode, uint32_t count) {
    RP1Request r = {.target = chip, .hz = hz, .mode = mode, .writeCount = count, .readCount = count};
    for (uint32_t i = 0; i < count; i++) r.bytes[i] = (uint8_t)(i * 37 + 11);
    return call(RP1SPIPins, r);
}
static void expect(const char *what, IOReturn got, IOReturn wanted) {
    if (got == wanted) return;
    printf("%s: 0x%x instead of 0x%x\n", what, got, wanted);
    bad++;
}
static void check(const char *what, int ok) {
    if (ok) return;
    printf("wrong: %s\n", what);
    bad++;
}
static void claim(uint32_t pin, uint32_t direction, uint32_t bias) { expect("claim", call(RP1Claim, (RP1Request){.target = pin, .direction = direction, .bias = bias, .level = direction}), 0); }
static void release(uint32_t pin) { expect("release", call(RP1Release, (RP1Request){.target = pin}), 0); }
static uint32_t inventory(uint32_t *high) {
    expect("inventory", call(RP1Inventory, (RP1Request){0}), 0);
    if (high) *high = reply.high;
    return reply.shifting;
}

int main(void) {
    const uint32_t bus = 7u << 19;
    io_service_t s = IOServiceGetMatchingService(kIOMainPortDefault, IOServiceMatching(RP1_GPIO_SERVICE));
    if (!s || IOServiceOpen(s, mach_task_self(), 0, &port)) return puts("The GPIO controller is not available"), 1;
    IOObjectRelease(s);
    expect("unclaimed pins", transfer(18, 1000000, 0, 3), kIOReturnNotOpen);
    claim(20, RP1Output, 0);
    claim(21, RP1Output, 0);
    claim(18, RP1Output, 0);
    claim(16, RP1Output, 0);
    uint8_t seen[2][RP1MaxBytes];
    for (uint32_t bias = RP1PullUp; bias <= RP1PullDown; bias++) {
        claim(19, RP1Input, bias);
        expect("transfer", transfer(18, 1000000, 0, RP1MaxBytes), 0);
        memcpy(seen[bias - 1], reply.bytes, RP1MaxBytes);
        check("lists the pins", inventory(0) == (bus | 1u << 18));
        release(19);
        check("ends with its first pin", inventory(0) == 0);
    }
    unsigned ones = 0, zeros = 0, same = 0;
    for (uint32_t i = 0; i < RP1MaxBytes; i++) {
        ones += seen[0][i] == 0xff;
        zeros += seen[1][i] == 0;
        same += seen[0][i] == (uint8_t)(i * 37 + 11) && seen[1][i] == seen[0][i];
    }
    printf("%s\n", same == RP1MaxBytes ? "GPIO20 and 19 are connected, all bytes came back" : "no wire, GPIO19 follows its resistor");
    check("data", same == RP1MaxBytes || (ones == RP1MaxBytes && zeros == RP1MaxBytes));

    claim(19, RP1Input, RP1PullUp);
    for (uint32_t mode = 0; mode < 4; mode++) {
        uint32_t high;
        expect("mode", transfer(18, 1000000, mode, 4), 0);
        inventory(&high);
        printf("mode %u: the clock rests %s\n", mode, high >> 21 & 1 ? "high" : "low");
        check("resting clock", (high >> 21 & 1) == mode / 2);
        check("chip select rests high", high >> 18 & 1);
    }
    const uint32_t rates[] = {100000, 1000000, 10000000, 50000000};
    for (unsigned i = 0; i < 4; i++) {
        uint32_t count = RP1MaxBytes;
        uint64_t start = mach_absolute_time();
        expect("rate", transfer(18, rates[i], 0, count), 0);
        double us = (double)(mach_absolute_time() - start) / 24, least = count * 8e6 / reply.hz;
        printf("%u Hz, really %u: %u bytes in %.0f us, at least %.0f\n", rates[i], reply.hz, count, us, least);
        check("speed", us >= least && reply.hz <= rates[i]);
    }

    // The hardware notes when GPIO16 goes down and up again.
    expect("watch", call(RP1Watch, (RP1Request){.target = 16, .level = 1}), 0);
    expect("watched transfer", transfer(16, 100000, 0, 100), 0);
    check("lists both devices", inventory(0) == (bus | 1u << 18 | 1u << 16));
    expect("edges", call(RP1Edges, (RP1Request){.target = 16, .timeoutMs = 100}), 0);
    if (reply.count == 2) {
        double us = (double)((reply.times[1] & ~RP1TimeRising) - (reply.times[0] & ~RP1TimeRising)) / 24;
        printf("chip select was low for %.0f us\n", us);
        check("order", !(reply.times[0] & RP1TimeRising) && (reply.times[1] & RP1TimeRising));
        check("length", us > 7900 && us < 9000);
    } else { printf("%u edges instead of 2\n", reply.count); bad++; }

    expect("stop watching", call(RP1Watch, (RP1Request){.target = 16}), 0);
    expect("write to the clock", call(RP1Write, (RP1Request){.target = 21, .level = 1}), kIOReturnBadArgument);
    expect("PWM on the data in", call(RP1Pulse, (RP1Request){.target = 19, .periodNs = 1000000, .highNs = 1000}), kIOReturnBadArgument);
    expect("shared pin as chip select", transfer(21, 1000000, 0, 1), kIOReturnBadArgument);
    release(16);
    check("goes on without one device", inventory(0) == (bus | 1u << 18));
    expect("transfer", transfer(18, 1000000, 0, 1), 0);
    release(21);
    check("ends with the clock", inventory(0) == 0);
    IOServiceClose(port);
    return puts(bad ? "FAILED" : "PASS"), bad != 0;
}
