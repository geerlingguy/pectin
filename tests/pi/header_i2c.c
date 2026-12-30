// Turns free header pins into I²C buses and asks for a device at every address. Works with and without devices.
// xcrun clang -O2 tests/pi/header_i2c.c -framework IOKit -o header_i2c && ./header_i2c
#include "../../drivers/gpio/RP1IO.h"
#include <IOKit/IOKitLib.h>
#include <mach/mach_time.h>
#include <stdio.h>

static io_connect_t port;
static RP1Reply reply;
static unsigned bad;
static IOReturn call(uint32_t op, RP1Request r) {
    r.version = RP1Version;
    size_t size = sizeof reply;
    return IOConnectCallStructMethod(port, op, &r, sizeof r, &reply, &size);
}
static IOReturn ask(uint32_t sda, uint32_t address, uint32_t hz) { return call(RP1I2CPins, (RP1Request){.target = address, .sda = sda, .hz = hz, .readCount = 1}); }
static void expect(const char *what, IOReturn got, IOReturn wanted) {
    if (got == wanted) return;
    printf("%s: 0x%x instead of 0x%x\n", what, got, wanted);
    bad++;
}

int main(void) {
    const uint32_t pairs[] = {4, 12, 22};
    io_service_t s = IOServiceGetMatchingService(kIOMainPortDefault, IOServiceMatching(RP1_GPIO_SERVICE));
    if (!s || IOServiceOpen(s, mach_task_self(), 0, &port)) return puts("The GPIO controller is not available"), 1;
    IOObjectRelease(s);
    expect("unclaimed pins", ask(4, 0x27, 100000), kIOReturnNotOpen);
    for (unsigned p = 0; p < 3; p++) {
        uint32_t sda = pairs[p];
        for (uint32_t pin = sda; pin <= sda + 1; pin++) expect("claim", call(RP1Claim, (RP1Request){.target = pin, .bias = RP1PullUp}), 0);
        for (uint32_t hz = 100000; hz <= 400000; hz += 300000) {
            unsigned found = 0, empty = 0;
            uint64_t start = mach_absolute_time();
            for (uint32_t address = 8; address < 0x78; address++) {
                IOReturn e = ask(sda, address, hz);
                if (e == kIOReturnNoDevice) empty++;
                else if (!e) { found++; printf("GPIO%u and %u: device at 0x%02x\n", sda, sda + 1, address); }
                else { printf("GPIO%u and %u: address 0x%02x failed, 0x%x\n", sda, sda + 1, address, e); bad++; break; }
            }
            // One address takes 11 beats of the bus.
            double each = (double)(mach_absolute_time() - start) * 1000 / 24 / 112 / 1000;
            printf("GPIO%u and %u, %u kHz: %u devices, %u empty addresses, %.0f us each\n", sda, sda + 1, hz / 1000, found, empty, each);
            if (each < 10e6 / hz) { puts("faster than the bus"); bad++; }
        }
        expect("inventory", call(RP1Inventory, (RP1Request){0}), 0);
        if (reply.wired != 3u << sda) { printf("inventory: 0x%x\n", reply.wired); bad++; }
        if (sda == 4) { // GPIO12 and 13 are on the same bus
            for (uint32_t pin = 12; pin <= 13; pin++) expect("claim", call(RP1Claim, (RP1Request){.target = pin, .bias = RP1PullUp}), 0);
            expect("second pair", ask(12, 0x27, 100000), kIOReturnExclusiveAccess);
            for (uint32_t pin = 12; pin <= 13; pin++) expect("release", call(RP1Release, (RP1Request){.target = pin}), 0);
        }
        expect("release", call(RP1Release, (RP1Request){.target = sda}), 0);
        expect("inventory", call(RP1Inventory, (RP1Request){0}), 0);
        if (reply.wired) { printf("still a bus: 0x%x\n", reply.wired); bad++; }
        expect("read", call(RP1Read, (RP1Request){.target = sda + 1}), 0);
        if (!reply.level) { puts("the clock pin stays low"); bad++; }
        expect("release", call(RP1Release, (RP1Request){.target = sda + 1}), 0);
    }
    return puts(bad ? "FAILED" : "PASS"), bad != 0;
}
