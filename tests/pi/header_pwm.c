// Runs PWM on a header pin and measures it on the pin itself. Leave the pin unconnected, or connect an LED with a resistor.
// xcrun clang -O2 tests/pi/header_pwm.c -framework IOKit -o header_pwm && ./header_pwm 18
#include "../../drivers/gpio/RP1IO.h"
#include <IOKit/IOKitLib.h>
#include <mach/mach_time.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

static io_connect_t port;
static RP1Reply reply;
static IOReturn call(uint32_t op, RP1Request r) {
    r.version = RP1Version;
    size_t size = sizeof reply;
    return IOConnectCallStructMethod(port, op, &r, sizeof r, &reply, &size);
}

// The share of the time that the pin reads high.
static double share(uint32_t pin) {
    unsigned high = 0, count = 40000;
    for (unsigned i = 0; i < count; i++) {
        if (call(RP1Read, (RP1Request){.target = pin})) return -1;
        high += reply.level;
    }
    return (double)high / count;
}

// The time between two rising edges, over half a second.
static double period(uint32_t pin) {
    uint64_t now, first = 0, last = 0, end = mach_absolute_time() + 500000000ull * 24 / 1000;
    unsigned before = 1, edges = 0;
    while ((now = mach_absolute_time()) < end) {
        if (call(RP1Read, (RP1Request){.target = pin})) return -1;
        if (reply.level && !before) { if (!first) first = now; last = now; edges++; }
        before = reply.level;
    }
    return edges > 1 ? (double)(last - first) * 1000 / 24 / (edges - 1) : 0;
}

int main(int argc, char **argv) {
    uint32_t pin = argc > 1 ? (uint32_t)atoi(argv[1]) : 18, bad = 0;
    io_service_t s = IOServiceGetMatchingService(kIOMainPortDefault, IOServiceMatching(RP1_GPIO_SERVICE));
    if (!s || IOServiceOpen(s, mach_task_self(), 0, &port)) return puts("The GPIO controller is not available"), 1;
    IOObjectRelease(s);
    printf("pulse before the claim: 0x%x\n", call(RP1Pulse, (RP1Request){.target = pin, .periodNs = 1000000}));
    IOReturn e = call(RP1Claim, (RP1Request){.target = pin, .direction = RP1Output});
    if (e) return printf("claim: 0x%x\n", e), 1;
    const uint32_t periods[] = {20000000, 1000000, 40000, 1000};
    const double shares[] = {0, 0.075, 0.25, 0.5, 0.9, 1};
    for (unsigned p = 0; p < 4; p++) for (unsigned i = 0; i < 6; i++) {
        e = call(RP1Pulse, (RP1Request){.target = pin, .periodNs = periods[p], .highNs = (uint32_t)(periods[p] * shares[i])});
        if (e) return printf("pulse: 0x%x\n", e), 1;
        // A new value starts with the next period.
        mach_wait_until(mach_absolute_time() + 50000000ull * 24 / 1000 + periods[p] / 20);
        double measured = share(pin);
        int ok = fabs(measured - shares[i]) < (shares[i] == 1 ? 0.002 : 0.03);
        bad += !ok;
        printf("%9u ns  wanted %5.1f %%  measured %5.1f %%  %s\n", periods[p], shares[i] * 100, measured * 100, ok ? "ok" : "WRONG");
        // Shorter periods are too fast for the reads.
        if (shares[i] == 0.5 && periods[p] >= 1000000) {
            double time = period(pin);
            ok = fabs(time / periods[p] - 1) < 0.01;
            bad += !ok;
            printf("%9u ns  measured %.0f ns  %s\n", periods[p], time, ok ? "ok" : "WRONG");
        }
    }
    call(RP1Inventory, (RP1Request){0});
    printf("pulsing: 0x%x\n", reply.pulsing);
    bad += reply.pulsing != 1u << pin;
    call(RP1Write, (RP1Request){.target = pin, .level = 1});
    double level = share(pin);
    call(RP1Inventory, (RP1Request){0});
    printf("plain output: %.0f %%, pulsing: 0x%x\n", level * 100, reply.pulsing);
    bad += level != 1 || reply.pulsing;
    IOServiceClose(port);
    return puts(bad ? "FAILED" : "PASS"), bad != 0;
}
