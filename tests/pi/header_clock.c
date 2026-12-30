// Runs the clock output on the header pins and measures it on the pins themselves. Leave the pins unconnected.
// xcrun clang -O2 tests/pi/header_clock.c -framework IOKit -o header_clock && ./header_clock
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

static int compare(const void *a, const void *b) {
    uint64_t x = *(const uint64_t *)a, y = *(const uint64_t *)b;
    return (x > y) - (x < y);
}

// The usual time between two rising edges, over a quarter of a second. A busy Pi misses some of them.
static double period(uint32_t pin) {
    static uint64_t times[4096];
    uint64_t now, last = 0, end = mach_absolute_time() + 250000000ull * 24 / 1000;
    unsigned before = 1, count = 0;
    while ((now = mach_absolute_time()) < end && count < 4096) {
        if (call(RP1Read, (RP1Request){.target = pin})) return -1;
        if (reply.level && !before) { if (last) times[count++] = now - last; last = now; }
        before = reply.level;
    }
    qsort(times, count, sizeof *times, compare);
    return count ? (double)times[count / 2] * 1000 / 24 : 0;
}

int main(void) {
    const uint32_t pins[] = {4, 5, 6, 18, 20, 21}, rates[] = {1000, 1234, 32768, 12288000, 25000000};
    uint32_t bad = 0;
    io_service_t s = IOServiceGetMatchingService(kIOMainPortDefault, IOServiceMatching(RP1_GPIO_SERVICE));
    if (!s || IOServiceOpen(s, mach_task_self(), 0, &port)) return puts("The GPIO controller is not available"), 1;
    IOObjectRelease(s);
    for (unsigned p = 0; p < 6; p++) {
        uint32_t pin = pins[p];
        IOReturn e = call(RP1Claim, (RP1Request){.target = pin, .direction = RP1Output});
        if (e) { printf("GPIO%u claim: 0x%x\n", pin, e); bad++; continue; }
        for (unsigned i = 0; i < 5; i++) {
            e = call(RP1Clock, (RP1Request){.target = pin, .hz = rates[i]});
            if (e) { printf("GPIO%u clock: 0x%x\n", pin, e); bad++; break; }
            uint32_t exact = reply.hz;
            double high = share(pin), time = rates[i] < 2000 ? period(pin) : 0;
            // Faster clocks are too fast for the reads, but half of these still have to be high.
            // RP1 looks at the pin every 5 ns, which matters for the fastest ones.
            int ok = fabs(high - 0.5) < 0.03 + 5e-9 * exact && (!time || fabs(time * rates[i] / 1e9 - 1) < 0.01) && fabs((double)exact / rates[i] - 1) < 1e-5;
            bad += !ok || (rates[i] < 2000 && !time);
            printf("GPIO%-2u %8u Hz  set %8u Hz  high %4.1f %%", pin, rates[i], exact, high * 100);
            if (time) printf("  measured %.1f Hz", 1e9 / time);
            puts(ok ? "  ok" : "  WRONG");
        }
        call(RP1Inventory, (RP1Request){0});
        bad += reply.clocking != 1u << pin;
        // PWM takes over the pin, and the plain output takes over from PWM.
        if (pin == 18) {
            e = call(RP1Pulse, (RP1Request){.target = pin, .periodNs = 1000000, .highNs = 250000});
            double high = share(pin);
            call(RP1Inventory, (RP1Request){0});
            int ok = !e && fabs(high - 0.25) < 0.03 && !reply.clocking && reply.pulsing == 1u << pin;
            bad += !ok;
            printf("GPIO18 PWM after the clock: %.1f %%%s\n", high * 100, ok ? "  ok" : "  WRONG");
        }
        // Another pin has the clock. PWM goes on as if nobody had asked.
        if (pin == 18) {
            call(RP1Claim, (RP1Request){.target = 5, .direction = RP1Output});
            IOReturn other = call(RP1Clock, (RP1Request){.target = 5, .hz = 1000}), refused = call(RP1Clock, (RP1Request){.target = pin, .hz = 1000});
            double high = share(pin);
            int ok = !other && refused == kIOReturnExclusiveAccess && fabs(high - 0.25) < 0.03;
            bad += !ok;
            printf("GPIO18 PWM after a refused clock: %.1f %%%s\n", high * 100, ok ? "  ok" : "  WRONG");
            call(RP1Release, (RP1Request){.target = 5});
        }
        call(RP1Write, (RP1Request){.target = pin, .level = 1});
        double level = share(pin);
        call(RP1Inventory, (RP1Request){0});
        bad += level != 1 || reply.clocking || reply.pulsing;
        call(RP1Release, (RP1Request){.target = pin});
    }
    IOServiceClose(port);
    return puts(bad ? "FAILED" : "PASS"), bad != 0;
}
