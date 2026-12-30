#pragma once
#include <stdint.h>

// IOServiceOpen type 0. IOConnectCallStructMethod with one complete request
// and one complete reply. Addresses and GPIO numbers are never MMIO offsets.
#define RP1_GPIO_SERVICE "PectinRP1GPIO"
#define RP1_I2C_SERVICE "PectinRP1I2C"
#define RP1_SPI_SERVICE "PectinRP1SPI"
enum RP1Operation {
    RP1Inventory, RP1Claim, RP1Read, RP1Write, RP1Release, RP1Edges,
    RP1I2CTransfer, RP1SPITransfer, RP1Watch, RP1Pulse, RP1Clock, RP1I2CPins,
    RP1SPIPins
};
enum RP1Bias { RP1NoPull, RP1PullUp, RP1PullDown };
enum RP1Direction { RP1Input, RP1Output };
enum RP1Edge { RP1Falling = 1, RP1Rising = 2 };
enum { RP1MaxBytes = 256, RP1MaxTimes = 32, RP1Version = 1 };
#define RP1TimeRising (1ull << 63)

typedef struct {
    uint32_t version;
    uint32_t target;       // GPIO number, 7-bit I2C address, or SPI chip select, a GPIO number for RP1SPIPins
    uint32_t direction, bias;
    union { uint32_t level, highNs, sda; }; // RP1Pulse uses the time spent high in each period, RP1I2CPins the GPIO of SDA
    uint32_t mode;          // SPI mode 0..3
    union { uint32_t hz, periodNs; }; // Maximum SPI clock, the rate of RP1Clock or RP1I2CPins, or the period of RP1Pulse
    uint32_t writeCount, readCount;
    uint32_t timeoutMs;     // RP1Edges only, zero returns immediately
    uint8_t bytes[RP1MaxBytes];
} RP1Request;

typedef struct {
    uint32_t version;
    uint32_t reserved, claimed; // GPIO bitmaps. Claimed includes all connections.
    union { uint32_t i2cHz, wired; }; // Inventory of the GPIO controller lists the pins that run RP1I2CPins
    union { uint32_t spiMask, shifting; }; // Only the opened controller supplies inventory. The GPIO controller lists the pins that run RP1SPIPins
    union { uint32_t level, pulsing; }; // Inventory lists the pins that run RP1Pulse
    union { uint32_t edges, clocking; }; // Inventory lists the pins that run RP1Clock
    uint32_t hz, count;
    uint32_t interrupts;
    union { uint32_t rising, high; };      // Inventory lists the pins that are high
    union { uint32_t falling, readable; }; // Inventory lists the pins whose level the hardware can read
    union {
        uint8_t bytes[RP1MaxBytes];
        uint64_t times[RP1MaxTimes]; // RP1Edges: mach_absolute_time of `count` edges, with RP1TimeRising for a rising one
    };
} RP1Reply;
