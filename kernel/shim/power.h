#pragma once
#include <stdint.h>

// Values from TF-A include/lib/psci/psci.h. Firmware starts the CPUs, powers
// the board off and restarts it. This shim itself turns CPUs off and suspends,
// because TF-A cannot suspend a Raspberry Pi 5.
#define CPU_OFF          0x84000002ULL
#define CPU_ON64         0xc4000003ULL
#define SYSTEM_OFF       0x84000008ULL
#define SYSTEM_RESET     0x84000009ULL
#define SYSTEM_SUSPEND64 0xc400000eULL

#define PSCI_DENIED     ((uint64_t)-3)
#define PSCI_ALREADY_ON ((uint64_t)-4)

enum action { Reply, Wake, Park, Suspend, PowerDown, Unknown };
struct power_call {
    enum action action;
    uint64_t value;  // immediate result, logical CPU, or firmware function
};

static inline struct power_call power_request(uint64_t fid, uint64_t argument, unsigned count) {
    switch (fid) {
    case 0x84000000: return (struct power_call){Reply, 0x10001}; // PSCI 1.1
    case 0x8400000a: {
        int known = argument == CPU_ON64 || argument == CPU_OFF || argument == SYSTEM_OFF ||
                    argument == SYSTEM_RESET || argument == SYSTEM_SUSPEND64;
        return (struct power_call){Reply, known ? 0 : UINT64_MAX};
    }
    case CPU_OFF: return (struct power_call){Park, PSCI_DENIED};
    case SYSTEM_SUSPEND64: return (struct power_call){Suspend, PSCI_DENIED};
    case SYSTEM_OFF:
    case SYSTEM_RESET: return (struct power_call){PowerDown, fid};
    case CPU_ON64: {
        unsigned index = argument & 255;
        if (index && index < count)
            return (struct power_call){Wake, index};
        return (struct power_call){Reply, (uint64_t)-2};
    }
    default: return (struct power_call){Unknown, UINT64_MAX};
    }
}

static inline uint64_t wake_result(uint64_t status) {
    return status == PSCI_ALREADY_ON ? 0 : status; // ALREADY_ON also consumes the event
}
