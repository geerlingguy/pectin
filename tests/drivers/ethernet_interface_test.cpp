#include <sys/ioctl.h>
#include <sys/sockio.h>
#include <net/if.h>
#include <net/if_media.h>
#include <cassert>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <initializer_list>
#include "interface.hpp"

namespace api = pectin::eth::iface;
using api::Operation;
static_assert(sizeof(ifreq) == 32 && sizeof(ifmediareq) == 44);
static_assert(offsetof(ifreq, ifr_mtu) == api::nameBytes);
static_assert(offsetof(ifreq, ifr_addr.sa_data) == api::addressOffset);
static_assert(api::decode(SIOCGIFMEDIA).pointerOffset == offsetof(ifmediareq, ifm_ulist));
static_assert(api::decode(SIOCGIFXMEDIA).pointerOffset == offsetof(ifmediareq, ifm_ulist));
static_assert(api::decode(SIOCSIFLLADDR).operation == Operation::Address);
static_assert(api::decode(SIOCSIFFLAGS).operation == Operation::Flags);
static_assert(api::decode(SIOCSIFMTU).operation == Operation::Mtu);
static_assert(api::decode(SIOCGIFDEVMTU).operation == Operation::Limits);
static_assert(offsetof(ifreq, ifr_devmtu) == api::nameBytes);
static_assert(api::decode(SIOCSIFMEDIA).operation == Operation::Select);
static_assert(offsetof(ifreq, ifr_media) == api::nameBytes);
static_assert(api::decode(SIOCADDMULTI).operation == Operation::Acknowledge);
static_assert(api::decode(SIOCDELMULTI).operation == Operation::Acknowledge);
static_assert(api::decode(SIOCGIFMTU).operation == Operation::Delegate);
static_assert(api::decode(0xc02d6938).operation == Operation::Delegate);
static_assert(api::decode(0xc0286948).operation == Operation::Delegate);
static_assert(api::decode(0x1c02c6938ul).operation == Operation::Delegate);

constexpr int none = IFM_ETHER | IFM_NONE, automatic = IFM_ETHER | IFM_AUTO;
constexpr int slow = IFM_ETHER | IFM_10_T, fast = IFM_ETHER | IFM_100_TX, gigabit = IFM_ETHER | IFM_1000_T;
constexpr int duplex = IFM_FDX, paused = IFM_FDX | IFM_FLOW;
constexpr int advertised[] = {
    none, automatic, slow | IFM_HDX, slow | duplex, slow | paused, fast | IFM_HDX, fast | duplex, fast | paused,
    gigabit | duplex, gigabit | paused
};

static void media() {
    constexpr struct { unsigned long cmd; unsigned offset, width; } cases[] = {
        {SIOCGIFMEDIA, 36, 8}, {SIOCGIFXMEDIA, 36, 8}, {0xc0286938, 36, 4},
        {0xc0306938, 40, 8}, {0xc0306948, 40, 8}
    };
    for (auto c : cases) {
        const auto request = api::decode(c.cmd);
        for (int n = -1; n <= 11; ++n) {
            uint8_t bytes[49];
            memset(bytes, 0x56, sizeof bytes);
            auto *raw = bytes + 1;
            const uint64_t address = c.width == 4 ? 0x92345678ull : 0x123456789abull;
            memcpy(raw + 32, &n, 4);
            memcpy(raw + c.offset, &address, c.width);
            unsigned calls = 0;
            auto copy = [&](const void *words, uint64_t dest, size_t count) {
                ++calls;
                assert(dest == address && count == (n > 10 ? 10 : n) * sizeof(int));
                assert(!memcmp(words, advertised, count));
                return 0;
            };
            const int error = api::report(request, raw, fast | duplex, true, {1000, true, true}, copy);
            assert(error == (n < 0 ? EINVAL : n > 0 && n < 10 ? E2BIG : 0));
            assert(calls == unsigned(n > 0));
            if (n < 0) continue;
            ifmediareq actual{};
            memcpy(&actual, raw, 36);
            assert(actual.ifm_status == (IFM_AVALID | IFM_ACTIVE) && !actual.ifm_mask);
            assert(actual.ifm_active == (gigabit | paused) && actual.ifm_current == (fast | duplex));
            assert(actual.ifm_count == 10 && raw[15] == 0x56 && bytes[0] == 0x56);
            assert(!memcmp(raw + c.offset, &address, c.width));
        }
    }
    const auto request = api::decode(SIOCGIFMEDIA);
    ifmediareq output{};
    auto fault = [](const void *, uint64_t, size_t) { return EFAULT; };
    assert(api::report(request, nullptr, automatic, false, {}, fault) == EINVAL);
    assert(!api::report(request, &output, automatic, false, {}, fault));
    assert(output.ifm_active == none && output.ifm_current == automatic && output.ifm_status == IFM_AVALID);
    output.ifm_count = 1;
    assert(api::report(request, &output, automatic, true, {100, false}, fault) == E2BIG);
    assert(output.ifm_active == (IFM_ETHER | IFM_100_TX | IFM_HDX));
    int value;
    output.ifm_count = 1;
    output.ifm_ulist = &value;
    assert(api::report(request, &output, automatic, true, {10, true}, fault) == EFAULT);
    assert(output.ifm_active == (slow | duplex));
}

static void choice() {
    ifreq req{};
    req.ifr_media = fast | duplex;
    assert(api::medium(&req, automatic) == (fast | duplex) && !api::medium(nullptr, automatic));
    for (int current : advertised)
        for (int wanted : advertised) assert(api::select(wanted, current) == wanted);
    // ifconfig en0 media 100baseTX, from automatic
    assert(api::select(fast, automatic) == (fast | paused));
    assert(api::select(fast | duplex | IFM_LOOP, automatic) == 0);
    // ... and mediaopt half-duplex, which ifconfig adds to the current options
    assert(api::select(fast | IFM_FDX | IFM_HDX, fast | duplex) == (fast | IFM_HDX));
    for (int unknown : {0, IFM_ETHER | IFM_2500_T, IFM_ETHER | IFM_10G_T, gigabit | IFM_HDX, int(IFM_IEEE80211 | IFM_AUTO)})
        assert(!api::select(unknown, automatic));

    // Clause 28 and 40: automatic offers everything, a chosen medium only itself
    const auto offers = [](int medium, unsigned base, unsigned gigabit) {
        const auto offer = api::advertise(medium);
        return offer.base == base && offer.gigabit == gigabit;
    };
    assert(offers(automatic, 0x0de1, 0x0300) && offers(none, 1, 0));
    assert(offers(slow | IFM_HDX, 0x21, 0) && offers(slow | duplex, 0x41, 0) && offers(slow | paused, 0xc41, 0));
    assert(offers(fast | IFM_HDX, 0x81, 0) && offers(fast | duplex, 0x101, 0) && offers(fast | paused, 0xd01, 0));
    assert(offers(gigabit | duplex, 1, 0x200) && offers(gigabit | paused, 0xc01, 0x200));
}

int main() {
    media();
    choice();
    ifreq req{};
    assert(!api::mtu(nullptr));
    for (int size = -1; size <= 9001; ++size) {
        req.ifr_mtu = size;
        assert(api::mtu(&req) == (size >= 68 && size <= 9000 ? unsigned(size) : 0));
    }
    req = {};
    api::limits(&req, 1500);
    assert(req.ifr_devmtu.ifdm_current == 1500 && req.ifr_devmtu.ifdm_min == 68 && req.ifr_devmtu.ifdm_max == 9000);
    for (unsigned bits = 0; bits < 16; ++bits) {
        const bool running = bits & 1, all = bits & 2, up = bits & 4, promisc = bits & 8;
        auto update = api::changes(running, all, (up ? IFF_UP : 0) | (promisc ? IFF_PROMISC : 0) | IFF_RUNNING);
        assert(update.engine == (running != up) && update.filter == (all != promisc));
        assert(update.running == up && update.promiscuous == promisc);
    }
    puts("PASS Darwin Ethernet requests, flags, MTU, media choices, list sizes and copy errors");
}
