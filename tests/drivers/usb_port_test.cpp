#include "port.hpp"
#include <cassert>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

using namespace pectin;

// Each argument is <tree>:<role of the USB-C port: 0 for none, 1 for device, 2 for host>.
int main(int argc, char **argv) {
    assert(argc > 1);
    for (int i = 1; i < argc; ++i) {
        char *expected = strrchr(argv[i], ':');
        assert(expected);
        *expected++ = 0;
        auto *f = fopen(argv[i], "rb");
        assert(f);
        std::vector<uint8_t> bytes(1 << 20);
        const auto size = static_cast<uint32_t>(fread(bytes.data(), 1, bytes.size(), f));
        fclose(f);
        const firmware::Tree tree{bytes.data(), size};
        const bool device = usb::port::enabled(tree), host = usb::port::host(tree);
        if (device != !strcmp(expected, "1") || host != !strcmp(expected, "2")) {
            fprintf(stderr, "%s: got device %d and host %d, expected %s\n", argv[i], device, host, expected);
            return 1;
        }
    }

    const auto network = [](const char *arguments) {
        const auto size = static_cast<uint32_t>(strlen(arguments) + 1);
        std::vector<uint8_t> bytes(arguments, arguments + size); // On the heap, so that reading too far is caught
        const bool found = firmware::loads({bytes.data(), size}, "g_ether");
        assert(firmware::loads({bytes.data(), size - 1}, "g_ether") == found);
        return found;
    };
    for (const auto *on : {"modules-load=g_ether", "modules-load=dwc2,g_ether", "modules-load=g_ether,dwc2",
                           "modules_load=dwc2,g_ether", "modules-load=dwc2,g_ether quiet root=PARTUUID=x",
                           "console=serial0,115200 quiet root=PARTUUID=x modules-load=dwc2,g_ether\n",
                           "modules-load=dwc2 modules-load=g_ether", "modules-load=g_ether modules-load=g_serial",
                           "modules-load=dwc2,,g_ether", "modules-load=dwc2,g-ether",
                           "modules-load=dwc2,g_ether,snd-dummy"})
        assert(network(on));
    for (const auto *off : {"", " ", "quiet", "g_ether", "modules-load=", "modules-load", "modules-load=dwc2",
                            "modules-load=dwc2,g_serial", "modules-load=dwc2,g_mass_storage", "modules-load=g_cdc",
                            "modules-load=g_multi", "modules-load=dwc2,g_ether2", "modules-load=g_eth",
                            "modules-load=my_g_ether", "modules-load=dwc2, g_ether", "modules-load=dwc2 g_ether",
                            "rd.modules-load=g_ether", "xmodules-load=g_ether", "modules-loads=g_ether",
                            "g_ether.dev_addr=1,g_ether", "a,modules-load=g_ether"})
        assert(!network(off));
    assert(!firmware::loads({}, "g_ether"));
    const auto dummy = [](const std::string &line) {
        return firmware::loads({reinterpret_cast<const uint8_t *>(line.c_str()), static_cast<uint32_t>(line.size() + 1)},
                               "snd_dummy");
    };
    assert(dummy("modules-load=snd-dummy") && dummy("modules_load=snd_dummy") && dummy("quiet modules-load=dwc2,g_ether,snd-dummy"));
    assert(dummy("modules-load=dwc2,g_ether modules-load=snd-dummy\n"));
    assert(!dummy("modules-load=dwc2,g_ether") && !dummy("snd-dummy") && !dummy("modules-load=snd-dummy2"));

    const uint8_t board[6]{0xd8, 0x3a, 0xdd, 0x01, 0x02, 0x03};
    uint8_t device[6], host[6];
    assert(usb::port::addresses(board, device, host));
    const uint8_t want_device[6]{0xda, 0x3a, 0xdd, 0x01, 0x02, 0x03}, want_host[6]{0xca, 0x3a, 0xdd, 0x01, 0x02, 0x03};
    assert(!memcmp(device, want_device, 6) && !memcmp(host, want_host, 6));
    // What Apple's driver does to the address it is given
    usb::port::for_apple(device);
    device[0] |= 2;
    device[5] = static_cast<uint8_t>(~device[5]);
    assert(!memcmp(device, want_device, 6));
    for (const uint8_t first : {uint8_t(0x02), uint8_t(0x01), uint8_t(0xda)}) {
        const uint8_t made_up[6]{first, 0x3a, 0xdd, 0x01, 0x02, 0x03};
        assert(!usb::port::addresses(made_up, device, host));
    }
    const uint8_t empty[6]{};
    assert(!usb::port::addresses(empty, device, host));

    char name[32];
    const auto check = [&](const char *full, unsigned length, const char *want) {
        assert(usb::port::model(name, full, length) == strlen(want) + 1 && !strcmp(name, want));
    };
    check("Raspberry Pi 5 (Model B, Rev 1.1)", 34, "Raspberry Pi 5");
    check("Raspberry Pi 500", 17, "Raspberry Pi 500");
    check("Raspberry Pi 500", 12, "Raspberry Pi");
    check("A name that is longer than the thirty-one characters", 53, "A name that is longer than the ");
    puts("PASS USB-C port: config.txt and cmdline.txt settings, addresses and name");
}
