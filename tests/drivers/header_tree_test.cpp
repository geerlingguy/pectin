#include "console.hpp"
#include "header_config.hpp"
#include <cassert>
#include <cstdio>
#include <cstring>
#include <vector>

using namespace pectin;
using console::Route;

static void check_console(uint8_t *data, size_t length, Route route) {
    const uintptr_t limit=reinterpret_cast<uintptr_t>(data)+length;
    auto args=firmware::Tree(data,length).get("/chosen","bootargs");
    assert(args.bytes && args.size>72);
    auto *line=data+(args.bytes-data);
    const auto initial=boot_console(data,limit);
    assert(initial.route==route && !initial.verbose);
    assert(boot_console(data,limit-1).route==Route::silent);
    auto check=[&](const char *text, Route expected, bool verbose=false) {
        const auto n=strlen(text);
        assert(n<args.size);
        memset(line,' ',args.size-1);
        memcpy(line,text,n);
        auto result=boot_console(data,limit);
        assert(result.route==expected && result.verbose==verbose);
    };
    check("root=PARTUUID=11111111-2222-3333-4444-555555555555",Route::silent);
    check("quiet console=tty1 serial=3",Route::silent);
    check("xconsole=serial0,115200 console=serial0,1152000",Route::silent);
    check("console=serial0,9600",Route::silent);
    check("quiet\tconsole=serial0,115200 console=tty1",route);
    check("console=serial0,115200 quietish",route,route!=Route::silent);
    check("console=ttyAMA10,115200",route==Route::debug ? route : Route::silent,route==Route::debug);
    check("console=ttyAMA0,115200",route==Route::header ? route : Route::silent,route==Route::header);
    check("console=serial0,115200",route,route!=Route::silent);
    line[args.size-1]='x';
    assert(boot_console(data,limit).route==Route::silent);
}

int main(int argc,char **argv) {
    assert(argc==7);
    for (int i=1;i<argc;++i) {
        auto *f=fopen(argv[i],"rb");
        assert(f);
        std::vector<uint8_t> bytes(1<<20);
        size_t len=fread(bytes.data(),1,bytes.size(),f);
        fclose(f);
        firmware::Tree t(bytes.data(),len);
        assert(rp1::usbInterrupts(t)==3);
        if (i==1) {
            const auto irq=t.get("/axi/pcie@1000120000/rp1/usb@200000","interrupts");
            assert(irq.size==8);
            auto &type=bytes[irq.bytes-bytes.data()+7];
            type=4;
            assert(rp1::usbInterrupts(t)==2);
            type=1;
            const auto map=t.get("/axi/msi-controller@1000130000","msi-ranges");
            assert(map.size==20);
            auto &vectors=bytes[map.bytes-bytes.data()+19];
            vectors=32;
            assert(!rp1::usbInterrupts(t));
            vectors=64;
        }
        const auto route=console::select(t);
        if (i==6) {
            assert(route==Route::silent);
            check_console(bytes.data(),len,route);
            continue;
        }
        if (i==2 || i==3) check_console(bytes.data(),len,route);
        const auto c=header::discover(t,route==console::Route::header);
        assert(c.valid && c.busClock==200000000 && c.interruptMap);
        assert(route==(i==3 ? console::Route::header : console::Route::debug));
        if (i==1) {
            assert(!c.uarts && !c.i2cHz && !c.spiHz[0] && c.reserved==3);
        } else {
            assert(c.i2cHz==100000);
            if (i==4) {
                assert(c.conflict==(3u<<8) && !c.spiHz[0] && !c.spiHz[1] && c.uarts==1);
            } else {
                assert(c.spiHz[0]==125000000 && c.spiHz[1]==125000000);
                assert(!c.conflict && c.reserved==0xcf8f && c.uarts==(i==2 ? 1 : 0));
            }
        }
    }
}
