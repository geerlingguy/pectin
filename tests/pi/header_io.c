// Pi 5 fixture with UART0, I2C1 and SPI0 enabled. The active tests
// require an empty header, except for TX/RX when using --loopback.
// Run --logged-out over SSH while the same user is not logged in on the Pi.
#include "../../drivers/gpio/RP1IO.h"
#include <IOKit/IOKitLib.h>
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <termios.h>
#include <unistd.h>
#include <stdlib.h>
#include <poll.h>

#define CHECK(test) do { if (!(test)) { fprintf(stderr,"failed at %d: %s\n", __LINE__, #test); exit(1); } } while (0)
static io_connect_t connectController(const char *type) {
    io_service_t s=IOServiceGetMatchingService(kIOMainPortDefault,IOServiceMatching(type));
    CHECK(s);
    io_registry_entry_t parent=0;
    CHECK(!IORegistryEntryGetParentEntry(s,kIOServicePlane,&parent));
    CHECK(IOObjectConformsTo(parent,"PectinRP1"));
    IOObjectRelease(parent);
    io_connect_t c=0;
    kern_return_t rc=IOServiceOpen(s,mach_task_self(),0,&c);
    IOObjectRelease(s);
    if (rc) fprintf(stderr,"open returned %x\n",rc);
    CHECK(!rc && c);
    return c;
}
static RP1Reply call(io_connect_t c,unsigned op,RP1Request r,IOReturn expected) {
    RP1Reply out={0};
    r.version=RP1Version;
    size_t bytes=sizeof(out);
    IOReturn rc=IOConnectCallStructMethod(c,op,&r,sizeof(r),&out,&bytes);
    if (rc!=expected) fprintf(stderr,"method %u target %u got %x expected %x\n",op,r.target,rc,expected);
    CHECK(rc==expected);
    if (!rc) CHECK(bytes==sizeof(out) && out.version==RP1Version);
    return out;
}
static void serialTest(int loop) {
    int fd=open("/dev/cu.uart0",O_RDWR|O_NOCTTY|O_NONBLOCK);
    if (fd<0) perror("open uart0");
    CHECK(fd>=0);
    struct termios t;
    CHECK(!tcgetattr(fd,&t));
    cfmakeraw(&t);
    t.c_cflag=CS8|CLOCAL|CREAD;
    CHECK(!cfsetspeed(&t,B115200) && !tcsetattr(fd,TCSANOW,&t));
    CHECK(!tcgetattr(fd,&t) && cfgetospeed(&t)==B115200);
    if (loop) {
        unsigned char tx[512],rx[sizeof(tx)];
        for (size_t j=0;j<sizeof(tx);++j) tx[j]=(unsigned char)(j*31+7);
        CHECK(write(fd,tx,sizeof(tx))==sizeof(tx));
        CHECK(!tcdrain(fd));
        size_t used=0;
        struct pollfd item={fd,POLLIN,0};
        while (used<sizeof(rx)) {
            if (poll(&item,1,1000)!=1) {
                fprintf(stderr,"UART timeout after %zu bytes\n",used);
                exit(1);
            }
            ssize_t n=read(fd,rx+used,sizeof(rx)-used);
            CHECK(n>0);
            for (ssize_t j=0;j<n;++j) if (tx[used+j]!=rx[used+j]) {
                fprintf(stderr,"byte %zu expected %02x received %02x\n",used+j,tx[used+j],rx[used+j]);
                exit(1);
            }
            used+=(size_t)n;
        }
        CHECK(!memcmp(tx,rx,sizeof(rx)));
        puts("UART0 512-byte loopback matched");
    }
    CHECK(!close(fd));
    puts("UART0 open, 115200 baud 8N1 and close passed");
}
static void active(io_connect_t c,io_connect_t i2c,io_connect_t spi0) {
    RP1Request pin={.target=17}, level=pin;
    for (unsigned i=0;i<28;++i)
        if ((0xcf8fu>>i)&1) call(c,RP1Claim,(RP1Request){.target=i},kIOReturnExclusiveAccess);
    RP1Request up={.target=17,.bias=RP1PullUp};
    call(c,RP1Claim,up,0);
    usleep(1000);
    CHECK(call(c,RP1Read,pin,0).level==1);
    RP1Reply levels=call(c,RP1Inventory,(RP1Request){0},0);
    CHECK(levels.readable&levels.high&(1u<<17));
    level.level=1;
    call(c,RP1Watch,level,0);
    CHECK(!call(c,RP1Edges,(RP1Request){.target=17,.timeoutMs=10},0).edges);
    call(c,RP1Write,pin,kIOReturnBadArgument);
    call(c,RP1Release,pin,0);
    call(c,RP1Claim,(RP1Request){.target=17,.bias=RP1PullDown},0);
    usleep(1000);
    CHECK(!call(c,RP1Read,pin,0).level);
    levels=call(c,RP1Inventory,(RP1Request){0},0);
    CHECK((levels.readable&(1u<<17)) && !(levels.high&(1u<<17)));
    call(c,RP1Release,pin,0);
    io_connect_t other=connectController(RP1_GPIO_SERVICE);
    call(other,RP1Claim,(RP1Request){.target=17,.direction=RP1Output},0);
    call(c,RP1Claim,pin,kIOReturnExclusiveAccess);
    call(other,RP1Write,level,0);
    CHECK(call(other,RP1Read,pin,0).level);
    call(other,RP1Write,pin,0);
    CHECK(!call(other,RP1Read,pin,0).level);
    CHECK(!IOServiceClose(other));
    call(c,RP1Claim,pin,0);
    call(c,RP1Release,pin,0);
    puts("GPIO17 input pulls, watch, output, exclusivity and automatic release passed");
    call(i2c,RP1I2CTransfer,(RP1Request){.target=0x44,.readCount=1},kIOReturnNoDevice);
    puts("I2C1 empty bus reported an address NACK as expected");
    RP1Request spi={.hz=1000000,.writeCount=4,.readCount=4,.bytes={0xa5,0x5a,0xff,0}};
    RP1Reply r=call(spi0,RP1SPITransfer,spi,0);
    CHECK(r.hz==spi.hz && r.count==4);
    printf("SPI0 CE0 completed %u bytes at %u Hz\n",r.count,r.hz);
    CHECK(!(call(c,RP1Inventory,(RP1Request){0},0).claimed&(1u<<17)));
}
int main(int argc,char **argv) {
    setbuf(stdout,NULL);
    alarm(12);
    int empty=argc==2 && !strcmp(argv[1],"--empty-header");
    int denied=argc==2 && !strcmp(argv[1],"--logged-out");
    int loop=argc==2 && !strcmp(argv[1],"--loopback");
    CHECK(argc==1 || empty || denied || loop);
    io_connect_t c=connectController(RP1_GPIO_SERVICE);
    io_connect_t i2c=connectController(RP1_I2C_SERVICE);
    io_connect_t spi=connectController(RP1_SPI_SERVICE);
    RP1Reply r=call(c,RP1Inventory,(RP1Request){0},0);
    RP1Reply wire=call(i2c,RP1Inventory,(RP1Request){0},0);
    RP1Reply ssi=call(spi,RP1Inventory,(RP1Request){0},0);
    printf("reserved=%x claimed=%x GPIO IRQ=%x I2C=%u SPI=%x\n",
           r.reserved,r.claimed,r.interrupts,wire.i2cHz,ssi.spiMask);
    CHECK(r.reserved==0xcf8f && r.interrupts==1 && !r.i2cHz && !r.spiMask);
    CHECK(wire.i2cHz==100000 && !wire.reserved && !wire.spiMask);
    CHECK(ssi.spiMask==3 && !ssi.reserved && !ssi.i2cHz);
    call(c,RP1I2CTransfer,(RP1Request){0},kIOReturnUnsupported);
    call(i2c,RP1SPITransfer,(RP1Request){0},kIOReturnUnsupported);
    call(spi,RP1Read,(RP1Request){.target=17},kIOReturnUnsupported);
    puts("RP1 parent and controller isolation passed");
    if (empty) {
        active(c,i2c,spi);
    } else if (denied) {
        CHECK(geteuid());
        call(c,RP1Claim,(RP1Request){.target=17},kIOReturnNotPrivileged);
        puts("A user who is not logged in cannot use the pins");
    } else {
        serialTest(loop);
    }
    CHECK(!IOServiceClose(spi));
    CHECK(!IOServiceClose(i2c));
    CHECK(!IOServiceClose(c));
    return 0;
}
