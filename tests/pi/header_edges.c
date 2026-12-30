// Switches a free header pin and compares the time of each change with the
// clock of this program. Nothing has to be connected to the pin.
#include "../../drivers/gpio/RP1IO.h"
#include <IOKit/IOKitLib.h>
#include <mach/mach_time.h>
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>

#define CHECK(test) do { if (!(test)) { fprintf(stderr,"failed at %d: %s\n", __LINE__, #test); exit(1); } } while (0)
static io_connect_t gpio;
static RP1Reply call(unsigned op,RP1Request r,IOReturn expected) {
    RP1Reply out={0};
    r.version=RP1Version;
    size_t bytes=sizeof(out);
    IOReturn rc=IOConnectCallStructMethod(gpio,op,&r,sizeof(r),&out,&bytes);
    if (rc!=expected) fprintf(stderr,"method %u target %u got %x expected %x\n",op,r.target,rc,expected);
    CHECK(rc==expected);
    return out;
}
int main(int argc,char **argv) {
    const uint32_t n=argc>1 ? (uint32_t)atoi(argv[1]) : 26;
    io_service_t s=IOServiceGetMatchingService(kIOMainPortDefault,IOServiceMatching(RP1_GPIO_SERVICE));
    CHECK(s && !IOServiceOpen(s,mach_task_self(),0,&gpio));
    mach_timebase_info_data_t base;
    mach_timebase_info(&base);
    const double us=(double)base.numer/base.denom/1000;
    const RP1Request pin={.target=n}, high={.target=n,.level=1};
    call(RP1Claim,(RP1Request){.target=n,.direction=RP1Output},0);
    call(RP1Watch,high,0);
    call(RP1Clock,(RP1Request){.target=n,.hz=1000},kIOReturnBadArgument);

    // More changes than one reply holds, with 100 us between them.
    enum { total=100 };
    uint64_t before[total], after[total];
    for (int i=0;i<total;++i) {
        before[i]=mach_absolute_time();
        call(RP1Write,i&1 ? pin : high,0);
        after[i]=mach_absolute_time();
        usleep(100);
    }
    double worst=0, sum=0;
    int seen=0;
    for (int reply=0;seen<total;++reply) {
        RP1Reply out=call(RP1Edges,pin,0);
        CHECK(out.count==(uint32_t)(total-seen<RP1MaxTimes ? total-seen : RP1MaxTimes));
        CHECK(reply ? !out.edges : out.rising==total/2 && out.falling==total/2);
        for (uint32_t i=0;i<out.count;++i,++seen) {
            const uint64_t time=out.times[i]&~RP1TimeRising;
            CHECK(!!(out.times[i]&RP1TimeRising)==!(seen&1));
            CHECK(time>=before[seen]);
            // The interrupt can arrive before the write returns.
            const double late=time>after[seen] ? (double)(time-after[seen])*us : 0;
            CHECK(late<1000);
            sum+=late;
            if (late>worst) worst=late;
        }
    }
    CHECK(!call(RP1Edges,pin,0).count);

    // Fast changes can merge while the Pi is busy, but most of them arrive.
    enum { EVERY=150 };
    for (int i=0;i<300;++i) call(RP1Write,i&1 ? pin : high,0);
    usleep(2000);
    RP1Reply out=call(RP1Edges,pin,0);
    CHECK(out.count==RP1MaxTimes && out.rising+out.falling>=EVERY && out.rising+out.falling<=300);
    call(RP1Watch,pin,0);
    call(RP1Release,pin,0);
    IOServiceClose(gpio);
    printf("GPIO%u: %d changes, the time is %.1f us late on average and %.1f us at most; %u of 300 fast ones counted\nPASS\n",n,total,sum/total,worst,out.rising+out.falling);
}
