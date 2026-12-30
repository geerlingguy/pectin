// Does what the camera processor does with every tile, for random sizes, crops
// and strides, and compares the result with the picture sample by sample.
#include "isp_tiles.hpp"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <vector>
using namespace pectin::hevc::isp;
#define CHECK(x) do { if (!(x)) { std::printf("FAILED line %d: %s\n",__LINE__,#x); std::exit(1); } } while (0)
namespace {
std::mt19937 dice(11);
uint32_t below(uint32_t n) { return uint32_t(dice()%n); }
struct Source {
    const Picture &p;
    uint32_t chroma;
    std::vector<uint8_t> bytes;
    // The sample at x of a row of 128 bytes, further columns a pitch apart.
    uint32_t sample(size_t row,uint32_t x) const {
        const uint32_t column=p.depth==8 ? 128 : 96;
        const size_t at=row+size_t(x/column)*p.pitch;
        if (p.depth==8) return bytes.at(at+x%column);
        uint32_t w;
        CHECK(at+x%column/3*4+4<=bytes.size());
        std::memcpy(&w,&bytes[at+x%column/3*4],4);
        return (w>>10*(x%3)&1023u)<<6;
    }
};
void one(const Picture &p) {
    const uint32_t unit=p.depth==8 ? 1 : 2, column=p.depth==8 ? 128 : 96, lines=(p.height+15)/16*16;
    Source s{p,lines*128,std::vector<uint8_t>(size_t((p.width+column-1)/column)*p.pitch)};
    for (auto &b : s.bytes) b=uint8_t(dice());
    std::vector<uint8_t> out[2], seen[2];
    for (unsigned k=0;k<2;++k) { out[k].resize(size_t(p.stride[k])*(p.shown_height>>k)); seen[k].resize(out[k].size()); }
    Tile tiles[max_tiles];
    const auto n=split(p,tiles);
    CHECK(n && n<=max_tiles);
    for (uint32_t i=0;i<n;++i) {
        const auto &t=tiles[i];
        const uint32_t w=t.output_width[0], h=t.output_height[0];
        // The specification's limits for tiles and addresses.
        CHECK(t.input_width>=16 && t.input_width<=640 && t.input_height>=16 && t.input_height<=3072);
        CHECK(w>=16 && h>=16 && !(w&1) && !(h&1) && !(t.input_width&1) && !(t.input_height&1));
        CHECK(!(t.input_x&1) && !(t.input_y&1) && !(t.cut_left[0]&1) && !(t.cut_top[0]&1));
        CHECK(!(t.input[0]%16) && !(t.input[1]%16) && !(t.output[0][0]%16) && !(t.output[1][0]%16));
        CHECK(t.input_x+t.input_width<=p.width && t.input_y+t.input_height<=p.height);
        CHECK(t.cut_left[0]+w+t.cut_right[0]==t.input_width && t.cut_top[0]+h+t.cut_bottom[0]==t.input_height);
        CHECK(t.cut_width[0]==w && t.cut_height[0]==h);
        CHECK(!!(t.edge&1)==!t.output_x[0] && !!(t.edge&2)==(t.output_x[0]+w==p.shown_width));
        CHECK(!!(t.edge&4)==!t.output_y[0] && !!(t.edge&8)==(t.output_y[0]+h==p.shown_height));
        for (unsigned k=0;k<2;++k) {
            // The hardware gets only the byte offset, and walks on from there.
            const uint32_t begin=t.input[k]%128/(p.depth==8 ? 1 : 4)*(p.depth==8 ? 1 : 3);
            const size_t start=t.input[k]/128*128+(k ? s.chroma : 0);
            for (uint32_t y=0;y<h>>k;++y) for (uint32_t x=0;x<w;++x) {
                const auto v=s.sample(start+(size_t(t.cut_top[0]>>k)+y)*128,begin+t.cut_left[0]+x);
                const size_t to=t.output[k][0]+size_t(y)*p.stride[k]+size_t(x)*unit;
                for (uint32_t b=0;b<unit;++b) { CHECK(!seen[k].at(to+b)++); out[k][to+b]=uint8_t(v>>8*b); }
            }
        }
    }
    for (unsigned k=0;k<2;++k) for (uint32_t y=0;y<p.shown_height>>k;++y) for (uint32_t x=0;x<p.stride[k];++x) {
        const size_t at=size_t(y)*p.stride[k]+x;
        const bool inside=x<p.shown_width*unit;
        CHECK(seen[k][at]==inside);
        if (!inside) continue;
        const auto v=s.sample((k ? s.chroma : 0)+size_t((p.y>>k)+y)*128,p.x+x/unit);
        CHECK(out[k][at]==uint8_t(v>>8*(x%unit)));
    }
}
Picture picture(uint32_t depth,uint32_t w,uint32_t h,uint32_t x,uint32_t y,uint32_t sw,uint32_t sh,uint32_t more=0) {
    const uint32_t stride=(sw*(depth==8 ? 1 : 2)+15)/16*16;
    return {depth,w,h,(h+15)/16*24*128,x,y,sw,sh,{stride+below(more+1)*16,stride+below(more+1)*16}};
}
uint32_t even(uint32_t from,uint32_t to) { return from+2*below((to-from)/2+1); }
}
int main() {
    for (const uint32_t depth : {8u,10u}) {
        one(picture(depth,3840,2160,0,0,3840,2160));
        one(picture(depth,1920,1088,0,0,1920,1080));
        one(picture(depth,16,16,0,0,16,16));
        one(picture(depth,4096,2176,0,0,4096,2160));
        one(picture(depth,2160,3840,0,0,2160,3840));
        one(picture(depth,2176,4096,8,0,2160,4096));
        // Every width around the tile boundaries.
        for (uint32_t w=560;w<=1200;w+=2) one(picture(depth,1200,16,0,0,w,16));
        for (uint32_t h=2990;h<=3060;h+=2) one(picture(depth,16,3060,0,0,16,h));
        for (unsigned i=0;i<1500;++i) {
            const uint32_t w=even(16,i%50 ? 1400 : 4096), h=even(16,i%50 ? 80 : 400);
            const uint32_t sw=even(16,w), sh=even(16,h);
            one(picture(depth,w,h,even(0,w-sw),even(0,h-sh),sw,sh,5));
        }
        const auto good=picture(depth,3840,2160,0,0,3840,2160);
        Tile tiles[max_tiles];
        const auto refused=[&](auto change) { auto p=good; change(p); return !split(p,tiles); };
        CHECK(split(good,tiles)==7);
        CHECK(refused([](Picture &p) { p.depth=9; }));
        CHECK(refused([](Picture &p) { p.width=4098; }));
        CHECK(refused([](Picture &p) { p.x=2; }));
        CHECK(refused([](Picture &p) { p.x=0xfffffffe; }));
        CHECK(refused([](Picture &p) { p.shown_width=0; }));
        CHECK(refused([](Picture &p) { p.shown_height=14; }));
        CHECK(refused([](Picture &p) { p.shown_height=2162; }));
        CHECK(refused([](Picture &p) { p.shown_width=3839; }));
        CHECK(refused([](Picture &p) { p.pitch+=64; }));
        CHECK(refused([](Picture &p) { p.stride[1]-=16; }));
        CHECK(refused([](Picture &p) { p.stride[0]+=8; }));
    }
    std::puts("PASS tiles of the camera processor cover every picture once, sample by sample");
}
