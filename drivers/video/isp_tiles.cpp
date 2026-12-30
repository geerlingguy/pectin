#include "isp_tiles.hpp"
namespace pectin::hevc::isp {
namespace {
// A tile may be 640 pixels wide. 576 are whole 64-byte units in the output for
// both depths, which writes fastest, and leave room for the pixels around it.
// Those are read and cut off again: the pipeline's filters need them, and
// Raspberry Pi's own library reads them even if every filter is off. It also
// limits the height to 3072.
constexpr uint32_t wide=576, tall=3008, around=16, least=16;
struct Span { uint32_t begin,size; };
constexpr Span widen(uint32_t from,uint32_t size,uint32_t limit,uint32_t step) noexcept {
    const uint32_t begin=from>around ? (from-around)/step*step : 0u, end=from+size+around;
    return {begin,(end<limit ? end : limit)-begin};
}
// No tile may be smaller than 16 pixels, so the one before gives some away.
constexpr uint32_t next(uint32_t left,uint32_t most) noexcept {
    return left<=most ? left : left-most<least ? most-64u : most;
}
static_assert(wide+2u*around+15u<=640u && tall+2u*around+1u<=3072u);
}
uint32_t split(const Picture &p,Tile (&out)[max_tiles]) noexcept {
    const bool deep=p.depth==10u;
    // 16 bytes hold 12 samples of 10 bits. Tiles start only at such a boundary.
    const uint32_t bytes=deep ? 2u : 1u, step=deep ? 12u : 16u, column=deep ? 96u : 128u;
    if ((!deep && p.depth!=8u) || p.width>4096u || p.height>4096u || p.pitch%128u ||
        ((p.width|p.height|p.x|p.y|p.shown_width|p.shown_height)&1u) ||
        p.shown_width<least || p.shown_height<least || p.x>p.width || p.shown_width>p.width-p.x ||
        p.y>p.height || p.shown_height>p.height-p.y) return 0;
    for (const auto stride : p.stride) if (stride%16u || stride<p.shown_width*bytes) return 0;
    uint32_t n=0;
    for (uint32_t y=0,h;y<p.shown_height;y+=h) {
        h=next(p.shown_height-y,tall);
        const auto v=widen(p.y+y,h,p.height,2u);
        for (uint32_t x=0,w;x<p.shown_width;x+=w) {
            w=next(p.shown_width-x,wide);
            const auto u=widen(p.x+x,w,p.width,step);
            const uint32_t from=u.begin/column*p.pitch+(deep ? u.begin%column/3u*4u : u.begin%column);
            const uint32_t left=p.x+x-u.begin, top=p.y+y-v.begin;
            Tile t{};
            t.edge=uint8_t((x ? 0u : 1u)|(x+w<p.shown_width ? 0u : 2u)|(y ? 0u : 4u)|(y+h<p.shown_height ? 0u : 8u));
            t.input[0]=from+v.begin*128u;
            t.input[1]=from+v.begin/2u*128u;
            t.input_x=uint16_t(u.begin);
            t.input_y=uint16_t(v.begin);
            t.input_width=uint16_t(u.size);
            t.input_height=uint16_t(v.size);
            t.cut_left[0]=uint16_t(left);
            t.cut_right[0]=uint16_t(u.size-left-w);
            t.cut_top[0]=uint16_t(top);
            t.cut_bottom[0]=uint16_t(v.size-top-h);
            t.cut_width[0]=t.output_width[0]=uint16_t(w);
            t.cut_height[0]=t.output_height[0]=uint16_t(h);
            t.output_x[0]=uint16_t(x);
            t.output_y[0]=uint16_t(y);
            t.output[0][0]=y*p.stride[0]+x*bytes;
            t.output[1][0]=y/2u*p.stride[1]+x*bytes;
            out[n++]=t;
        }
    }
    return n;
}
}
