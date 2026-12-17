/*
 * AtomBIOS command table interpreter.
 *
 * Adapted from Linux drivers/gpu/drm/amd/amdgpu/atom.c at tag v6.18
 * (git blob 7a063e44d4298d8d666f8243114ffb2f50f049d6), with the constants
 * from atom.h and the byte accessors from radeon/atom-bits.h.
 * https://github.com/torvalds/linux/blob/v6.18/drivers/gpu/drm/amd/amdgpu/atom.c
 *
 * Retained: the opcode table, operand decoding, indirect I/O programs,
 * table execution, the stuck-loop timeout and ASIC_Init parameters.
 * Changed for pectin: C++ in a freestanding kext, heap-only state, ROM
 * reads bounds-checked, delays busy-wait, PLL and MC accesses (unused on
 * GCN, where amdgpu also leaves them unimplemented) log and read zero,
 * debug tracing replaced by one line per command table, VBIOS string
 * parsing dropped.
 *
 * Copyright 2008 Advanced Micro Devices, Inc.
 *
 * Permission is hereby granted, free of charge, to any person obtaining a
 * copy of this software and associated documentation files (the "Software"),
 * to deal in the Software without restriction, including without limitation
 * the rights to use, copy, modify, merge, publish, distribute, sublicense,
 * and/or sell copies of the Software, and to permit persons to whom the
 * Software is furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.  IN NO EVENT SHALL
 * THE COPYRIGHT HOLDER(S) OR AUTHOR(S) BE LIABLE FOR ANY CLAIM, DAMAGES OR
 * OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE,
 * ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR
 * OTHER DEALINGS IN THE SOFTWARE.
 *
 * Author: Stanislaw Skowronek
 */

#include "atom_bios.hpp"
#include "vma2_kpi.hpp"

namespace pectin::pci::atom {
namespace {

constexpr uint16_t kBiosMagic = 0xAA55;
constexpr uint32_t kAtiMagicPtr = 0x30;
constexpr char kAtiMagic[] = " 761295520";
constexpr uint32_t kRomTablePtr = 0x48;
constexpr uint32_t kRomMagicPtr = 4;
constexpr uint32_t kRomCmdPtr = 0x1E;
constexpr uint32_t kRomDataPtr = 0x20;

constexpr int kCmdInit = 0;
constexpr uint32_t kDataFwiPtr = 0xC;
constexpr uint32_t kDataIioPtr = 0x32;
constexpr uint32_t kFwiDefSclkPtr = 8;
constexpr uint32_t kFwiDefMclkPtr = 0xC;

constexpr uint32_t kCtSizePtr = 0;
constexpr uint32_t kCtWsPtr = 4;
constexpr uint32_t kCtPsPtr = 5;
constexpr uint32_t kCtPsMask = 0x7F;
constexpr uint32_t kCtCodePtr = 6;

constexpr int kOpCnt = 127;
constexpr int kOpEot = 91;
constexpr uint8_t kCaseMagic = 0x63;
constexpr uint16_t kCaseEnd = 0x5A5A;

enum : int { ARG_REG, ARG_PS, ARG_WS, ARG_FB, ARG_ID, ARG_IMM, ARG_PLL, ARG_MC };
enum : int { SRC_DWORD, SRC_WORD0, SRC_WORD8, SRC_WORD16, SRC_BYTE0, SRC_BYTE8, SRC_BYTE16, SRC_BYTE24 };

constexpr uint32_t WS_QUOTIENT = 0x40, WS_REMAINDER = 0x41, WS_DATAPTR = 0x42, WS_SHIFT = 0x43,
                   WS_OR_MASK = 0x44, WS_AND_MASK = 0x45, WS_FB_WINDOW = 0x46, WS_ATTRIBUTES = 0x47,
                   WS_REGPTR = 0x48;

enum : uint8_t { IIO_NOP, IIO_START, IIO_READ, IIO_WRITE, IIO_CLEAR, IIO_SET, IIO_MOVE_INDEX, IIO_MOVE_ATTR,
                 IIO_MOVE_DATA, IIO_END };

constexpr int IO_MM = 0, IO_PCI = 1, IO_SYSIO = 2, IO_IIO = 0x80;

enum : int { COND_ABOVE, COND_ABOVEOREQUAL, COND_ALWAYS, COND_BELOW, COND_BELOWOREQUAL, COND_EQUAL,
             COND_NOTEQUAL };
enum : int { PORT_ATI, PORT_PCI, PORT_SYSIO };
enum : int { UNIT_MICROSEC, UNIT_MILLISEC };

constexpr uint64_t kCmdTimeoutUsec = 20ULL * 1000 * 1000;
constexpr unsigned kMaxDepth = 16;
// Index of VRAM_UsageByFirmware in ATOM_MASTER_LIST_OF_DATA_TABLES.
constexpr int kDataVramUsage = 11;
constexpr uint32_t kScratchDefault = 20u << 10;
constexpr uint32_t kScratchMax = 1u << 20;

constexpr uint32_t atom_arg_mask[8] = {0xFFFFFFFF, 0xFFFF, 0xFFFF00, 0xFFFF0000,
                                       0xFF,       0xFF00, 0xFF0000, 0xFF000000};
constexpr uint8_t atom_arg_shift[8] = {0, 0, 8, 16, 0, 8, 16, 24};
// Translate the destination alignment field to the source alignment encoding.
constexpr uint8_t atom_dst_to_src[8][4] = {
    {0, 0, 0, 0}, {1, 2, 3, 0}, {1, 2, 3, 0}, {1, 2, 3, 0},
    {4, 5, 6, 7}, {4, 5, 6, 7}, {4, 5, 6, 7}, {4, 5, 6, 7},
};
constexpr uint8_t atom_def_dst[8] = {0, 0, 1, 2, 0, 1, 2, 3};
constexpr uint8_t atom_iio_len[] = {1, 2, 3, 3, 3, 3, 4, 4, 4, 3};

} // namespace

struct Context {
    Card card;
    const uint8_t *bios;
    uint32_t bios_size;
    uint32_t cmd_table, data_table;
    uint16_t *iio;

    uint16_t data_block;
    uint32_t fb_base;
    uint32_t divmul[2];
    uint16_t io_attr;
    uint16_t reg_block;
    uint8_t shift;
    int cs_equal, cs_above;
    int io_mode;
    uint32_t *scratch;
    uint32_t scratch_size_bytes;

    unsigned depth;
    unsigned tables;
    unsigned errors;
};

namespace {

struct Exec {
    Context *ctx;
    uint32_t *ps, *ws;
    int ps_size, ws_size;
    int ps_shift;
    uint16_t start;
    unsigned last_jump;
    uint64_t last_jump_usec;
    bool abort;
};

// Out-of-range ROM reads return zero instead of faulting.
uint8_t get_u8(const Context *c, uint32_t p) { return p < c->bios_size ? c->bios[p] : 0; }
uint16_t get_u16(const Context *c, uint32_t p) { return uint16_t(get_u8(c, p) | get_u8(c, p + 1) << 8); }
uint32_t get_u32(const Context *c, uint32_t p) { return get_u16(c, p) | uint32_t(get_u16(c, p + 2)) << 16; }

#define U8(ptr) get_u8(ctx->ctx, (ptr))
#define U16(ptr) get_u16(ctx->ctx, (ptr))
#define U32(ptr) get_u32(ctx->ctx, (ptr))
#define CU8(ptr) get_u8(ctx, (ptr))
#define CU16(ptr) get_u16(ctx, (ptr))
#define CU32(ptr) get_u32(ctx, (ptr))

void problem(Context *ctx, const char *what, uint32_t value) {
    ++ctx->errors;
    klog("[pectin:atom] %s 0x%x\n", what, value);
}

int execute_locked(Context *ctx, int index, uint32_t *params, int params_size);

uint32_t atom_iio_execute(Context *ctx, uint32_t base, uint32_t index, uint32_t data) {
    uint32_t temp = 0xCDCDCDCD;
    for (unsigned steps = 0; steps < 4096; ++steps) {
        const auto width = [&](uint32_t o) { return 0xFFFFFFFFu >> (32 - CU8(base + o)); };
        switch (CU8(base)) {
        case IIO_NOP:
            base++;
            break;
        case IIO_READ:
            temp = ctx->card.reg_read(ctx->card.cookie, CU16(base + 1));
            base += 3;
            break;
        case IIO_WRITE:
            ctx->card.reg_write(ctx->card.cookie, CU16(base + 1), temp);
            base += 3;
            break;
        case IIO_CLEAR:
            temp &= ~(width(1) << CU8(base + 2));
            base += 3;
            break;
        case IIO_SET:
            temp |= width(1) << CU8(base + 2);
            base += 3;
            break;
        case IIO_MOVE_INDEX:
            temp &= ~(width(1) << CU8(base + 3));
            temp |= ((index >> CU8(base + 2)) & width(1)) << CU8(base + 3);
            base += 4;
            break;
        case IIO_MOVE_DATA:
            temp &= ~(width(1) << CU8(base + 3));
            temp |= ((data >> CU8(base + 2)) & width(1)) << CU8(base + 3);
            base += 4;
            break;
        case IIO_MOVE_ATTR:
            temp &= ~(width(1) << CU8(base + 3));
            temp |= ((uint32_t(ctx->io_attr) >> CU8(base + 2)) & width(1)) << CU8(base + 3);
            base += 4;
            break;
        case IIO_END:
            return temp;
        default:
            problem(ctx, "unknown IIO opcode", CU8(base));
            return 0;
        }
    }
    problem(ctx, "IIO program did not end at", base);
    return 0;
}

uint32_t reg_read(Context *g, uint32_t idx) {
    switch (g->io_mode) {
    case IO_MM:
        return g->card.reg_read(g->card.cookie, idx);
    case IO_PCI:
        problem(g, "PCI register read not implemented", idx);
        return 0;
    case IO_SYSIO:
        problem(g, "SYSIO register read not implemented", idx);
        return 0;
    default:
        if (!(g->io_mode & 0x80)) {
            problem(g, "bad IO mode", g->io_mode);
            return 0;
        }
        if (!g->iio[g->io_mode & 0x7F]) {
            problem(g, "undefined indirect IO read method", g->io_mode & 0x7F);
            return 0;
        }
        return atom_iio_execute(g, g->iio[g->io_mode & 0x7F], idx, 0);
    }
}

void reg_write(Context *g, uint32_t idx, uint32_t val) {
    switch (g->io_mode) {
    case IO_MM:
        g->card.reg_write(g->card.cookie, idx, idx == 0 ? val << 2 : val);
        return;
    case IO_PCI:
        problem(g, "PCI register write not implemented", idx);
        return;
    case IO_SYSIO:
        problem(g, "SYSIO register write not implemented", idx);
        return;
    default:
        if (!(g->io_mode & 0x80)) {
            problem(g, "bad IO mode", g->io_mode);
            return;
        }
        // amdgpu looks write programs up by the full mode byte, bit 7 included.
        if (!g->iio[g->io_mode & 0xFF]) {
            problem(g, "undefined indirect IO write method", g->io_mode & 0x7F);
            return;
        }
        atom_iio_execute(g, g->iio[g->io_mode & 0xFF], idx, val);
    }
}

uint32_t atom_get_src_int(Exec *ctx, uint8_t attr, int *ptr, uint32_t *saved) {
    uint32_t idx, val = 0xCDCDCDCD;
    Context *gctx = ctx->ctx;
    const uint32_t arg = attr & 7;
    const uint32_t align = (attr >> 3) & 7;
    switch (arg) {
    case ARG_REG:
        idx = U16(*ptr);
        (*ptr) += 2;
        idx += gctx->reg_block;
        val = reg_read(gctx, idx);
        break;
    case ARG_PS:
        idx = U8(*ptr);
        (*ptr)++;
        if (int(idx) < ctx->ps_size)
            val = ctx->ps[idx];
        else
            problem(gctx, "PS index out of range", idx);
        break;
    case ARG_WS:
        idx = U8(*ptr);
        (*ptr)++;
        switch (idx) {
        case WS_QUOTIENT: val = gctx->divmul[0]; break;
        case WS_REMAINDER: val = gctx->divmul[1]; break;
        case WS_DATAPTR: val = gctx->data_block; break;
        case WS_SHIFT: val = gctx->shift; break;
        case WS_OR_MASK: val = 1u << gctx->shift; break;
        case WS_AND_MASK: val = ~(1u << gctx->shift); break;
        case WS_FB_WINDOW: val = gctx->fb_base; break;
        case WS_ATTRIBUTES: val = gctx->io_attr; break;
        case WS_REGPTR: val = gctx->reg_block; break;
        default:
            if (int(idx) < ctx->ws_size)
                val = ctx->ws[idx];
            else
                problem(gctx, "WS index out of range", idx);
        }
        break;
    case ARG_ID:
        idx = U16(*ptr);
        (*ptr) += 2;
        val = U32(idx + gctx->data_block);
        break;
    case ARG_FB:
        idx = U8(*ptr);
        (*ptr)++;
        if (gctx->fb_base + idx * 4 + 4 > gctx->scratch_size_bytes) {
            problem(gctx, "fb read beyond scratch region", gctx->fb_base + idx * 4);
            val = 0;
        } else {
            val = gctx->scratch[gctx->fb_base / 4 + idx];
        }
        break;
    case ARG_IMM:
        switch (align) {
        case SRC_DWORD:
            val = U32(*ptr);
            (*ptr) += 4;
            break;
        case SRC_WORD0:
        case SRC_WORD8:
        case SRC_WORD16:
            val = U16(*ptr);
            (*ptr) += 2;
            break;
        default:
            val = U8(*ptr);
            (*ptr)++;
            break;
        }
        return val;
    case ARG_PLL:
        idx = U8(*ptr);
        (*ptr)++;
        problem(gctx, "PLL read not implemented", idx);
        val = 0;
        break;
    case ARG_MC:
        idx = U8(*ptr);
        (*ptr)++;
        problem(gctx, "MC read not implemented", idx);
        val = 0;
        break;
    }
    if (saved) *saved = val;
    val &= atom_arg_mask[align];
    val >>= atom_arg_shift[align];
    return val;
}

void atom_skip_src_int(uint8_t attr, int *ptr) {
    const uint32_t align = (attr >> 3) & 7, arg = attr & 7;
    switch (arg) {
    case ARG_REG:
    case ARG_ID:
        (*ptr) += 2;
        break;
    case ARG_PLL:
    case ARG_MC:
    case ARG_PS:
    case ARG_WS:
    case ARG_FB:
        (*ptr)++;
        break;
    case ARG_IMM:
        (*ptr) += align == SRC_DWORD ? 4 : align <= SRC_WORD16 ? 2 : 1;
        break;
    }
}

uint32_t atom_get_src(Exec *ctx, uint8_t attr, int *ptr) { return atom_get_src_int(ctx, attr, ptr, nullptr); }

uint32_t atom_get_src_direct(Exec *ctx, uint8_t align, int *ptr) {
    uint32_t val;
    if (align == SRC_DWORD) {
        val = U32(*ptr);
        (*ptr) += 4;
    } else if (align <= SRC_WORD16) {
        val = U16(*ptr);
        (*ptr) += 2;
    } else {
        val = U8(*ptr);
        (*ptr)++;
    }
    return val;
}

uint8_t dst_align(uint8_t attr) { return atom_dst_to_src[(attr >> 3) & 7][(attr >> 6) & 3]; }

uint32_t atom_get_dst(Exec *ctx, int arg, uint8_t attr, int *ptr, uint32_t *saved) {
    return atom_get_src_int(ctx, uint8_t(arg | dst_align(attr) << 3), ptr, saved);
}

void atom_skip_dst(int arg, uint8_t attr, int *ptr) { atom_skip_src_int(uint8_t(arg | dst_align(attr) << 3), ptr); }

void atom_put_dst(Exec *ctx, int arg, uint8_t attr, int *ptr, uint32_t val, uint32_t saved) {
    const uint32_t align = dst_align(attr);
    uint32_t idx;
    Context *gctx = ctx->ctx;
    val <<= atom_arg_shift[align];
    val &= atom_arg_mask[align];
    saved &= ~atom_arg_mask[align];
    val |= saved;
    switch (arg) {
    case ARG_REG:
        idx = U16(*ptr);
        (*ptr) += 2;
        idx += gctx->reg_block;
        reg_write(gctx, idx, val);
        break;
    case ARG_PS:
        idx = U8(*ptr);
        (*ptr)++;
        if (int(idx) >= ctx->ps_size) {
            problem(gctx, "PS index out of range", idx);
            return;
        }
        ctx->ps[idx] = val;
        break;
    case ARG_WS:
        idx = U8(*ptr);
        (*ptr)++;
        switch (idx) {
        case WS_QUOTIENT: gctx->divmul[0] = val; break;
        case WS_REMAINDER: gctx->divmul[1] = val; break;
        case WS_DATAPTR: gctx->data_block = uint16_t(val); break;
        case WS_SHIFT: gctx->shift = uint8_t(val); break;
        case WS_OR_MASK:
        case WS_AND_MASK: break;
        case WS_FB_WINDOW: gctx->fb_base = val; break;
        case WS_ATTRIBUTES: gctx->io_attr = uint16_t(val); break;
        case WS_REGPTR: gctx->reg_block = uint16_t(val); break;
        default:
            if (int(idx) >= ctx->ws_size) {
                problem(gctx, "WS index out of range", idx);
                return;
            }
            ctx->ws[idx] = val;
        }
        break;
    case ARG_FB:
        idx = U8(*ptr);
        (*ptr)++;
        if (gctx->fb_base + idx * 4 + 4 > gctx->scratch_size_bytes)
            problem(gctx, "fb write beyond scratch region", gctx->fb_base + idx * 4);
        else
            gctx->scratch[gctx->fb_base / 4 + idx] = val;
        break;
    case ARG_PLL:
        idx = U8(*ptr);
        (*ptr)++;
        problem(gctx, "PLL write not implemented", idx);
        break;
    case ARG_MC:
        idx = U8(*ptr);
        (*ptr)++;
        problem(gctx, "MC write not implemented", idx);
        break;
    }
}

// The arithmetic and logic ops share one shape: dst = dst OP src.
enum class Alu { Add, And, Or, Sub, Xor };
void atom_op_alu(Exec *ctx, int *ptr, int arg, Alu op) {
    const uint8_t attr = U8((*ptr)++);
    uint32_t saved;
    int dptr = *ptr;
    uint32_t dst = atom_get_dst(ctx, arg, attr, ptr, &saved);
    const uint32_t src = atom_get_src(ctx, attr, ptr);
    switch (op) {
    case Alu::Add: dst += src; break;
    case Alu::And: dst &= src; break;
    case Alu::Or: dst |= src; break;
    case Alu::Sub: dst -= src; break;
    case Alu::Xor: dst ^= src; break;
    }
    atom_put_dst(ctx, arg, attr, &dptr, dst, saved);
}

void atom_op_calltable(Exec *ctx, int *ptr, int) {
    const int idx = U8((*ptr)++);
    int r = 0;
    if (U16(ctx->ctx->cmd_table + 4 + 2 * idx))
        r = execute_locked(ctx->ctx, idx, ctx->ps + ctx->ps_shift, ctx->ps_size - ctx->ps_shift);
    if (r) ctx->abort = true;
}

void atom_op_clear(Exec *ctx, int *ptr, int arg) {
    uint8_t attr = U8((*ptr)++);
    uint32_t saved;
    int dptr = *ptr;
    attr &= 0x38;
    attr |= atom_def_dst[attr >> 3] << 6;
    atom_get_dst(ctx, arg, attr, ptr, &saved);
    atom_put_dst(ctx, arg, attr, &dptr, 0, saved);
}

void atom_op_compare(Exec *ctx, int *ptr, int arg) {
    const uint8_t attr = U8((*ptr)++);
    const uint32_t dst = atom_get_dst(ctx, arg, attr, ptr, nullptr);
    const uint32_t src = atom_get_src(ctx, attr, ptr);
    ctx->ctx->cs_equal = dst == src;
    ctx->ctx->cs_above = dst > src;
}

void atom_op_delay(Exec *ctx, int *ptr, int arg) {
    const unsigned count = U8((*ptr)++);
    udelay(arg == UNIT_MICROSEC ? count : count * 1000u);
}

void atom_op_div(Exec *ctx, int *ptr, int arg) {
    const uint8_t attr = U8((*ptr)++);
    const uint32_t dst = atom_get_dst(ctx, arg, attr, ptr, nullptr);
    const uint32_t src = atom_get_src(ctx, attr, ptr);
    ctx->ctx->divmul[0] = src ? dst / src : 0;
    ctx->ctx->divmul[1] = src ? dst % src : 0;
}

void atom_op_div32(Exec *ctx, int *ptr, int arg) {
    const uint8_t attr = U8((*ptr)++);
    const uint32_t dst = atom_get_dst(ctx, arg, attr, ptr, nullptr);
    const uint32_t src = atom_get_src(ctx, attr, ptr);
    if (src) {
        const uint64_t val64 = (dst | uint64_t(ctx->ctx->divmul[1]) << 32) / src;
        ctx->ctx->divmul[0] = uint32_t(val64);
        ctx->ctx->divmul[1] = uint32_t(val64 >> 32);
    } else {
        ctx->ctx->divmul[0] = 0;
        ctx->ctx->divmul[1] = 0;
    }
}

void atom_op_jump(Exec *ctx, int *ptr, int arg) {
    int execute = 0;
    const int target = U16(*ptr);
    (*ptr) += 2;
    Context *g = ctx->ctx;
    switch (arg) {
    case COND_ABOVE: execute = g->cs_above; break;
    case COND_ABOVEOREQUAL: execute = g->cs_above || g->cs_equal; break;
    case COND_ALWAYS: execute = 1; break;
    case COND_BELOW: execute = !(g->cs_above || g->cs_equal); break;
    case COND_BELOWOREQUAL: execute = !g->cs_above; break;
    case COND_EQUAL: execute = g->cs_equal; break;
    case COND_NOTEQUAL: execute = !g->cs_equal; break;
    }
    if (!execute) return;
    const uint64_t now = now_usec();
    if (ctx->last_jump == unsigned(ctx->start + target)) {
        if (now - ctx->last_jump_usec > kCmdTimeoutUsec) {
            klog("[pectin:atom] stuck in loop at 0x%04x for more than 20 s; aborting\n", ctx->start + target);
            ++g->errors;
            ctx->abort = true;
        }
    } else {
        ctx->last_jump = ctx->start + target;
        ctx->last_jump_usec = now;
    }
    *ptr = ctx->start + target;
}

void atom_op_mask(Exec *ctx, int *ptr, int arg) {
    const uint8_t attr = U8((*ptr)++);
    uint32_t saved;
    int dptr = *ptr;
    uint32_t dst = atom_get_dst(ctx, arg, attr, ptr, &saved);
    const uint32_t mask = atom_get_src_direct(ctx, (attr >> 3) & 7, ptr);
    const uint32_t src = atom_get_src(ctx, attr, ptr);
    dst &= mask;
    dst |= src;
    atom_put_dst(ctx, arg, attr, &dptr, dst, saved);
}

void atom_op_move(Exec *ctx, int *ptr, int arg) {
    const uint8_t attr = U8((*ptr)++);
    uint32_t saved;
    int dptr = *ptr;
    if (((attr >> 3) & 7) != SRC_DWORD) {
        atom_get_dst(ctx, arg, attr, ptr, &saved);
    } else {
        atom_skip_dst(arg, attr, ptr);
        saved = 0xCDCDCDCD;
    }
    const uint32_t src = atom_get_src(ctx, attr, ptr);
    atom_put_dst(ctx, arg, attr, &dptr, src, saved);
}

void atom_op_mul(Exec *ctx, int *ptr, int arg) {
    const uint8_t attr = U8((*ptr)++);
    const uint32_t dst = atom_get_dst(ctx, arg, attr, ptr, nullptr);
    const uint32_t src = atom_get_src(ctx, attr, ptr);
    ctx->ctx->divmul[0] = dst * src;
}

void atom_op_mul32(Exec *ctx, int *ptr, int arg) {
    const uint8_t attr = U8((*ptr)++);
    const uint32_t dst = atom_get_dst(ctx, arg, attr, ptr, nullptr);
    const uint32_t src = atom_get_src(ctx, attr, ptr);
    const uint64_t val64 = uint64_t(dst) * src;
    ctx->ctx->divmul[0] = uint32_t(val64);
    ctx->ctx->divmul[1] = uint32_t(val64 >> 32);
}

void atom_op_setdatablock(Exec *ctx, int *ptr, int) {
    const int idx = U8(*ptr);
    (*ptr)++;
    if (!idx)
        ctx->ctx->data_block = 0;
    else if (idx == 255)
        ctx->ctx->data_block = ctx->start;
    else
        ctx->ctx->data_block = U16(ctx->ctx->data_table + 4 + 2 * idx);
}

void atom_op_setfbbase(Exec *ctx, int *ptr, int) {
    const uint8_t attr = U8((*ptr)++);
    ctx->ctx->fb_base = atom_get_src(ctx, attr, ptr);
}

void atom_op_setport(Exec *ctx, int *ptr, int arg) {
    switch (arg) {
    case PORT_ATI: {
        const int port = U16(*ptr);
        ctx->ctx->io_mode = port ? IO_IIO | port : IO_MM;
        (*ptr) += 2;
        break;
    }
    case PORT_PCI:
        ctx->ctx->io_mode = IO_PCI;
        (*ptr)++;
        break;
    case PORT_SYSIO:
        ctx->ctx->io_mode = IO_SYSIO;
        (*ptr)++;
        break;
    }
}

void atom_op_setregblock(Exec *ctx, int *ptr, int) {
    ctx->ctx->reg_block = U16(*ptr);
    (*ptr) += 2;
}

// SHIFT_LEFT and SHIFT_RIGHT: byte shift count, default destination alignment.
void atom_op_shift(Exec *ctx, int *ptr, int arg, bool left) {
    uint8_t attr = U8((*ptr)++);
    uint32_t saved;
    int dptr = *ptr;
    attr &= 0x38;
    attr |= atom_def_dst[attr >> 3] << 6;
    uint32_t dst = atom_get_dst(ctx, arg, attr, ptr, &saved);
    const uint8_t shift = uint8_t(atom_get_src_direct(ctx, SRC_BYTE0, ptr));
    dst = left ? dst << shift : dst >> shift;
    atom_put_dst(ctx, arg, attr, &dptr, dst, saved);
}

// SHL and SHR: shift the full destination register, then select the field.
void atom_op_shl_shr(Exec *ctx, int *ptr, int arg, bool left) {
    const uint8_t attr = U8((*ptr)++);
    uint32_t saved;
    int dptr = *ptr;
    const uint32_t align = dst_align(attr);
    atom_get_dst(ctx, arg, attr, ptr, &saved);
    uint32_t dst = saved;
    const uint8_t shift = uint8_t(atom_get_src(ctx, attr, ptr));
    dst = left ? dst << shift : dst >> shift;
    dst &= atom_arg_mask[align];
    dst >>= atom_arg_shift[align];
    atom_put_dst(ctx, arg, attr, &dptr, dst, saved);
}

void atom_op_switch(Exec *ctx, int *ptr, int) {
    const uint8_t attr = U8((*ptr)++);
    const uint32_t src = atom_get_src(ctx, attr, ptr);
    while (U16(*ptr) != kCaseEnd) {
        if (U8(*ptr) != kCaseMagic) {
            problem(ctx->ctx, "bad case at", uint32_t(*ptr));
            return;
        }
        (*ptr)++;
        const uint32_t val = atom_get_src(ctx, uint8_t((attr & 0x38) | ARG_IMM), ptr);
        const uint32_t target = U16(*ptr);
        if (val == src) {
            *ptr = ctx->start + target;
            return;
        }
        (*ptr) += 2;
    }
    (*ptr) += 2;
}

void atom_op_test(Exec *ctx, int *ptr, int arg) {
    const uint8_t attr = U8((*ptr)++);
    const uint32_t dst = atom_get_dst(ctx, arg, attr, ptr, nullptr);
    const uint32_t src = atom_get_src(ctx, attr, ptr);
    ctx->ctx->cs_equal = (dst & src) == 0;
}

void atom_op_processds(Exec *ctx, int *ptr, int) {
    const uint16_t val = U16(*ptr);
    (*ptr) += val + 2;
}

// Opcode layout from amdgpu's opcode_table: most operations come in groups
// of six, one per destination kind (REG, PS, WS, FB, PLL, MC).
constexpr int kDst[6] = {ARG_REG, ARG_PS, ARG_WS, ARG_FB, ARG_PLL, ARG_MC};

void dispatch(Exec *ctx, int *ptr, int op) {
    if (op >= 1 && op <= 54) {
        const int group = (op - 1) / 6, arg = kDst[(op - 1) % 6];
        switch (group) {
        case 0: atom_op_move(ctx, ptr, arg); return;
        case 1: atom_op_alu(ctx, ptr, arg, Alu::And); return;
        case 2: atom_op_alu(ctx, ptr, arg, Alu::Or); return;
        case 3: atom_op_shift(ctx, ptr, arg, true); return;
        case 4: atom_op_shift(ctx, ptr, arg, false); return;
        case 5: atom_op_mul(ctx, ptr, arg); return;
        case 6: atom_op_div(ctx, ptr, arg); return;
        case 7: atom_op_alu(ctx, ptr, arg, Alu::Add); return;
        case 8: atom_op_alu(ctx, ptr, arg, Alu::Sub); return;
        }
    }
    switch (op) {
    case 55: atom_op_setport(ctx, ptr, PORT_ATI); return;
    case 56: atom_op_setport(ctx, ptr, PORT_PCI); return;
    case 57: atom_op_setport(ctx, ptr, PORT_SYSIO); return;
    case 58: atom_op_setregblock(ctx, ptr, 0); return;
    case 59: atom_op_setfbbase(ctx, ptr, 0); return;
    }
    if (op >= 60 && op <= 65) return atom_op_compare(ctx, ptr, kDst[op - 60]);
    if (op == 66) return atom_op_switch(ctx, ptr, 0);
    if (op >= 67 && op <= 73) {
        constexpr int cond[7] = {COND_ALWAYS, COND_EQUAL, COND_BELOW, COND_ABOVE,
                                 COND_BELOWOREQUAL, COND_ABOVEOREQUAL, COND_NOTEQUAL};
        return atom_op_jump(ctx, ptr, cond[op - 67]);
    }
    if (op >= 74 && op <= 79) return atom_op_test(ctx, ptr, kDst[op - 74]);
    switch (op) {
    case 80: atom_op_delay(ctx, ptr, UNIT_MILLISEC); return;
    case 81: atom_op_delay(ctx, ptr, UNIT_MICROSEC); return;
    case 82: atom_op_calltable(ctx, ptr, 0); return;
    case 83: problem(ctx->ctx, "unimplemented REPEAT at", uint32_t(*ptr - 1)); return;
    }
    if (op >= 84 && op <= 89) return atom_op_clear(ctx, ptr, kDst[op - 84]);
    switch (op) {
    case 90: return;           // NOP
    case kOpEot: return;       // functionally a NOP
    }
    if (op >= 92 && op <= 97) return atom_op_mask(ctx, ptr, kDst[op - 92]);
    switch (op) {
    case 98: (*ptr)++; return; // POST_CARD: output byte ignored
    case 99: problem(ctx->ctx, "BIOS beeped at", uint32_t(*ptr - 1)); return;
    case 100: problem(ctx->ctx, "unimplemented SAVE_REG at", uint32_t(*ptr - 1)); return;
    case 101: problem(ctx->ctx, "unimplemented RESTORE_REG at", uint32_t(*ptr - 1)); return;
    case 102: atom_op_setdatablock(ctx, ptr, 0); return;
    }
    if (op >= 103 && op <= 108) return atom_op_alu(ctx, ptr, kDst[op - 103], Alu::Xor);
    if (op >= 109 && op <= 114) return atom_op_shl_shr(ctx, ptr, kDst[op - 109], true);
    if (op >= 115 && op <= 120) return atom_op_shl_shr(ctx, ptr, kDst[op - 115], false);
    switch (op) {
    case 121: (*ptr)++; return; // DEBUG: output byte ignored
    case 122: atom_op_processds(ctx, ptr, 0); return;
    case 123: atom_op_mul32(ctx, ptr, ARG_PS); return;
    case 124: atom_op_mul32(ctx, ptr, ARG_WS); return;
    case 125: atom_op_div32(ctx, ptr, ARG_PS); return;
    case 126: atom_op_div32(ctx, ptr, ARG_WS); return;
    }
}

int execute_locked(Context *ctx, int index, uint32_t *params, int params_size) {
    if (index < 0 || index > 0xFF) return -1;
    const int base = CU16(ctx->cmd_table + 4 + 2 * index);
    if (!base) return -1;
    if (ctx->depth >= kMaxDepth) {
        problem(ctx, "command tables nested too deeply at table", uint32_t(index));
        return -1;
    }
    const int len = CU16(base + kCtSizePtr);
    const int ws = CU8(base + kCtWsPtr);
    const int ps = CU8(base + kCtPsPtr) & kCtPsMask;
    int ptr = base + kCtCodePtr;

    klog("[pectin:atom] depth %u table 0x%02x @0x%04x len %d ws %d ps %d\n", ctx->depth, index, base, len, ws, ps);
    ++ctx->tables;

    Exec ectx;
    ectx.ctx = ctx;
    ectx.ps_shift = ps / 4;
    ectx.start = uint16_t(base);
    ectx.ps = params;
    ectx.ps_size = params_size;
    ectx.abort = false;
    ectx.last_jump = 0;
    ectx.last_jump_usec = 0;
    ectx.ws = nullptr;
    ectx.ws_size = 0;
    if (ws) {
        ectx.ws = static_cast<uint32_t *>(kpi_IOMallocData(4u * ws));
        if (!ectx.ws) return -1;
        mem_zero(ectx.ws, 4u * ws);
        ectx.ws_size = ws;
    }

    int ret = 0;
    ++ctx->depth;
    for (;;) {
        const int op = CU8(ptr++);
        if (ectx.abort) {
            klog("[pectin:atom] stuck executing table 0x%02x @0x%04x (len %d, WS %d, PS %d) at 0x%04x\n", index, base,
                 len, ws, ps, ptr - 1);
            ret = -1;
            break;
        }
        if (op <= 0 || op >= kOpCnt) {
            if (op) problem(ctx, "invalid opcode at", uint32_t(ptr - 1));
            break;
        }
        dispatch(&ectx, &ptr, op);
        if (op == kOpEot) break;
    }
    --ctx->depth;
    if (ectx.ws) kpi_IOFreeData(ectx.ws, 4u * ws);
    return ret;
}

bool same(const Context *ctx, uint32_t at, const char *text) {
    for (uint32_t i = 0; text[i]; ++i)
        if (CU8(at + i) != uint8_t(text[i])) return false;
    return true;
}

void index_iio(Context *ctx, uint32_t base) {
    ctx->iio = static_cast<uint16_t *>(kpi_IOMallocData(2 * 256));
    if (!ctx->iio) return;
    mem_zero(ctx->iio, 2 * 256);
    while (CU8(base) == IIO_START) {
        ctx->iio[CU8(base + 1)] = uint16_t(base + 2);
        base += 2;
        while (CU8(base) != IIO_END) {
            const uint8_t op = CU8(base);
            if (op >= sizeof atom_iio_len || base >= ctx->bios_size) return;
            base += atom_iio_len[op];
        }
        base += 3;
    }
}

// amdgpu_atombios_allocate_fb_scratch(): VRAM_UsageByFirmware sizes the
// scratch area that FB operands address, 20 KiB when the table is absent.
void allocate_scratch(Context *ctx) {
    const uint32_t table = CU16(ctx->data_table + 4 + 2 * kDataVramUsage);
    uint32_t bytes = table ? uint32_t(CU16(table + 4 + 4)) * 1024u : 0;
    if (!bytes) bytes = kScratchDefault;
    if (bytes > kScratchMax) bytes = kScratchMax;
    ctx->scratch = static_cast<uint32_t *>(kpi_IOMallocData(bytes));
    if (!ctx->scratch) return;
    mem_zero(ctx->scratch, bytes);
    ctx->scratch_size_bytes = bytes;
}

} // namespace

Context *parse(const Card &card, const uint8_t *bios, uint32_t size) noexcept {
    auto *ctx = static_cast<Context *>(kpi_IOMallocData(sizeof(Context)));
    if (!ctx) return nullptr;
    mem_zero(ctx, sizeof(Context));
    ctx->card = card;
    ctx->bios = bios;
    ctx->bios_size = size;
    const char *failure = nullptr;
    const uint32_t base = CU16(kRomTablePtr);
    if (CU16(0) != kBiosMagic)
        failure = "invalid BIOS magic";
    else if (!same(ctx, kAtiMagicPtr, kAtiMagic))
        failure = "invalid ATI magic";
    else if (!same(ctx, base + kRomMagicPtr, "ATOM"))
        failure = "invalid ATOM magic";
    if (failure) {
        klog("[pectin:atom] %s\n", failure);
        kpi_IOFreeData(ctx, sizeof(Context));
        return nullptr;
    }
    ctx->cmd_table = CU16(base + kRomCmdPtr);
    ctx->data_table = CU16(base + kRomDataPtr);
    index_iio(ctx, CU16(ctx->data_table + kDataIioPtr) + 4);
    allocate_scratch(ctx);
    if (!ctx->iio || !ctx->scratch) {
        destroy(ctx);
        return nullptr;
    }
    return ctx;
}

void destroy(Context *ctx) noexcept {
    if (!ctx) return;
    if (ctx->iio) kpi_IOFreeData(ctx->iio, 2 * 256);
    if (ctx->scratch) kpi_IOFreeData(ctx->scratch, ctx->scratch_size_bytes);
    kpi_IOFreeData(ctx, sizeof(Context));
}

int execute_table(Context *ctx, int index, uint32_t *params, int params_size) noexcept {
    ctx->data_block = 0;
    ctx->reg_block = 0;
    ctx->fb_base = 0;
    ctx->io_mode = IO_MM;
    ctx->divmul[0] = 0;
    ctx->divmul[1] = 0;
    ctx->depth = 0;
    ctx->tables = 0;
    ctx->errors = 0;
    return execute_locked(ctx, index, params, params_size);
}

void default_clocks(const Context *ctx, uint32_t *sclk, uint32_t *mclk) noexcept {
    const uint32_t hwi = CU16(ctx->data_table + kDataFwiPtr);
    *sclk = hwi ? CU32(hwi + kFwiDefSclkPtr) : 0;
    *mclk = hwi ? CU32(hwi + kFwiDefMclkPtr) : 0;
}

int asic_init(Context *ctx) noexcept {
    uint32_t ps[16];
    mem_zero(ps, sizeof ps);
    default_clocks(ctx, &ps[0], &ps[1]);
    if (!ps[0] || !ps[1]) return 1;
    if (!CU16(ctx->cmd_table + 4 + 2 * kCmdInit)) return 1;
    return execute_table(ctx, kCmdInit, ps, 16);
}

bool command_revision(const Context *ctx, int index, uint8_t *frev, uint8_t *crev) noexcept {
    const uint32_t at = CU16(ctx->cmd_table + 4 + 2 * index);
    if (!at) return false;
    *frev = CU8(at + 2);
    *crev = CU8(at + 3);
    return true;
}

bool data_table(const Context *ctx, int index, uint16_t *offset, uint16_t *size, uint8_t *frev,
                uint8_t *crev) noexcept {
    const uint16_t at = CU16(ctx->data_table + 4 + 2 * index);
    if (!at) return false;
    *offset = at;
    if (size) *size = CU16(at);
    if (frev) *frev = CU8(at + 2u);
    if (crev) *crev = CU8(at + 3u);
    return true;
}

const uint8_t *scratch(const Context *ctx, uint32_t *bytes) noexcept {
    *bytes = ctx->scratch_size_bytes;
    return reinterpret_cast<const uint8_t *>(ctx->scratch);
}

unsigned tables_run(const Context *ctx) noexcept { return ctx->tables; }
unsigned errors(const Context *ctx) noexcept { return ctx->errors; }

} // namespace pectin::pci::atom
