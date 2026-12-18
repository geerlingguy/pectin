#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <errno.h>
#include <limits.h>
typedef uint8_t __u8; typedef uint16_t __u16; typedef uint32_t __u32; typedef uint64_t __u64; typedef int32_t __s32;
typedef uint8_t u8; typedef uint16_t u16; typedef uint32_t u32; typedef uint64_t u64;
typedef int8_t s8; typedef int16_t s16; typedef int32_t s32; typedef int64_t s64;
typedef uint16_t __le16; typedef uint32_t __le32; typedef uint64_t __le64;
typedef uint16_t __be16; typedef uint32_t __be32;
#define IS_ENABLED(x) 0
#define __iomem
#define __user
#define __packed __attribute__((packed))
#define __maybe_unused __attribute__((unused))
#define fallthrough __attribute__((fallthrough))
#define BIT(n) (1UL << (n))
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define min(a,b) ((a) < (b) ? (a) : (b))
#define max(a,b) ((a) > (b) ? (a) : (b))
#define min_t(t,a,b) ((t)(a) < (t)(b) ? (t)(a) : (t)(b))
#define max_t(t,a,b) ((t)(a) > (t)(b) ? (t)(a) : (t)(b))
#define clamp(v,lo,hi) min(max(v,lo),hi)
#define abs(x) ((x) < 0 ? -(x) : (x))
#define DIV_ROUND_UP(n,d) (((n) + (d) - 1) / (d))
#define unlikely(x) (x)
#define likely(x) (x)
#define WARN_ON(x) (x)
#define WARN_ON_ONCE(x) (x)
#define le16_to_cpu(x) (x)
#define le32_to_cpu(x) (x)
#define cpu_to_le16(x) (x)
#define cpu_to_le32(x) (x)
#define be16_to_cpu(x) __builtin_bswap16(x)
#define be32_to_cpu(x) __builtin_bswap32(x)
#define cpu_to_be16(x) __builtin_bswap16(x)
#define cpu_to_be32(x) __builtin_bswap32(x)
#define pr_info(...) printf(__VA_ARGS__)
#define pr_err(...) printf(__VA_ARGS__)
#define pr_warn(...) printf(__VA_ARGS__)
#define pr_debug(...) do {} while (0)
#define dev_err(d, ...) printf(__VA_ARGS__)
#define dev_info(d, ...) printf(__VA_ARGS__)
#define dev_warn(d, ...) printf(__VA_ARGS__)
#define dev_dbg(d, ...) do {} while (0)
#define GFP_KERNEL 0
#define kzalloc(s, f) calloc(1, (s))
#define kmalloc(s, f) malloc(s)
#define kcalloc(n, s, f) calloc((n), (s))
#define kzalloc_obj(t) ((t *)calloc(1, sizeof(t)))
#define kzalloc_flex(t, m, n) ((t *)calloc(1, sizeof(t) + (n) * sizeof(((t *)0)->m[0])))
#define kmemdup(p, s, f) ({ void *__d = malloc(s); if (__d) memcpy(__d, (p), (s)); __d; })
#define kfree(p) free((void *)(p))
#define struct_size(p, m, n) (sizeof(*(p)) + (n) * sizeof((p)->m[0]))
#define flex_array_size(p, m, n) ((n) * sizeof((p)->m[0]))
void pm_udelay(unsigned us);
#define udelay(x) pm_udelay(x)
#define mdelay(x) pm_udelay((x) * 1000)
#define msleep(x) pm_udelay((x) * 1000)
#define usleep_range(a, b) pm_udelay(a)
#define do_div(n, base) ({ uint32_t __b = (base); uint32_t __r = (uint32_t)((n) % __b); (n) = (n) / __b; __r; })
static inline uint64_t div_u64(uint64_t a, uint32_t b) { return a / b; }
static inline int64_t div64_s64(int64_t a, int64_t b) { return a / b; }
static inline uint64_t div64_u64(uint64_t a, uint64_t b) { return a / b; }
#define EXPORT_SYMBOL(x)
#define MODULE_FIRMWARE(x)
#define mutex_lock(x) do {} while (0)
#define mutex_unlock(x) do {} while (0)
struct mutex { int dummy; };
struct seq_file;
struct device;
struct work_struct { int dummy; };
struct list_head { struct list_head *next, *prev; };
typedef int irqreturn_t;
struct kref { int refcount; };
struct delayed_work { int dummy; };
#define offset_in_page(p) ((unsigned long)(p) & 4095)
#define pr_warn_ratelimited(...) printf(__VA_ARGS__)
#ifndef EINVAL
#include <errno.h>
#endif
#define __counted_by(x)
#define __counted_by_le(x)
#ifndef EINVAL
#define EINVAL 22
#endif
#ifndef ENOMEM
#define ENOMEM 12
#endif
#ifndef ENODEV
#define ENODEV 19
#endif
#ifndef EOPNOTSUPP
#define EOPNOTSUPP 95
#endif
#ifndef ETIME
#define ETIME 62
#endif
#ifndef EBUSY
#define EBUSY 16
#endif
#ifndef ERANGE
#define ERANGE 34
#endif
#ifndef ENOENT
#define ENOENT 2
#endif
#define swap(a, b) do { __typeof__(a) __t = (a); (a) = (b); (b) = __t; } while (0)
static inline int pm_fls(unsigned x) { return x ? 32 - __builtin_clz(x) : 0; }
#define fls(x) pm_fls(x) /* macOS libc has its own fls(int) */
static inline int sysfs_emit_at(char *buf, int at, const char *fmt, ...) { return 0; }
#define upper_32_bits(n) ((uint32_t)(((uint64_t)(n)) >> 32))
#define lower_32_bits(n) ((uint32_t)(n))
#define memcpy_toio(d, s, n) memcpy((d), (s), (n))
#define dev_emerg(d, ...) printf(__VA_ARGS__)
#define msecs_to_jiffies(x) (x)
static inline bool schedule_delayed_work(struct delayed_work *w, unsigned long d) { return false; }
static inline void orderly_poweroff(bool f) {}
