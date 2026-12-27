// Runs unaligned atomics and FCMLA at EL0 of an emulated Cortex-A76. This file and emulation_entry.S stand in for
// XNU's exception entry, vm_fault and copyin. From Project Malum (Cam396).
#include "complex_float.h"
void before_swap(void);
#define BEFORE_SWAP before_swap
#include "unaligned.c"

int pectin_arm64e_el1_shim(arm_saved_state64_t *ss, uint32_t esr);

#define PAGE 4096ULL
#define USER 0x10000000ULL  // page n of the program is at USER + n * PAGE
#define SVC 0xd4000001u
enum { Code, Data, Next, ReadOnlyData, CodeEnd, Pages = 8, Cpus = 4 };  // ReadOnlyData is the memory of Data again
enum rights { NoAccess, ReadWrite, ReadOnly, Uncached };
enum on_fault { Refuse, PageIn, CopyOnWrite };
enum outcome { Done, Segv, Bus, Ill, Broken };

struct context {
    arm_saved_state64_t ss;
    uint8_t gap[0x130 - sizeof(arm_saved_state64_t)];
    uint64_t neon_flavor, neon_gap, v[32][2];
    uint32_t fpsr, fpcr;
    uint64_t end;
};
_Static_assert(offsetof(struct context, v) == 0x140 && sizeof(struct context) == 0x350, "arm_context_t");

struct thread {  // TPIDR_EL1
    uint64_t resume_sp, outcome, far, passed_on, wait_for_page, gap[31];
    uint64_t translated, gap2[41], bound, gap3[8];
};
_Static_assert(offsetof(struct thread, translated) == THREAD_TRANSLATED_OFF, "translated flag");
_Static_assert(offsetof(struct thread, bound) == 0x270, "bound processor");

uint64_t *volatile pectin_kept_sites;
static struct thread threads[Cpus];
static uint8_t memory[Pages][PAGE] __attribute__((aligned(4096))), copy[PAGE] __attribute__((aligned(4096)));
static uint64_t l0[512] __attribute__((aligned(4096))), l1[512] __attribute__((aligned(4096)));
static uint64_t l2[512] __attribute__((aligned(4096))), l3[512] __attribute__((aligned(4096)));
static enum on_fault on_fault[Pages];
static unsigned failures, faults_inside;

void run_user(struct context *context);
__attribute__((noreturn)) void leave_user(uint64_t sp);
void other_start(void);
extern const uint8_t user_access_start[], user_access_end[], recovery[];
extern const uint32_t programs[], byte_adder[], store_loop[], load_loop[], programs_end[];

void *memset(void *to, int value, unsigned long size) {
    for (unsigned long i = 0; i < size; ++i) ((volatile uint8_t *)to)[i] = (uint8_t)value;
    return to;
}
void *memcpy(void *to, const void *from, unsigned long size) {
    for (unsigned long i = 0; i < size; ++i) ((volatile uint8_t *)to)[i] = ((const uint8_t *)from)[i];
    return to;
}
static int same(const void *a, const void *b, unsigned long size) {
    for (unsigned long i = 0; i < size; ++i)
        if (((const volatile uint8_t *)a)[i] != ((const uint8_t *)b)[i]) return 0;
    return 1;
}
static void print(const char *text) {
    while (*text) *(volatile uint32_t *)0x09000000 = (uint8_t)*text++;
}
static void check(int passed, const char *what) {
    if (passed || failures++ >= 1) return;  // run.py reads one line
    print("FAIL ");
    print(what);
    print("\n");
}
static struct thread *self(void) { return (struct thread *)current_thread(); }

static uint64_t next(void) {
    static uint64_t state = 0x2545f4914f6cdd1dULL;
    state ^= state << 13;
    state ^= state >> 7;
    state ^= state << 17;
    return state;
}

// 4 KiB pages. The UART and this program belong to EL1 alone.
static void map(uint32_t page, const void *at, enum rights rights) {
    uint64_t entry = (uintptr_t)at | 0x743;  // access flag, inner shareable, EL0, page
    if (rights == NoAccess) entry = 0;
    if (rights == ReadOnly) entry |= 1u << 7;
    if (rights == Uncached) entry |= 2u << 2;
    *(volatile uint64_t *)&l3[page] = 0;
    __asm__ volatile("dsb ishst\ntlbi vaae1is, %0\ndsb ish\nisb" :: "r"((USER + page * PAGE) >> 12) : "memory");
    *(volatile uint64_t *)&l3[page] = entry;
    __asm__ volatile("dsb ishst\nisb" ::: "memory");
}
void build_tables(void) {
    l0[0] = (uintptr_t)l1 | 3;
    l1[0] = (uintptr_t)l2 | 3;
    l1[1] = 0x40000000 | 0x701 | 1ULL << 54;
    l2[0x09000000 >> 21] = 0x09000000 | 0x405 | 3ULL << 53;
    l2[USER >> 21] = (uintptr_t)l3 | 3;
}
void mmu_on(void) {
    // Memory types: write-back, device, uncached. 48-bit addresses in TTBR0 only, with the top byte ignored.
    __asm__ volatile("msr mair_el1, %0\nmsr tcr_el1, %1\nmsr ttbr0_el1, %2\nisb\ntlbi vmalle1\ndsb nsh\nisb\n"
                     "mrs x9, sctlr_el1\norr x9, x9, %3\nbic x9, x9, #(1 << 23)\nmsr sctlr_el1, x9\nisb\nmsr pan, #1"
                     :: "r"(0x4400ffULL), "r"(5ULL << 32 | 1ULL << 37 | 1ULL << 23 | 0x3510), "r"(l0), "r"(0x1005ULL)
                     : "x9", "memory");
}

// XNU's part.
uint64_t xnu_phystokv(uint64_t pa) { return pa; }
const volatile uint64_t gphys_base = 0, real_phys_size = UINT64_MAX;
int xnu_copyin(uint64_t user, void *kernel, uint64_t bytes) {
    const uint64_t par = at_el0(user, 0);
    if (par & 1) return 14;
    memcpy(kernel, (const void *)((par & 0xfffffffff000) | (user & 4095)), bytes);
    return 0;
}
__attribute__((noreturn)) static void end_run(enum outcome outcome, uint64_t far) {
    self()->outcome = outcome;
    self()->far = far;
    leave_user(self()->resume_sp);
}
// Returns 1 if the access can be repeated.
static int vm_fault(uint64_t far, int write) {
    const uint64_t page = (far - USER) / PAGE;
    if (far < USER || page >= Pages) return 0;
    if (self()->wait_for_page) {  // take_page_away() brings it back
        while (at_el0(far, write) & 1) __asm__ volatile("yield");
        return 1;
    }
    if (on_fault[page] == PageIn) {
        map((uint32_t)page, memory[page], ReadWrite);
    } else if (on_fault[page] == CopyOnWrite && write) {
        memcpy(copy, memory[page], PAGE);
        map((uint32_t)page, copy, ReadWrite);
    } else {
        return 0;
    }
    on_fault[page] = Refuse;
    return 1;
}
void xnu_user_abort(arm_saved_state64_t *ss, uint64_t esr, uint64_t address, uint32_t status, uint32_t protection) {
    (void)ss;
    if (esr >> 26 != 0x24 || (esr & 63) != status || protection != (esr >> 6 & 1 ? 3 : 1)) end_run(Broken, 1);
    if (!vm_fault(address, protection == 3)) end_run(Segv, address);
}
int xnu_alignment_fault(arm_saved_state64_t *ss, int *result) {
    (void)ss;
    (void)result;
    self()->passed_on++;
    return -1;
}

void user_exception(arm_saved_state64_t *ss) {
    uint64_t esr, far, pan;
    __asm__ volatile("mrs %0, esr_el1\nmrs %1, far_el1" : "=r"(esr), "=r"(far));
    if (esr >> 26 == 0x15) end_run(Done, 0);  // SVC
    if (esr >> 26 == 0) {
        const int result = pectin_arm64e_el1_shim(ss, (uint32_t)esr);
        if (result == SHIM_HANDLED) return;
        if (result != SHIM_DATA_ABORT) end_run(Ill, ss->pc);
        esr = ss->esr;
        far = ss->far;
    }
    if (esr >> 26 != 0x24) end_run(Broken, 2);
    if ((esr & 63) != ALIGNMENT_FAULT) {
        xnu_user_abort(ss, esr, far, esr & 63, esr >> 6 & 1 ? 3 : 1);
        return;
    }
    int unused = 0;
    const int result = platform_alignment_fault(ss, &unused);
    __asm__ volatile("mrs %0, pan" : "=r"(pan));
    if (!pan) end_run(Broken, 3);
    if (result) end_run(Bus, far);
}

// Like handle_kernel_abort: vm_fault first, then the table.
struct registers { uint64_t x[31], elr; };
void kernel_exception(struct registers *registers) {
    uint64_t esr, far;
    __asm__ volatile("mrs %0, esr_el1\nmrs %1, far_el1" : "=r"(esr), "=r"(far));
    const uint32_t status = esr & 63;
    if (esr >> 26 != 0x25 || registers->elr < (uintptr_t)user_access_start ||
        registers->elr >= (uintptr_t)user_access_end) {
        check(0, "exception at EL1");
        for (;;) __asm__ volatile("wfe");
    }
    __atomic_fetch_add(&faults_inside, 1, __ATOMIC_RELAXED);
    if (status >= 4 && status < 16 && vm_fault(far, esr >> 6 & 1)) return;
    registers->x[0] = 14;
    registers->elr = (uintptr_t)recovery;
}

static enum outcome run(struct context *context) {
    run_user(context);
    return (enum outcome)self()->outcome;
}
static void set_code(uint32_t page, uint32_t at, const uint32_t *words, uint32_t count) {
    memcpy(memory[page] + at, words, count * 4);
    __asm__ volatile("dsb ish\nic ialluis\ndsb ish\nisb" ::: "memory");
}
static void random_context(struct context *context) {
    memset(context, 0, sizeof *context);
    context->ss.flavor = ARM_SAVED_STATE64;
    for (unsigned r = 0; r < 31; ++r) context->ss.x[r] = next();
    context->ss.sp = USER + Next * PAGE;
    context->ss.cpsr = (uint32_t)(next() & 15) << 28;
    context->ss.pc = USER;
}
static void reset_pages(enum rights rights, enum on_fault action) {
    for (uint32_t page = Data; page < Pages; ++page) {
        on_fault[page] = page == Data ? action : Refuse;
        map(page, memory[page], page == Data ? rights : ReadWrite);
    }
    map(ReadOnlyData, memory[Data], ReadOnly);
}

// before_swap() changes the page once.
static enum rights race_rights;
static enum on_fault race_action;
static int race_armed;
void before_swap(void) {
    if (!race_armed) return;
    race_armed = 0;
    on_fault[Data] = race_action;
    map(Data, memory[Data], race_rights);
}

// Every form of every instruction. aligned is one the A76 has that does the same on aligned memory.
#define RN 5u
#define RS 6u
#define RT 7u
struct form { uint32_t word, aligned, width, stores; };
enum { Forms = 138 };
static struct form forms[Forms];
static unsigned form_count;

static void add_form(uint32_t word, uint32_t aligned, uint32_t stores) {
    for (uint32_t size = 1; size < 4; ++size) {
        if ((word & 0x3f800000) == 0x19800000 && size + (word >> 22 & 3) >= 5) continue;  // no such LDAPURS
        const uint32_t common = size << 30 | RN << 5 | RT;
        if (form_count == Forms) {
            check(0, "number of forms");
            return;
        }
        forms[form_count++] = (struct form){word | common, aligned | common, 1u << size, stores};
    }
}
static void list_forms(void) {
    for (uint32_t order = 0; order < 4; ++order) {
        for (uint32_t opc = 0; opc < 9; ++opc) {  // LDADD to LDUMIN, SWP
            const uint32_t word = 0x38200000 | order << 22 | RS << 16 | opc << 12;
            add_form(word, word, 1);
        }
        const uint32_t cas = 0x08a07c00 | (order & 1) << 22 | (order >> 1) << 15 | RS << 16;
        add_form(cas, cas, 1);
    }
    add_form(0x089ffc00, 0x089ffc00, 1);  // STLR
    add_form(0x08dffc00, 0x08dffc00, 0);  // LDAR
    add_form(0x38bfc000, 0x38bfc000, 0);  // LDAPR
    for (uint32_t opc = 0; opc < 4; ++opc)  // STLUR, LDAPUR and LDAPURS, compared with STUR and LDUR
        add_form(0x19000000 | opc << 22, 0x38000000 | opc << 22, !opc);
}
static int is_unscaled(const struct form *form) { return (form->word & 0x3f200c00) == 0x19000000; }

// The result is what the CPU itself does with aligned memory, and no other byte changes.
static void check_form(const struct form *form, uint32_t at, uint32_t round) {
    static struct context got, want;
    static uint8_t expected[32];
    uint8_t *const bytes = &memory[Data][PAGE - 32];
    const uint64_t address = USER + Data * PAGE + PAGE - 32 + at, reference = USER + Next * PAGE + 64;
    const uint32_t aligned = at % form->width == 0, across = !aligned && (at & 15) + form->width > 16;
    const int32_t offset = is_unscaled(form) ? (int32_t)(next() % 512) - 256 : 0;
    const uint32_t registers = round % 8 == 7 ? 31 : 0;  // the zero register
    const uint32_t code[2] = {form->word | ((uint32_t)offset & 511) << 12 | registers, SVC};
    const uint32_t code_aligned[2] = {form->aligned | registers, SVC};

    random_context(&got);
    uint64_t old = next();
    if (round % 3 == 0) old |= 1ULL << (8 * form->width - 1);
    if (round % 4 == 0) got.ss.x[RS] = old;  // so that compare-and-swap stores
    if (round % 5 == 0) got.ss.x[RS] = old + 1;
    want = got;
    for (unsigned i = 0; i < 32; ++i) expected[i] = (uint8_t)next();
    memcpy(expected + at, &old, form->width);
    memcpy(bytes, expected, 32);

    memcpy(memory[Next] + 64, &old, 8);
    set_code(Code, 0, code_aligned, 2);
    want.ss.x[RN] = reference;
    check(run(&want) == Done, "aligned access");
    if (!across) memcpy(expected + at, memory[Next] + 64, form->width);

    set_code(Code, 0, code, 2);
    const uint64_t tag = round & 1 ? next() << 56 : 0;
    got.ss.x[RN] = want.ss.x[RN] = (address - (uint64_t)(int64_t)offset) | tag;
    self()->passed_on = 0;
    const enum outcome outcome = run(&got);
    if (across && is_unscaled(form)) return;  // byte by byte
    if (across) {
        check(outcome == Bus && self()->passed_on == 1 && got.ss.pc == USER, "access across 16 bytes");
    } else {
        check(outcome == Done && !self()->passed_on, "unaligned access");
        check(got.ss.pc == want.ss.pc && got.ss.cpsr == want.ss.cpsr && same(got.ss.x, want.ss.x, sizeof got.ss.x),
              "registers");
    }
    check(same(bytes, expected, 32), "memory");
}

// One access to Data, which holds 0x11 in every byte, that stores something else unless it is a load.
static enum outcome access_data(const struct form *form, uint64_t address, struct context *context) {
    const uint32_t code[2] = {form->word, SVC};
    set_code(Code, 0, code, 2);
    random_context(context);
    context->ss.x[RN] = address;
    context->ss.x[RS] = 0x1111111111111111;
    context->ss.x[RT] = 0x2222222222222222;
    memset(memory[Data], 0x11, 64);
    self()->passed_on = 0;
    return run(context);
}
static int changed(const uint8_t *bytes) {
    int result = 0;
    for (unsigned i = 0; i < 64; ++i) result |= bytes[i] != 0x11;
    return result;
}
static int stores_same_value(const struct form *form) {  // LDSET, the maxima and minima, and SWP
    return ((form->word & 0x3f208c00) == 0x38200000 && (form->word >> 12 & 7) >= 3) ||
           (form->word & 0x3f20fc00) == 0x38208000;
}

static void check_pages(const struct form *form, uint32_t at) {
    static struct context context;
    const uint64_t address = USER + Data * PAGE + at;
    const int stores = (int)form->stores, visible = stores && !stores_same_value(form);

    reset_pages(NoAccess, Refuse);
    check(access_data(form, address, &context) == Segv && self()->far == address && context.ss.pc == USER &&
          !changed(memory[Data]), "missing page");
    reset_pages(NoAccess, PageIn);
    check(access_data(form, address, &context) == Done && changed(memory[Data]) == visible, "page brought in");
    reset_pages(ReadOnly, Refuse);
    check(access_data(form, address, &context) == (stores ? Segv : Done) && !changed(memory[Data]), "read-only page");
    reset_pages(ReadOnly, CopyOnWrite);
    memset(copy, 0x11, 64);
    check(access_data(form, address, &context) == Done && !changed(memory[Data]) && changed(copy) == visible,
          "copy-on-write");
    reset_pages(Uncached, Refuse);
    check(access_data(form, address, &context) == Bus && self()->passed_on == 1 && !changed(memory[Data]),
          "uncached page");

    // Another thread changes the page after the check and before the store. A load inside 8 bytes has none.
    const int swaps = stores || (at & 7) + form->width > 8;
    static const struct { enum rights rights; enum on_fault action; } races[] = {
        {NoAccess, Refuse}, {ReadOnly, Refuse}, {ReadOnly, CopyOnWrite}};
    for (unsigned i = 0; i < 3; ++i) {
        reset_pages(ReadWrite, Refuse);
        race_rights = races[i].rights;
        race_action = races[i].action;
        race_armed = 1;
        memset(copy, 0x11, 64);
        const enum outcome outcome = access_data(form, address, &context);
        const int refused = i == 0 ? swaps : i == 1 ? stores : 0;
        check(outcome == (refused ? Segv : Done) && race_armed == !swaps && !changed(memory[Data]),
              "page changed before the store");
        check(i != 2 || changed(copy) == visible, "copy-on-write before the store");
    }
    race_armed = 0;
}

// Goes to XNU untouched.
static void check_passed_on(void) {
    static struct context context;
    static uint64_t secret[4] __attribute__((aligned(32)));
    static const uint32_t others[] = {
        0x885ffc00 | RN << 5 | RT, 0x885f7c00 | RN << 5 | RT,  // LDAXR, LDXR
        0x8800fc00 | RS << 16 | RN << 5 | RT,                  // STLXR
        0x48207c00 | RS << 16 | RN << 5 | 8,                   // CASP
    };
    static const uint64_t kernel[] = {0xfffffe0008d80001, 0x0080000000000001, 0x0000800000000001,
                                      0xff80000000000001, 0x00007fffffffffff};
    int unused = 0;
    reset_pages(ReadWrite, Refuse);
    for (unsigned i = 0; i < sizeof others / sizeof *others; ++i) {
        set_code(Code, 0, &others[i], 1);
        random_context(&context);
        context.ss.x[RN] = USER + Data * PAGE + 1;
        self()->passed_on = 0;
        check(platform_alignment_fault(&context.ss, &unused) == -1 && self()->passed_on == 1, "exclusive access");
    }
    for (unsigned i = 0; i < form_count; ++i) {
        const struct form *form = &forms[i];
        self()->translated = self()->bound = 1;
        const enum outcome outcome = access_data(form, USER + Data * PAGE + 1, &context);
        check(is_unscaled(form) ? outcome == Done : outcome == Bus && self()->passed_on == 1 && !changed(memory[Data]),
              "translated thread");
        self()->translated = self()->bound = 0;

        for (unsigned k = 0; k < sizeof kernel / sizeof *kernel; ++k) {
            random_context(&context);
            context.ss.x[RN] = kernel[k];
            self()->passed_on = 0;
            set_code(Code, 0, &form->word, 1);
            check(platform_alignment_fault(&context.ss, &unused) == -1 && self()->passed_on == 1, "kernel address");
        }
        // This program's own memory, which is mapped for EL1 only.
        memset(secret, 0x11, sizeof secret);
        check(access_data(form, (uintptr_t)secret + 1, &context) == Segv && secret[0] == 0x1111111111111111 &&
              secret[1] == secret[0] && context.ss.x[RT] == 0x2222222222222222, "memory of EL1");
    }
}

// What platform_kernel_fault does for a fault code and an entry of XNU's table, see xnu_kernel_fault.
static uint64_t kernel_fault(uint64_t code, uint64_t recover_entry) {
    register uint64_t x0 __asm__("x0");
    register uint64_t x3 __asm__("x3") = code;
    register uint64_t x27 __asm__("x27") = recover_entry;
    __asm__ volatile("bl platform_kernel_fault" : "=r"(x0) : "r"(x3), "r"(x27) : "x30", "cc");
    return x0;
}

// Several CPUs work on the same bytes.
enum { Times = 8000 };
static struct { const uint32_t *program; uint64_t address; } jobs[Cpus];
static uint32_t phase, finished, workers;
static uint64_t errors[Cpus];

void other_cpu(uint64_t cpu) {
    static struct context contexts[Cpus];
    struct context *context = &contexts[cpu];
    __asm__ volatile("msr tpidr_el1, %0\nisb" :: "r"(&threads[cpu]));
    for (uint32_t seen = 0;; ++seen) {
        while (__atomic_load_n(&phase, __ATOMIC_ACQUIRE) == seen) __asm__ volatile("yield");
        if (!jobs[cpu].program) continue;
        memset(context, 0, sizeof *context);
        context->ss.flavor = ARM_SAVED_STATE64;
        context->ss.pc = USER + (uint64_t)(jobs[cpu].program - programs) * 4;
        context->ss.x[0] = jobs[cpu].address;
        context->ss.x[2] = Times;
        self()->wait_for_page = 1;
        errors[cpu] = run(context) == Done ? context->ss.x[7] : ~0ULL;
        self()->wait_for_page = 0;
        __atomic_fetch_add(&finished, 1, __ATOMIC_SEQ_CST);
    }
}
static int working(void) { return __atomic_load_n(&finished, __ATOMIC_ACQUIRE) != workers; }

// Nothing may be written while the program does not have the page.
static void take_page_away(void) {
    const volatile uint64_t *bytes = (const volatile uint64_t *)memory[Data];
    for (unsigned turn = 0; working(); ++turn) {
        map(Data, memory[Data], turn & 1 ? ReadOnly : NoAccess);
        const uint64_t a = bytes[0], b = bytes[1];
        for (unsigned i = 0; i < 50; ++i) __asm__ volatile("yield");
        check(bytes[0] == a && bytes[1] == b, "store to a page that was taken away");
        map(Data, memory[Data], ReadWrite);
        while (bytes[0] == a && bytes[1] == b && working()) __asm__ volatile("yield");
        for (uint64_t i = next() & 63; i; --i) __asm__ volatile("yield");
    }
}
static void run_jobs(int take_away) {
    memset(errors, 0, sizeof errors);
    __atomic_store_n(&finished, 0, __ATOMIC_SEQ_CST);
    workers = 0;
    for (unsigned cpu = 0; cpu < Cpus; ++cpu) workers += jobs[cpu].program != 0;
    __atomic_fetch_add(&phase, 1, __ATOMIC_SEQ_CST);
    if (take_away) take_page_away();
    while (working()) __asm__ volatile("yield");
    check(!errors[1] && !errors[2] && !errors[3], "torn value or stopped program");
}
static void check_threads(void) {
    const uint64_t data = USER + Data * PAGE, read_only = USER + ReadOnlyData * PAGE;
    set_code(Code, 0, programs, (uint32_t)(programs_end - programs));
    for (int take_away = 0; take_away < 2; ++take_away) {
        for (uint32_t at = 1; at < 8; at += 3) {
            // A neighbor uses the CPU's own LDADDB on the last of the 16 bytes.
            reset_pages(ReadWrite, Refuse);
            memset(memory[Data], 0, 64);
            for (unsigned cpu = 1; cpu < 3; ++cpu) jobs[cpu].program = programs, jobs[cpu].address = data + at;
            jobs[3].program = byte_adder;
            jobs[3].address = data + 15;
            run_jobs(take_away);
            uint64_t sum;
            memcpy(&sum, memory[Data] + at, 8);
            check((uint32_t)sum == 2 * Times, "lost addition");
            check(memory[Data][15] == (uint8_t)Times, "lost addition next to it");
        }
        for (uint32_t at = 1; at < 8; at += 2) {
            reset_pages(ReadWrite, Refuse);
            memset(memory[Data], 0, 64);
            jobs[1].program = store_loop;
            jobs[2].program = jobs[3].program = load_loop;
            jobs[1].address = jobs[2].address = data + at;
            jobs[3].address = read_only + at;
            run_jobs(take_away);
        }
    }
    check(faults_inside, "no page changed during an access");
}

// Runs of FCMLA, FCADD and FMLAL, also over the end of a page, give the same as one after the other.
static void check_complex(void) {
    static struct context got, want;
    map(CodeEnd + 1, memory[Pages - 1], ReadOnly);  // not next to it in physical memory
    static const uint32_t words[] = {0x6ec0c400, 0x6ec0cc00, 0x6e80e400, 0x2f401000, 0x4fb00000};
    for (unsigned round = 0; round < 2000; ++round) {
        uint32_t code[13];
        const uint32_t count = 1 + round % 12, at = round & 1 ? PAGE - 4 * (1 + round % 7) : 64;
        random_context(&got);
        for (unsigned i = 0; i < 64; ++i) got.v[i / 2][i & 1] = next();
        got.neon_flavor = 0x17;
        got.fpcr = (next() & 15) << 22;
        got.fpsr = next() & 0x9f;
        got.ss.pc = USER + CodeEnd * PAGE + at;
        want = got;
        for (unsigned i = 0; i < count; ++i) {
            // Few registers, so that results are used again.
            code[i] = words[next() % 5] | (next() & 7) << 16 | (next() & 7) << 5 | (next() & 7);
            struct float_operands operands;
            memcpy(operands.vd, want.v[code[i] & 31], 16);
            memcpy(operands.vn, want.v[code[i] >> 5 & 31], 16);
            memcpy(operands.vm, want.v[complex_vm(code[i])], 16);
            want.fpsr |= complex_float(code[i], &operands, want.fpcr) >> 8;
            memcpy(want.v[code[i] & 31], operands.vd, 16);
        }
        code[count] = SVC;
        want.ss.pc += 4 * (count + 1);
        const uint32_t space = (PAGE - at) / 4, first = count + 1 < space ? count + 1 : space;
        set_code(CodeEnd, at, code, first);
        set_code(Pages - 1, 0, code + first, count + 1 - first);
        // Where a run must not go on.
        for (unsigned i = 0; i < 13; ++i) memcpy(memory[CodeEnd + 1] + 4 * i, &words[0], 4);
        if (round % 4 == 3) {  // a debugger steps through it
            struct context step = got;
            step.ss.cpsr |= 1u << 21;
            const uint64_t pc = step.ss.pc;
            check(pectin_arm64e_el1_shim(&step.ss, 1u << 25) == SHIM_HANDLED && step.ss.pc == pc + 4, "single step");
        }
        check(run(&got) == Done && got.ss.pc == want.ss.pc && same(got.ss.x, want.ss.x, sizeof got.ss.x),
              "run of complex instructions");
        check(same(got.v, want.v, sizeof got.v) && got.fpsr == want.fpsr && got.fpcr == want.fpcr, "complex results");
    }
}

void test(void) {
    __asm__ volatile("msr tpidr_el1, %0\nisb" :: "r"(&threads[0]));
    map(Code, memory[Code], ReadOnly);
    reset_pages(ReadWrite, Refuse);
    list_forms();
    check(form_count == Forms, "number of forms");
    for (unsigned i = 0; i < form_count; ++i) {
        for (uint32_t at = 0; at < 32; ++at)
            for (uint32_t round = 0; round < 24; ++round) check_form(&forms[i], at, round);
    }
    for (unsigned i = 0; i < form_count; ++i) {
        check_pages(&forms[i], 1);
        check_pages(&forms[i], 7);
    }
    check_passed_on();
    check(kernel_fault(0x30, 1) == 1 && kernel_fault(7, 0) == 1 && kernel_fault(0x35, 1) == 2 &&
          kernel_fault(0x35, 0) == 3, "fault codes of the kernel");
    reset_pages(ReadWrite, Refuse);
    check_complex();
    for (uint64_t cpu = 1; cpu < Cpus; ++cpu) {
        register uint64_t x0 __asm__("x0") = 0xc4000003;  // PSCI CPU_ON
        register uint64_t x1 __asm__("x1") = cpu;
        register uint64_t x2 __asm__("x2") = (uintptr_t)other_start;
        register uint64_t x3 __asm__("x3") = cpu;
        __asm__ volatile("hvc #0" : "+r"(x0) : "r"(x1), "r"(x2), "r"(x3) : "memory");
        check(!x0, "CPU_ON");
    }
    check_threads();
    if (!failures) print("PASS unaligned atomics and runs of complex instructions\n");
}
