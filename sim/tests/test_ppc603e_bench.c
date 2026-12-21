// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
// test_ppc603e_bench.c -- PowerPC 603e bare-metal microbenchmarks and
// IEEE-754 / ALU corner compliance suite (MPC603EUM/AD, MPEFPC32B/AD, IEEE Std 754-1985)

#include <stdint.h>

extern uint32_t bench_lmw_stmw_loop(uint32_t *frame, uint32_t iters);
extern uint32_t asm_test_sraw_rot_corners(void);

#define UART_TX      (*(volatile uint8_t  *)0x80000388U)
#define TEST_CTRL    (*(volatile uint32_t *)0x7FFF0000U)
#define PERF_CYC_HI  (*(volatile uint32_t *)0x7FFF0010U)
#define PERF_CYC_LO  (*(volatile uint32_t *)0x7FFF0014U)
#define PERF_INS_HI  (*(volatile uint32_t *)0x7FFF0018U)
#define PERF_INS_LO  (*(volatile uint32_t *)0x7FFF001CU)
#define TRACE_CTL    (*(volatile uint32_t *)0x7FFF0020U)

// FPSCR bit masks (PowerPC MPEFPC32B/AD, Ch. 2.1.4)
#define FPSCR_FX      0x80000000U
#define FPSCR_VX      0x20000000U
#define FPSCR_OX      0x10000000U
#define FPSCR_UX      0x08000000U
#define FPSCR_ZX      0x04000000U
#define FPSCR_XX      0x02000000U
#define FPSCR_VXSNAN  0x01000000U
#define FPSCR_VXISI   0x00800000U
#define FPSCR_VXIDI   0x00400000U
#define FPSCR_VXZDZ   0x00200000U
#define FPSCR_VXIMZ   0x00100000U
#define FPSCR_VXVC    0x00080000U
#define FPSCR_VXSQRT  0x00000200U
#define FPSCR_VXCVI   0x00000100U

// Cacheable RAM layout (0x00040000 stack grows downward)
#define DHRY_RAM_BASE   0x00041000U
#define LMW_FRAME_BASE  0x00042000U
#define STREAM_SRC_BASE 0x00044000U
#define STREAM_DST_BASE 0x00045000U
#define FP_WORK_BASE    0x00046000U
#define FP_SCRATCH_BASE 0x00047000U

static inline void trace_pause(void) {
    TRACE_CTL = 1U;
    __asm__ volatile ("sync" ::: "memory");
}

static inline void trace_resume(void) {
    TRACE_CTL = 0U;
    __asm__ volatile ("sync" ::: "memory");
}

static inline uint64_t read_cycles(void) {
    uint32_t hi1, lo, hi2;
    do {
        hi1 = PERF_CYC_HI;
        lo  = PERF_CYC_LO;
        hi2 = PERF_CYC_HI;
    } while (hi1 != hi2);
    return ((uint64_t)hi1 << 32) | (uint64_t)lo;
}

static inline uint64_t read_insns(void) {
    uint32_t hi1, lo, hi2;
    do {
        hi1 = PERF_INS_HI;
        lo  = PERF_INS_LO;
        hi2 = PERF_INS_HI;
    } while (hi1 != hi2);
    return ((uint64_t)hi1 << 32) | (uint64_t)lo;
}

static void puts_uart(const char *s) {
    while (*s) {
        UART_TX = (uint8_t)(*s++);
    }
}

static void puthex32(uint32_t v) {
    static const char hex[] = "0123456789ABCDEF";
    for (int i = 28; i >= 0; i -= 4) {
        UART_TX = (uint8_t)hex[(v >> i) & 0xFU];
    }
}

static void puthex64(uint64_t v) {
    puthex32((uint32_t)(v >> 32));
    puthex32((uint32_t)(v & 0xFFFFFFFFULL));
}

// 64-bit unsigned division without libgcc (__udivdi3)
static uint64_t udiv64(uint64_t num, uint64_t den, uint64_t *rem_out) {
    uint64_t q = 0;
    uint64_t r = 0;
    if (den == 0) {
        if (rem_out) *rem_out = 0;
        return 0;
    }
    for (int i = 63; i >= 0; i--) {
        r = (r << 1) | ((num >> i) & 1ULL);
        if (r >= den) {
            r -= den;
            q |= (1ULL << i);
        }
    }
    if (rem_out) *rem_out = r;
    return q;
}

static void putu64_dec(uint64_t v) {
    char buf[24];
    int n = 0;
    if (v == 0) {
        UART_TX = '0';
        return;
    }
    while (v > 0) {
        uint64_t rem = 0;
        v = udiv64(v, 10ULL, &rem);
        buf[n++] = (char)('0' + (int)rem);
    }
    while (n > 0) {
        UART_TX = (uint8_t)buf[--n];
    }
}

static void fail(uint32_t code) {
    puts_uart("FAIL 0x");
    puthex32(code);
    puts_uart("\n");
    TEST_CTRL = code;
    while (1) {}
}

static void fail_u64(uint32_t code, uint64_t got, uint64_t exp) {
    puts_uart("FAIL 0x");
    puthex32(code);
    puts_uart(" got=0x");
    puthex64(got);
    puts_uart(" exp=0x");
    puthex64(exp);
    puts_uart("\n");
    TEST_CTRL = code;
    while (1) {}
}

static void report_kernel(const char *name, uint64_t cycles, uint64_t insns, uint32_t chk) {
    trace_pause();
    uint64_t cpi_x1000 = udiv64(cycles * 1000ULL + (insns >> 1), insns, 0);
    puts_uart("  [KERNEL ");
    puts_uart(name);
    puts_uart("] cycles=");
    putu64_dec(cycles);
    puts_uart(" insns=");
    putu64_dec(insns);
    puts_uart(" CPI_x1000=");
    putu64_dec(cpi_x1000);
    puts_uart(" chk=0x");
    puthex32(chk);
    puts_uart("\n");
    trace_resume();
}

// Kernel 1: Dhrystone-like integer ALU, struct, string, and branch loop
typedef struct DhryRec {
    struct DhryRec *ptr_comp;
    int32_t         discr;
    int32_t         enum_comp;
    int32_t         int_comp;
    char            str_comp[32];
} DhryRec;

typedef struct {
    DhryRec rec_a;
    DhryRec rec_b;
    int32_t arr1[32];
    int32_t arr2[8][8];
    char    str_buf[32];
} DhryWorkspace;

__attribute__((noinline))
static void dhry_strcpy(char *dst, const char *src) {
    while ((*dst++ = *src++) != '\0') {}
}

__attribute__((noinline))
static int32_t dhry_strcmp(const char *a, const char *b) {
    while (*a && (*a == *b)) {
        a++;
        b++;
    }
    return (int32_t)(uint8_t)*a - (int32_t)(uint8_t)*b;
}

__attribute__((noinline))
static int32_t dhry_proc2(int32_t a, int32_t b, int32_t sel) {
    int32_t r = a + b;
    switch (sel & 3) {
        case 0:
            r = (r * 7) - (b >> 1);
            break;
        case 1:
            r = (r ^ (b << 3)) + 19;
            break;
        case 2:
            r = (b != 0) ? (r / ((b & 7) + 1)) : (r + 11);
            break;
        default:
            r = ((r & 0xFFFF) * 3) + (a >> 2);
            break;
    }
    return r;
}

__attribute__((noinline))
static uint32_t dhry_proc1(DhryWorkspace *ws, DhryRec *rec, int32_t iter) {
    DhryRec *next = rec->ptr_comp;
    int32_t idx = iter & 31;
    int32_t r = rec->int_comp;

    switch (rec->discr) {
        case 0:
            r = dhry_proc2(r, next->int_comp, iter);
            next->enum_comp = (iter + 1) & 3;
            break;
        case 1:
            r = (r * 5) + ws->arr1[idx] - next->int_comp;
            next->enum_comp = 2;
            break;
        case 2:
            r = (r >> 1) ^ (ws->arr2[iter & 7][(iter >> 3) & 7] + 37);
            next->enum_comp = 0;
            break;
        case 3:
            if (r > next->int_comp) {
                r -= next->int_comp;
            } else {
                r += (iter * 3) + 1;
            }
            next->enum_comp = 1;
            break;
        default:
            r = (r + ws->arr1[(idx + 7) & 31]) ^ 0x5A5A;
            next->enum_comp = 3;
            break;
    }

    next->int_comp = (r & 0xFFFF) - 0x4000;
    ws->arr1[idx] = next->int_comp + iter;
    ws->arr2[iter & 7][(iter + 3) & 7] = r ^ ws->arr1[(idx + 1) & 31];
    rec->discr = (rec->discr + 1) % 5;
    return (uint32_t)r;
}

__attribute__((noinline))
static uint32_t kernel_int_dhry(uint32_t iters) {
    DhryWorkspace *ws = (DhryWorkspace *)DHRY_RAM_BASE;

    ws->rec_a.ptr_comp  = &ws->rec_b;
    ws->rec_a.discr     = 0;
    ws->rec_a.enum_comp = 1;
    ws->rec_a.int_comp  = 40;
    ws->rec_b.ptr_comp  = &ws->rec_a;
    ws->rec_b.discr     = 2;
    ws->rec_b.enum_comp = 0;
    ws->rec_b.int_comp  = 17;

    dhry_strcpy(ws->rec_a.str_comp, "PPC603E_DHRY_REC_A");
    dhry_strcpy(ws->rec_b.str_comp, "PPC603E_DHRY_REC_B");

    for (int32_t i = 0; i < 32; i++) {
        ws->arr1[i] = i * 13 + 7;
    }
    for (int32_t i = 0; i < 8; i++) {
        for (int32_t j = 0; j < 8; j++) {
            ws->arr2[i][j] = (i * 17) - (j * 5) + 3;
        }
    }

    uint32_t acc = 0x811C9DC5U;
    DhryRec *cur = &ws->rec_a;
    for (uint32_t i = 0; i < iters; i++) {
        dhry_strcpy(ws->str_buf, cur->str_comp);
        ws->str_buf[17] = (char)('A' + (i & 7U));
        int32_t cmp = dhry_strcmp(ws->str_buf, cur->ptr_comp->str_comp);
        uint32_t v = dhry_proc1(ws, cur, (int32_t)i);
        acc ^= v + (uint32_t)cmp + (uint32_t)cur->ptr_comp->int_comp;
        acc = (acc << 5) | (acc >> 27);
        acc *= 0x01000193U;
        cur = cur->ptr_comp;
    }
    return acc;
}

// Kernel 3: 4 KB L1-resident dcbz, word copy, lwbrx/stwbrx, and unaligned loop
static inline uint32_t ppc_lwbrx(const uint32_t *base, uint32_t byte_off) {
    uint32_t v;
    __asm__ volatile ("lwbrx %0, %1, %2" : "=r"(v) : "b"(base), "r"(byte_off) : "memory");
    return v;
}

static inline void ppc_stwbrx(uint32_t v, uint32_t *base, uint32_t byte_off) {
    __asm__ volatile ("stwbrx %0, %1, %2" :: "r"(v), "b"(base), "r"(byte_off) : "memory");
}

static void init_mem_stream(void) {
    uint32_t *src = (uint32_t *)STREAM_SRC_BASE;
    for (uint32_t i = 0; i < 1024U; i++) {
        src[i] = 0x13579BDFU ^ (i * 0x9E3779B9U);
    }
}

__attribute__((noinline))
static uint32_t kernel_mem_stream(uint32_t passes) {
    uint32_t *src = (uint32_t *)STREAM_SRC_BASE;
    uint32_t *dst = (uint32_t *)STREAM_DST_BASE;

    for (uint32_t p = 0; p < passes; p++) {
        // 1. dcbz zero-fill 4 KB (128 x 32-byte cache lines)
        uint8_t *dp = (uint8_t *)dst;
        for (uint32_t off = 0; off < 4096U; off += 32U) {
            __asm__ volatile ("dcbz 0, %0" :: "r"(dp + off) : "memory");
        }

        // 2. 4 KB aligned word copy (4x unrolled)
        for (uint32_t i = 0; i < 1024U; i += 4U) {
            uint32_t w0 = src[i + 0U];
            uint32_t w1 = src[i + 1U];
            uint32_t w2 = src[i + 2U];
            uint32_t w3 = src[i + 3U];
            dst[i + 0U] = w0 + p;
            dst[i + 1U] = w1 + p;
            dst[i + 2U] = w2 + p;
            dst[i + 3U] = w3 + p;
        }

        // 3. 4 KB byte-reverse copy via lwbrx, then back via stwbrx
        for (uint32_t off = 0; off < 4096U; off += 16U) {
            uint32_t b0 = ppc_lwbrx(dst, off + 0U);
            uint32_t b1 = ppc_lwbrx(dst, off + 4U);
            uint32_t b2 = ppc_lwbrx(dst, off + 8U);
            uint32_t b3 = ppc_lwbrx(dst, off + 12U);
            uint32_t idx = off >> 2;
            src[idx + 0U] = b0;
            src[idx + 1U] = b1;
            src[idx + 2U] = b2;
            src[idx + 3U] = b3;
        }
        for (uint32_t off = 0; off < 4096U; off += 16U) {
            uint32_t idx = off >> 2;
            ppc_stwbrx(src[idx + 0U], dst, off + 0U);
            ppc_stwbrx(src[idx + 1U], dst, off + 4U);
            ppc_stwbrx(src[idx + 2U], dst, off + 8U);
            ppc_stwbrx(src[idx + 3U], dst, off + 12U);
        }

        // 4. Unaligned 32-bit loads/stores straddling 8-byte boundaries
        uint8_t *bs = (uint8_t *)src;
        uint8_t *bd = (uint8_t *)dst;
        for (uint32_t off = 0; off < 512U; off += 8U) {
            uint32_t u1, u5, u6, u7;
            __asm__ volatile ("lwz %0, 1(%1)" : "=r"(u1) : "b"(bs + off) : "memory");
            __asm__ volatile ("lwz %0, 5(%1)" : "=r"(u5) : "b"(bs + off) : "memory");
            __asm__ volatile ("lwz %0, 6(%1)" : "=r"(u6) : "b"(bs + off) : "memory");
            __asm__ volatile ("lwz %0, 7(%1)" : "=r"(u7) : "b"(bs + off) : "memory");
            uint32_t mix = (u1 ^ u5) + (u6 ^ u7);
            __asm__ volatile ("stw %0, 5(%1)" :: "r"(mix), "b"(bd + off) : "memory");
            __asm__ volatile ("stw %0, 2(%1)" :: "r"(u6),  "b"(bd + off) : "memory");
        }
    }

    uint32_t chk = 0;
    for (uint32_t i = 0; i < 1024U; i++) {
        chk = ((chk << 3) | (chk >> 29)) ^ dst[i];
    }
    return chk;
}

// Hardware FPU inline wrappers (prevent compile-time constant folding)
static inline double u64_to_f64(uint64_t bits) {
    volatile uint64_t *slot = (volatile uint64_t *)FP_SCRATCH_BASE;
    double d;
    *slot = bits;
    __asm__ volatile ("lfd %0, 0(%1)" : "=d"(d) : "b"(slot) : "memory");
    return d;
}

static inline uint64_t f64_to_u64(double d) {
    volatile uint64_t *slot = (volatile uint64_t *)FP_SCRATCH_BASE;
    __asm__ volatile ("stfd %0, 0(%1)" :: "d"(d), "b"(slot) : "memory");
    return *slot;
}

static inline void ppc_set_fpscr(uint32_t val) {
    double d = u64_to_f64((uint64_t)val);
    __asm__ volatile ("mtfsf 0xFF, %0" :: "d"(d));
}

static inline uint32_t ppc_get_fpscr(void) {
    double d;
    __asm__ volatile ("mffs %0" : "=d"(d));
    return (uint32_t)(f64_to_u64(d) & 0xFFFFFFFFULL);
}

static inline double ppc_fadd(double a, double b) {
    double r;
    __asm__ volatile ("fadd %0, %1, %2" : "=d"(r) : "d"(a), "d"(b));
    return r;
}

static inline double ppc_fsub(double a, double b) {
    double r;
    __asm__ volatile ("fsub %0, %1, %2" : "=d"(r) : "d"(a), "d"(b));
    return r;
}

static inline double ppc_fmul(double a, double b) {
    double r;
    __asm__ volatile ("fmul %0, %1, %2" : "=d"(r) : "d"(a), "d"(b));
    return r;
}

static inline double ppc_fdiv(double a, double b) {
    double r;
    __asm__ volatile ("fdiv %0, %1, %2" : "=d"(r) : "d"(a), "d"(b));
    return r;
}

static inline double ppc_fmadd(double a, double c, double b) {
    double r;
    __asm__ volatile ("fmadd %0, %1, %2, %3" : "=d"(r) : "d"(a), "d"(c), "d"(b));
    return r;
}

static inline double ppc_fnmsub(double a, double c, double b) {
    double r;
    __asm__ volatile ("fnmsub %0, %1, %2, %3" : "=d"(r) : "d"(a), "d"(c), "d"(b));
    return r;
}

static inline double ppc_fmadds(double a, double c, double b) {
    double r;
    __asm__ volatile ("fmadds %0, %1, %2, %3" : "=d"(r) : "d"(a), "d"(c), "d"(b));
    return r;
}

static inline double ppc_fnmsubs(double a, double c, double b) {
    double r;
    __asm__ volatile ("fnmsubs %0, %1, %2, %3" : "=d"(r) : "d"(a), "d"(c), "d"(b));
    return r;
}

static inline double ppc_fdivs(double a, double b) {
    double r;
    __asm__ volatile ("fdivs %0, %1, %2" : "=d"(r) : "d"(a), "d"(b));
    return r;
}

static inline double ppc_frsp(double b) {
    double r;
    __asm__ volatile ("frsp %0, %1" : "=d"(r) : "d"(b));
    return r;
}

static inline double ppc_fsel(double a, double c, double b) {
    double r;
    __asm__ volatile ("fsel %0, %1, %2, %3" : "=d"(r) : "d"(a), "d"(c), "d"(b));
    return r;
}

static inline double ppc_fres(double b) {
    double r;
    __asm__ volatile ("fres %0, %1" : "=d"(r) : "d"(b));
    return r;
}

static inline double ppc_frsqrte(double b) {
    double r;
    __asm__ volatile ("frsqrte %0, %1" : "=d"(r) : "d"(b));
    return r;
}

static inline int32_t ppc_fctiwz(double b) {
    volatile int32_t *slot = (volatile int32_t *)(FP_SCRATCH_BASE + 8U);
    double tmp;
    __asm__ volatile (
        "fctiwz %0, %1\n\t"
        "stfiwx %0, 0, %2"
        : "=&d"(tmp)
        : "d"(b), "r"(slot)
        : "memory"
    );
    return *slot;
}

static inline int32_t ppc_fctiw(double b) {
    volatile int32_t *slot = (volatile int32_t *)(FP_SCRATCH_BASE + 8U);
    double tmp;
    __asm__ volatile (
        "fctiw %0, %1\n\t"
        "stfiwx %0, 0, %2"
        : "=&d"(tmp)
        : "d"(b), "r"(slot)
        : "memory"
    );
    return *slot;
}

static inline uint32_t ppc_fcmpu_cr0(double a, double b) {
    uint32_t cr;
    __asm__ volatile (
        "fcmpu 0, %1, %2\n\t"
        "mfcr  %0"
        : "=r"(cr)
        : "d"(a), "d"(b)
        : "cr0"
    );
    return (cr >> 28) & 0xFU;
}

static inline uint32_t ppc_fcmpo_cr0(double a, double b) {
    uint32_t cr;
    __asm__ volatile (
        "fcmpo 0, %1, %2\n\t"
        "mfcr  %0"
        : "=r"(cr)
        : "d"(a), "d"(b)
        : "cr0"
    );
    return (cr >> 28) & 0xFU;
}

// Kernel 4: IEEE-754 double and single FMA, fdiv, frsp, fctiwz, fsel, fcmpu
typedef struct {
    double da[16];
    double db[16];
    double dc[16];
    double sa[16];
    double sb[16];
    double sc[16];
    double c_one;
    double c_half;
    double c_bias;
    double c_zero;
} FpWork;

static void init_fp_work(FpWork *w) {
    // Seed L1-resident inputs using exact bit patterns (zero uncached ROM loads in hot loop)
    uint64_t base_a = 0x3FF4000000000000ULL; // 1.25
    uint64_t base_b = 0xBFE8000000000000ULL; // -0.75
    uint64_t base_c = 0x3FE0000000000000ULL; // 0.50
    for (uint32_t i = 0; i < 16U; i++) {
        uint64_t step = (uint64_t)i << 47;
        w->da[i] = u64_to_f64(base_a + step);
        w->db[i] = u64_to_f64(base_b + (step >> 1));
        w->dc[i] = u64_to_f64(base_c + (step >> 2));
        w->sa[i] = ppc_frsp(w->da[i]);
        w->sb[i] = ppc_frsp(w->db[i]);
        w->sc[i] = ppc_frsp(w->dc[i]);
    }
    w->c_one  = u64_to_f64(0x3FF0000000000000ULL);
    w->c_half = u64_to_f64(0x3FE0000000000000ULL);
    w->c_bias = u64_to_f64(0x4004000000000000ULL); // 2.5
    w->c_zero = u64_to_f64(0x0000000000000000ULL);
}

__attribute__((noinline))
static uint64_t kernel_fp_ieee754(uint32_t iters) {
    FpWork *w = (FpWork *)FP_WORK_BASE;
    double acc_d = w->c_one;
    double acc_s = w->c_half;
    double bias  = w->c_bias;
    double zero  = w->c_zero;
    int32_t ichk = 0;

    for (uint32_t it = 0; it < iters; it++) {
        for (uint32_t k = 0; k < 16U; k++) {
            double a = w->da[k];
            double b = w->db[k];
            double c = w->dc[k];

            double t1  = ppc_fmadd(a, c, b);
            double t2  = ppc_fnmsub(t1, c, b);
            double sel = ppc_fsel(t2, t1, t2);
            double sr  = ppc_frsp(sel);

            double s1  = ppc_fmadds(w->sa[k], w->sc[k], w->sb[k]);
            double s2  = ppc_fnmsubs(s1, w->sc[k], sr);

            uint32_t cr0 = ppc_fcmpu_cr0(t1, sel);
            if (cr0 & 0x4U) {
                ichk += 3;
            } else {
                ichk ^= (int32_t)cr0;
            }
            ichk += ppc_fctiwz(ppc_fmadd(t1, bias, s2));

            acc_d = ppc_fmadd(acc_d, w->c_half, sel);
            acc_s = ppc_fmadds(acc_s, w->c_half, s2);
            w->db[k] = ppc_fsel(t1, b, c);
        }

        // One double fdiv and one single fdivs per outer iteration (safe denom >= 1.5)
        double denom_d = ppc_fmadd(w->da[it & 15U], w->c_half, bias);
        double denom_s = ppc_frsp(denom_d);
        double qd = ppc_fdiv(acc_d, denom_d);
        double qs = ppc_fdivs(acc_s, denom_s);
        acc_d = ppc_fsel(ppc_fsub(qd, zero), qd, bias);
        acc_s = ppc_frsp(ppc_fmadd(qs, w->c_half, w->c_one));
    }

    uint64_t bd = f64_to_u64(acc_d);
    uint64_t bs = f64_to_u64(acc_s);
    return bd ^ ((bs << 7) | (bs >> 57)) ^ (uint64_t)(uint32_t)ichk;
}

// Strict bit-exact IEEE-754 and FPSCR corner assertions
static void assert_bits(uint32_t code, double got, uint64_t exp_bits) {
    uint64_t got_bits = f64_to_u64(got);
    if (got_bits != exp_bits) {
        fail_u64(code, got_bits, exp_bits);
    }
}

static void assert_fpscr_mask(uint32_t code, uint32_t must_set, uint32_t must_clr) {
    uint32_t f = ppc_get_fpscr();
    if (((f & must_set) != must_set) || ((f & must_clr) != 0U)) {
        fail_u64(code, (uint64_t)f, (uint64_t)must_set);
    }
}

static void verify_ieee754_and_alu_corners(void) {
    // IEEE-754 double bit patterns
    const uint64_t POS_ZERO    = 0x0000000000000000ULL;
    const uint64_t NEG_ZERO    = 0x8000000000000000ULL;
    const uint64_t MIN_SUBN    = 0x0000000000000001ULL;
    const uint64_t NEG_MINSUB  = 0x8000000000000001ULL;
    const uint64_t MAX_SUBN    = 0x000FFFFFFFFFFFFFULL;
    const uint64_t MIN_NORM    = 0x0010000000000000ULL;
    const uint64_t ONE         = 0x3FF0000000000000ULL;
    const uint64_t NEG_ONE     = 0xBFF0000000000000ULL;
    const uint64_t TWO         = 0x4000000000000000ULL;
    const uint64_t HALF        = 0x3FE0000000000000ULL;
    const uint64_t ONE_PLUS1   = 0x3FF0000000000001ULL; // 1.0 + 2^-52
    const uint64_t ONE_PLUS2   = 0x3FF0000000000002ULL; // 1.0 + 2*2^-52
    const uint64_t HALF_ULP    = 0x3CA0000000000000ULL; // 2^-53
    const uint64_t NEG_HALF_ULP= 0xBCA0000000000000ULL; // -2^-53
    const uint64_t DBL_MAX     = 0x7FEFFFFFFFFFFFFFULL;
    const uint64_t NEG_DBL_MAX = 0xFFEFFFFFFFFFFFFFULL;
    const uint64_t POS_INF     = 0x7FF0000000000000ULL;
    const uint64_t NEG_INF     = 0xFFF0000000000000ULL;
    const uint64_t QNAN        = 0x7FF8000000000001ULL;
    const uint64_t SNAN        = 0x7FF0000000000001ULL;
    const uint64_t CANON_QNAN  = 0x7FF8000000000000ULL;

    double pz   = u64_to_f64(POS_ZERO);
    double nz   = u64_to_f64(NEG_ZERO);
    double mins = u64_to_f64(MIN_SUBN);
    double nmin = u64_to_f64(NEG_MINSUB);
    double maxs = u64_to_f64(MAX_SUBN);
    double mnor = u64_to_f64(MIN_NORM);
    double one  = u64_to_f64(ONE);
    double none = u64_to_f64(NEG_ONE);
    double two  = u64_to_f64(TWO);
    double half = u64_to_f64(HALF);
    double pinf = u64_to_f64(POS_INF);
    double ninf = u64_to_f64(NEG_INF);
    double qnan = u64_to_f64(QNAN);
    double snan = u64_to_f64(SNAN);
    double dmax = u64_to_f64(DBL_MAX);
    double ndmx = u64_to_f64(NEG_DBL_MAX);

    ppc_set_fpscr(0U);

    // 1. Normals & true 106-bit fused multiply-add precision:
    // (1 + 2^-52) * (1 - 2^-52) - 1 = -2^-104 (exact via FMA; 0.0 if unfused!)
    double a_fma = u64_to_f64(0x3FF0000000000001ULL);
    double c_fma = u64_to_f64(0x3FEFFFFFFFFFFFFEULL); // 1 - 2^-52
    assert_bits(0xF101, ppc_fmadd(a_fma, c_fma, none), 0xB970000000000000ULL);
    assert_bits(0xF102, ppc_fnmsub(a_fma, c_fma, one), 0x3970000000000000ULL);

    // 2. Subnormals: 0x0000000000000001 & 0x000FFFFFFFFFFFFF
    assert_bits(0xF201, ppc_fadd(maxs, mins), MIN_NORM);
    assert_bits(0xF202, ppc_fsub(mnor, mins), MAX_SUBN);
    assert_bits(0xF203, ppc_fmul(mins, two),  0x0000000000000002ULL);
    assert_bits(0xF204, ppc_fmul(maxs, one),  MAX_SUBN);
    assert_bits(0xF205, ppc_fdiv(mins, one),  MIN_SUBN);
    assert_bits(0xF206, ppc_fdiv(maxs, one),  MAX_SUBN);

    // Subnormal underflow across all 4 FPSCR RN modes
    ppc_set_fpscr(0U); // RN=00 (nearest-even): 2^-1075 rounds to +0.0 (even)
    assert_bits(0xF207, ppc_fmul(mins, half), POS_ZERO);
    assert_fpscr_mask(0xF208, FPSCR_UX | FPSCR_XX | FPSCR_FX, 0U);
    ppc_set_fpscr(1U); // RN=01 (zero)
    assert_bits(0xF209, ppc_fmul(mins, half), POS_ZERO);
    ppc_set_fpscr(2U); // RN=10 (+Inf): 2^-1075 rounds UP to MIN_SUBN!
    assert_bits(0xF20A, ppc_fmul(mins, half), MIN_SUBN);
    assert_bits(0xF20B, ppc_fmul(nmin, half), NEG_ZERO);
    ppc_set_fpscr(3U); // RN=11 (-Inf): -2^-1075 rounds DOWN to -MIN_SUBN!
    assert_bits(0xF20C, ppc_fmul(mins, half), POS_ZERO);
    assert_bits(0xF20D, ppc_fmul(nmin, half), NEG_MINSUB);
    ppc_set_fpscr(0U);

    // 3. Signed zeros (+/-0.0)
    assert_bits(0xF301, ppc_fadd(pz, nz), POS_ZERO);
    assert_bits(0xF302, ppc_fadd(nz, nz), NEG_ZERO);
    assert_bits(0xF303, ppc_fsub(pz, pz), POS_ZERO);
    assert_bits(0xF304, ppc_fsub(nz, pz), NEG_ZERO);
    assert_bits(0xF305, ppc_fmul(pz, none), NEG_ZERO);
    assert_bits(0xF306, ppc_fmul(nz, none), POS_ZERO);
    ppc_set_fpscr(3U); // RN=-Inf: +0 + (-0) = -0, (+0) - (+0) = -0
    assert_bits(0xF307, ppc_fadd(pz, nz), NEG_ZERO);
    assert_bits(0xF308, ppc_fsub(pz, pz), NEG_ZERO);
    ppc_set_fpscr(0U);
    if (ppc_fcmpu_cr0(pz, nz) != 0x2U) fail(0xF309); // EQ
    assert_bits(0xF30A, ppc_fsel(nz, one, none), ONE); // -0.0 >= 0.0 -> frC
    ppc_set_fpscr(0U);
    assert_bits(0xF30B, ppc_fdiv(one, pz), POS_INF);
    assert_fpscr_mask(0xF30C, FPSCR_ZX | FPSCR_FX, 0U);
    assert_bits(0xF30D, ppc_fdiv(one, nz), NEG_INF);

    // 4. Infinities (+/-Inf) & invalid operation FPSCR flags
    assert_bits(0xF401, ppc_fadd(pinf, pinf), POS_INF);
    assert_bits(0xF402, ppc_fadd(ninf, ninf), NEG_INF);
    assert_bits(0xF403, ppc_fdiv(one, pinf),  POS_ZERO);
    assert_bits(0xF404, ppc_fdiv(one, ninf),  NEG_ZERO);
    assert_bits(0xF405, ppc_fsel(pinf, one, none), ONE);
    assert_bits(0xF406, ppc_fsel(ninf, one, none), NEG_ONE);

    ppc_set_fpscr(0U);
    assert_bits(0xF407, ppc_fsub(pinf, pinf), CANON_QNAN);
    assert_fpscr_mask(0xF408, FPSCR_VXISI | FPSCR_VX | FPSCR_FX, 0U);

    ppc_set_fpscr(0U);
    assert_bits(0xF409, ppc_fmul(pinf, pz), CANON_QNAN);
    assert_fpscr_mask(0xF40A, FPSCR_VXIMZ | FPSCR_VX | FPSCR_FX, 0U);

    ppc_set_fpscr(0U);
    assert_bits(0xF40B, ppc_fdiv(pinf, pinf), CANON_QNAN);
    assert_fpscr_mask(0xF40C, FPSCR_VXIDI | FPSCR_VX | FPSCR_FX, 0U);

    ppc_set_fpscr(0U);
    assert_bits(0xF40D, ppc_fdiv(pz, pz), CANON_QNAN);
    assert_fpscr_mask(0xF40E, FPSCR_VXZDZ | FPSCR_VX | FPSCR_FX, 0U);

    // 5. QNaN & SNaN propagation, compares, fsel, frsp, fctiwz
    ppc_set_fpscr(0U);
    assert_bits(0xF501, ppc_fadd(qnan, one), QNAN);
    assert_fpscr_mask(0xF502, 0U, FPSCR_VXSNAN | FPSCR_VX);

    ppc_set_fpscr(0U);
    assert_bits(0xF503, ppc_fadd(snan, one), QNAN); // Quieted payload + VXSNAN
    assert_fpscr_mask(0xF504, FPSCR_VXSNAN | FPSCR_VX | FPSCR_FX, 0U);

    ppc_set_fpscr(0U);
    if (ppc_fcmpu_cr0(qnan, one) != 0x1U) fail(0xF505); // UN
    assert_fpscr_mask(0xF506, 0U, FPSCR_VXSNAN | FPSCR_VXVC);

    ppc_set_fpscr(0U);
    if (ppc_fcmpu_cr0(snan, one) != 0x1U) fail(0xF507); // UN + VXSNAN
    assert_fpscr_mask(0xF508, FPSCR_VXSNAN | FPSCR_VX | FPSCR_FX, 0U);

    ppc_set_fpscr(0U);
    if (ppc_fcmpo_cr0(qnan, one) != 0x1U) fail(0xF509); // UN + VXVC
    assert_fpscr_mask(0xF50A, FPSCR_VXVC | FPSCR_VX | FPSCR_FX, FPSCR_VXSNAN);

    assert_bits(0xF50B, ppc_fsel(qnan, one, none), NEG_ONE); // NaN selects frB

    ppc_set_fpscr(0U);
    assert_bits(0xF50C, ppc_frsp(snan), CANON_QNAN);
    assert_fpscr_mask(0xF50D, FPSCR_VXSNAN | FPSCR_VX | FPSCR_FX, 0U);

    ppc_set_fpscr(0U);
    if (ppc_fctiwz(qnan) != (int32_t)0x80000000U) fail(0xF50E);
    assert_fpscr_mask(0xF50F, FPSCR_VXCVI | FPSCR_VX | FPSCR_FX, 0U);
    ppc_set_fpscr(0U);
    if (ppc_fctiwz(pinf) != (int32_t)0x7FFFFFFFU) fail(0xF510);
    assert_fpscr_mask(0xF511, FPSCR_VXCVI | FPSCR_VX | FPSCR_FX, 0U);
    ppc_set_fpscr(0U);
    if (ppc_fctiwz(ninf) != (int32_t)0x80000000U) fail(0xF512);
    assert_fpscr_mask(0xF513, FPSCR_VXCVI | FPSCR_VX | FPSCR_FX, 0U);

    // 6. All 4 FPSCR RN rounding modes (tie-to-even, overflow, frsp, fctiw)
    double op1  = u64_to_f64(ONE_PLUS1);
    double hulp = u64_to_f64(HALF_ULP);
    double nhlp = u64_to_f64(NEG_HALF_ULP);
    double s_tie_even = u64_to_f64(0x3FF0000010000000ULL); // 1.0 + 2^-24 (exact single half-ULP)
    double s_tie_odd  = u64_to_f64(0x3FF0000030000000ULL); // 1.0 + 3*2^-24
    double f_one_half = u64_to_f64(0x3FF8000000000000ULL); // 1.5
    double f_two_half = u64_to_f64(0x4004000000000000ULL); // 2.5

    // RN = 00 (Round to Nearest-Even)
    ppc_set_fpscr(0U);
    assert_bits(0xF601, ppc_fadd(one, hulp), ONE);
    assert_bits(0xF602, ppc_fadd(op1, hulp), ONE_PLUS2);
    assert_bits(0xF603, ppc_fadd(none, nhlp), NEG_ONE);
    assert_bits(0xF604, ppc_fadd(dmax, dmax), POS_INF);
    assert_bits(0xF605, ppc_fadd(ndmx, ndmx), NEG_INF);
    assert_bits(0xF606, ppc_frsp(s_tie_even), ONE);
    assert_bits(0xF607, ppc_frsp(s_tie_odd),  0x3FF0000040000000ULL);
    if (ppc_fctiw(f_one_half) != 2 || ppc_fctiw(f_two_half) != 2) fail(0xF608);

    // RN = 01 (Round toward Zero)
    ppc_set_fpscr(1U);
    assert_bits(0xF611, ppc_fadd(one, hulp), ONE);
    assert_bits(0xF612, ppc_fadd(op1, hulp), ONE_PLUS1);
    assert_bits(0xF613, ppc_fadd(none, nhlp), NEG_ONE);
    assert_bits(0xF614, ppc_fadd(dmax, dmax), DBL_MAX);
    assert_bits(0xF615, ppc_fadd(ndmx, ndmx), NEG_DBL_MAX);
    assert_bits(0xF616, ppc_frsp(s_tie_odd),  0x3FF0000020000000ULL);
    if (ppc_fctiw(f_one_half) != 1 || ppc_fctiw(f_two_half) != 2) fail(0xF617);

    // RN = 10 (Round toward +Infinity)
    ppc_set_fpscr(2U);
    assert_bits(0xF621, ppc_fadd(one, hulp), ONE_PLUS1);
    assert_bits(0xF622, ppc_fadd(op1, hulp), ONE_PLUS2);
    assert_bits(0xF623, ppc_fadd(none, nhlp), NEG_ONE);
    assert_bits(0xF624, ppc_fadd(dmax, dmax), POS_INF);
    assert_bits(0xF625, ppc_fadd(ndmx, ndmx), NEG_DBL_MAX);
    assert_bits(0xF626, ppc_frsp(s_tie_even), 0x3FF0000020000000ULL);
    if (ppc_fctiw(f_one_half) != 2 || ppc_fctiw(f_two_half) != 3) fail(0xF627);

    // RN = 11 (Round toward -Infinity)
    ppc_set_fpscr(3U);
    assert_bits(0xF631, ppc_fadd(one, hulp), ONE);
    assert_bits(0xF632, ppc_fadd(op1, hulp), ONE_PLUS1);
    assert_bits(0xF633, ppc_fadd(none, nhlp), 0xBFF0000000000001ULL);
    assert_bits(0xF634, ppc_fadd(dmax, dmax), DBL_MAX);
    assert_bits(0xF635, ppc_fadd(ndmx, ndmx), NEG_INF);
    assert_bits(0xF636, ppc_frsp(s_tie_odd),  0x3FF0000020000000ULL);
    if (ppc_fctiw(f_one_half) != 1 || ppc_fctiw(f_two_half) != 2) fail(0xF637);

    ppc_set_fpscr(0U);
    // Verify mtfsfi 7, imm also updates FPSCR[RN] cleanly
    __asm__ volatile ("mtfsfi 7, 2");
    if ((ppc_get_fpscr() & 3U) != 2U) fail(0xF640);
    assert_bits(0xF641, ppc_fadd(one, hulp), ONE_PLUS1);
    __asm__ volatile ("mtfsfi 7, 3");
    if ((ppc_get_fpscr() & 3U) != 3U) fail(0xF642);
    assert_bits(0xF643, ppc_fadd(none, nhlp), 0xBFF0000000000001ULL);
    __asm__ volatile ("mtfsfi 7, 0");
    if ((ppc_get_fpscr() & 3U) != 0U) fail(0xF644);
    ppc_set_fpscr(0U);

    // 7. fres & frsqrte (special cases + architectural accuracy per MPEFPC32B/AD)
    ppc_set_fpscr(0U);
    assert_bits(0xF701, ppc_fres(pz),   POS_INF);
    assert_fpscr_mask(0xF702, FPSCR_ZX | FPSCR_FX, 0U);
    assert_bits(0xF703, ppc_fres(nz),   NEG_INF);
    assert_bits(0xF704, ppc_fres(pinf), POS_ZERO);
    assert_bits(0xF705, ppc_fres(ninf), NEG_ZERO);
    assert_bits(0xF706, ppc_fres(qnan), QNAN);
    ppc_set_fpscr(0U);
    assert_bits(0xF707, ppc_fres(snan), QNAN);
    assert_fpscr_mask(0xF708, FPSCR_VXSNAN | FPSCR_VX | FPSCR_FX, 0U);
    assert_bits(0xF709, ppc_fres(two),  HALF);
    assert_bits(0xF70A, ppc_fres(u64_to_f64(0x3FD0000000000000ULL)), 0x4010000000000000ULL);
    // Relative accuracy check for fres(3.0): |3 * fres(3) - 1| <= 1/256
    double three = u64_to_f64(0x4008000000000000ULL);
    double r3 = ppc_fres(three);
    double err_fres = ppc_fsub(ppc_fmul(three, r3), one);
    double tol_256 = u64_to_f64(0x3F70000000000000ULL); // 2^-8 = 1/256
    double neg_tol_256 = u64_to_f64(0xBF70000000000000ULL);
    if ((ppc_fcmpu_cr0(err_fres, tol_256) & 0x4U) || (ppc_fcmpu_cr0(err_fres, neg_tol_256) & 0x8U)) {
        fail(0xF70B);
    }

    ppc_set_fpscr(0U);
    assert_bits(0xF711, ppc_frsqrte(pz),   POS_INF);
    assert_fpscr_mask(0xF712, FPSCR_ZX | FPSCR_FX, 0U);
    assert_bits(0xF713, ppc_frsqrte(nz),   NEG_INF);
    assert_bits(0xF714, ppc_frsqrte(pinf), POS_ZERO);
    ppc_set_fpscr(0U);
    assert_bits(0xF715, ppc_frsqrte(none), CANON_QNAN);
    assert_fpscr_mask(0xF716, FPSCR_VXSQRT | FPSCR_VX | FPSCR_FX, 0U);
    assert_bits(0xF717, ppc_frsqrte(qnan), QNAN);
    ppc_set_fpscr(0U);
    assert_bits(0xF718, ppc_frsqrte(snan), QNAN);
    assert_fpscr_mask(0xF719, FPSCR_VXSNAN | FPSCR_VX | FPSCR_FX, 0U);
    assert_bits(0xF71A, ppc_frsqrte(one),  ONE);
    assert_bits(0xF71B, ppc_frsqrte(u64_to_f64(0x4010000000000000ULL)), HALF); // 1/sqrt(4) = 0.5
    assert_bits(0xF71C, ppc_frsqrte(u64_to_f64(0x3FD0000000000000ULL)), TWO);  // 1/sqrt(0.25) = 2.0

    // Accuracy check for frsqrte(2.0) and frsqrte(1.5): |x*y*y - 1| <= 1/16
    double tol_16     = u64_to_f64(0x3FB0000000000000ULL); // 2^-4 = 1/16
    double neg_tol_16 = u64_to_f64(0xBFB0000000000000ULL);
    double y2 = ppc_frsqrte(two);
    double e2 = ppc_fsub(ppc_fmul(two, ppc_fmul(y2, y2)), one);
    if ((ppc_fcmpu_cr0(e2, tol_16) & 0x4U) || (ppc_fcmpu_cr0(e2, neg_tol_16) & 0x8U)) {
        fail(0xF71D);
    }
    double one_pt_five = u64_to_f64(0x3FF8000000000000ULL);
    double y15 = ppc_frsqrte(one_pt_five);
    double e15 = ppc_fsub(ppc_fmul(one_pt_five, ppc_fmul(y15, y15)), one);
    if ((ppc_fcmpu_cr0(e15, tol_16) & 0x4U) || (ppc_fcmpu_cr0(e15, neg_tol_16) & 0x8U)) {
        fail(0xF71E);
    }

    // 8. ALU sraw/srawi negative sticky carry & wrap-around rotate masks (MB > ME)
    uint32_t alu_rc = asm_test_sraw_rot_corners();
    if (alu_rc != 0U) {
        fail(alu_rc);
    }
}

void c_main(void) {
    uint64_t c0, c1, i0, i1;

    puts_uart("[PPC603e Bench] Warming L1 I$/D$ and running 4 kernels...\n");

    // Kernel 1: int_dhry (warmup then 200 measured iterations)
    (void)kernel_int_dhry(2U);
    c0 = read_cycles();
    i0 = read_insns();
    uint32_t chk1 = kernel_int_dhry(200U);
    c1 = read_cycles();
    i1 = read_insns();
    report_kernel("int_dhry", c1 - c0, i1 - i0, chk1);

    // Kernel 2: prolog_lmw_stmw (warmup then 200 measured iterations)
    uint32_t *lmw_frame = (uint32_t *)LMW_FRAME_BASE;
    (void)bench_lmw_stmw_loop(lmw_frame, 2U);
    c0 = read_cycles();
    i0 = read_insns();
    uint32_t chk2 = bench_lmw_stmw_loop(lmw_frame, 200U);
    c1 = read_cycles();
    i1 = read_insns();
    report_kernel("prolog_lmw_stmw", c1 - c0, i1 - i0, chk2);

    // Kernel 3: mem_stream (init + warmup then 4 measured 4 KB passes)
    init_mem_stream();
    (void)kernel_mem_stream(1U);
    init_mem_stream();
    c0 = read_cycles();
    i0 = read_insns();
    uint32_t chk3 = kernel_mem_stream(4U);
    c1 = read_cycles();
    i1 = read_insns();
    report_kernel("mem_stream", c1 - c0, i1 - i0, chk3);

    // Kernel 4: fp_ieee754 (init + warmup then 64 measured iterations)
    init_fp_work((FpWork *)FP_WORK_BASE);
    (void)kernel_fp_ieee754(2U);
    init_fp_work((FpWork *)FP_WORK_BASE);
    c0 = read_cycles();
    i0 = read_insns();
    uint64_t chk4 = kernel_fp_ieee754(64U);
    c1 = read_cycles();
    i1 = read_insns();
    report_kernel("fp_ieee754", c1 - c0, i1 - i0, (uint32_t)(chk4 ^ (chk4 >> 32)));

    // Strict bit-exact IEEE-754, FPSCR, sraw/srawi, and wrap-around rotate assertions
    puts_uart("  [CORNERS] Verifying IEEE-754 / FPSCR / sraw / wrap-rot... ");
    verify_ieee754_and_alu_corners();
    puts_uart("OK\n");

    // Exact golden checksum assertions across all 4 kernels
    uint32_t chk4_fold = (uint32_t)(chk4 ^ (chk4 >> 32));
    if (chk1 != 0x2DF81078U)      fail_u64(0xB001, chk1, 0x2DF81078ULL);
    if (chk2 != 0x0D96EA31U)      fail_u64(0xB002, chk2, 0x0D96EA31ULL);
    if (chk3 != 0x2DE51067U)      fail_u64(0xB003, chk3, 0x2DE51067ULL);
    if (chk4_fold != 0xB38FCC38U) fail_u64(0xB004, chk4_fold, 0xB38FCC38ULL);

    puts_uart("[PPC603e Bench] ALL BENCHMARKS & CORNER ASSERTIONS PASSED!\n");
    TEST_CTRL = 0x50415353U;
}
