// Test of vclmul[h].[vv,vx] at every SEW: Zvbc defines them for SEW=64 and
// Zvbc32e (draft version 0.0.13) for SEW=8, 16 and 32.
//
// This file contains the whole test, including main(). By default the hart
// is expected to implement both extensions. A test defines ZVBC or ZVBC32E
// as 0 before including this file if the hart does not implement that
// extension: the SEW values it would have defined are then expected to be
// reserved. See test_zvbc32e.c, test_zvbc32e_only.c, test_zvbc32e_elen_32.c
// and test_zvbc_only.c.
//
// The expected hashes were produced by an independent model.

#pragma once

#include "runtime.h"

#include <stdint.h>

#ifndef ZVBC
#define ZVBC 1
#endif
#ifndef ZVBC32E
#define ZVBC32E 1
#endif

#define MSTATUS_VS 0x00000600

#if __riscv_xlen == 64
#define STORE_XLEN sd
#else
#define STORE_XLEN sw
#endif

#define STR_(x) #x
#define STR(x) STR_(x)

// vtype encodings.
#define VTYPE_SEW(log2_bytes) ((unsigned long)(log2_bytes) << 3)
#define VTYPE_M2 0x01UL
#define VTYPE_RESERVED_LMUL 0x04UL
#define VTYPE_VILL (1UL << (__riscv_xlen - 1))

// The instructions are emitted as raw encodings so that no assembler support
// is needed. `rs1` is vs1 for the .vv forms and an x register for .vx.
#define VCLMUL(high, vx, vm, vd, vs2, rs1)                                                                             \
  ((0x0cu | (uint32_t)(high)) << 26 | (uint32_t)(vm) << 25 | (uint32_t)(vs2) << 20 | (uint32_t)(rs1) << 15 |           \
   ((vx) ? 6u : 2u) << 12 | (uint32_t)(vd) << 7 | 0x57u)

// Registers used by run_insn().
#define VD 4
#define VS2 8
#define VS1 12
#define RS1 28 // t3

// The usual operands: vclmul[h].vv v4, v8, v12 and vclmul[h].vx v4, v8, t3.
#define INSN(high, vx, vm) VCLMUL(high, vx, vm, VD, VS2, (vx) ? RS1 : VS1)

static unsigned failures;

// Records mcause and skips the trapping instruction. It is only installed
// while run_insn() executes the instruction under test.
// Uses t5 and t6, which are clobbered by run_insn().
volatile unsigned long trap_cause;
__asm__(".pushsection .text\n"
        ".p2align 6\n"
        "skip_trap_handler:\n"
        "  csrr t5, mcause\n"
        "  la t6, trap_cause\n"
        "  " STR(STORE_XLEN) " t5, 0(t6)\n"
                             "  csrr t5, mepc\n"
                             "  addi t5, t5, 4\n"
                             "  csrw mepc, t5\n"
                             "  mret\n"
                             ".popsection\n");
extern void skip_trap_handler(void);

// A single instruction followed by ret.
static uint32_t insn_buffer[2] __attribute__((aligned(4)));

#define NO_TRAP (~0UL)
#define ILLEGAL_INSTRUCTION 2UL

// The state of one vector register: VLEN is at least 128.
#define VBYTES 16
typedef struct {
  uint8_t b[VBYTES];
} vreg_t;

// Execute `insn` with the given vl and vtype, after loading v0 (the mask),
// v4, v8 and v12 from `mask`, `vd`, `vs2` and `vs1` and t3 from `rs1`.
// The value of v4 afterwards is written to `result`. Returns mcause if the
// instruction trapped, otherwise NO_TRAP.
static __attribute__((noinline)) unsigned long run_insn(
  uint32_t insn,
  unsigned long vtype,
  unsigned long vl,
  const vreg_t *mask,
  const vreg_t *vd,
  const vreg_t *vs2,
  const vreg_t *vs1,
  unsigned long rs1,
  vreg_t *result
) {
  insn_buffer[0] = insn;
  insn_buffer[1] = 0x00008067; // ret
  trap_cause = NO_TRAP;
  __asm__ volatile("fence.i\n"
                   "la t1, skip_trap_handler\n"
                   "csrrw t4, mtvec, t1\n"
                   "li t1, " STR(VBYTES) "\n"
                                         "vsetvli x0, t1, e8, m1, tu, mu\n"
                                         "vle8.v v0, (%[mask])\n"
                                         "vle8.v v4, (%[vd])\n"
                                         "vle8.v v8, (%[vs2])\n"
                                         "vle8.v v12, (%[vs1])\n"
                                         "mv t3, %[rs1]\n"
                                         "vsetvl x0, %[vl], %[vtype]\n"
                                         "jalr ra, 0(%[buf])\n"
                                         "csrw mtvec, t4\n"
                                         "li t1, " STR(VBYTES) "\n"
                                                               "vsetvli x0, t1, e8, m1, tu, mu\n"
                                                               "vse8.v v4, (%[result])\n"
                   :
                   : [mask] "r"(mask),
                     [vd] "r"(vd),
                     [vs2] "r"(vs2),
                     [vs1] "r"(vs1),
                     [rs1] "r"(rs1),
                     [vl] "r"(vl),
                     [vtype] "r"(vtype),
                     [buf] "r"(insn_buffer),
                     [result] "r"(result)
                   : "ra", "t1", "t3", "t4", "t5", "t6", "v0", "v4", "v8", "v12", "memory");
  return trap_cause;
}

// ELEN is 64 if SEW=64 is a legal vtype setting.
static int elen_is_64(void) {
  unsigned long vtype;
  __asm__ volatile("vsetvli %[vtype], x0, e64, m1, ta, ma\n"
                   "csrr %[vtype], vtype\n"
                   : [vtype] "=r"(vtype));
  return (vtype & VTYPE_VILL) == 0;
}

// Whether vclmul[h] is defined for elements of 2^log2_bytes bytes.
static int sew_supported(unsigned log2_bytes) {
  return log2_bytes == 3 ? (ZVBC && elen_is_64()) : ZVBC32E;
}

// ---------------------------------------------------------------------------
// Element access and a bit-serial model of the carryless product.

static uint64_t get_elem(const vreg_t *v, unsigned log2_bytes, unsigned i) {
  uint64_t x = 0;
  for (unsigned k = 0; k < (1u << log2_bytes); k++) {
    x |= (uint64_t)v->b[(i << log2_bytes) + k] << (8 * k);
  }
  return x;
}

static void set_elem(vreg_t *v, unsigned log2_bytes, unsigned i, uint64_t x) {
  for (unsigned k = 0; k < (1u << log2_bytes); k++) {
    v->b[(i << log2_bytes) + k] = (uint8_t)(x >> (8 * k));
  }
}

static uint64_t sew_mask(unsigned log2_bytes) {
  return log2_bytes == 3 ? ~(uint64_t)0 : ((uint64_t)1 << (8u << log2_bytes)) - 1;
}

// The low or high SEW bits of the 2*SEW-bit carryless product of the low SEW
// bits of a and b.
static uint64_t clmul(int high, unsigned log2_bytes, uint64_t a, uint64_t b) {
  unsigned sew = 8u << log2_bytes;
  uint64_t lo = 0, hi = 0;
  a &= sew_mask(log2_bytes);
  for (unsigned i = 0; i < sew; i++) {
    if ((b >> i) & 1) {
      lo ^= a << i;
      if (i != 0) {
        hi ^= a >> (64 - i);
      }
    }
  }
  if (!high) {
    return lo & sew_mask(log2_bytes);
  }
  return log2_bytes == 3 ? hi : (lo >> sew) & sew_mask(log2_bytes);
}

static int vreg_equal(const vreg_t *a, const vreg_t *b) {
  for (unsigned i = 0; i < VBYTES; i++) {
    if (a->b[i] != b->b[i]) {
      return 0;
    }
  }
  return 1;
}

static const vreg_t all_ones = {
  {0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff}
};

// ---------------------------------------------------------------------------
// Directed tests of single elements.

static const struct {
  uint8_t high, log2_bytes;
  uint64_t a, b, expected;
} products[] = {
  // SEW=8
  {0, 0, 0x00, 0xff, 0x00},
  {1, 0, 0x00, 0xff, 0x00},
  {0, 0, 0x01, 0xa5, 0xa5},
  {1, 0, 0x01, 0xa5, 0x00},
  {0, 0, 0x80, 0x80, 0x00},
  {1, 0, 0x80, 0x80, 0x40},
  {0, 0, 0xff, 0xff, 0x55},
  {1, 0, 0xff, 0xff, 0x55},
  {0, 0, 0x53, 0xca, 0x7e},
  {1, 0, 0x53, 0xca, 0x3f},
  // SEW=16
  {0, 1, 0x0001, 0xbeef, 0xbeef},
  {1, 1, 0x0001, 0xbeef, 0x0000},
  {0, 1, 0x8000, 0x8000, 0x0000},
  {1, 1, 0x8000, 0x8000, 0x4000},
  {0, 1, 0xffff, 0xffff, 0x5555},
  {1, 1, 0xffff, 0xffff, 0x5555},
  {0, 1, 0x1021, 0x8005, 0xd0a5},
  {1, 1, 0x1021, 0x8005, 0x0810},
  // SEW=32
  {0, 2, 0x00000002, 0x80000001, 0x00000002},
  {1, 2, 0x00000002, 0x80000001, 0x00000001},
  {0, 2, 0x80000000, 0x80000000, 0x00000000},
  {1, 2, 0x80000000, 0x80000000, 0x40000000},
  {0, 2, 0xffffffff, 0xffffffff, 0x55555555},
  {1, 2, 0xffffffff, 0xffffffff, 0x55555555},
  {0, 2, 0x04c11db7, 0xedb88320, 0x7d76efe0},
  {1, 2, 0x04c11db7, 0xedb88320, 0x03fbb75f},
  // SEW=64
  {0, 3, 0x0000000000000001, 0xfedcba9876543210, 0xfedcba9876543210},
  {1, 3, 0x0000000000000001, 0xfedcba9876543210, 0x0000000000000000},
  {0, 3, 0x8000000000000000, 0x8000000000000000, 0x0000000000000000},
  {1, 3, 0x8000000000000000, 0x8000000000000000, 0x4000000000000000},
  {0, 3, 0xffffffffffffffff, 0xffffffffffffffff, 0x5555555555555555},
  {1, 3, 0xffffffffffffffff, 0xffffffffffffffff, 0x5555555555555555},
  {0, 3, 0x42f0e1eba9ea3693, 0xc96c5795d7870f42, 0xa4bbb8c8af15a8e6},
  {1, 3, 0x42f0e1eba9ea3693, 0xc96c5795d7870f42, 0x338ad47a898eee92},
  {0, 3, 0x42f0e1eba9ea3693, 0xffffffff80000001, 0x0ea3e8d329ea3693},
  {1, 3, 0x42f0e1eba9ea3693, 0xffffffff80000001, 0x3e505f597871c222},
};

static void test_products(void) {
  for (unsigned i = 0; i < sizeof(products) / sizeof(products[0]); i++) {
    unsigned high = products[i].high, log2_bytes = products[i].log2_bytes;
    if (!sew_supported(log2_bytes)) {
      continue;
    }
    if (clmul(high, log2_bytes, products[i].a, products[i].b) != products[i].expected) {
      printf("products[%u]: the model disagrees with the expected value\n", i);
      failures++;
    }
    for (unsigned vx = 0; vx < 2; vx++) {
      // The .vx forms use the low SEW bits of rs1, or its sign extension
      // if SEW > XLEN.
      unsigned long rs1 = (unsigned long)products[i].b;
      if (vx) {
        if (log2_bytes == 3 && (uint64_t)(long)rs1 != products[i].b) {
          continue;
        }
        if ((8u << log2_bytes) < __riscv_xlen) {
          rs1 |= ~0UL << (8u << log2_bytes);
        }
      }
      // Element 1 is in the tail.
      vreg_t vd = all_ones, vs2 = all_ones, vs1 = all_ones, expected = all_ones, result;
      set_elem(&vs2, log2_bytes, 0, products[i].a);
      set_elem(&vs1, log2_bytes, 0, products[i].b);
      set_elem(&expected, log2_bytes, 0, products[i].expected);
      unsigned long cause =
        run_insn(INSN(high, vx, 1), VTYPE_SEW(log2_bytes), 1, &all_ones, &vd, &vs2, &vs1, rs1, &result);
      if (cause != NO_TRAP || !vreg_equal(&result, &expected)) {
        printf(
          "products[%u] vx=%u: mcause %ld, got 0x%016llx\n",
          i,
          vx,
          (long)cause,
          (unsigned long long)get_elem(&result, log2_bytes, 0)
        );
        failures++;
      }
    }
  }
}

// ---------------------------------------------------------------------------
// The mask, the tail and vl are used like in any other instruction.

static void test_masking(void) {
  static const vreg_t mask = {{0x35}}; // elements 0, 2, 4 and 5 are active
  for (unsigned log2_bytes = 0; log2_bytes < 4; log2_bytes++) {
    if (!sew_supported(log2_bytes)) {
      continue;
    }
    unsigned vl = 5; // element 5 and above are in the tail
    unsigned elements = VBYTES >> log2_bytes;
    if (vl > elements) {
      vl = elements;
    }
    for (unsigned op = 0; op < 4; op++) {
      unsigned high = op >> 1, vx = op & 1;
      unsigned long rs1 = 0x9d2c5681UL;
      vreg_t vd, vs2, vs1, expected, result;
      for (unsigned i = 0; i < VBYTES; i++) {
        vd.b[i] = 0xa0 + i;
        vs2.b[i] = 0x87 - 13 * i;
        vs1.b[i] = 0x3d + 29 * i;
      }
      expected = vd;
      for (unsigned i = 0; i < vl; i++) {
        if ((mask.b[0] >> i) & 1) {
          uint64_t b = vx ? (uint64_t)(long)rs1 : get_elem(&vs1, log2_bytes, i);
          set_elem(&expected, log2_bytes, i, clmul(high, log2_bytes, get_elem(&vs2, log2_bytes, i), b));
        }
      }
      // vtype: tail undisturbed, mask undisturbed.
      unsigned long cause =
        run_insn(INSN(high, vx, 0), VTYPE_SEW(log2_bytes), vl, &mask, &vd, &vs2, &vs1, rs1, &result);
      if (cause != NO_TRAP || !vreg_equal(&result, &expected)) {
        printf("masking: SEW=%u high=%u vx=%u: mcause %ld\n", 8u << log2_bytes, high, vx, (long)cause);
        failures++;
      }
    }
  }
}

// ---------------------------------------------------------------------------
// Reserved encodings raise an illegal-instruction exception and leave vd
// unchanged.

static void check_trap(int line, int trap_expected, uint32_t insn, unsigned long vtype) {
  static const vreg_t zero;
  vreg_t vd, result;
  for (unsigned i = 0; i < VBYTES; i++) {
    vd.b[i] = 0x11 * i;
  }
  unsigned long cause = run_insn(insn, vtype, 1, &zero, &vd, &all_ones, &all_ones, 3, &result);
  if (trap_expected ? (cause != ILLEGAL_INSTRUCTION || !vreg_equal(&result, &vd)) : cause != NO_TRAP) {
    printf(
      "line %d: insn 0x%08x vtype 0x%lx: mcause %ld, expected %s\n",
      line,
      (unsigned)insn,
      vtype,
      (long)cause,
      trap_expected ? "an illegal instruction" : "no trap"
    );
    failures++;
  }
}
#define LEGAL(insn, vtype) check_trap(__LINE__, 0, insn, vtype)
#define ILLEGAL(insn, vtype) check_trap(__LINE__, 1, insn, vtype)

static void test_illegal(void) {
  for (unsigned op = 0; op < 4; op++) {
    unsigned high = op >> 1, vx = op & 1;
    for (unsigned log2_bytes = 0; log2_bytes < 4; log2_bytes++) {
      unsigned long vtype = VTYPE_SEW(log2_bytes);

      // Every SEW that is not defined by Zvbc or Zvbc32e is reserved. If
      // ELEN is 32 then SEW=64 sets vtype.vill.
      if (!sew_supported(log2_bytes)) {
        ILLEGAL(INSN(high, vx, 1), vtype);
        ILLEGAL(INSN(high, vx, 0), vtype);
        continue;
      }
      LEGAL(INSN(high, vx, 1), vtype);
      LEGAL(INSN(high, vx, 0), vtype);

      // vtype.vill is set.
      ILLEGAL(INSN(high, vx, 1), VTYPE_RESERVED_LMUL);

      // A masked instruction cannot write v0.
      LEGAL(VCLMUL(high, vx, 1, 0, VS2, vx ? RS1 : VS1), vtype);
      ILLEGAL(VCLMUL(high, vx, 0, 0, VS2, vx ? RS1 : VS1), vtype);

      // The register numbers must be multiples of LMUL. rs1 = 13 is x13
      // for the .vx forms, which is not constrained.
      LEGAL(INSN(high, vx, 1), vtype | VTYPE_M2);
      ILLEGAL(VCLMUL(high, vx, 1, VD + 1, VS2, vx ? RS1 : VS1), vtype | VTYPE_M2);
      ILLEGAL(VCLMUL(high, vx, 1, VD, VS2 + 1, vx ? RS1 : VS1), vtype | VTYPE_M2);
      if (vx) {
        LEGAL(VCLMUL(high, vx, 1, VD, VS2, VS1 + 1), vtype | VTYPE_M2);
      } else {
        ILLEGAL(VCLMUL(high, vx, 1, VD, VS2, VS1 + 1), vtype | VTYPE_M2);
      }
    }
  }
}

// ---------------------------------------------------------------------------
// Pseudo-random sweep. The results are compared against the bit-serial model
// above and their FNV-1a hashes against those of an independent model.

static uint32_t rng_state;
static uint32_t rng(void) {
  rng_state ^= rng_state << 13;
  rng_state ^= rng_state >> 17;
  rng_state ^= rng_state << 5;
  return rng_state;
}

// A quarter of the bytes are 0x00 or 0xff.
static uint8_t rng_byte(void) {
  uint32_t r = rng();
  switch (r >> 29) {
  case 0:
    return 0x00;
  case 1:
    return 0xff;
  default:
    return (uint8_t)(r >> 8);
  }
}

#define SWEEP_ITERATIONS 8

// Indexed by [log2(SEW / 8)][high][vx].
static const uint32_t sweep_hashes[4][2][2] = {
  {{0xbfcda4db, 0x9c51780e}, {0x71325e14, 0x6aceb82c}},
  {{0x0eadba06, 0x0a08544e}, {0xb9c04e60, 0x944f2f7f}},
  {{0x953fd7be, 0xc94a7422}, {0x044d34bc, 0x303ef511}},
  {{0xaa30b958, 0x51c0a363}, {0x44e3f4d2, 0x125803c3}},
};

static void test_sweep(void) {
  for (unsigned log2_bytes = 0; log2_bytes < 4; log2_bytes++) {
    if (!sew_supported(log2_bytes)) {
      continue;
    }
    unsigned elements = VBYTES >> log2_bytes;
    for (unsigned op = 0; op < 4; op++) {
      unsigned high = op >> 1, vx = op & 1;
      uint32_t hash = 2166136261u;
      unsigned mismatches = 0;
      rng_state = 0x2545f491u + 16 * log2_bytes + op;
      for (unsigned iteration = 0; iteration < SWEEP_ITERATIONS; iteration++) {
        vreg_t vs2, vs1, result;
        for (unsigned i = 0; i < VBYTES; i++) {
          vs2.b[i] = rng_byte();
          vs1.b[i] = rng_byte();
        }
        // The sign extension of a 32-bit value, so that the operand is the
        // same on RV32 and RV64 for every SEW.
        unsigned long rs1 = (unsigned long)(long)(int32_t)rng();
        unsigned long cause =
          run_insn(INSN(high, vx, 1), VTYPE_SEW(log2_bytes), elements, &all_ones, &all_ones, &vs2, &vs1, rs1, &result);
        if (cause != NO_TRAP) {
          mismatches++;
        }
        for (unsigned i = 0; i < elements; i++) {
          uint64_t b = vx ? (uint64_t)(long)rs1 : get_elem(&vs1, log2_bytes, i);
          if (get_elem(&result, log2_bytes, i) != clmul(high, log2_bytes, get_elem(&vs2, log2_bytes, i), b)) {
            mismatches++;
          }
        }
        for (unsigned i = 0; i < VBYTES; i++) {
          hash = (hash ^ result.b[i]) * 16777619u;
        }
      }
      if (mismatches != 0 || hash != sweep_hashes[log2_bytes][high][vx]) {
        printf(
          "sweep: SEW=%u high=%u vx=%u: %u mismatches, hash 0x%08x\n",
          8u << log2_bytes,
          high,
          vx,
          mismatches,
          (unsigned)hash
        );
        failures++;
      }
    }
  }
}

#if __riscv_xlen == 64
// vclmul[h].vx with SEW=64 uses all of rs1.
static void test_rs1_64(void) {
  if (!sew_supported(3)) {
    return;
  }
  for (unsigned high = 0; high < 2; high++) {
    vreg_t vs2, expected, result;
    set_elem(&vs2, 3, 0, 0x42f0e1eba9ea3693);
    set_elem(&vs2, 3, 1, 0xffffffffffffffff);
    set_elem(&expected, 3, 0, high ? 0x338ad47a898eee92 : 0xa4bbb8c8af15a8e6);
    set_elem(&expected, 3, 1, high ? 0x4724328cb282fac1 : 0xb8dbcd734d7d053e);
    unsigned long cause =
      run_insn(INSN(high, 1, 1), VTYPE_SEW(3), 2, &all_ones, &all_ones, &vs2, &all_ones, 0xc96c5795d7870f42, &result);
    if (cause != NO_TRAP || !vreg_equal(&result, &expected)) {
      printf("rs1_64: high=%u: mcause %ld\n", high, (long)cause);
      failures++;
    }
  }
}
#endif

int main(void) {
  unsigned long vs = MSTATUS_VS;
  __asm__ volatile("csrs mstatus, %0" : : "r"(vs));

  test_products();
  test_masking();
  test_illegal();
  test_sweep();
#if __riscv_xlen == 64
  test_rs1_64();
#endif

  if (failures != 0) {
    printf("%u checks failed\n", failures);
  }
  return failures != 0;
}
