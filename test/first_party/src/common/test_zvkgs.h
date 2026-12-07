// Test of vghsh.[vv,vs] and vgmul.[vv,vs]: Zvkg defines the .vv forms and
// Zvkgs (draft version 0.0.13) the .vs forms, in which vs2 is a scalar
// element group that is used for every element group of vd.
//
// This file contains the whole test, including main(). By default the hart
// is expected to implement Zvkgs. A test defines ZVKGS as 0 before including
// this file if the hart implements Zvkg but not Zvkgs: the .vs encodings are
// then expected to be reserved. See test_zvkgs.c and test_zvkg_only.c.
//
// The test adapts to VLEN (32 to 512 bits). The expected hashes and the
// known answers were produced by an independent model.

#pragma once

#include "runtime.h"

#include <stdint.h>

#ifndef ZVKGS
#define ZVKGS 1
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
#define VTYPE_E8 (0UL << 3)
#define VTYPE_E16 (1UL << 3)
#define VTYPE_E32 (2UL << 3)
#define VTYPE_E64 (3UL << 3)
#define VTYPE_M1 0x00UL
#define VTYPE_M2 0x01UL
#define VTYPE_M4 0x02UL
#define VTYPE_M8 0x03UL
#define VTYPE_RESERVED_LMUL 0x04UL
#define VTYPE_MF2 0x07UL

// The instructions are emitted as raw encodings so that no assembler support
// is needed.
enum {
  VGHSH_VV,
  VGMUL_VV,
  VGHSH_VS,
  VGMUL_VS,
  NUM_OPS
};
#define OP_IS_VS(op) ((op) >= VGHSH_VS)
#define OP_IS_VGHSH(op) (((op) & 1) == 0)

static uint32_t encode(unsigned op, unsigned vm, unsigned vd, unsigned vs2, unsigned vs1) {
  static const uint32_t funct6[NUM_OPS] = {0x2c, 0x28, 0x23, 0x29};
  if (!OP_IS_VGHSH(op)) {
    vs1 = 0x11; // vgmul has no vs1 operand
  }
  return funct6[op] << 26 | (uint32_t)vm << 25 | (uint32_t)vs2 << 20 | (uint32_t)vs1 << 15 | 2u << 12 |
         (uint32_t)vd << 7 | 0x77u;
}

// Registers used by run_insn(): three LMUL=8 register groups.
#define VD 8
#define VS1 16
#define VS2 24

// The usual operands: vghsh.[vv,vs] v8, v24, v16 and vgmul.[vv,vs] v8, v24.
#define INSN(op) encode(op, 1, VD, VS2, VS1)

static unsigned failures;
volatile int last_failure_line;
#define FAIL()                                                                                                         \
  do {                                                                                                                 \
    failures++;                                                                                                        \
    last_failure_line = __LINE__;                                                                                      \
  } while (0)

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

// The state of an LMUL=8 register group, for VLEN up to 512. Each check
// uses only the first bytes of it, to keep the test short on slow simulators:
// that number of bytes is passed to the functions below, and run_insn() takes
// it in 32-bit words.
#define EG_BYTES 16 // an element group is four 32-bit elements
#define MAX_VLENB 64
#define GROUP_BYTES (8 * MAX_VLENB)
typedef struct {
  uint8_t b[GROUP_BYTES];
} vgroup_t;

// VLEN / 8.
static unsigned vlenb;

// The number of bytes in an LMUL=8 register group, and in two element groups.
#define ALL_BYTES (8 * vlenb)
#define TWO_EG_BYTES (2 * EG_BYTES)

// Execute `insn` with the given vl, vtype and vstart, after loading the
// first `words` 32-bit words of the register groups v8-v15, v16-v23 and
// v24-v31 from `vd`, `vs1` and `vs2`. The same part of v8-v15 is written to
// `result` afterwards. Returns mcause if the instruction trapped, otherwise
// NO_TRAP.
static __attribute__((noinline)) unsigned long run_insn(
  uint32_t insn,
  unsigned long vtype,
  unsigned long vl,
  unsigned long vstart,
  unsigned long words,
  const vgroup_t *vd,
  const vgroup_t *vs1,
  const vgroup_t *vs2,
  vgroup_t *result
) {
  insn_buffer[0] = insn;
  insn_buffer[1] = 0x00008067; // ret
  trap_cause = NO_TRAP;
  // Load and store with the smallest LMUL that holds `words`.
  unsigned long load_vtype = VTYPE_E32 | VTYPE_M1;
  for (unsigned long capacity = vlenb / 4; capacity < words; capacity *= 2) {
    load_vtype++;
  }
  __asm__ volatile("la t1, skip_trap_handler\n"
                   "csrrw t4, mtvec, t1\n"
                   "fence.i\n"
                   "vsetvl t1, %[words], %[load_vtype]\n"
                   "vle32.v v8, (%[vd])\n"
                   "vle32.v v16, (%[vs1])\n"
                   "vle32.v v24, (%[vs2])\n"
                   "vsetvl x0, %[vl], %[vtype]\n"
                   "csrw vstart, %[vstart]\n"
                   "jalr ra, 0(%[buf])\n"
                   "csrw mtvec, t4\n"
                   "vsetvl t1, %[words], %[load_vtype]\n"
                   "vse32.v v8, (%[result])\n"
                   :
                   : [vd] "r"(vd),
                     [vs1] "r"(vs1),
                     [vs2] "r"(vs2),
                     [vl] "r"(vl),
                     [vtype] "r"(vtype),
                     [vstart] "r"(vstart),
                     [words] "r"(words),
                     [load_vtype] "r"(load_vtype),
                     [buf] "r"(insn_buffer),
                     [result] "r"(result)
                   : "ra",
                     "t1",
                     "t4",
                     "t5",
                     "t6",
                     "v8",
                     "v9",
                     "v10",
                     "v11",
                     "v12",
                     "v13",
                     "v14",
                     "v15",
                     "v16",
                     "v17",
                     "v18",
                     "v19",
                     "v20",
                     "v21",
                     "v22",
                     "v23",
                     "v24",
                     "v25",
                     "v26",
                     "v27",
                     "v28",
                     "v29",
                     "v30",
                     "v31",
                     "memory");
  return trap_cause;
}

// ---------------------------------------------------------------------------
// A bit-serial model of the instructions.

static uint8_t brev8(uint8_t x) {
  x = (uint8_t)((x & 0xf0) >> 4 | (x & 0x0f) << 4);
  x = (uint8_t)((x & 0xcc) >> 2 | (x & 0x33) << 2);
  return (uint8_t)((x & 0xaa) >> 1 | (x & 0x55) << 1);
}

// A 128-bit value read from little-endian bytes with the bits of each byte
// reversed.
typedef struct {
  uint64_t lo, hi;
} u128_t;

static u128_t load_brev8(const uint8_t *b) {
  u128_t x = {0, 0};
  for (unsigned i = 0; i < 8; i++) {
    x.lo |= (uint64_t)brev8(b[i]) << (8 * i);
    x.hi |= (uint64_t)brev8(b[8 + i]) << (8 * i);
  }
  return x;
}

// z = brev8(brev8(s) * brev8(h)) in GF(2^128), with the product reduced by
// x^128 + x^7 + x^2 + x + 1. The operands are little-endian 128-bit values.
static void gf_multiply(uint8_t *z, const uint8_t *s, const uint8_t *h) {
  u128_t S = load_brev8(s), H = load_brev8(h), Z = {0, 0};
  for (unsigned bit = 0; bit < 128; bit++) {
    if (((bit < 64 ? S.lo : S.hi) >> (bit % 64)) & 1) {
      Z.lo ^= H.lo;
      Z.hi ^= H.hi;
    }
    unsigned reduce = (unsigned)(H.hi >> 63);
    H.hi = H.hi << 1 | H.lo >> 63;
    H.lo <<= 1;
    if (reduce) {
      H.lo ^= 0x87;
    }
  }
  for (unsigned i = 0; i < 8; i++) {
    z[i] = brev8((uint8_t)(Z.lo >> (8 * i)));
    z[8 + i] = brev8((uint8_t)(Z.hi >> (8 * i)));
  }
}

static void copy_bytes(vgroup_t *dest, const vgroup_t *src, unsigned bytes) {
  for (unsigned i = 0; i < bytes; i++) {
    dest->b[i] = src->b[i];
  }
}

static int equal_bytes(const vgroup_t *a, const vgroup_t *b, unsigned bytes) {
  for (unsigned i = 0; i < bytes; i++) {
    if (a->b[i] != b->b[i]) {
      return 0;
    }
  }
  return 1;
}

// The value of the vd register group after `op` has processed the element
// groups from vstart / 4 up to vl / 4. `scalar` is the element group that
// the .vs forms use for every element group of vd.
static void model(
  unsigned op,
  unsigned vl,
  unsigned vstart,
  const vgroup_t *vd,
  const vgroup_t *vs1,
  const vgroup_t *vs2,
  const uint8_t *scalar,
  vgroup_t *expected,
  unsigned bytes
) {
  copy_bytes(expected, vd, bytes);
  for (unsigned eg = vstart / 4; eg < vl / 4; eg++) {
    uint8_t s[EG_BYTES];
    for (unsigned i = 0; i < EG_BYTES; i++) {
      s[i] = vd->b[eg * EG_BYTES + i];
      if (OP_IS_VGHSH(op)) {
        s[i] ^= vs1->b[eg * EG_BYTES + i];
      }
    }
    gf_multiply(&expected->b[eg * EG_BYTES], s, OP_IS_VS(op) ? scalar : &vs2->b[eg * EG_BYTES]);
  }
}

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

static void fill_random(vgroup_t *v, unsigned bytes) {
  for (unsigned i = 0; i < bytes; i++) {
    v->b[i] = rng_byte();
  }
}

// A hart may raise an illegal-instruction exception for a vstart value that
// the instruction would never produce itself, as Spike does for any non-zero
// vstart. This is probed with vgmul.vv, and every form must then agree.
static int nonzero_vstart_supported;

static void probe_nonzero_vstart(void) {
  static const vgroup_t zero;
  vgroup_t result;
  nonzero_vstart_supported =
    run_insn(INSN(VGMUL_VV), VTYPE_E32 | VTYPE_M8, 8, 4, TWO_EG_BYTES / 4, &zero, &zero, &zero, &result) == NO_TRAP;
}

// Whether `vtype` is a supported setting: SEW=32 needs LMUL >= 32 / ELEN.
static int vtype_supported(unsigned long vtype) {
  unsigned long result;
  __asm__ volatile("vsetvl %[result], x0, %[vtype]\n"
                   "csrr %[result], vtype\n"
                   : [result] "=&r"(result)
                   : [vtype] "r"(vtype));
  return (long)result >= 0;
}

// Whether the hart implements the extension that defines `op`.
static int op_supported(unsigned op) {
  return OP_IS_VS(op) ? ZVKGS : 1;
}

// ---------------------------------------------------------------------------
// Known answers: the two GHASH steps of test case 2 of the GCM specification
// (McGrew and Viega), which has H = AES_0(0), one block of ciphertext and
// the length block.

static const uint8_t gcm_h[EG_BYTES] =
  {0x66, 0xe9, 0x4b, 0xd4, 0xef, 0x8a, 0x2c, 0x3b, 0x88, 0x4c, 0xfa, 0x59, 0xca, 0x34, 0x2b, 0x2e};
static const uint8_t gcm_c[EG_BYTES] =
  {0x03, 0x88, 0xda, 0xce, 0x60, 0xb6, 0xa3, 0x92, 0xf3, 0x28, 0xc2, 0xb9, 0x71, 0xb2, 0xfe, 0x78};
static const uint8_t gcm_len[EG_BYTES] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x80};
static const uint8_t gcm_x1[EG_BYTES] =
  {0x5e, 0x2e, 0xc7, 0x46, 0x91, 0x70, 0x62, 0x88, 0x2c, 0x85, 0xb0, 0x68, 0x53, 0x53, 0xde, 0xb7};
static const uint8_t gcm_x2[EG_BYTES] =
  {0xf3, 0x8c, 0xbb, 0x1a, 0xd6, 0x92, 0x23, 0xdc, 0xc3, 0x45, 0x7a, 0xe5, 0xb6, 0xb0, 0xf8, 0x85};

static void test_known_answers(void) {
  for (unsigned op = 0; op < NUM_OPS; op++) {
    if (!op_supported(op)) {
      continue;
    }
    // Element group 0 computes X1 = (0 ^ C) * H and element group 1 computes
    // X2 = (X1 ^ len) * H. vgmul is given the sums. Only the .vv forms read
    // the second element group of vs2.
    vgroup_t vd, vs1, vs2, expected, result;
    for (unsigned i = 0; i < EG_BYTES; i++) {
      vd.b[i] = vs1.b[i] = vs1.b[EG_BYTES + i] = 0;
      vs2.b[i] = gcm_h[i];
      vs2.b[EG_BYTES + i] = OP_IS_VS(op) ? 0xa5 : gcm_h[i];
      if (OP_IS_VGHSH(op)) {
        vs1.b[i] = gcm_c[i];
        vd.b[EG_BYTES + i] = gcm_x1[i];
        vs1.b[EG_BYTES + i] = gcm_len[i];
      } else {
        vd.b[i] = gcm_c[i];
        vd.b[EG_BYTES + i] = gcm_x1[i] ^ gcm_len[i];
      }
      expected.b[i] = gcm_x1[i];
      expected.b[EG_BYTES + i] = gcm_x2[i];
    }
    unsigned long cause = run_insn(INSN(op), VTYPE_E32 | VTYPE_M8, 8, 0, TWO_EG_BYTES / 4, &vd, &vs1, &vs2, &result);
    if (cause != NO_TRAP || !equal_bytes(&result, &expected, TWO_EG_BYTES)) {
      printf("known answers: op %u: mcause %ld\n", op, (long)cause);
      FAIL();
    }
  }
}

// ---------------------------------------------------------------------------
// Every LMUL, with vl covering the whole register group, or its first
// MAX_ELEMENT_GROUPS element groups. The .vs forms use element group 0 of vs2
// throughout. At the first LMUL that has two element
// groups, also vl=0, a tail and a non-zero vstart: element groups outside
// [vstart / 4, vl / 4) are unchanged.

#define MAX_ELEMENT_GROUPS 4

static void test_element_groups(void) {
  static const struct {
    unsigned long vtype;
    unsigned vlen_multiple_x2; // 2 * LMUL
  } lmuls[] = {{VTYPE_MF2, 1}, {VTYPE_M1, 2}, {VTYPE_M2, 4}, {VTYPE_M4, 8}, {VTYPE_M8, 16}};
  int variants_done = 0;

  rng_state = 0x1915c0deu;
  for (unsigned l = 0; l < sizeof(lmuls) / sizeof(lmuls[0]); l++) {
    // An element group must fit in LMUL * VLEN bits, otherwise the encoding
    // is reserved. It is also reserved if vtype.vill is set.
    unsigned groups = 0;
    if (vtype_supported(VTYPE_E32 | lmuls[l].vtype)) {
      groups = vlenb * lmuls[l].vlen_multiple_x2 / 2 / EG_BYTES;
    }
    unsigned bytes = groups != 0 ? groups * EG_BYTES : TWO_EG_BYTES;
    unsigned variants = groups >= 2 && !variants_done ? 4 : 1;
    variants_done |= groups >= 2;
    for (unsigned op = 0; op < NUM_OPS; op++) {
      for (unsigned variant = 0; variant < variants; variant++) {
        unsigned vl = 4 * (groups < MAX_ELEMENT_GROUPS ? groups : MAX_ELEMENT_GROUPS), vstart = 0;
        if (variant == 1) {
          vl = 0;
        } else if (variant == 2) {
          vl -= 4; // the last element group is in the tail
        } else if (variant == 3) {
          vstart = 4; // the first element group is skipped
        }
        vgroup_t vd, vs1, vs2, expected, result;
        fill_random(&vd, bytes);
        fill_random(&vs1, bytes);
        fill_random(&vs2, bytes);
        model(op, vl, vstart, &vd, &vs1, &vs2, vs2.b, &expected, bytes);
        int legal = op_supported(op) && groups != 0 && (vstart == 0 || nonzero_vstart_supported);
        unsigned long cause =
          run_insn(INSN(op), VTYPE_E32 | lmuls[l].vtype, vl, vstart, bytes / 4, &vd, &vs1, &vs2, &result);
        if (legal ? (cause != NO_TRAP || !equal_bytes(&result, &expected, bytes))
                  : (cause != ILLEGAL_INSTRUCTION || !equal_bytes(&result, &vd, bytes))) {
          printf(
            "element groups: op %u 2*LMUL=%u vl=%u vstart=%u: mcause %ld\n",
            op,
            lmuls[l].vlen_multiple_x2,
            vl,
            vstart,
            (long)cause
          );
          FAIL();
        }
      }
    }
  }
}

// ---------------------------------------------------------------------------
// The scalar element group of the .vs forms occupies ceil(128 / VLEN)
// registers. It need not be aligned to LMUL: with LMUL=8, use the second
// possible position in the v24-v31 group.

static unsigned scalar_registers(void) {
  return vlenb >= EG_BYTES ? 1 : EG_BYTES / vlenb;
}

static void test_scalar_position(void) {
  rng_state = 0x5ca1a2u;
  for (unsigned op = VGHSH_VS; ZVKGS && op < NUM_OPS; op++) {
    unsigned offset = scalar_registers();
    vgroup_t vd, vs1, vs2, expected, result;
    fill_random(&vd, ALL_BYTES);
    fill_random(&vs1, ALL_BYTES);
    fill_random(&vs2, ALL_BYTES);
    model(op, 8, 0, &vd, &vs1, &vs2, &vs2.b[offset * vlenb], &expected, ALL_BYTES);
    unsigned long cause = run_insn(
      encode(op, 1, VD, VS2 + offset, VS1),
      VTYPE_E32 | VTYPE_M8,
      8,
      0,
      ALL_BYTES / 4,
      &vd,
      &vs1,
      &vs2,
      &result
    );
    if (cause != NO_TRAP || !equal_bytes(&result, &expected, ALL_BYTES)) {
      printf("scalar position: op %u: mcause %ld\n", op, (long)cause);
      FAIL();
    }
  }
}

// ---------------------------------------------------------------------------
// Reserved encodings raise an illegal-instruction exception and leave vd
// unchanged. Only v8 and the registers after it that hold the first two
// element groups are checked.

static void check_trap(int line, int trap_expected, uint32_t insn, unsigned long vtype, unsigned vl, unsigned vstart) {
  static const vgroup_t zero;
  vgroup_t vd, result;
  for (unsigned i = 0; i < TWO_EG_BYTES; i++) {
    vd.b[i] = (uint8_t)(0x11 * i + 1);
  }
  unsigned long cause = run_insn(insn, vtype, vl, vstart, TWO_EG_BYTES / 4, &vd, &zero, &zero, &result);
  if (trap_expected ? (cause != ILLEGAL_INSTRUCTION || !equal_bytes(&result, &vd, TWO_EG_BYTES)) : cause != NO_TRAP) {
    printf(
      "line %d: insn 0x%08x vtype 0x%lx vl %u vstart %u: mcause %ld, expected %s\n",
      line,
      (unsigned)insn,
      vtype,
      vl,
      vstart,
      (long)cause,
      trap_expected ? "an illegal instruction" : "no trap"
    );
    failures++;
    last_failure_line = line;
  }
}
#define LEGAL(insn, vtype, vl, vstart) check_trap(__LINE__, 0, insn, vtype, vl, vstart)
#define ILLEGAL(insn, vtype, vl, vstart) check_trap(__LINE__, 1, insn, vtype, vl, vstart)
#define LEGAL_IF(cond, insn, vtype, vl, vstart) check_trap(__LINE__, !(cond), insn, vtype, vl, vstart)

static void test_illegal(void) {
  const unsigned long m8 = VTYPE_E32 | VTYPE_M8, m4 = VTYPE_E32 | VTYPE_M4;
  const unsigned sreg = scalar_registers();

  for (unsigned op = 0; op < NUM_OPS; op++) {
    // Without Zvkgs the .vs encodings are reserved.
    if (!op_supported(op)) {
      ILLEGAL(INSN(op), m8, 8, 0);
      ILLEGAL(INSN(op), m8, 0, 0);
      continue;
    }
    LEGAL(INSN(op), m8, 8, 0);

    // There are no masked forms.
    ILLEGAL(encode(op, 0, VD, VS2, VS1), m8, 8, 0);

    // SEW must be 32. If ELEN is 32 then SEW=64 sets vtype.vill.
    ILLEGAL(INSN(op), VTYPE_E8 | VTYPE_M8, 8, 0);
    ILLEGAL(INSN(op), VTYPE_E16 | VTYPE_M8, 8, 0);
    ILLEGAL(INSN(op), VTYPE_E64 | VTYPE_M8, 8, 0);

    // vtype.vill is set.
    ILLEGAL(INSN(op), VTYPE_E32 | VTYPE_RESERVED_LMUL, 8, 0);

    // vl and vstart must be multiples of EGS=4.
    ILLEGAL(INSN(op), m8, 6, 0);
    ILLEGAL(INSN(op), m8, 8, 2);
    LEGAL_IF(nonzero_vstart_supported, INSN(op), m8, 8, 4);

    // vd and vs1 must be multiples of LMUL.
    LEGAL(encode(op, 1, 12, VS2, 20), m4, 4, 0);
    ILLEGAL(encode(op, 1, 10, VS2, 20), m4, 4, 0);
    LEGAL_IF(!OP_IS_VGHSH(op), encode(op, 1, 12, VS2, 18), m4, 4, 0);

    if (!OP_IS_VS(op)) {
      // vs2 must be a multiple of LMUL, and may be vd or vs1.
      ILLEGAL(encode(op, 1, VD, 26, VS1), m4, 4, 0);
      LEGAL(encode(op, 1, VD, VD, VS1), m4, 4, 0);
      LEGAL(encode(op, 1, VD, VS1, VS1), m4, 4, 0);
      continue;
    }

    // vs2 is a scalar element group of sreg registers. It cannot overlap
    // the vd register group, here v8-v11.
    ILLEGAL(encode(op, 1, 8, 8, VS1), m4, 4, 0);
    ILLEGAL(encode(op, 1, 8, 12 - sreg, VS1), m4, 4, 0);
    LEGAL(encode(op, 1, 8, 12, VS1), m4, 4, 0);
    LEGAL(encode(op, 1, 8, 4, VS1), m4, 4, 0);
    LEGAL(encode(op, 1, 8, 8 - sreg, VS1), m4, 4, 0);

    // vs2 must be a multiple of sreg, but not of LMUL.
    LEGAL_IF(sreg == 1, encode(op, 1, 8, 7, VS1), m4, 4, 0);
    LEGAL_IF(sreg == 1, encode(op, 1, 8, 13, VS1), m4, 4, 0);
    LEGAL_IF(sreg <= 2, encode(op, 1, 8, 14, VS1), m4, 4, 0);

    // vs2 may overlap vs1.
    LEGAL(encode(op, 1, VD, VS1, VS1), m4, 4, 0);
    LEGAL(encode(op, 1, VD, VS1 + 4 - sreg, VS1), m4, 4, 0);
  }
}

// ---------------------------------------------------------------------------
// Pseudo-random sweep over two element groups. The results are compared
// against the bit-serial model above and their FNV-1a hashes against those
// of an independent model.

#define SWEEP_ITERATIONS 8

// Indexed by the operation.
static const uint32_t sweep_hashes[NUM_OPS] = {0x504d2953, 0xdca11540, 0x7fb42a6c, 0xd54b3944};

static void test_sweep(void) {
  for (unsigned op = 0; op < NUM_OPS; op++) {
    if (!op_supported(op)) {
      continue;
    }
    uint32_t hash = 2166136261u;
    unsigned mismatches = 0;
    rng_state = 0x2545f491u + op;
    for (unsigned iteration = 0; iteration < SWEEP_ITERATIONS; iteration++) {
      vgroup_t vd, vs1, vs2, expected, result;
      fill_random(&vd, TWO_EG_BYTES);
      fill_random(&vs1, TWO_EG_BYTES);
      fill_random(&vs2, TWO_EG_BYTES);
      model(op, 8, 0, &vd, &vs1, &vs2, vs2.b, &expected, TWO_EG_BYTES);
      unsigned long cause = run_insn(INSN(op), VTYPE_E32 | VTYPE_M8, 8, 0, TWO_EG_BYTES / 4, &vd, &vs1, &vs2, &result);
      if (cause != NO_TRAP || !equal_bytes(&result, &expected, TWO_EG_BYTES)) {
        mismatches++;
      }
      for (unsigned i = 0; i < TWO_EG_BYTES; i++) {
        hash = (hash ^ result.b[i]) * 16777619u;
      }
    }
    if (mismatches != 0 || hash != sweep_hashes[op]) {
      printf("sweep: op %u: %u mismatches, hash 0x%08x\n", op, mismatches, (unsigned)hash);
      FAIL();
    }
  }
}

int main(void) {
  unsigned long vs = MSTATUS_VS;
  __asm__ volatile("csrs mstatus, %0" : : "r"(vs));

  unsigned long vlenb_csr;
  __asm__ volatile("csrr %0, vlenb" : "=r"(vlenb_csr));
  vlenb = (unsigned)vlenb_csr;
  if (vlenb < 4 || vlenb > MAX_VLENB) {
    printf("unsupported VLEN: %u bytes\n", vlenb);
    return 1;
  }

  probe_nonzero_vstart();
  test_known_answers();
  test_element_groups();
  test_scalar_position();
  test_illegal();
  test_sweep();

  if (failures != 0) {
    printf("%u checks failed, the last one at line %d\n", failures, last_failure_line);
  }
  return failures != 0;
}
