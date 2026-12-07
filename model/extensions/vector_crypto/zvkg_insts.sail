// =======================================================================================
// This Sail RISC-V architecture model, comprising all files and
// directories except where otherwise noted is subject the BSD
// two-clause license in the LICENSE file.
//
// SPDX-License-Identifier: BSD-2-Clause
// =======================================================================================

function clause currentlyEnabled(Ext_Zvkg) = hartSupports(Ext_Zvkg) & currentlyEnabled(Ext_Zve32x)
function clause currentlyEnabled(Ext_Zvkgs) = hartSupports(Ext_Zvkgs) & currentlyEnabled(Ext_Zvkg)

// Zvkg defines the vector-vector (.vv) forms of vghsh and vgmul, and Zvkgs
// the vector-scalar (.vs) forms, in which vs2 is a scalar element group.
private function zvkg_form_enabled(form : zvkg_form) -> bool =
  match form {
    ZVKG_VV => currentlyEnabled(Ext_Zvkg),
    ZVKG_VS => currentlyEnabled(Ext_Zvkgs),
  }

// The vs2 operand is a register group in the .vv forms, and is checked with
// vs1 and vd. In the .vs forms it is a scalar element group, which must be
// aligned to its own EMUL and must not overlap vd.
private function zvkg_valid_vs2(form : zvkg_form, vs2 : vregidx, vd : vregidx) -> bool = {
  let LMUL_pow = get_lmul_pow();
  match form {
    ZVKG_VV => valid_reg_group(vs2, LMUL_pow),
    ZVKG_VS => zvk_valid_scalar_eg(vs2, vd, LMUL_pow, 128),
  }
}

// The index of the vs2 element group used for element group i of vd.
private function zvkg_vs2_index(form : zvkg_form, i : nat) -> nat =
  match form {
    ZVKG_VV => i,
    ZVKG_VS => 0,
  }

union clause instruction = VGHSH : (zvkg_form, vregidx, vregidx, vregidx)

mapping encdec_vghsh : zvkg_form <-> bits(6) = {
  ZVKG_VV <-> 0b101100,
  ZVKG_VS <-> 0b100011,
}

$[wavedrom "VGHSH.OP _ _ _ OPMVV _ OP-VE"]
mapping clause encdec = VGHSH(form, vs2, vs1, vd)
  <-> encdec_vghsh(form) @ 0b1 @ encdec_vreg(vs2) @ encdec_vreg(vs1) @ 0b010 @ encdec_vreg(vd) @ 0b1110111
  when zvkg_form_enabled(form) & get_sew() == 32 & zvk_check_encdec(128, 4)

function clause execute VGHSH(form, vs2, vs1, vd) = {
  let SEW      = get_sew();
  let LMUL_pow = get_lmul_pow();
  let num_elem = get_num_elem(LMUL_pow, SEW);

  if not(valid_reg_group(vs1, LMUL_pow)) |
     not(zvkg_valid_vs2(form, vs2, vd)) |
     not(valid_reg_group(vd, LMUL_pow))
  then return Illegal_Instruction();

  assert(SEW == 32);

  let vs1_val = read_vreg(num_elem, SEW, LMUL_pow, vs1);
  let vd_val  = read_vreg(num_elem, SEW, LMUL_pow, vd);

  let eg_len   = (unsigned(vl) / 4);
  let eg_start = (unsigned(vstart) / 4);

  foreach (i from eg_start to (eg_len - 1)) {
    assert(i * 4 + 3 < num_elem);

    let Y : bits(128) = get_velem_quad(vd_val, i);
    let X : bits(128) = get_velem_quad(vs1_val, i);
    var H : bits(128) = brev8(zvk_read_eg128(vs2, zvkg_vs2_index(form, i)));

    var Z : bits(128) = zeros();
    let S : bits(128) = brev8(Y ^ X);

    foreach (b from 0 to 127) {
      if S[b] == 0b1 then Z = Z ^ H;

      let reduce = H[127] == 0b1;
      H = H << 1;
      if reduce then H = H[127..8] @ (H[7..0] ^ 0x87);
    };

    write_velem_quad(vd, SEW, brev8(Z), i);
  };

  set_vstart(zeros());
  RETIRE_SUCCESS
}

mapping vghsh_mnemonic : zvkg_form <-> string = {
  ZVKG_VV <-> "vghsh.vv",
  ZVKG_VS <-> "vghsh.vs",
}

mapping clause assembly = VGHSH(form, vs2, vs1, vd)
  <-> vghsh_mnemonic(form) ^ spc() ^ vreg_name(vd) ^ sep() ^ vreg_name(vs2) ^ sep() ^ vreg_name(vs1)

union clause instruction = VGMUL : (zvkg_form, vregidx, vregidx)

mapping encdec_vgmul : zvkg_form <-> bits(6) = {
  ZVKG_VV <-> 0b101000,
  ZVKG_VS <-> 0b101001,
}

$[wavedrom "VGMUL.OP _ _ _ OPMVV _ OP-VE"]
mapping clause encdec = VGMUL(form, vs2, vd)
  <-> encdec_vgmul(form) @ 0b1 @ encdec_vreg(vs2) @ 0b10001 @ 0b010 @ encdec_vreg(vd) @ 0b1110111
  when zvkg_form_enabled(form) & get_sew() == 32 & zvk_check_encdec(128, 4)

function clause execute VGMUL(form, vs2, vd) = {
  let SEW      = get_sew();
  let LMUL_pow = get_lmul_pow();
  let num_elem = get_num_elem(LMUL_pow, SEW);

  if not(zvkg_valid_vs2(form, vs2, vd)) |
     not(valid_reg_group(vd, LMUL_pow))
  then return Illegal_Instruction();

  assert(SEW == 32);

  let vd_val  = read_vreg(num_elem, SEW, LMUL_pow, vd);

  let eg_len   = (unsigned(vl) / 4);
  let eg_start = (unsigned(vstart) / 4);

  foreach (i from eg_start to (eg_len - 1)) {
    assert(i * 4 + 3 < num_elem);

    let Y : bits(128) = brev8(get_velem_quad(vd_val, i));
    var H : bits(128) = brev8(zvk_read_eg128(vs2, zvkg_vs2_index(form, i)));
    var Z : bits(128) = zeros();

    foreach (b from 0 to 127) {
      if Y[b] == 0b1 then Z = Z ^ H;

      let reduce = H[127] == 0b1;
      H = H << 1;
      if reduce then H = H[127..8] @ (H[7..0] ^ 0x87);
    };

    write_velem_quad(vd, SEW, brev8(Z), i);
  };

  set_vstart(zeros());
  RETIRE_SUCCESS
}

mapping vgmul_mnemonic : zvkg_form <-> string = {
  ZVKG_VV <-> "vgmul.vv",
  ZVKG_VS <-> "vgmul.vs",
}

mapping clause assembly = VGMUL(form, vs2, vd)
  <-> vgmul_mnemonic(form) ^ spc() ^ vreg_name(vd) ^ sep() ^ vreg_name(vs2)
