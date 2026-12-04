"""Floating-point audit: the list of test cases (single source of truth).

Each case runs ONE RISC-V F-extension instruction on fixed 32-bit input
patterns, with an explicit (static) rounding mode where the instruction has
one, and stores the raw result bits. gen.py turns this list into C code for
the Spike and Arches wrappers; compare.py uses the same list to label results.

  kind    instruction form                                result
  ----    ----------------                                ------
  fp2     op.s  rd, rs1, rs2[, rm]     (float, float)     float bits
  fp3     op.s  rd, rs1, rs2, rs3, rm  (fused mul-add)    float bits
  fp1     op.s  rd, rs1[, rm]          (fsqrt)            float bits
  cmp     op.s  rd(int), rs1, rs2      (feq/flt/fle)      integer
  cls     fclass.s rd(int), rs1                           integer
  f2i     fcvt.{w,wu,l,lu}.s rd(int), rs1, rm             integer (64-bit cases store 2 words: lo, hi)
  i2f     fcvt.s.{w,wu} rd, rs1(int), rm                  float bits
  flags   any of the above, run between `fsflags x0` and `frflags` -> stores fflags   (CSR group)
  dyn     fp2 with rm=dyn after `fsrmi <mode>`                                         (CSR group)

`expect` is what the RISC-V spec / IEEE 754 says (my reading); Spike is the
authority, and compare.py flags any case where Spike disagrees with `expect`.
"""

# ---- input bit patterns (IEEE 754 binary32) ----
ONE      = 0x3F800000  # 1.0
NONE_    = 0xBF800000  # -1.0
TWO      = 0x40000000  # 2.0
THREE    = 0x40400000  # 3.0
HALF     = 0x3F000000  # 0.5
TWO_P_M24 = 0x33800000 # 2^-24 (half an ulp of 1.0)
NTWO_P_M24 = 0xB3800000
A        = 0x3F800800  # 1 + 2^-12   (A*A = 1 + 2^-11 + 2^-24: needs 25 bits)
C        = 0x3F801000  # 1 + 2^-11
NC       = 0xBF801000  # -(1 + 2^-11)
FLT_MAX  = 0x7F7FFFFF
NFLT_MAX = 0xFF7FFFFF
INF      = 0x7F800000
NINF     = 0xFF800000
QNAN     = 0x7FC00000  # canonical quiet NaN (RISC-V)
QNAN_PL  = 0x7FC12345  # quiet NaN with a payload
SNAN     = 0x7F800001  # signaling NaN
PZERO    = 0x00000000
NZERO    = 0x80000000
MINNORM  = 0x00800000  # smallest normal 2^-126
MINSUB   = 0x00000001  # smallest subnormal 2^-149
TWO_P_M100 = 0x0D800000  # 2^-100 (2^-100 * 2^-100 underflows)
F2_5     = 0x40200000  # 2.5
FN2_5    = 0xC0200000  # -2.5
F1E10    = 0x501502F9  # 1e10 (too big for int32)
FN1E10   = 0xD01502F9
FN0_5    = 0xBF000000  # -0.5
FN3      = 0xC0400000  # -3.0
F3E9     = 0x4F32D05E  # ~3e9 (fits uint32, not int32)

M32 = 0xFFFFFFFF

def case(name, kind, op, rm, ins, expect, note=""):
    return dict(name=name, kind=kind, op=op, rm=rm, ins=ins, expect=expect, note=note)

# =========================== SHARED: run on Spike AND Arches ===========================
SHARED = [
    # --- static rounding modes on an exact tie: 1 + 2^-24 is exactly halfway between 1 and next float
    case("add_tie_rne", "fp2", "fadd.s", "rne", [ONE, TWO_P_M24], 0x3F800000, "tie -> even (1.0)"),
    case("add_tie_rtz", "fp2", "fadd.s", "rtz", [ONE, TWO_P_M24], 0x3F800000, "toward zero"),
    case("add_tie_rdn", "fp2", "fadd.s", "rdn", [ONE, TWO_P_M24], 0x3F800000, "toward -inf"),
    case("add_tie_rup", "fp2", "fadd.s", "rup", [ONE, TWO_P_M24], 0x3F800001, "toward +inf"),
    case("add_tie_rmm", "fp2", "fadd.s", "rmm", [ONE, TWO_P_M24], 0x3F800001, "tie -> away from zero"),
    case("add_neg_tie_rdn", "fp2", "fadd.s", "rdn", [NONE_, NTWO_P_M24], 0xBF800001, "-1 - 2^-24 toward -inf"),
    case("add_neg_tie_rup", "fp2", "fadd.s", "rup", [NONE_, NTWO_P_M24], 0xBF800000, "-1 - 2^-24 toward +inf"),
    # --- 1/3 is not representable: the 4 directed modes pick different neighbours
    case("div_third_rne", "fp2", "fdiv.s", "rne", [ONE, THREE], 0x3EAAAAAB),
    case("div_third_rtz", "fp2", "fdiv.s", "rtz", [ONE, THREE], 0x3EAAAAAA),
    case("div_third_rdn", "fp2", "fdiv.s", "rdn", [ONE, THREE], 0x3EAAAAAA),
    case("div_third_rup", "fp2", "fdiv.s", "rup", [ONE, THREE], 0x3EAAAAAB),
    case("sqrt2_rne", "fp1", "fsqrt.s", "rne", [TWO], 0x3FB504F3),
    case("sqrt2_rup", "fp1", "fsqrt.s", "rup", [TWO], 0x3FB504F4, "sqrt(2) rounded up"),
    # --- overflow: result depends on rounding mode (inf vs FLT_MAX)
    case("mul_ovf_rne", "fp2", "fmul.s", "rne", [FLT_MAX, TWO], INF),
    case("mul_ovf_rtz", "fp2", "fmul.s", "rtz", [FLT_MAX, TWO], FLT_MAX, "overflow toward zero -> FLT_MAX"),
    case("mul_ovf_rdn", "fp2", "fmul.s", "rdn", [FLT_MAX, TWO], FLT_MAX),
    case("mul_ovf_rup", "fp2", "fmul.s", "rup", [FLT_MAX, TWO], INF),
    case("mul_novf_rdn", "fp2", "fmul.s", "rdn", [NFLT_MAX, TWO], NINF),
    case("mul_novf_rtz", "fp2", "fmul.s", "rtz", [NFLT_MAX, TWO], NFLT_MAX),
    # --- underflow / subnormals
    case("mul_unf_rne", "fp2", "fmul.s", "rne", [TWO_P_M100, TWO_P_M100], PZERO, "2^-200 -> 0"),
    case("mul_unf_rup", "fp2", "fmul.s", "rup", [TWO_P_M100, TWO_P_M100], MINSUB, "2^-200 rounded up -> smallest subnormal"),
    case("mul_subnormal", "fp2", "fmul.s", "rne", [MINNORM, HALF], 0x00400000, "exact subnormal result"),
    # --- fused multiply-add: A*A = 1 + 2^-11 + 2^-24 needs 25 bits; fused keeps the 2^-24
    case("fmadd_fused",  "fp3", "fmadd.s",  "rne", [A, A, NC], TWO_P_M24, "a*b+c rounded once; (a*b)+c would give 0"),
    case("fmsub_fused",  "fp3", "fmsub.s",  "rne", [A, A, C],  TWO_P_M24, "a*b-c"),
    case("fnmadd_fused", "fp3", "fnmadd.s", "rne", [A, A, NC], NTWO_P_M24, "-(a*b)-c"),
    case("fnmsub_fused", "fp3", "fnmsub.s", "rne", [A, A, C],  NTWO_P_M24, "-(a*b)+c"),
    # --- NaN results: RISC-V always returns the canonical NaN 0x7FC00000 (x86 default NaN is 0xFFC00000)
    case("div_0_0",      "fp2", "fdiv.s", "rne", [PZERO, PZERO], QNAN, "0/0"),
    case("sub_inf_inf",  "fp2", "fsub.s", "rne", [INF, INF], QNAN, "inf - inf"),
    case("mul_0_inf",    "fp2", "fmul.s", "rne", [PZERO, INF], QNAN, "0 * inf (ray-box slab tests)"),
    case("sqrt_neg",     "fp1", "fsqrt.s", "rne", [NONE_], QNAN, "sqrt(-1)"),
    case("add_nan_payload", "fp2", "fadd.s", "rne", [QNAN_PL, ONE], QNAN, "payload NOT propagated in RISC-V"),
    case("add_snan",     "fp2", "fadd.s", "rne", [SNAN, ONE], QNAN, "signaling NaN -> canonical qNaN"),
    # --- division by zero
    case("div_1_p0", "fp2", "fdiv.s", "rne", [ONE, PZERO], INF),
    case("div_1_n0", "fp2", "fdiv.s", "rne", [ONE, NZERO], NINF),
    case("div_n1_p0", "fp2", "fdiv.s", "rne", [NONE_, PZERO], NINF),
    # --- signed zero in add
    case("add_n0_p0_rne", "fp2", "fadd.s", "rne", [NZERO, PZERO], PZERO, "x + (-x) = +0 ..."),
    case("add_n0_p0_rdn", "fp2", "fadd.s", "rdn", [NZERO, PZERO], NZERO, "... except toward -inf: -0"),
    case("add_n0_n0",     "fp2", "fadd.s", "rne", [NZERO, NZERO], NZERO),
    # --- min/max: one NaN -> return the other; -0 < +0
    case("min_nan_1", "fp2", "fmin.s", None, [QNAN, ONE], ONE),
    case("min_1_nan", "fp2", "fmin.s", None, [ONE, QNAN], ONE),
    case("max_nan_1", "fp2", "fmax.s", None, [QNAN, ONE], ONE),
    case("max_1_nan", "fp2", "fmax.s", None, [ONE, QNAN], ONE),
    case("min_nan_nan", "fp2", "fmin.s", None, [QNAN_PL, QNAN_PL], QNAN, "both NaN -> canonical NaN"),
    case("min_snan_1", "fp2", "fmin.s", None, [SNAN, ONE], ONE),
    case("min_n0_p0", "fp2", "fmin.s", None, [NZERO, PZERO], NZERO),
    case("min_p0_n0", "fp2", "fmin.s", None, [PZERO, NZERO], NZERO),
    case("max_n0_p0", "fp2", "fmax.s", None, [NZERO, PZERO], PZERO),
    case("max_p0_n0", "fp2", "fmax.s", None, [PZERO, NZERO], PZERO),
    # --- comparisons with NaN and signed zero
    case("feq_nan_nan", "cmp", "feq.s", None, [QNAN, QNAN], 0),
    case("flt_nan_1",   "cmp", "flt.s", None, [QNAN, ONE], 0),
    case("fle_1_nan",   "cmp", "fle.s", None, [ONE, QNAN], 0),
    case("feq_n0_p0",   "cmp", "feq.s", None, [NZERO, PZERO], 1, "-0 == +0"),
    # --- float -> int: rounding mode and saturation
    case("cvt_w_2.5_rne", "f2i", "fcvt.w.s", "rne", [F2_5], 2),
    case("cvt_w_2.5_rtz", "f2i", "fcvt.w.s", "rtz", [F2_5], 2),
    case("cvt_w_2.5_rup", "f2i", "fcvt.w.s", "rup", [F2_5], 3),
    case("cvt_w_2.5_rmm", "f2i", "fcvt.w.s", "rmm", [F2_5], 3),
    case("cvt_w_-2.5_rne", "f2i", "fcvt.w.s", "rne", [FN2_5], (-2) & M32),
    case("cvt_w_-2.5_rdn", "f2i", "fcvt.w.s", "rdn", [FN2_5], (-3) & M32),
    case("cvt_w_nan",   "f2i", "fcvt.w.s", "rtz", [QNAN], 0x7FFFFFFF, "NaN -> 2^31-1"),
    case("cvt_w_1e10",  "f2i", "fcvt.w.s", "rtz", [F1E10], 0x7FFFFFFF, "saturate"),
    case("cvt_w_-1e10", "f2i", "fcvt.w.s", "rtz", [FN1E10], 0x80000000, "saturate"),
    case("cvt_w_inf",   "f2i", "fcvt.w.s", "rtz", [INF], 0x7FFFFFFF),
    case("cvt_w_-inf",  "f2i", "fcvt.w.s", "rtz", [NINF], 0x80000000),
    case("cvt_wu_-1",   "f2i", "fcvt.wu.s", "rtz", [NONE_], 0, "negative -> 0"),
    case("cvt_wu_-0.5", "f2i", "fcvt.wu.s", "rtz", [FN0_5], 0),
    case("cvt_wu_3e9",  "f2i", "fcvt.wu.s", "rtz", [F3E9], None, "fits uint32; rv64 stores it sign-extended"),
    case("cvt_l_-1",    "f2i", "fcvt.l.s", "rtz", [NONE_], (-1) & 0xFFFFFFFFFFFFFFFF, "64-bit signed"),
    case("cvt_l_-3",    "f2i", "fcvt.l.s", "rtz", [FN3], (-3) & 0xFFFFFFFFFFFFFFFF),
    case("cvt_l_nan",   "f2i", "fcvt.l.s", "rtz", [QNAN], 0x7FFFFFFFFFFFFFFF),
    case("cvt_lu_-1",   "f2i", "fcvt.lu.s", "rtz", [NONE_], 0),
    # --- int -> float: rounding of integers above 2^24
    case("cvt_s_w_2^24+1_rne", "i2f", "fcvt.s.w", "rne", [16777217], 0x4B800000, "tie -> even"),
    case("cvt_s_w_2^24+1_rup", "i2f", "fcvt.s.w", "rup", [16777217], 0x4B800001),
    case("cvt_s_w_2^24+3_rne", "i2f", "fcvt.s.w", "rne", [16777219], 0x4B800002, "tie -> even (up)"),
    case("cvt_s_wu_max_rne",   "i2f", "fcvt.s.wu", "rne", [0xFFFFFFFF], 0x4F800000, "4294967295 -> 2^32"),
    # --- fclass (Arches decodes it as fmv.x.w: see riscv.cpp:726)
    case("fclass_-inf",  "cls", "fclass.s", None, [NINF],  1 << 0),
    case("fclass_-1",    "cls", "fclass.s", None, [NONE_], 1 << 1),
    case("fclass_-0",    "cls", "fclass.s", None, [NZERO], 1 << 3),
    case("fclass_+0",    "cls", "fclass.s", None, [PZERO], 1 << 4),
    case("fclass_+sub",  "cls", "fclass.s", None, [MINSUB], 1 << 5),
    case("fclass_+inf",  "cls", "fclass.s", None, [INF],   1 << 7),
    case("fclass_snan",  "cls", "fclass.s", None, [SNAN],  1 << 8),
    case("fclass_qnan",  "cls", "fclass.s", None, [QNAN],  1 << 9),
]

# ====================== CSR GROUP: Spike only (Arches crashes on CSR access) ======================
# fflags bits: NX=1 inexact, UF=2 underflow, OF=4 overflow, DZ=8 divide-by-zero, NV=16 invalid
NX, UF, OF, DZ, NV = 1, 2, 4, 8, 16
CSR = [
    case("flags_exact",     "flags", "fadd.s", "rne", [ONE, TWO], 0, "1+2: no flags"),
    case("flags_inexact",   "flags", "fdiv.s", "rne", [ONE, THREE], NX),
    case("flags_divzero",   "flags", "fdiv.s", "rne", [ONE, PZERO], DZ),
    case("flags_0_0",       "flags", "fdiv.s", "rne", [PZERO, PZERO], NV),
    case("flags_overflow",  "flags", "fmul.s", "rne", [FLT_MAX, TWO], OF | NX),
    case("flags_underflow", "flags", "fmul.s", "rne", [TWO_P_M100, TWO_P_M100], UF | NX),
    case("flags_sqrt_neg",  "flags", "fsqrt.s", "rne", [NONE_], NV),
    case("flags_flt_qnan",  "flags", "flt.s", None, [QNAN, ONE], NV, "flt/fle signal on quiet NaN"),
    case("flags_feq_qnan",  "flags", "feq.s", None, [QNAN, ONE], 0, "feq is quiet"),
    case("flags_min_snan",  "flags", "fmin.s", None, [SNAN, ONE], NV),
    case("flags_cvt_nan",   "flags", "fcvt.w.s", "rtz", [QNAN], NV),
    case("flags_cvt_2.5",   "flags", "fcvt.w.s", "rtz", [F2_5], NX),
    case("dyn_tie_rtz", "dyn", "fadd.s", "rtz", [ONE, TWO_P_M24], 0x3F800000, "frm=rtz, rm=dyn"),
    case("dyn_tie_rup", "dyn", "fadd.s", "rup", [ONE, TWO_P_M24], 0x3F800001, "frm=rup, rm=dyn"),
    case("dyn_div_rdn", "dyn", "fdiv.s", "rdn", [ONE, THREE], 0x3EAAAAAA, "frm=rdn, rm=dyn"),
]

def words(c):
    """How many 32-bit result words a case stores."""
    return 2 if c["op"] in ("fcvt.l.s", "fcvt.lu.s") else 1
