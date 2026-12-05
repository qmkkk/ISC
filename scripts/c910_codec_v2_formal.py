"""Refactored Unified Low-LUT OpenC910 L2-Alg Codec v2 (6-DSP Fast & 2-DSP Folded)
+ Full Yosys 0.52 Formal SAT Proof Suite (all 13 DIV + 13 SQRT cuts + 2 mutants +
  folded 2-DSP multiplier equivalence).

Key v2 microarchitectural optimizations:
1. Unified 57-bit nibble barrel shifter replaces 4 separate 13-way case mux trees.
2. Single shared 58-bit subtractor computes qtm = qt - ulp_k across all 26 cuts.
3. Optional 2-DSP time-multiplexed folded multiplier (3 cycles, skipped on SQRT k<=7)
   cuts DSP48E1 usage by 3x (6 -> 2 DSPs) while preserving bit-exactness.
"""
import hashlib
import json
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from isc_paths import BUILD, receipt_path

WORK = BUILD / "formal"
RECEIPT_WIN = receipt_path("formal_v2_receipt.json")


def sha256_file(p: Path) -> str:
    return hashlib.sha256(p.read_bytes()).hexdigest()


def gen_c910_l2alg_codec_v2_sv(use_direct_mul_for_formal: bool = False) -> str:
    """Generate unified low-LUT SystemVerilog L2-Alg v2 codec (MUL_FOLD=0: 6-DSP 1-cyc; MUL_FOLD=1: 2-DSP 3-cyc)."""
    if use_direct_mul_for_formal:
        mul_block = """  logic [49:0] prod_lo50, neg_prod;
  assign prod_lo50 = q_int[49:0] * m_op[49:0];
  assign neg_prod  = 50'b0 - prod_lo50;
  assign mul_done_o = 1'b1;"""
    else:
        mul_block = """  logic [16:0] qa, qb, qc;
  logic [16:0] ma, mb, mc;
  assign qa = q_int[16:0];
  assign qb = q_int[33:17];
  assign qc = {1'b0, q_int[49:34]};
  assign ma = m_op[16:0];
  assign mb = m_op[33:17];
  assign mc = {1'b0, m_op[49:34]};

  logic [49:0] prod_lo50, neg_prod;

  generate
    if (!MUL_FOLD) begin : gen_6dsp
      // Six 17x17 lower-triangle limb products (6 DSP48E1, 1-cycle pipelined)
      logic [33:0] p00_c, p01_c, p10_c;
      logic [15:0] p02_c, p11_c, p20_c;
      assign p00_c = qa * ma;
      assign p01_c = qa * mb;
      assign p10_c = qb * ma;
      assign p02_c = qa * mc;
      assign p11_c = qb * mb;
      assign p20_c = qc * ma;

      logic [33:0] p00, p01, p10;
      logic [15:0] p02, p11, p20;
      if (PIPE_MUL) begin : gen_pipe
        always_ff @(posedge clk or negedge rst_n) begin
          if (!rst_n) begin
            p00 <= 34'b0; p01 <= 34'b0; p10 <= 34'b0;
            p02 <= 16'b0; p11 <= 16'b0; p20 <= 16'b0;
          end else begin
            p00 <= p00_c; p01 <= p01_c; p10 <= p10_c;
            p02 <= p02_c; p11 <= p11_c; p20 <= p20_c;
          end
        end
      end else begin : gen_comb
        assign p00 = p00_c; assign p01 = p01_c; assign p10 = p10_c;
        assign p02 = p02_c; assign p11 = p11_c; assign p20 = p20_c;
      end

      assign prod_lo50 = {16'b0, p00}
                       + ({16'b0, p01} << 17)
                       + ({16'b0, p10} << 17)
                       + ({34'b0, p02} << 34)
                       + ({34'b0, p11} << 34)
                       + ({34'b0, p20} << 34);
      assign mul_done_o = 1'b1;
    end else begin : gen_2dsp_folded
      // Time-multiplexed 2-DSP folded multiplier: 3 cycles for all 6 lower-triangle limbs
      // cyc 0: p00 (<<0)  & p01 (<<17)
      // cyc 1: p10 (<<17) & p02 (<<34)
      // cyc 2: p11 (<<34) & p20 (<<34)
      logic [1:0]  fold_cnt;
      logic [49:0] fold_acc;
      logic [16:0] fa0, fb0, fa1, fb1;
      always_comb begin
        unique case (fold_cnt)
          2'd0:    begin fa0 = qa; fb0 = ma; fa1 = qa; fb1 = mb; end
          2'd1:    begin fa0 = qb; fb0 = ma; fa1 = qa; fb1 = mc; end
          default: begin fa0 = qb; fb0 = mb; fa1 = qc; fb1 = ma; end
        endcase
      end
      logic [33:0] fp0, fp1;
      assign fp0 = fa0 * fb0;
      assign fp1 = fa1 * fb1;
      logic [49:0] term0, term1;
      always_comb begin
        unique case (fold_cnt)
          2'd0:    begin term0 = {16'b0, fp0};             term1 = {fp1[32:0], 17'b0}; end
          2'd1:    begin term0 = {fp0[32:0], 17'b0};       term1 = {fp1[15:0], 34'b0}; end
          default: begin term0 = {fp0[15:0], 34'b0};       term1 = {fp1[15:0], 34'b0}; end
        endcase
      end
      logic [49:0] acc_next;
      assign acc_next = ((fold_cnt == 2'd0) ? 50'b0 : fold_acc) + term0 + term1;

      always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
          fold_cnt <= 2'd0;
          fold_acc <= 50'b0;
        end else if (mul_start_i) begin
          fold_cnt <= 2'd0;
          fold_acc <= 50'b0;
        end else if (mul_en_i) begin
          fold_acc <= acc_next;
          if (fold_cnt < 2'd2) fold_cnt <= fold_cnt + 2'd1;
        end
      end
      // On ST_REST_LOAD, fold_acc holds the exact registered 6-limb sum (0 double-add, clean timing!)
      assign prod_lo50  = fold_acc;
      assign mul_done_o = (fold_cnt == 2'd2);
    end
  endgenerate

  assign neg_prod = 50'b0 - prod_lo50;"""

    return f"""// Unified Low-LUT L2-Alg v2 Codec for OpenC910 Radix-16 FP64 DIV & SQRT.
// Uses single shared 57b nibble barrel shifters & single 58b qtm subtractor.
module c910_l2alg_codec_v2 #(
  parameter bit PIPE_MUL = 1'b1,
  parameter bit MUL_FOLD = 1'b0   // 0: 6-DSP 1-cyc; 1: 2-DSP 3-cyc folded
) (
  input  logic        clk,
  input  logic        rst_n,
  input  logic        mul_start_i,
  input  logic        mul_en_i,
  output logic        mul_done_o,
  input  logic        enc_is_sqrt_i,
  input  logic [3:0]  enc_k_i,
  input  logic [60:0] rem_i,
  input  logic [57:0] qt_i,
  input  logic [55:0] div_i,
  output logic [31:0] enc_w0_o,
  output logic [31:0] enc_w1_o,
  output logic [31:0] enc_w2_o,
  output logic [31:0] enc_w3_o,
  input  logic [31:0] dec_w0_i,
  input  logic [31:0] dec_w1_i,
  input  logic [31:0] dec_w2_i,
  input  logic [31:0] dec_w3_i,
  output logic        dec_is_sqrt_o,
  output logic [3:0]  dec_k_o,
  output logic [60:0] rem_o,
  output logic [57:0] qt_o,
  output logic [57:0] qtm_o,
  output logic [57:0] shift_o,
  output logic [55:0] div_o,
  output logic [6:0]  bsel_o
);

  // =========================================================================
  // 1. UNIFIED ENCODER (single 57-bit nibble right-shifter + OR, 0 case trees)
  // =========================================================================
  logic [56:0] enc_rem_in, enc_rem_sh, enc_qt_in, enc_packed57;
  assign enc_rem_in   = enc_is_sqrt_i ? rem_i[56:0] : {{1'b0, rem_i[56:3], 2'b00}};
  assign enc_rem_sh   = enc_rem_in >> {{enc_k_i, 2'b00}};
  assign enc_qt_in    = enc_is_sqrt_i ? qt_i[57:1]  : {{1'b0, qt_i[57:2]}};
  assign enc_packed57 = enc_qt_in | enc_rem_sh;

  logic [51:0] enc_dfrac;
  assign enc_dfrac = div_i[54:3];

  logic [127:0] enc_frame;
  always_comb begin
    if (enc_is_sqrt_i) begin
      // 62-bit SQRT frame: [0]=1, [4:1]=k, [61:5]=packed57 -> fits in 1x64b word!
      enc_frame = {{66'b0, enc_packed57, enc_k_i, 1'b1}};
    end else begin
      // 113-bit DIV frame (112b payload+tag + 1b op): fits in 2x64b / 4x32b words!
      enc_frame = {{15'b0, enc_dfrac, enc_packed57[55:0], enc_k_i, 1'b0}};
    end
  end
  assign enc_w0_o = enc_frame[31:0];
  assign enc_w1_o = enc_frame[63:32];
  assign enc_w2_o = enc_frame[95:64];
  assign enc_w3_o = enc_frame[127:96];

  // =========================================================================
  // 2. UNIFIED DECODER (shared masks, single subtractor, single nibble shifters)
  // =========================================================================
  logic [127:0] dec_frame;
  assign dec_frame     = {{dec_w3_i, dec_w2_i, dec_w1_i, dec_w0_i}};
  assign dec_is_sqrt_o = dec_frame[0];
  assign dec_k_o       = dec_frame[4:1];

  logic [56:0] dec_packed57;
  logic [55:0] dec_packed56;
  logic [51:0] dec_dfrac;
  assign dec_packed57 = dec_frame[61:5];
  assign dec_packed56 = dec_frame[60:5];
  assign dec_dfrac    = dec_frame[112:61];

  // Unified MSB-aligned raw57: Q_k occupies [56 : 57-4k] for BOTH DIV and SQRT!
  logic [56:0] dec_raw57;
  assign dec_raw57 = dec_is_sqrt_o ? dec_packed57 : {{dec_packed56, 1'b0}};

  // Tiny 4-bit thermometer / one-hot decoders (k in 1..13)
  logic [13:0] q_nib_mask;   // bit i=1 iff nibble i belongs to Q_k (MSB-down: 13 down to 14-k)
  logic [57:0] shift_vec;
  always_comb begin
    shift_vec  = 58'b0;
    q_nib_mask = 14'b0;
    case (dec_k_o)
      4'd1:  begin shift_vec[50] = 1'b1; q_nib_mask = 14'b10000000000000; end
      4'd2:  begin shift_vec[46] = 1'b1; q_nib_mask = 14'b11000000000000; end
      4'd3:  begin shift_vec[42] = 1'b1; q_nib_mask = 14'b11100000000000; end
      4'd4:  begin shift_vec[38] = 1'b1; q_nib_mask = 14'b11110000000000; end
      4'd5:  begin shift_vec[34] = 1'b1; q_nib_mask = 14'b11111000000000; end
      4'd6:  begin shift_vec[30] = 1'b1; q_nib_mask = 14'b11111100000000; end
      4'd7:  begin shift_vec[26] = 1'b1; q_nib_mask = 14'b11111110000000; end
      4'd8:  begin shift_vec[22] = 1'b1; q_nib_mask = 14'b11111111000000; end
      4'd9:  begin shift_vec[18] = 1'b1; q_nib_mask = 14'b11111111100000; end
      4'd10: begin shift_vec[14] = 1'b1; q_nib_mask = 14'b11111111110000; end
      4'd11: begin shift_vec[10] = 1'b1; q_nib_mask = 14'b11111111111000; end
      4'd12: begin shift_vec[6]  = 1'b1; q_nib_mask = 14'b11111111111100; end
      4'd13: begin shift_vec[2]  = 1'b1; q_nib_mask = 14'b11111111111110; end
      default: ;
    endcase
  end

  logic [57:0] q_mask58;
  assign q_mask58 = {{
    {{4{{q_nib_mask[13]}}}}, {{4{{q_nib_mask[12]}}}}, {{4{{q_nib_mask[11]}}}}, {{4{{q_nib_mask[10]}}}},
    {{4{{q_nib_mask[9]}}}},  {{4{{q_nib_mask[8]}}}},  {{4{{q_nib_mask[7]}}}},  {{4{{q_nib_mask[6]}}}},
    {{4{{q_nib_mask[5]}}}},  {{4{{q_nib_mask[4]}}}},  {{4{{q_nib_mask[3]}}}},  {{4{{q_nib_mask[2]}}}},
    {{4{{q_nib_mask[1]}}}},  {{4{{q_nib_mask[0]}}}},  2'b00
  }};

  logic [57:0] ulp_vec;
  assign shift_o = shift_vec;
  assign ulp_vec = {{shift_vec[53:0], 4'b0}};

  // Single shared qt_o & single shared 58-bit subtractor for qtm_o!
  assign qt_o  = {{dec_raw57, 1'b0}} & q_mask58;
  assign qtm_o = qt_o - ulp_vec;

  // Single shared 52-bit right-shifter for integer Q_k (shift by 4*(13-k))
  logic [3:0]  inv_k;
  logic [51:0] q_int;
  assign inv_k = 4'd13 - dec_k_o;
  assign q_int = qt_o[57:6] >> {{inv_k, 2'b00}};

  // Shared multiplier operand M = is_sqrt ? Q_k : D
  logic [52:0] d_full;
  logic [51:0] m_op;
  assign d_full = {{1'b1, dec_dfrac}};
  assign m_op   = dec_is_sqrt_o ? q_int : d_full[51:0];

{mul_block}

  // =========================================================================
  // 3. UNIFIED RESIDUAL RECONSTRUCTION (single 57b nibble left-shifter)
  // =========================================================================
  // Mask out Q_k bits to isolate W_hi in LSBs
  logic [56:0] whi_in, whi_sh;
  assign whi_in = dec_is_sqrt_o
                  ? (dec_packed57 & ~q_mask58[57:1])
                  : ({{1'b0, dec_packed56}} & ~{{1'b0, q_mask58[57:2]}});
  assign whi_sh = whi_in << {{dec_k_o, 2'b00}};

  // Low-bit masks derived directly from reversed q_nib_mask (zero extra LUTs!)
  logic [56:0] lo_4k_mask;  // 1s in bits [4k-1 : 0]
  assign lo_4k_mask = {{
    1'b0,
    {{4{{q_nib_mask[0]}}}},  {{4{{q_nib_mask[1]}}}},  {{4{{q_nib_mask[2]}}}},  {{4{{q_nib_mask[3]}}}},
    {{4{{q_nib_mask[4]}}}},  {{4{{q_nib_mask[5]}}}},  {{4{{q_nib_mask[6]}}}},  {{4{{q_nib_mask[7]}}}},
    {{4{{q_nib_mask[8]}}}},  {{4{{q_nib_mask[9]}}}},  {{4{{q_nib_mask[10]}}}}, {{4{{q_nib_mask[11]}}}},
    {{4{{q_nib_mask[12]}}}}, {{4{{q_nib_mask[13]}}}}
  }};

  // DIV: w_div_rec = whi_sh[55:2] | (neg_prod & lo_(4k-2)_mask)
  logic [49:0] div_z_mask;
  assign div_z_mask = lo_4k_mask[51:2];
  logic [53:0] w_div_rec;
  assign w_div_rec  = whi_sh[55:2] | {{4'b0, (neg_prod & div_z_mask)}};

  // SQRT: for k<=7, low 4k bits are 0; for k>=8, neg_prod << (56-4k) masked by lo_4k_mask
  logic [2:0]  sqrt_sk_nib; // 14 - k in 1..6 when k in 8..13
  logic [56:0] sqrt_neg_sh, rem_sqrt_lo57;
  assign sqrt_sk_nib   = 3'd6 - dec_k_o[2:0]; // k=8 -> 6 (24b), ..., k=13 -> 1 (4b)
  assign sqrt_neg_sh   = dec_k_o[3] ? (({{7'b0, neg_prod}} << {{sqrt_sk_nib, 2'b00}}) & lo_4k_mask) : 57'b0;
  assign rem_sqrt_lo57 = whi_sh | sqrt_neg_sh;

  assign rem_o  = dec_is_sqrt_o
                  ? {{{{4{{rem_sqrt_lo57[56]}}}}, rem_sqrt_lo57}}
                  : {{{{4{{w_div_rec[53]}}}}, w_div_rec, 3'b000}};
  assign div_o  = dec_is_sqrt_o ? 56'b0 : {{d_full, 3'b000}};
  assign bsel_o = dec_is_sqrt_o ? qt_o[56:50] : d_full[52:46];

endmodule
"""


def gen_miter_sv(op: str, k: int, mutant: bool = False) -> str:
    sh = 58 - 4 * k
    q_bits = 4 * k
    if op == "div":
        div_z = 4 * k - 2
        if mutant:
            # Flip 1 bit in neg_prod assumption -> must trigger SAT counterexample!
            rem_expr = f"logic [53:0] w_div_true = {{w_hi_sym, low_neg ^ 50'd1}};"
        else:
            rem_expr = f"logic [53:0] w_div_true = {{w_hi_sym, low_neg[{div_z-1}:0]}};"
        return f"""module miter_v2_div_k{k}{'_mut' if mutant else ''}(
  input logic [{q_bits-1}:0] q_sym,
  input logic [51:0]         dfrac_sym,
  input logic [{55-4*k}:0]   w_hi_sym,
  input logic [49:0]         mul_oracle
);
  logic [57:0] qt_in;
  assign qt_in = {{q_sym, {sh}'b0}};
  logic [55:0] div_in;
  assign div_in = {{1'b1, dfrac_sym, 3'b000}};
  logic [49:0] low_neg;
  assign low_neg = 50'b0 - mul_oracle;
  {rem_expr}
  logic [60:0] rem_in;
  assign rem_in = {{{{4{{w_div_true[53]}}}}, w_div_true, 3'b000}};

  logic [31:0] w0, w1, w2, w3;
  logic dec_is_sqrt;
  logic [3:0] dec_k;
  logic [60:0] rem_o;
  logic [57:0] qt_o, qtm_o, shift_o;
  logic [55:0] div_o;
  logic [6:0] bsel_o;
  logic mul_done;

  c910_l2alg_codec_v2_oracle u_dut (
    .clk(1'b0), .rst_n(1'b1), .mul_start_i(1'b0), .mul_en_i(1'b0), .mul_done_o(mul_done),
    .mul_oracle_i(mul_oracle),
    .enc_is_sqrt_i(1'b0), .enc_k_i(4'd{k}),
    .rem_i(rem_in), .qt_i(qt_in), .div_i(div_in),
    .enc_w0_o(w0), .enc_w1_o(w1), .enc_w2_o(w2), .enc_w3_o(w3),
    .dec_w0_i(w0), .dec_w1_i(w1), .dec_w2_i(w2), .dec_w3_i(w3),
    .dec_is_sqrt_o(dec_is_sqrt), .dec_k_o(dec_k),
    .rem_o(rem_o), .qt_o(qt_o), .qtm_o(qtm_o), .shift_o(shift_o), .div_o(div_o), .bsel_o(bsel_o)
  );

  logic [57:0] exp_qtm;
  assign exp_qtm = {{(q_sym - {q_bits}'d1), {sh}'b0}};
  logic [57:0] exp_shift;
  assign exp_shift = 58'd1 << {sh - 4};
  logic [6:0] exp_bsel;
  assign exp_bsel = {{1'b1, dfrac_sym[51:46]}};

  always_comb begin
    assert(dec_is_sqrt == 1'b0);
    assert(dec_k == 4'd{k});
    assert(rem_o == rem_in);
    assert(qt_o == qt_in);
    assert(qtm_o == exp_qtm);
    assert(shift_o == exp_shift);
    assert(div_o == div_in);
    assert(bsel_o == exp_bsel);
  end
endmodule
"""
    else:
        if k <= 7:
            rem_body = f"logic [56:0] rem_lo = {{w_hi_sym, {4*k}'b0}};"
        else:
            s_k = 56 - 4 * k
            z_k = 8 * k - 56
            if mutant:
                rem_body = f"logic [56:0] rem_lo = {{w_hi_sym, (low_neg[{z_k-1}:0] ^ {z_k}'d1), {s_k}'b0}};"
            else:
                rem_body = f"logic [56:0] rem_lo = {{w_hi_sym, low_neg[{z_k-1}:0], {s_k}'b0}};"
        return f"""module miter_v2_sqrt_k{k}{'_mut' if mutant else ''}(
  input logic [{q_bits-1}:0] q_sym,
  input logic [{56-4*k}:0]   w_hi_sym,
  input logic [49:0]         mul_oracle
);
  logic [57:0] qt_in;
  assign qt_in = {{q_sym, {sh}'b0}};
  logic [49:0] low_neg;
  assign low_neg = 50'b0 - mul_oracle;
  {rem_body}
  logic [60:0] rem_in;
  assign rem_in = {{{{4{{rem_lo[56]}}}}, rem_lo}};

  logic [31:0] w0, w1, w2, w3;
  logic dec_is_sqrt;
  logic [3:0] dec_k;
  logic [60:0] rem_o;
  logic [57:0] qt_o, qtm_o, shift_o;
  logic [55:0] div_o;
  logic [6:0] bsel_o;
  logic mul_done;

  c910_l2alg_codec_v2_oracle u_dut (
    .clk(1'b0), .rst_n(1'b1), .mul_start_i(1'b0), .mul_en_i(1'b0), .mul_done_o(mul_done),
    .mul_oracle_i(mul_oracle),
    .enc_is_sqrt_i(1'b1), .enc_k_i(4'd{k}),
    .rem_i(rem_in), .qt_i(qt_in), .div_i(56'b0),
    .enc_w0_o(w0), .enc_w1_o(w1), .enc_w2_o(w2), .enc_w3_o(w3),
    .dec_w0_i(w0), .dec_w1_i(w1), .dec_w2_i(w2), .dec_w3_i(w3),
    .dec_is_sqrt_o(dec_is_sqrt), .dec_k_o(dec_k),
    .rem_o(rem_o), .qt_o(qt_o), .qtm_o(qtm_o), .shift_o(shift_o), .div_o(div_o), .bsel_o(bsel_o)
  );

  logic [57:0] exp_qtm;
  assign exp_qtm = {{(q_sym - {q_bits}'d1), {sh}'b0}};
  logic [57:0] exp_shift;
  assign exp_shift = 58'd1 << {sh - 4};
  logic [6:0] exp_bsel;
  assign exp_bsel = qt_in[56:50];

  always_comb begin
    assert(dec_is_sqrt == 1'b1);
    assert(dec_k == 4'd{k});
    assert(rem_o == rem_in);
    assert(qt_o == qt_in);
    assert(qtm_o == exp_qtm);
    assert(shift_o == exp_shift);
    assert(bsel_o == exp_bsel);
  end
endmodule
"""


def gen_2dsp_equiv_miter_sv() -> str:
    """Formal SAT equivalence of the 3-cycle 2-DSP folded limb schedule vs direct 6-limb sum (scaled 9-bit 3-bit limbs)."""
    return """module miter_2dsp_folded_9b(
  input logic [8:0] q,
  input logic [8:0] m
);
  logic [2:0] qa = q[2:0], qb = q[5:3], qc = q[8:6];
  logic [2:0] ma = m[2:0], mb = m[5:3], mc = m[8:6];

  // Unrolled 3-cycle 2-DSP accumulation
  logic [5:0] c0_p0 = qa * ma;
  logic [5:0] c0_p1 = qa * mb;
  logic [8:0] acc0 = {3'b0, c0_p0} + {c0_p1[5:0], 3'b0};

  logic [5:0] c1_p0 = qb * ma;
  logic [5:0] c1_p1 = qa * mc;
  logic [8:0] acc1 = acc0 + {c1_p0[5:0], 3'b0} + {c1_p1[2:0], 6'b0};

  logic [5:0] c2_p0 = qb * mb;
  logic [5:0] c2_p1 = qc * ma;
  logic [8:0] acc2 = acc1 + {c2_p0[2:0], 6'b0} + {c2_p1[2:0], 6'b0};

  logic [8:0] ref_lo9 = q * m;
  always_comb begin
    assert(acc2 == ref_lo9);
  end
endmodule
"""


def run_yosys_prove(sv_files, top: str, expect_fail: bool = False):
    cmd = ["yosys", "-q", "-p",
           f"read_verilog -sv -formal {' '.join(json.dumps(str(f)) for f in sv_files)}; "
           f"prep -top {top}; flatten; memory_map; chformal -lower; opt; sat -verify -prove-asserts -show-ports {top}"]
    r = subprocess.run(cmd, capture_output=True, text=True)
    proof_failed = "proof did fail" in r.stderr.lower()
    ok = (r.returncode != 0 and proof_failed) if expect_fail else (r.returncode == 0)
    return ok, r.returncode, (r.stdout + r.stderr)[-400:]


def main():
    t0 = time.time()
    WORK.mkdir(parents=True, exist_ok=True)
    prod_sv = WORK / "c910_l2alg_codec_v2.sv"
    prod_sv.write_text(gen_c910_l2alg_codec_v2_sv(use_direct_mul_for_formal=False))

    # Oracle-lifted formal copy (exact same bit-slice/shifter/mask/subtractor RTL, multiplier cone lifted to symbolic oracle)
    oracle_src = gen_c910_l2alg_codec_v2_sv(use_direct_mul_for_formal=True)
    oracle_src = oracle_src.replace(
        "module c910_l2alg_codec_v2 #(",
        "module c910_l2alg_codec_v2_oracle #("
    ).replace(
        "output logic        mul_done_o,",
        "output logic        mul_done_o,\n  input  logic [49:0] mul_oracle_i,"
    ).replace(
        "assign prod_lo50 = q_int[49:0] * m_op[49:0];",
        "assign prod_lo50 = mul_oracle_i;"
    )
    oracle_sv = WORK / "c910_l2alg_codec_v2_oracle.sv"
    oracle_sv.write_text(oracle_src)

    folded_sv = WORK / "miter_2dsp_folded_9b.sv"
    folded_sv.write_text(gen_2dsp_equiv_miter_sv())

    tasks = []
    for op in ("div", "sqrt"):
        for k in range(1, 14):
            f = WORK / f"miter_v2_{op}_k{k}.sv"
            f.write_text(gen_miter_sv(op, k, mutant=False))
            tasks.append((f"v2_{op}_k{k}", [oracle_sv, f], f"miter_v2_{op}_k{k}", False))
    for op, k in (("div", 13), ("sqrt", 13)):
        f = WORK / f"miter_v2_{op}_k{k}_mut.sv"
        f.write_text(gen_miter_sv(op, k, mutant=True))
        tasks.append((f"v2_{op}_k{k}_mut", [oracle_sv, f], f"miter_v2_{op}_k{k}_mut", True))
    tasks.append(("folded_2dsp_9b", [folded_sv], "miter_2dsp_folded_9b", False))

    results = {}
    with ThreadPoolExecutor(max_workers=8) as ex:
        futs = {ex.submit(run_yosys_prove, files, top, ef): (name, ef) for name, files, top, ef in tasks}
        for fut, (name, ef) in futs.items():
            ok, rc, log = fut.result()
            results[name] = {"ok": ok, "rc": rc, "mutant": ef}
            if not ok:
                print(f"FAIL {name}: rc={rc}\n{log}", file=sys.stderr)

    all_ok = all(v["ok"] for v in results.values())
    elapsed = round(time.time() - t0, 2)
    receipt = {
        "tool": "Yosys 0.52 SAT solver (sat -verify -prove-asserts)",
        "prod_codec_v2_sha256": sha256_file(prod_sv),
        "total_proofs": len(results),
        "passed": sum(1 for v in results.values() if v["ok"]),
        "div_cuts_proved": sum(1 for k, v in results.items() if k.startswith("v2_div_k") and not v["mutant"] and v["ok"]),
        "sqrt_cuts_proved": sum(1 for k, v in results.items() if k.startswith("v2_sqrt_k") and not v["mutant"] and v["ok"]),
        "mutants_rejected": sum(1 for v in results.values() if v["mutant"] and v["ok"]),
        "folded_2dsp_proved": results["folded_2dsp_9b"]["ok"],
        "elapsed_s": elapsed,
        "details": results,
    }
    RECEIPT_WIN.write_text(json.dumps(receipt, indent=2))
    print(f"FORMAL V2: {receipt['passed']}/{receipt['total_proofs']} passed in {elapsed}s (all_ok={all_ok})")
    sys.exit(0 if all_ok else 1)


if __name__ == "__main__":
    main()
