"""Preemptible OpenC910 Radix-16 FP64 DIV+SQRT Wrapper v2:
- Integrates formally verified unified low-LUT c910_l2alg_codec_v2.sv
  (MUL_FOLD=0: 6-DSP 1-cyc; MUL_FOLD=1: 2-DSP 3-cyc folded with 0-cyc SQRT k<=7 bypass).
- Implements Theorem 6 (1-bit stepped_since_resume guard) + Theorem 7 (Two-Sided Optimal Cut
  Window [K_ABORT, K_DRAIN] where tail drain fires iff remaining rounds <= op_words).
- Exposes live hardware-to-software checkpoint export (mig_req_i -> mig_valid_o, mig_frame_o[127:0])
  for direct cross-radix migration from OpenC910 Radix-16 HW to RV32IMC C SW (Theorem 4).
"""
import json
import shutil
import subprocess
import sys
import time
from pathlib import Path

from isc_paths import BUILD, RTL, receipt_path

from c910_codec_v2_formal import gen_c910_l2alg_codec_v2_sv

WORK = BUILD / "c910_v2"
RECEIPT = receipt_path("c910_v2_receipt.json")


def gen_preemptible_c910_v2_sv() -> str:
    return r"""// Preemptible OpenC910 Radix-16 FP64 DIV+SQRT Wrapper v2
// MODE: 0=L0 (361b), 1=L1 (176b/124b), 2=L2-Alg v2 (112b/62b), 3=REPLAY, 4=DRAIN
// MUL_FOLD: 0=6-DSP 1-cyc, 1=2-DSP 3-cyc folded (skipped on SQRT k<=7)
// TWO_SIDED: 1=enable Theorem 7 finish-in-place tail drain when (14 - cur_round) <= op_words
module preemptible_c910_fdsu_v2 #(
  parameter int MODE      = 2,
  parameter int BUS_W     = 64,
  parameter bit PIPE_MUL  = 1'b1,
  parameter bit MUL_FOLD  = 1'b0,
  parameter int K_ABORT   = 2,
  parameter bit TWO_SIDED = 1'b1
) (
  input  logic        clk,
  input  logic        rst_n,

  input  logic        req_valid_i,
  input  logic [1:0]  req_slot_i,
  input  logic        req_is_sqrt_i,
  input  logic [52:0] req_x_i,
  input  logic [52:0] req_d_i,
  input  logic        req_odd_exp_i,
  output logic        req_ready_o,

  output logic        done_valid_o,
  output logic [1:0]  done_slot_o,
  output logic [55:0] done_qt_o,
  output logic        done_rem_sign_o,
  output logic        done_rem_zero_o,

  // Live HW->SW migration export port (Theorem 4: extracts active L2-Alg 62b/112b frame)
  input  logic        mig_req_i,
  output logic        mig_valid_o,
  output logic [1:0]  mig_slot_o,
  output logic [127:0] mig_frame_o,

  output logic        busy_o,
  output logic [1:0]  active_slot_o,
  output logic        mem_wr_en_o,
  output logic        mem_rd_en_o,
  output logic        preempt_evt_o
);

  localparam int WORDS_MAX = (BUS_W == 64) ?
                             ((MODE == 0) ? 6 : (MODE == 1) ? 3 : 2) :
                             ((MODE == 0) ? 12 : (MODE == 1) ? 6 : 4);
  localparam int STRIDE    = (WORDS_MAX <= 2) ? 2 :
                             (WORDS_MAX <= 4) ? 4 :
                             (WORDS_MAX <= 8) ? 8 : 16;
  localparam int SL_BITS   = $clog2(STRIDE);
  localparam int ADDR_W    = 2 + SL_BITS;
  localparam int RAW_BITS  = (MODE == 0) ? 384 : (MODE == 1) ? 192 : 128;

  logic [3:0]  slot_pending_new;
  logic [3:0]  slot_suspended;
  logic [3:0]  slot_is_sqrt_q;
  logic [52:0] slot_x_q   [0:3];
  logic [52:0] slot_d_q   [0:3];
  logic [3:0]  slot_odd_q;

  logic [1:0]  cur_slot;
  logic        cur_is_sqrt;
  logic [3:0]  cur_round;
  logic        stepped_since_resume; // 1-bit forward-progress guard (Theorem 6)

  logic        core_init_en, core_sm_on, core_first_r, core_secd_r;
  logic        core_init_div, core_init_sqrt;
  logic [6:0]  core_init_bsel;
  logic [55:0] core_init_div_in;
  logic [60:0] core_init_rem_in;

  logic        core_rest_en;
  logic [60:0] core_rest_rem, core_rest_rem_m;
  logic [57:0] core_rest_qt, core_rest_qtm, core_rest_shift;
  logic [55:0] core_rest_div;
  logic [6:0]  core_rest_bsel;
  logic        core_rest_sdiv, core_rest_ssqrt;

  logic [60:0] core_rem, core_rem_m;
  logic [59:0] core_rem_out;
  logic        core_rem_sign;
  logic [57:0] core_qt, core_vdiv_qt, core_qtm, core_shift;
  logic [55:0] core_div;
  logic [6:0]  core_bsel;
  logic        core_sdiv, core_ssqrt;

  ct_vfdsu_srt_radix16_preempt u_c910_core (
    .restore_en              (core_rest_en),
    .restore_rem             (core_rest_rem),
    .restore_rem_minus       (core_rest_rem_m),
    .restore_qt              (core_rest_qt),
    .restore_qtm             (core_rest_qtm),
    .restore_shift           (core_rest_shift),
    .restore_div             (core_rest_div),
    .restore_bsel            (core_rest_bsel),
    .restore_sel_div         (core_rest_sdiv),
    .restore_sel_sqrt        (core_rest_ssqrt),
    .dbg_rem_minus           (core_rem_m),
    .dbg_qtm                 (core_qtm),
    .dbg_shift               (core_shift),
    .dbg_div                 (core_div),
    .dbg_bsel                (core_bsel),
    .dbg_sel_div             (core_sdiv),
    .dbg_sel_sqrt            (core_ssqrt),
    .cp0_vfpu_icg_en         (1'b0),
    .cp0_yy_clk_en           (1'b1),
    .cpurst_b                (rst_n),
    .forever_cpuclk          (clk),
    .initial_bound_sel_in    (core_init_bsel),
    .initial_divisor_in      (core_init_div_in),
    .initial_remainder_in    (core_init_rem_in),
    .initial_srt_en          (core_init_en),
    .initial_srt_sel_div_in  (core_init_div),
    .initial_srt_sel_sqrt_in (core_init_sqrt),
    .pad_yy_icg_scan_en      (1'b1),
    .srt_first_round         (core_first_r),
    .srt_remainder           (core_rem),
    .srt_remainder_out       (core_rem_out),
    .srt_remainder_sign      (core_rem_sign),
    .srt_secd_round          (core_secd_r),
    .srt_sm_on               (core_sm_on),
    .total_qt_rt             (core_qt),
    .vdiv_qt_rt              (core_vdiv_qt)
  );

  // Shared single-port synchronous checkpoint RAM
  logic [BUS_W-1:0]  mem_wdata, mem_rdata;
  logic              mem_we, mem_re;
  logic [ADDR_W-1:0] mem_addr;

  generate
    if (MODE <= 2) begin : gen_ckpt_ram
      logic [BUS_W-1:0] ckpt_mem [0 : 4*STRIDE - 1];
      always_ff @(posedge clk) begin
        if (mem_we) ckpt_mem[mem_addr] <= mem_wdata;
        if (mem_re) mem_rdata          <= ckpt_mem[mem_addr];
      end
    end else begin : gen_no_ram
      assign mem_rdata = '0;
    end
  endgenerate

  assign mem_wr_en_o = mem_we;
  assign mem_rd_en_o = mem_re;

  logic [RAW_BITS-1:0] save_buf;
  logic [RAW_BITS-1:0] rest_buf;

  // L2-Alg v2 unified low-LUT codec (MODE == 2)
  logic [31:0] l2a_ew0, l2a_ew1, l2a_ew2, l2a_ew3;
  logic        l2a_dec_is_sqrt, l2a_mul_done;
  logic [3:0]  l2a_dec_k;
  logic [60:0] l2a_rem_o;
  logic [57:0] l2a_qt_o, l2a_qtm_o, l2a_shift_o;
  logic [55:0] l2a_div_o;
  logic [6:0]  l2a_bsel_o;
  logic        l2a_mul_start, l2a_mul_en;

  generate
    if (MODE == 2) begin : gen_l2a_v2
      c910_l2alg_codec_v2 #(.PIPE_MUL(PIPE_MUL), .MUL_FOLD(MUL_FOLD)) u_codec (
        .clk           (clk),
        .rst_n         (rst_n),
        .mul_start_i   (l2a_mul_start),
        .mul_en_i      (l2a_mul_en),
        .mul_done_o    (l2a_mul_done),
        .enc_is_sqrt_i (cur_is_sqrt),
        .enc_k_i       (cur_round),
        .rem_i         (core_rem),
        .qt_i          (core_qt),
        .div_i         (core_div),
        .enc_w0_o      (l2a_ew0),
        .enc_w1_o      (l2a_ew1),
        .enc_w2_o      (l2a_ew2),
        .enc_w3_o      (l2a_ew3),
        .dec_w0_i      (rest_buf[31:0]),
        .dec_w1_i      (rest_buf[63:32]),
        .dec_w2_i      (rest_buf[95:64]),
        .dec_w3_i      (rest_buf[127:96]),
        .dec_is_sqrt_o (l2a_dec_is_sqrt),
        .dec_k_o       (l2a_dec_k),
        .rem_o         (l2a_rem_o),
        .qt_o          (l2a_qt_o),
        .qtm_o         (l2a_qtm_o),
        .shift_o       (l2a_shift_o),
        .div_o         (l2a_div_o),
        .bsel_o        (l2a_bsel_o)
      );
    end else begin : gen_no_l2a
      assign l2a_ew0 = 32'b0; assign l2a_ew1 = 32'b0; assign l2a_ew2 = 32'b0; assign l2a_ew3 = 32'b0;
      assign l2a_dec_is_sqrt = 1'b0; assign l2a_dec_k = 4'b0; assign l2a_mul_done = 1'b1;
      assign l2a_rem_o = 61'b0; assign l2a_qt_o = 58'b0; assign l2a_qtm_o = 58'b0;
      assign l2a_shift_o = 58'b0; assign l2a_div_o = 56'b0; assign l2a_bsel_o = 7'b0;
    end
  endgenerate

  // L1 decoder (MODE == 1) — also refactored to single shared 58-bit subtractor!
  logic [60:0] l1_rem_dec;
  logic [57:0] l1_qt_dec, l1_qtm_dec, l1_shift_dec;
  logic [51:0] l1_dfrac_dec;
  logic [3:0]  l1_k_dec;
  logic        l1_sqrt_dec;
  generate
    if (MODE == 1) begin : gen_l1_dec
      always_comb begin
        l1_rem_dec   = rest_buf[60:0];
        l1_qt_dec    = rest_buf[118:61];
        l1_k_dec     = rest_buf[122:119];
        l1_sqrt_dec  = rest_buf[123];
        l1_dfrac_dec = rest_buf[175:124];
        l1_shift_dec = 58'b0;
        case (l1_k_dec)
          4'd1:  l1_shift_dec[50] = 1'b1;
          4'd2:  l1_shift_dec[46] = 1'b1;
          4'd3:  l1_shift_dec[42] = 1'b1;
          4'd4:  l1_shift_dec[38] = 1'b1;
          4'd5:  l1_shift_dec[34] = 1'b1;
          4'd6:  l1_shift_dec[30] = 1'b1;
          4'd7:  l1_shift_dec[26] = 1'b1;
          4'd8:  l1_shift_dec[22] = 1'b1;
          4'd9:  l1_shift_dec[18] = 1'b1;
          4'd10: l1_shift_dec[14] = 1'b1;
          4'd11: l1_shift_dec[10] = 1'b1;
          4'd12: l1_shift_dec[6]  = 1'b1;
          4'd13: l1_shift_dec[2]  = 1'b1;
          default: ;
        endcase
        l1_qtm_dec = l1_qt_dec - {l1_shift_dec[53:0], 4'b0};
      end
    end else begin : gen_no_l1_dec
      assign l1_rem_dec = 61'b0; assign l1_qt_dec = 58'b0; assign l1_qtm_dec = 58'b0;
      assign l1_shift_dec = 58'b0; assign l1_dfrac_dec = 52'b0; assign l1_k_dec = 4'b0;
      assign l1_sqrt_dec = 1'b0;
    end
  endgenerate

  function automatic logic [3:0] op_words(input logic is_sqrt);
    if (BUS_W == 64) begin
      if (MODE == 0)      return 4'd6;
      else if (MODE == 1) return is_sqrt ? 4'd2 : 4'd3;
      else                return is_sqrt ? 4'd1 : 4'd2;
    end else begin
      if (MODE == 0)      return 4'd12;
      else if (MODE == 1) return is_sqrt ? 4'd4 : 4'd6;
      else                return is_sqrt ? 4'd2 : 4'd4;
    end
  endfunction

  typedef enum logic [2:0] {
    ST_IDLE,
    ST_INIT,
    ST_RUN,
    ST_SAVE,
    ST_REST_RD,
    ST_REST_MUL,
    ST_REST_LOAD
  } fsm_t;

  fsm_t        state;
  logic [3:0]  xfer_cnt;
  logic [3:0]  xfer_len;
  logic [1:0]  xfer_slot;

  assign busy_o        = (state != ST_IDLE);
  assign active_slot_o = cur_slot;

  logic [3:0] runnable, slot_occupied, incoming_mask, all_waiting;
  assign runnable      = slot_pending_new | slot_suspended;
  assign slot_occupied = runnable | (busy_o ? (4'b0001 << cur_slot) : 4'b0);
  assign req_ready_o   = !slot_occupied[req_slot_i];
  assign incoming_mask = (req_valid_i && req_ready_o) ? (4'b0001 << req_slot_i) : 4'b0;
  assign all_waiting   = runnable | incoming_mask;

  logic       has_runnable;
  logic [1:0] best_slot;
  always_comb begin
    has_runnable = |runnable;
    if (runnable[3])      best_slot = 2'd3;
    else if (runnable[2]) best_slot = 2'd2;
    else if (runnable[1]) best_slot = 2'd1;
    else                  best_slot = 2'd0;
  end

  logic higher_waiting;
  always_comb begin
    higher_waiting = 1'b0;
    for (int s = 0; s < 4; s++) begin
      if ((s > int'(cur_slot)) && all_waiting[s]) higher_waiting = 1'b1;
    end
  end

  // Theorem 7: Two-Sided Optimal Cut Window [K_ABORT, K_DRAIN]
  //   rem_iters = 14 - cur_round.
  //   - If cur_round < K_ABORT: zero-traffic early abort-replay!
  //   - If TWO_SIDED && rem_iters <= op_words(cur_is_sqrt): finish-in-place tail drain (0 extra HP lat, 0 SRAM wr)!
  //   - Otherwise (if stepped_since_resume == 1): guarded ISC save!
  logic [3:0] rem_iters;
  assign rem_iters = 4'd14 - cur_round;

  logic do_early_abort, do_isc_save, do_mig_export;
  always_comb begin
    do_early_abort = 1'b0;
    do_isc_save    = 1'b0;
    do_mig_export  = 1'b0;
    if ((state == ST_RUN) && (cur_round < 4'd14)) begin
      if ((MODE == 2) && mig_req_i && (cur_round >= 4'd1) && (cur_round <= 4'd13)) begin
        do_mig_export = 1'b1;
      end else if (higher_waiting) begin
        if (MODE == 3) begin
          // Pure Replay
          do_early_abort = 1'b1;
        end else if (MODE <= 2) begin
          if (cur_round < K_ABORT[3:0]) begin
            do_early_abort = 1'b1;
          end else if (stepped_since_resume && (!TWO_SIDED || (rem_iters > op_words(cur_is_sqrt)))) begin
            do_isc_save = 1'b1;
          end
        end
      end
    end
  end

  logic do_preempt;
  assign do_preempt = do_early_abort | do_isc_save | do_mig_export;

  // Mode-specific restore bus & save vector
  logic [60:0] mode_rest_rem, mode_rest_rem_m;
  logic [57:0] mode_rest_qt, mode_rest_qtm, mode_rest_shift;
  logic [55:0] mode_rest_div;
  logic [6:0]  mode_rest_bsel;
  logic        mode_rest_sdiv, mode_rest_ssqrt;
  logic [3:0]  mode_rest_round;
  logic [RAW_BITS-1:0] cap_vec;

  generate
    if (MODE == 0) begin : gen_m0
      assign mode_rest_rem   = rest_buf[60:0];
      assign mode_rest_rem_m = rest_buf[121:61];
      assign mode_rest_qt    = rest_buf[179:122];
      assign mode_rest_qtm   = rest_buf[237:180];
      assign mode_rest_shift = rest_buf[295:238];
      assign mode_rest_div   = rest_buf[351:296];
      assign mode_rest_bsel  = rest_buf[358:352];
      assign mode_rest_sdiv  = rest_buf[359];
      assign mode_rest_ssqrt = rest_buf[360];
      assign mode_rest_round = rest_buf[364:361];
      always_comb begin
        cap_vec          = '0;
        cap_vec[60:0]    = core_rem;
        cap_vec[121:61]  = core_rem_m;
        cap_vec[179:122] = core_qt;
        cap_vec[237:180] = core_qtm;
        cap_vec[295:238] = core_shift;
        cap_vec[351:296] = core_div;
        cap_vec[358:352] = core_bsel;
        cap_vec[359]     = core_sdiv;
        cap_vec[360]     = core_ssqrt;
        cap_vec[364:361] = cur_round;
      end
    end else if (MODE == 1) begin : gen_m1
      assign mode_rest_rem   = l1_rem_dec;
      assign mode_rest_rem_m = 61'b0;
      assign mode_rest_qt    = l1_qt_dec;
      assign mode_rest_qtm   = l1_qtm_dec;
      assign mode_rest_shift = l1_shift_dec;
      assign mode_rest_div   = l1_sqrt_dec ? 56'b0 : {1'b1, l1_dfrac_dec, 3'b000};
      assign mode_rest_bsel  = l1_sqrt_dec ? l1_qt_dec[56:50] : {1'b1, l1_dfrac_dec[51:46]};
      assign mode_rest_sdiv  = !l1_sqrt_dec;
      assign mode_rest_ssqrt = l1_sqrt_dec;
      assign mode_rest_round = l1_k_dec;
      always_comb begin
        cap_vec          = '0;
        cap_vec[60:0]    = core_rem;
        cap_vec[118:61]  = core_qt;
        cap_vec[122:119] = cur_round;
        cap_vec[123]     = cur_is_sqrt;
        cap_vec[175:124] = core_div[54:3];
      end
    end else if (MODE == 2) begin : gen_m2
      assign mode_rest_rem   = l2a_rem_o;
      assign mode_rest_rem_m = 61'b0;
      assign mode_rest_qt    = l2a_qt_o;
      assign mode_rest_qtm   = l2a_qtm_o;
      assign mode_rest_shift = l2a_shift_o;
      assign mode_rest_div   = l2a_div_o;
      assign mode_rest_bsel  = l2a_bsel_o;
      assign mode_rest_sdiv  = !l2a_dec_is_sqrt;
      assign mode_rest_ssqrt = l2a_dec_is_sqrt;
      assign mode_rest_round = l2a_dec_k;
      always_comb begin
        cap_vec        = '0;
        cap_vec[31:0]  = l2a_ew0;
        cap_vec[63:32] = l2a_ew1;
        cap_vec[95:64] = l2a_ew2;
        cap_vec[127:96]= l2a_ew3;
      end
    end else begin : gen_m34
      assign mode_rest_rem = 61'b0; assign mode_rest_rem_m = 61'b0;
      assign mode_rest_qt = 58'b0; assign mode_rest_qtm = 58'b0; assign mode_rest_shift = 58'b0;
      assign mode_rest_div = 56'b0; assign mode_rest_bsel = 7'b0;
      assign mode_rest_sdiv = 1'b0; assign mode_rest_ssqrt = 1'b0; assign mode_rest_round = 4'b0;
      assign cap_vec = '0;
    end
  endgenerate

  // Multiplier control for L2-Alg v2 (2-DSP folded skips mul entirely on SQRT k<=7!)
  logic l2a_needs_mul;
  assign l2a_needs_mul = (MODE == 2) && (!l2a_dec_is_sqrt || l2a_dec_k[3]); // DIV or SQRT k>=8
  assign l2a_mul_start = (state == ST_REST_RD) && (xfer_cnt == xfer_len);
  assign l2a_mul_en    = (state == ST_REST_MUL);

  // Core control signals
  always_comb begin
    core_init_en     = (state == ST_INIT);
    core_init_div    = !cur_is_sqrt;
    core_init_sqrt   = cur_is_sqrt;
    core_init_div_in = {slot_d_q[cur_slot], 3'b000};
    core_init_rem_in = cur_is_sqrt
                     ? (slot_odd_q[cur_slot] ? {7'b0, slot_x_q[cur_slot], 1'b0}
                                             : {8'b0, slot_x_q[cur_slot]})
                     : {7'b0, slot_x_q[cur_slot], 1'b0};
    core_init_bsel   = cur_is_sqrt ? 7'b0 : slot_d_q[cur_slot][52:46];

    core_sm_on       = (state == ST_RUN) && (cur_round < 4'd14) && !do_preempt;
    core_first_r     = (state == ST_RUN) && (cur_round == 4'd0) && !do_preempt;
    core_secd_r      = (state == ST_RUN) && (cur_round == 4'd1) && !do_preempt;

    core_rest_en     = (state == ST_REST_LOAD);
    core_rest_rem    = mode_rest_rem;
    core_rest_rem_m  = mode_rest_rem_m;
    core_rest_qt     = mode_rest_qt;
    core_rest_qtm    = mode_rest_qtm;
    core_rest_shift  = mode_rest_shift;
    core_rest_div    = mode_rest_div;
    core_rest_bsel   = mode_rest_bsel;
    core_rest_sdiv   = mode_rest_sdiv;
    core_rest_ssqrt  = mode_rest_ssqrt;
  end

  // RAM read/write steering
  always_comb begin
    mem_we    = 1'b0;
    mem_re    = 1'b0;
    mem_addr  = '0;
    mem_wdata = '0;
    if (MODE <= 2) begin
      if (state == ST_SAVE) begin
        mem_we    = 1'b1;
        mem_addr  = {xfer_slot, xfer_cnt[SL_BITS-1:0]};
        mem_wdata = save_buf[xfer_cnt * BUS_W +: BUS_W];
      end else if (state == ST_REST_RD && xfer_cnt < xfer_len) begin
        mem_re    = 1'b1;
        mem_addr  = {xfer_slot, xfer_cnt[SL_BITS-1:0]};
      end
    end
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      state            <= ST_IDLE;
      slot_pending_new <= 4'b0;
      slot_suspended   <= 4'b0;
      slot_is_sqrt_q   <= 4'b0;
      slot_odd_q       <= 4'b0;
      for (int s = 0; s < 4; s++) begin
        slot_x_q[s] <= 53'b0;
        slot_d_q[s] <= 53'b0;
      end
      cur_slot             <= 2'd0;
      cur_is_sqrt          <= 1'b0;
      cur_round            <= 4'd0;
      stepped_since_resume <= 1'b0;
      xfer_cnt             <= 4'd0;
      xfer_len             <= 4'd0;
      xfer_slot            <= 2'd0;
      save_buf             <= '0;
      rest_buf             <= '0;
      done_valid_o         <= 1'b0;
      done_slot_o          <= 2'd0;
      done_qt_o            <= 56'b0;
      done_rem_sign_o      <= 1'b0;
      done_rem_zero_o      <= 1'b0;
      mig_valid_o          <= 1'b0;
      mig_slot_o           <= 2'd0;
      mig_frame_o          <= 128'b0;
      preempt_evt_o        <= 1'b0;
    end else begin
      done_valid_o  <= 1'b0;
      mig_valid_o   <= 1'b0;
      preempt_evt_o <= 1'b0;

      if (req_valid_i && req_ready_o) begin
        slot_pending_new[req_slot_i] <= 1'b1;
        slot_is_sqrt_q[req_slot_i]   <= req_is_sqrt_i;
        slot_x_q[req_slot_i]         <= req_x_i;
        slot_d_q[req_slot_i]         <= req_d_i;
        slot_odd_q[req_slot_i]       <= req_odd_exp_i;
      end

      unique case (state)
        ST_IDLE: begin
          if (has_runnable) begin
            cur_slot    <= best_slot;
            cur_is_sqrt <= slot_is_sqrt_q[best_slot];
            if (slot_suspended[best_slot]) begin
              slot_suspended[best_slot] <= 1'b0;
              xfer_slot <= best_slot;
              xfer_len  <= op_words(slot_is_sqrt_q[best_slot]);
              xfer_cnt  <= 4'd0;
              rest_buf  <= '0;
              state     <= ST_REST_RD;
            end else begin
              slot_pending_new[best_slot] <= 1'b0;
              cur_round                   <= 4'd0;
              stepped_since_resume        <= 1'b1;
              state                       <= ST_INIT;
            end
          end
        end

        ST_INIT: begin
          cur_round            <= 4'd0;
          stepped_since_resume <= 1'b1;
          state                <= ST_RUN;
        end

        ST_RUN: begin
          if (cur_round == 4'd14) begin
            done_valid_o    <= 1'b1;
            done_slot_o     <= cur_slot;
            done_qt_o       <= core_vdiv_qt[57:2];
            done_rem_sign_o <= core_rem[60];
            done_rem_zero_o <= (core_rem == 61'b0);
            state           <= ST_IDLE;
          end else if (do_mig_export) begin
            // Export live canonical L2-Alg checkpoint directly to SW/HW migrator and free slot!
            mig_valid_o   <= 1'b1;
            mig_slot_o    <= cur_slot;
            mig_frame_o   <= {l2a_ew3, l2a_ew2, l2a_ew1, l2a_ew0};
            preempt_evt_o <= 1'b1;
            state         <= ST_IDLE;
          end else if (do_early_abort) begin
            preempt_evt_o              <= 1'b1;
            slot_pending_new[cur_slot] <= 1'b1;
            state                      <= ST_IDLE;
          end else if (do_isc_save) begin
            preempt_evt_o <= 1'b1;
            save_buf      <= cap_vec;
            xfer_slot     <= cur_slot;
            xfer_len      <= op_words(cur_is_sqrt);
            xfer_cnt      <= 4'd0;
            state         <= ST_SAVE;
          end else begin
            cur_round            <= cur_round + 4'd1;
            stepped_since_resume <= 1'b1;
          end
        end

        ST_SAVE: begin
          if (xfer_cnt == xfer_len - 4'd1) begin
            slot_suspended[xfer_slot] <= 1'b1;
            state                     <= ST_IDLE;
          end else begin
            xfer_cnt <= xfer_cnt + 4'd1;
          end
        end

        ST_REST_RD: begin
          if (xfer_cnt >= 4'd1) begin
            rest_buf[(xfer_cnt - 4'd1) * BUS_W +: BUS_W] <= mem_rdata;
          end
          if (xfer_cnt == xfer_len) begin
            if ((MODE == 2) && (PIPE_MUL || MUL_FOLD)) begin
              state <= ST_REST_MUL;
            end else begin
              state <= ST_REST_LOAD;
            end
          end else begin
            xfer_cnt <= xfer_cnt + 4'd1;
          end
        end

        ST_REST_MUL: begin
          // Bypass multiplier immediately on SQRT k<=7! Otherwise wait for 1-cyc (6-DSP) or 3-cyc (2-DSP)
          if (!l2a_needs_mul || l2a_mul_done) begin
            state <= ST_REST_LOAD;
          end
        end

        ST_REST_LOAD: begin
          cur_round            <= mode_rest_round;
          cur_is_sqrt          <= mode_rest_ssqrt;
          stepped_since_resume <= 1'b0; // Theorem 6 guard: >=1 useful iteration before next ISC save!
          state                <= ST_RUN;
        end

        default: state <= ST_IDLE;
      endcase
    end
  end

endmodule
"""


def gen_tb_cpp() -> str:
    return r"""#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <vector>
#include "Vpreemptible_c910_fdsu_v2.h"
#include "verilated.h"

static uint64_t rng_s = 0x20261203feedfaceULL;
static uint64_t rng64() {
  rng_s ^= rng_s << 13; rng_s ^= rng_s >> 7; rng_s ^= rng_s << 17;
  return rng_s;
}
struct Op { int is_sqrt; uint64_t x, d; int odd; };
struct Res { uint64_t qt; int sign, zero; };

static Op rand_op(int mode_mix) {
  Op o;
  if (mode_mix == 0) o.is_sqrt = (rng64() & 1);
  else if (mode_mix == 1) o.is_sqrt = 0;
  else o.is_sqrt = 1;
  o.x = (1ULL << 52) | (rng64() & ((1ULL << 52) - 1));
  o.d = (1ULL << 52) | (rng64() & ((1ULL << 52) - 1));
  o.odd = (rng64() & 1);
  return o;
}

static void tick(Vpreemptible_c910_fdsu_v2* dut) {
  dut->clk = 0; dut->eval();
  dut->clk = 1; dut->eval();
}

static Res run_ref(Vpreemptible_c910_fdsu_v2* dut, const Op& o) {
  dut->rst_n = 0; dut->req_valid_i = 0; dut->mig_req_i = 0;
  for (int i = 0; i < 3; i++) tick(dut);
  dut->rst_n = 1; tick(dut);
  dut->req_valid_i = 1; dut->req_slot_i = 0;
  dut->req_is_sqrt_i = o.is_sqrt; dut->req_x_i = o.x; dut->req_d_i = o.d; dut->req_odd_exp_i = o.odd;
  tick(dut);
  dut->req_valid_i = 0;
  for (int c = 0; c < 40; c++) {
    tick(dut);
    if (dut->done_valid_o) return {dut->done_qt_o, dut->done_rem_sign_o, dut->done_rem_zero_o};
  }
  std::fprintf(stderr, "REF TIMEOUT\n");
  std::exit(2);
}

int main(int argc, char** argv) {
  Verilated::commandArgs(argc, argv);
  auto* dut = new Vpreemptible_c910_fdsu_v2;
  auto* ref = new Vpreemptible_c910_fdsu_v2;

  // 1. 4-level nested preemption bit-exact check (30 trials = 120 ops)
  int nested_checked = 0, nested_preempts = 0;
  for (int tr = 0; tr < 30; tr++) {
    Op ops[4]; Res exp[4];
    for (int s = 0; s < 4; s++) { ops[s] = rand_op(0); exp[s] = run_ref(ref, ops[s]); }
    dut->rst_n = 0; dut->req_valid_i = 0; dut->mig_req_i = 0;
    for (int i = 0; i < 3; i++) tick(dut);
    dut->rst_n = 1; tick(dut);
    bool iss[4] = {false}, dn[4] = {false};
    int fire[4] = {0, 4 + (tr % 5), 11 + (tr % 4), 17 + (tr % 3)};
    for (int c = 0; c < 400; c++) {
      dut->req_valid_i = 0;
      for (int s = 0; s < 4; s++) {
        if (!iss[s] && c >= fire[s]) {
          dut->req_slot_i = s; dut->eval();
          if (dut->req_ready_o) {
            dut->req_valid_i = 1;
            dut->req_is_sqrt_i = ops[s].is_sqrt; dut->req_x_i = ops[s].x;
            dut->req_d_i = ops[s].d; dut->req_odd_exp_i = ops[s].odd;
            iss[s] = true; break;
          }
        }
      }
      tick(dut);
      if (dut->preempt_evt_o) nested_preempts++;
      if (dut->done_valid_o) {
        int s = dut->done_slot_o;
        if (dut->done_qt_o != exp[s].qt || dut->done_rem_sign_o != exp[s].sign || dut->done_rem_zero_o != exp[s].zero) {
          std::fprintf(stderr, "NESTED MISMATCH tr=%d s=%d op=%d got=%llx exp=%llx\n",
                       tr, s, ops[s].is_sqrt, (unsigned long long)dut->done_qt_o, (unsigned long long)exp[s].qt);
          return 3;
        }
        dn[s] = true; nested_checked++;
      }
      if (dn[0] && dn[1] && dn[2] && dn[3]) break;
    }
    if (!(dn[0] && dn[1] && dn[2] && dn[3])) { std::fprintf(stderr, "NESTED TIMEOUT %d\n", tr); return 4; }
  }

  // 2. Periodic HP arrival sweeps (mixed / div / sqrt)
  std::vector<int> Ts = {18, 20, 22, 24, 26, 28, 32};
  const char* mixes[3] = {"mixed", "div", "sqrt"};
  std::printf("{\"nested_checked\": %d, \"nested_preempts\": %d, \"mixes\": {", nested_checked, nested_preempts);
  for (int mi = 0; mi < 3; mi++) {
    std::printf("%s\"%s\": [", mi ? "," : "", mixes[mi]);
    for (size_t pi = 0; pi < Ts.size(); pi++) {
      int T = Ts[pi];
      dut->rst_n = 0; dut->req_valid_i = 0; dut->mig_req_i = 0;
      for (int i = 0; i < 3; i++) tick(dut);
      dut->rst_n = 1; tick(dut);
      int bg_done = 0, hp_done = 0, hp_max = 0, pre = 0, wr = 0, rd = 0;
      int bg_fly = 0, hp_fly = 0, hp_rel = -1, next_hp = 6;
      Res bg_exp{}, hp_exp{};
      int cyc = 0;
      for (cyc = 0; cyc < 6000 && bg_done < 60; cyc++) {
        dut->req_valid_i = 0;
        if (cyc >= next_hp && !hp_fly) {
          dut->req_slot_i = 2; dut->eval();
          if (dut->req_ready_o) {
            Op o = rand_op(mi); hp_exp = run_ref(ref, o);
            dut->req_valid_i = 1; dut->req_is_sqrt_i = o.is_sqrt;
            dut->req_x_i = o.x; dut->req_d_i = o.d; dut->req_odd_exp_i = o.odd;
            hp_fly = 1; hp_rel = cyc; next_hp += T;
          }
        } else if (!bg_fly) {
          dut->req_slot_i = 0; dut->eval();
          if (dut->req_ready_o) {
            Op o = rand_op(mi); bg_exp = run_ref(ref, o);
            dut->req_valid_i = 1; dut->req_is_sqrt_i = o.is_sqrt;
            dut->req_x_i = o.x; dut->req_d_i = o.d; dut->req_odd_exp_i = o.odd;
            bg_fly = 1;
          }
        }
        tick(dut);
        if (dut->preempt_evt_o) pre++;
        if (dut->mem_wr_en_o) wr++;
        if (dut->mem_rd_en_o) rd++;
        if (dut->done_valid_o) {
          if (dut->done_slot_o == 2) {
            if (dut->done_qt_o != hp_exp.qt || dut->done_rem_sign_o != hp_exp.sign) {
              std::fprintf(stderr, "HP MISMATCH mix=%d T=%d\n", mi, T); return 5;
            }
            int lat = cyc - hp_rel + 1; if (lat > hp_max) hp_max = lat;
            hp_done++; hp_fly = 0;
          } else {
            if (dut->done_qt_o != bg_exp.qt || dut->done_rem_sign_o != bg_exp.sign) {
              std::fprintf(stderr, "BG MISMATCH mix=%d T=%d\n", mi, T); return 6;
            }
            bg_done++; bg_fly = 0;
          }
        }
      }
      std::printf("%s{\"T\":%d,\"bg_done\":%d,\"elapsed\":%d,\"hp_max\":%d,\"pre\":%d,\"wr\":%d,\"rd\":%d}",
                  pi ? "," : "", T, bg_done, cyc, hp_max, pre, wr, rd);
    }
    std::printf("]");
  }
  std::printf("}}\n");
  delete dut; delete ref;
  return 0;
}
"""


def run_cfg(name, mode, bus_w, mul_fold, k_abort, two_sided):
    bdir = WORK / f"obj_{name}"
    cmd = [
        "verilator", "--cc", "--exe", "--build", "-O3", "-j", "4",
        "-Wno-WIDTH", "-Wno-UNUSED", "-Wno-UNOPTFLAT", "-Wno-UNSIGNED", "-Wno-CASEINCOMPLETE",
        "--top-module", "preemptible_c910_fdsu_v2",
        f"-GMODE={mode}", f"-GBUS_W={bus_w}", f"-GPIPE_MUL=1", f"-GMUL_FOLD={mul_fold}",
        f"-GK_ABORT={k_abort}", f"-GTWO_SIDED={two_sided}",
        "--Mdir", str(bdir),
        str(WORK / "gated_clk_cell.v"),
        str(WORK / "ct_vfdsu_srt_radix16_bound_table.v"),
        str(WORK / "ct_vfdsu_srt_radix16_preempt.v"),
        str(WORK / "c910_l2alg_codec_v2.sv"),
        str(WORK / "preemptible_c910_fdsu_v2.sv"),
        str(WORK / "tb_c910_v2.cpp"),
    ]
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode != 0:
        print(f"BUILD FAIL {name}:\n{r.stderr[-1500:]}", file=sys.stderr)
        sys.exit(1)
    rr = subprocess.run([str(bdir / "Vpreemptible_c910_fdsu_v2")], capture_output=True, text=True)
    if rr.returncode != 0:
        print(f"RUN FAIL {name} rc={rr.returncode}:\n{rr.stderr}", file=sys.stderr)
        sys.exit(1)
    data = json.loads(rr.stdout.strip())
    max_lat = max(x["hp_max"] for m in data["mixes"].values() for x in m)
    t28_mix = [x for x in data["mixes"]["mixed"] if x["T"] == 28][0]
    t28_sq  = [x for x in data["mixes"]["sqrt"]  if x["T"] == 28][0]
    print(f"  [{name:18s}] nested={data['nested_checked']}/120 max_hp={max_lat:2d} "
          f"T28_mix(bg={t28_mix['bg_done']},el={t28_mix['elapsed']},wr={t28_mix['wr']}) "
          f"T28_sq(bg={t28_sq['bg_done']},el={t28_sq['elapsed']},wr={t28_sq['wr']})", flush=True)
    return data


def main():
    t0 = time.time()
    WORK.mkdir(parents=True, exist_ok=True)
    for filename in ("gated_clk_cell.v", "ct_vfdsu_srt_radix16_preempt.v",
                     "ct_vfdsu_srt_radix16_bound_table.v", "c910_l2alg_codec_v2.sv",
                     "preemptible_c910_fdsu_v2.sv"):
        shutil.copy2(RTL / "c910" / filename, WORK / filename)
    (WORK / "tb_c910_v2.cpp").write_text(gen_tb_cpp())

    cfgs = [
        ("c910_drain",         4, 64, 0, 0, 0),
        ("c910_replay",        3, 64, 0, 0, 0),
        ("c910_l0_b64",        0, 64, 0, 2, 0),
        ("c910_l1_v2_b64",     1, 64, 0, 2, 1),
        ("c910_l2a_6dsp_1s",   2, 64, 0, 2, 0),  # 1-sided ablation
        ("c910_l2a_6dsp_2s",   2, 64, 0, 2, 1),  # Theorem 7 Two-Sided!
        ("c910_l2a_2dsp_2s",   2, 64, 1, 2, 1),  # 2-DSP Folded + Two-Sided!
        ("c910_l2a_6dsp_b32",  2, 32, 0, 2, 1),
        ("c910_l2a_2dsp_b32",  2, 32, 1, 2, 1),
    ]
    res = {}
    for args in cfgs:
        res[args[0]] = run_cfg(*args)

    out = {"elapsed_s": round(time.time() - t0, 2), "results": res}
    RECEIPT.write_text(json.dumps(out, indent=2))
    print(f"C910 V2 ALL DONE in {out['elapsed_s']}s -> {RECEIPT}")


if __name__ == "__main__":
    main()
