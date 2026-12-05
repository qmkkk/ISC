// Unified Low-LUT L2-Alg v2 Codec for OpenC910 Radix-16 FP64 DIV & SQRT.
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
  assign enc_rem_in   = enc_is_sqrt_i ? rem_i[56:0] : {1'b0, rem_i[56:3], 2'b00};
  assign enc_rem_sh   = enc_rem_in >> {enc_k_i, 2'b00};
  assign enc_qt_in    = enc_is_sqrt_i ? qt_i[57:1]  : {1'b0, qt_i[57:2]};
  assign enc_packed57 = enc_qt_in | enc_rem_sh;

  logic [51:0] enc_dfrac;
  assign enc_dfrac = div_i[54:3];

  logic [127:0] enc_frame;
  always_comb begin
    if (enc_is_sqrt_i) begin
      // 62-bit SQRT frame: [0]=1, [4:1]=k, [61:5]=packed57 -> fits in 1x64b word!
      enc_frame = {66'b0, enc_packed57, enc_k_i, 1'b1};
    end else begin
      // 113-bit DIV frame (112b payload+tag + 1b op): fits in 2x64b / 4x32b words!
      enc_frame = {15'b0, enc_dfrac, enc_packed57[55:0], enc_k_i, 1'b0};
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
  assign dec_frame     = {dec_w3_i, dec_w2_i, dec_w1_i, dec_w0_i};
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
  assign dec_raw57 = dec_is_sqrt_o ? dec_packed57 : {dec_packed56, 1'b0};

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
  assign q_mask58 = {
    {4{q_nib_mask[13]}}, {4{q_nib_mask[12]}}, {4{q_nib_mask[11]}}, {4{q_nib_mask[10]}},
    {4{q_nib_mask[9]}},  {4{q_nib_mask[8]}},  {4{q_nib_mask[7]}},  {4{q_nib_mask[6]}},
    {4{q_nib_mask[5]}},  {4{q_nib_mask[4]}},  {4{q_nib_mask[3]}},  {4{q_nib_mask[2]}},
    {4{q_nib_mask[1]}},  {4{q_nib_mask[0]}},  2'b00
  };

  logic [57:0] ulp_vec;
  assign shift_o = shift_vec;
  assign ulp_vec = {shift_vec[53:0], 4'b0};

  // Single shared qt_o & single shared 58-bit subtractor for qtm_o!
  assign qt_o  = {dec_raw57, 1'b0} & q_mask58;
  assign qtm_o = qt_o - ulp_vec;

  // Single shared 52-bit right-shifter for integer Q_k (shift by 4*(13-k))
  logic [3:0]  inv_k;
  logic [51:0] q_int;
  assign inv_k = 4'd13 - dec_k_o;
  assign q_int = qt_o[57:6] >> {inv_k, 2'b00};

  // Shared multiplier operand M = is_sqrt ? Q_k : D
  logic [52:0] d_full;
  logic [51:0] m_op;
  assign d_full = {1'b1, dec_dfrac};
  assign m_op   = dec_is_sqrt_o ? q_int : d_full[51:0];

  logic [16:0] qa, qb, qc;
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

  assign neg_prod = 50'b0 - prod_lo50;

  // =========================================================================
  // 3. UNIFIED RESIDUAL RECONSTRUCTION (single 57b nibble left-shifter)
  // =========================================================================
  // Mask out Q_k bits to isolate W_hi in LSBs
  logic [56:0] whi_in, whi_sh;
  assign whi_in = dec_is_sqrt_o
                  ? (dec_packed57 & ~q_mask58[57:1])
                  : ({1'b0, dec_packed56} & ~{1'b0, q_mask58[57:2]});
  assign whi_sh = whi_in << {dec_k_o, 2'b00};

  // Low-bit masks derived directly from reversed q_nib_mask (zero extra LUTs!)
  logic [56:0] lo_4k_mask;  // 1s in bits [4k-1 : 0]
  assign lo_4k_mask = {
    1'b0,
    {4{q_nib_mask[0]}},  {4{q_nib_mask[1]}},  {4{q_nib_mask[2]}},  {4{q_nib_mask[3]}},
    {4{q_nib_mask[4]}},  {4{q_nib_mask[5]}},  {4{q_nib_mask[6]}},  {4{q_nib_mask[7]}},
    {4{q_nib_mask[8]}},  {4{q_nib_mask[9]}},  {4{q_nib_mask[10]}}, {4{q_nib_mask[11]}},
    {4{q_nib_mask[12]}}, {4{q_nib_mask[13]}}
  };

  // DIV: w_div_rec = whi_sh[55:2] | (neg_prod & lo_(4k-2)_mask)
  logic [49:0] div_z_mask;
  assign div_z_mask = lo_4k_mask[51:2];
  logic [53:0] w_div_rec;
  assign w_div_rec  = whi_sh[55:2] | {4'b0, (neg_prod & div_z_mask)};

  // SQRT: for k<=7, low 4k bits are 0; for k>=8, neg_prod << (56-4k) masked by lo_4k_mask
  logic [2:0]  sqrt_sk_nib; // 14 - k in 1..6 when k in 8..13
  logic [56:0] sqrt_neg_sh, rem_sqrt_lo57;
  assign sqrt_sk_nib   = 3'd6 - dec_k_o[2:0]; // k=8 -> 6 (24b), ..., k=13 -> 1 (4b)
  assign sqrt_neg_sh   = dec_k_o[3] ? (({7'b0, neg_prod} << {sqrt_sk_nib, 2'b00}) & lo_4k_mask) : 57'b0;
  assign rem_sqrt_lo57 = whi_sh | sqrt_neg_sh;

  assign rem_o  = dec_is_sqrt_o
                  ? {{4{rem_sqrt_lo57[56]}}, rem_sqrt_lo57}
                  : {{4{w_div_rec[53]}}, w_div_rec, 3'b000};
  assign div_o  = dec_is_sqrt_o ? 56'b0 : {d_full, 3'b000};
  assign bsel_o = dec_is_sqrt_o ? qt_o[56:50] : d_full[52:46];

endmodule
