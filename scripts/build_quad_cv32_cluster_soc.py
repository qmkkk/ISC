"""End-to-End 4-Core Mixed-Criticality OpenHW CV32E40P RISC-V Cluster SoC Evaluation
(Compiled GCC 13.2 -O2 -march=rv32imc C Binaries across 4 Unmodified CV32E40P Cores!).

Part A: Quad-Core FP64 Cholesky + Dual-RT Control Cluster (4x CV32E40P + 1x OpenC910 v2)
  - Core 0 (slot 0, BG) & Core 1 (slot 1, BG): Order-10 Cholesky FP64 (10 SQRT + 45 DIV each)
  - Core 2 (slot 2, RT-Med) & Core 3 (slot 3, RT-High): Dual independent periodic RT FP64 loops
  - Compares: private4 (4x FDSU), drain, replay, l0_b64, l1_v2 (0-DSP), l2a_6dsp, l2a_2dsp (2-DSP!)

Part B: Quad-Core 100 MHz 256-bit NIST P-256 ECC Cluster (4x CV32E40P + 1x Mont256 v2)
  - Core 0 (slot 0, BG) & Core 1 (slot 1, BG): 24-step chained NIST P-256 Montgomery chains
  - Core 2 (slot 2, RT-Med) & Core 3 (slot 3, RT-High): Dual independent periodic RT P-256 auth loops
  - Compares: private4 (4x ECC = 64 DSP!), drain, replay, l0 (548b), l2_2s (258b streaming + 2-sided!)
"""
import json
import math
import random
import struct
import subprocess
import sys
import time
from pathlib import Path

from isc_paths import BUILD, CV32_ROOT, RISCV_PREFIX, RTL, receipt_path, require_cv32

CV32_RTL = CV32_ROOT / "rtl"
CV32_BHV = CV32_ROOT / "bhv"
C910_V2 = RTL / "c910"
MONT_V2 = RTL / "mont"
WORK     = BUILD / "soc_4core"
RECEIPT = receipt_path("quad_cluster_receipt.json")
GCC      = RISCV_PREFIX + "gcc"
OBJCOPY  = RISCV_PREFIX + "objcopy"

P256 = (1 << 256) - (1 << 224) + (1 << 192) + (1 << 96) - 1
R_INV_P256 = pow(1 << 256, -1, P256)
MINV_P256 = (-pow(P256, -1, 1 << 16)) & 0xFFFF

CRT0_S = r"""
.section .text.init
.global _start
_start:
  la sp, _stack_top
  call main
1: j 1b
"""

LINK_LD = r"""
ENTRY(_start)
MEMORY { RAM (rwx) : ORIGIN = 0x00000000, LENGTH = 16K }
SECTIONS {
  .text : { *(.text.init) *(.text*) } > RAM
  .rodata : { *(.rodata*) } > RAM
  .data : { *(.data*) } > RAM
  .bss : { *(.bss*) *(COMMON) } > RAM
  _stack_top = ORIGIN(RAM) + LENGTH(RAM) - 16;
}
"""


def compile_c_to_hex(src_c: str, stem: str, out_dir: Path) -> Path:
    c_path = out_dir / f"{stem}.c"
    elf = out_dir / f"{stem}.elf"
    binf = out_dir / f"{stem}.bin"
    hexf = out_dir / f"{stem}.hex"
    c_path.write_text(src_c)
    cmd = [
        GCC, "-O2", "-march=rv32imc", "-mabi=ilp32", "-nostdlib", "-ffreestanding",
        "-T", str(out_dir / "link.ld"),
        str(out_dir / "crt0.S"), str(c_path), "-lgcc", "-o", str(elf),
    ]
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode != 0:
        print(f"GCC FAIL {stem}:\n{r.stderr}", file=sys.stderr)
        sys.exit(1)
    subprocess.run([OBJCOPY, "-O", "binary", str(elf), str(binf)], check=True)
    raw = binf.read_bytes()
    while len(raw) % 4 != 0:
        raw += b"\x00"
    words = [int.from_bytes(raw[i:i+4], "little") for i in range(0, len(raw), 4)]
    hexf.write_text("\n".join(f"{w:08x}" for w in words) + "\n")
    return hexf


# =============================================================================
# PART A: 4-CORE FP64 OPENC910 V2 CLUSTER
# =============================================================================
QUAD_FDSU_SV = r"""// 4-Core OpenHW CV32E40P Mixed-Criticality Cluster + Shared Preemptible OpenC910 v2
// ARCH: 0=PRIVATE4, 1=DRAIN, 2=REPLAY, 3=L0_B64, 4=L1_V2, 5=L2A_6DSP, 6=L2A_2DSP
module quad_cv32_fdsu_soc #(
  parameter int ARCH      = 5,
  parameter int MEM_WORDS = 4096,
  parameter string HEX_C0 = "c0.hex",
  parameter string HEX_C1 = "c1.hex",
  parameter string HEX_C2 = "c2.hex",
  parameter string HEX_C3 = "c3.hex"
) (
  input  logic        clk,
  input  logic        rst_n,
  output logic [3:0]  done_o,
  output logic [31:0] hash0_o, hash1_o, hash2_o, hash3_o,
  output logic [31:0] cyc0_o,  cyc1_o,
  output logic [31:0] lat2_o,  lat3_o,
  output logic [31:0] preempt_cnt_o,
  output logic [31:0] mem_wr_cnt_o,
  output logic [31:0] mem_rd_cnt_o
);
  logic [31:0] g_cycle;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) g_cycle <= 32'b0;
    else        g_cycle <= g_cycle + 32'd1;
  end

  logic        i_req [0:3], i_rvalid [0:3];
  logic [31:0] i_addr [0:3], i_rdata [0:3];
  logic        d_req [0:3], d_we [0:3], d_rvalid [0:3];
  logic [3:0]  d_be  [0:3];
  logic [31:0] d_addr [0:3], d_wdata [0:3], d_rdata [0:3];

  genvar c;
  generate
    for (c = 0; c < 4; c++) begin : gen_core
      cv32e40p_core #(
        .PULP_XPULP(0), .PULP_CLUSTER(0), .FPU(0), .PULP_ZFINX(0), .NUM_MHPMCOUNTERS(1)
      ) u_cpu (
        .clk_i(clk), .rst_ni(rst_n), .pulp_clock_en_i(1'b1), .scan_cg_en_i(1'b1),
        .boot_addr_i(32'h0), .mtvec_addr_i(32'h0), .dm_halt_addr_i(32'h0),
        .hart_id_i(c[31:0]), .dm_exception_addr_i(32'h0),
        .instr_req_o(i_req[c]), .instr_gnt_i(i_req[c]), .instr_rvalid_i(i_rvalid[c]),
        .instr_addr_o(i_addr[c]), .instr_rdata_i(i_rdata[c]),
        .data_req_o(d_req[c]), .data_gnt_i(d_req[c]), .data_rvalid_i(d_rvalid[c]),
        .data_we_o(d_we[c]), .data_be_o(d_be[c]), .data_addr_o(d_addr[c]),
        .data_wdata_o(d_wdata[c]), .data_rdata_i(d_rdata[c]),
        .apu_req_o(), .apu_gnt_i(1'b0), .apu_operands_o(), .apu_op_o(), .apu_flags_o(),
        .apu_rvalid_i(1'b0), .apu_result_i(32'b0), .apu_flags_i(5'b0),
        .irq_i(32'b0), .irq_ack_o(), .irq_id_o(),
        .debug_req_i(1'b0), .debug_havereset_o(), .debug_running_o(), .debug_halted_o(),
        .fetch_enable_i(1'b1), .core_sleep_o()
      );
    end
  endgenerate

  logic [31:0] sram0 [0:MEM_WORDS-1], sram1 [0:MEM_WORDS-1];
  logic [31:0] sram2 [0:MEM_WORDS-1], sram3 [0:MEM_WORDS-1];
`ifndef SYNTHESIS
  initial begin
    for (int k = 0; k < MEM_WORDS; k++) begin
      sram0[k]=0; sram1[k]=0; sram2[k]=0; sram3[k]=0;
    end
    $readmemh(HEX_C0, sram0); $readmemh(HEX_C1, sram1);
    $readmemh(HEX_C2, sram2); $readmemh(HEX_C3, sram3);
  end
`endif

  logic [52:0] reg_x [0:3], reg_d [0:3];
  logic [3:0]  reg_sqrt, reg_odd, req_pend, res_ready;
  logic [55:0] reg_qt [0:3];
  logic [3:0]  reg_rsign, reg_rzero;
  logic [31:0] hash_q [0:3], metric_q [0:3];

  assign hash0_o = hash_q[0]; assign hash1_o = hash_q[1];
  assign hash2_o = hash_q[2]; assign hash3_o = hash_q[3];
  assign cyc0_o  = metric_q[0]; assign cyc1_o = metric_q[1];
  assign lat2_o  = metric_q[2]; assign lat3_o = metric_q[3];

  logic        acc_accept [0:3], acc_done [0:3];
  logic [55:0] acc_qt [0:3];
  logic        acc_rsign [0:3], acc_rzero [0:3];
  logic        sh_mem_wr, sh_mem_rd, sh_preempt;

  generate
    if (ARCH == 0) begin : gen_priv4
      assign sh_mem_wr = 1'b0; assign sh_mem_rd = 1'b0; assign sh_preempt = 1'b0;
      for (c = 0; c < 4; c++) begin : gen_pu
        logic rdy_c;
        assign acc_accept[c] = req_pend[c] && rdy_c;
        preemptible_c910_fdsu_v2 #(.MODE(4), .BUS_W(64), .PIPE_MUL(1), .MUL_FOLD(0), .K_ABORT(0), .TWO_SIDED(0)) u_p (
          .clk(clk), .rst_n(rst_n),
          .req_valid_i(req_pend[c]), .req_slot_i(2'd0),
          .req_is_sqrt_i(reg_sqrt[c]), .req_x_i(reg_x[c]), .req_d_i(reg_d[c]), .req_odd_exp_i(reg_odd[c]),
          .req_ready_o(rdy_c),
          .done_valid_o(acc_done[c]), .done_slot_o(), .done_qt_o(acc_qt[c]),
          .done_rem_sign_o(acc_rsign[c]), .done_rem_zero_o(acc_rzero[c]),
          .mig_req_i(1'b0), .mig_valid_o(), .mig_slot_o(), .mig_frame_o(),
          .busy_o(), .active_slot_o(), .mem_wr_en_o(), .mem_rd_en_o(), .preempt_evt_o()
        );
      end
    end else begin : gen_shared
      localparam int U_MODE = (ARCH == 1) ? 4 : (ARCH == 2) ? 3 : (ARCH == 3) ? 0 : (ARCH == 4) ? 1 : 2;
      localparam bit U_FOLD = (ARCH == 6) ? 1'b1 : 1'b0;
      localparam int U_KAB  = (ARCH >= 3) ? 2 : 0;
      localparam bit U_2S   = (ARCH >= 4) ? 1'b1 : 1'b0;

      // Priority issue: Core 3 (highest) > Core 2 > Core 1 > Core 0
      logic        sh_req_v, sh_rdy, sh_done_v, sh_rsign, sh_rzero;
      logic [1:0]  sh_req_s, sh_done_s;
      logic [55:0] sh_qt;
      always_comb begin
        sh_req_v = 1'b0; sh_req_s = 2'd0;
        if      (req_pend[3]) begin sh_req_v = 1'b1; sh_req_s = 2'd3; end
        else if (req_pend[2]) begin sh_req_v = 1'b1; sh_req_s = 2'd2; end
        else if (req_pend[1]) begin sh_req_v = 1'b1; sh_req_s = 2'd1; end
        else if (req_pend[0]) begin sh_req_v = 1'b1; sh_req_s = 2'd0; end
        for (int k = 0; k < 4; k++) begin
          acc_accept[k] = sh_req_v && sh_rdy && (sh_req_s == k[1:0]);
          acc_done[k]   = sh_done_v && (sh_done_s == k[1:0]);
          acc_qt[k]     = sh_qt;
          acc_rsign[k]  = sh_rsign;
          acc_rzero[k]  = sh_rzero;
        end
      end

      preemptible_c910_fdsu_v2 #(
        .MODE(U_MODE), .BUS_W(64), .PIPE_MUL(1), .MUL_FOLD(U_FOLD), .K_ABORT(U_KAB), .TWO_SIDED(U_2S)
      ) u_sh (
        .clk(clk), .rst_n(rst_n),
        .req_valid_i(sh_req_v), .req_slot_i(sh_req_s),
        .req_is_sqrt_i(reg_sqrt[sh_req_s]), .req_x_i(reg_x[sh_req_s]),
        .req_d_i(reg_d[sh_req_s]), .req_odd_exp_i(reg_odd[sh_req_s]),
        .req_ready_o(sh_rdy),
        .done_valid_o(sh_done_v), .done_slot_o(sh_done_s),
        .done_qt_o(sh_qt), .done_rem_sign_o(sh_rsign), .done_rem_zero_o(sh_rzero),
        .mig_req_i(1'b0), .mig_valid_o(), .mig_slot_o(), .mig_frame_o(),
        .busy_o(), .active_slot_o(),
        .mem_wr_en_o(sh_mem_wr), .mem_rd_en_o(sh_mem_rd), .preempt_evt_o(sh_preempt)
      );
    end
  endgenerate

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      preempt_cnt_o <= 32'b0; mem_wr_cnt_o <= 32'b0; mem_rd_cnt_o <= 32'b0;
      done_o <= 4'b0; req_pend <= 4'b0; res_ready <= 4'b0;
      reg_sqrt <= 4'b0; reg_odd <= 4'b0; reg_rsign <= 4'b0; reg_rzero <= 4'b0;
      for (int k = 0; k < 4; k++) begin
        i_rvalid[k] <= 1'b0; i_rdata[k] <= 32'b0;
        d_rvalid[k] <= 1'b0; d_rdata[k] <= 32'b0;
        reg_x[k] <= 53'b0; reg_d[k] <= 53'b0; reg_qt[k] <= 56'b0;
        hash_q[k] <= 32'b0; metric_q[k] <= 32'b0;
      end
    end else begin
      if (sh_preempt) preempt_cnt_o <= preempt_cnt_o + 32'd1;
      if (sh_mem_wr)  mem_wr_cnt_o  <= mem_wr_cnt_o  + 32'd1;
      if (sh_mem_rd)  mem_rd_cnt_o  <= mem_rd_cnt_o  + 32'd1;

      for (int k = 0; k < 4; k++) begin
        if (acc_accept[k]) req_pend[k] <= 1'b0;
        if (acc_done[k]) begin
          res_ready[k] <= 1'b1; reg_qt[k] <= acc_qt[k];
          reg_rsign[k] <= acc_rsign[k]; reg_rzero[k] <= acc_rzero[k];
        end

        i_rvalid[k] <= i_req[k];
        if (i_req[k]) begin
          case (k)
            0: i_rdata[0] <= sram0[i_addr[0][$clog2(MEM_WORDS)+1:2]];
            1: i_rdata[1] <= sram1[i_addr[1][$clog2(MEM_WORDS)+1:2]];
            2: i_rdata[2] <= sram2[i_addr[2][$clog2(MEM_WORDS)+1:2]];
            3: i_rdata[3] <= sram3[i_addr[3][$clog2(MEM_WORDS)+1:2]];
          endcase
        end

        d_rvalid[k] <= d_req[k];
        if (d_req[k]) begin
          if (d_addr[k][31:28] == 4'h2) begin
            if (d_we[k]) begin
              case (d_addr[k][7:0])
                8'h00: reg_x[k][31:0]  <= d_wdata[k];
                8'h04: reg_x[k][52:32] <= d_wdata[k][20:0];
                8'h08: reg_d[k][31:0]  <= d_wdata[k];
                8'h0C: reg_d[k][52:32] <= d_wdata[k][20:0];
                8'h10: begin
                  reg_sqrt[k] <= d_wdata[k][0]; reg_odd[k] <= d_wdata[k][1];
                  req_pend[k] <= 1'b1; res_ready[k] <= 1'b0;
                end
                8'h40: hash_q[k]   <= d_wdata[k];
                8'h44: metric_q[k] <= d_wdata[k];
                8'h48: done_o[k]   <= d_wdata[k][0];
                default: ;
              endcase
            end else begin
              case (d_addr[k][7:0])
                8'h14: d_rdata[k] <= {31'b0, res_ready[k]};
                8'h18: d_rdata[k] <= reg_qt[k][31:0];
                8'h1C: d_rdata[k] <= {6'b0, reg_rzero[k], reg_rsign[k], reg_qt[k][55:32]};
                8'h30: d_rdata[k] <= g_cycle;
                default: d_rdata[k] <= 32'b0;
              endcase
            end
          end else begin
            if (d_we[k]) begin
              case (k)
                0: begin
                  if (d_be[0][0]) sram0[d_addr[0][$clog2(MEM_WORDS)+1:2]][7:0]   <= d_wdata[0][7:0];
                  if (d_be[0][1]) sram0[d_addr[0][$clog2(MEM_WORDS)+1:2]][15:8]  <= d_wdata[0][15:8];
                  if (d_be[0][2]) sram0[d_addr[0][$clog2(MEM_WORDS)+1:2]][23:16] <= d_wdata[0][23:16];
                  if (d_be[0][3]) sram0[d_addr[0][$clog2(MEM_WORDS)+1:2]][31:24] <= d_wdata[0][31:24];
                end
                1: begin
                  if (d_be[1][0]) sram1[d_addr[1][$clog2(MEM_WORDS)+1:2]][7:0]   <= d_wdata[1][7:0];
                  if (d_be[1][1]) sram1[d_addr[1][$clog2(MEM_WORDS)+1:2]][15:8]  <= d_wdata[1][15:8];
                  if (d_be[1][2]) sram1[d_addr[1][$clog2(MEM_WORDS)+1:2]][23:16] <= d_wdata[1][23:16];
                  if (d_be[1][3]) sram1[d_addr[1][$clog2(MEM_WORDS)+1:2]][31:24] <= d_wdata[1][31:24];
                end
                2: begin
                  if (d_be[2][0]) sram2[d_addr[2][$clog2(MEM_WORDS)+1:2]][7:0]   <= d_wdata[2][7:0];
                  if (d_be[2][1]) sram2[d_addr[2][$clog2(MEM_WORDS)+1:2]][15:8]  <= d_wdata[2][15:8];
                  if (d_be[2][2]) sram2[d_addr[2][$clog2(MEM_WORDS)+1:2]][23:16] <= d_wdata[2][23:16];
                  if (d_be[2][3]) sram2[d_addr[2][$clog2(MEM_WORDS)+1:2]][31:24] <= d_wdata[2][31:24];
                end
                3: begin
                  if (d_be[3][0]) sram3[d_addr[3][$clog2(MEM_WORDS)+1:2]][7:0]   <= d_wdata[3][7:0];
                  if (d_be[3][1]) sram3[d_addr[3][$clog2(MEM_WORDS)+1:2]][15:8]  <= d_wdata[3][15:8];
                  if (d_be[3][2]) sram3[d_addr[3][$clog2(MEM_WORDS)+1:2]][23:16] <= d_wdata[3][23:16];
                  if (d_be[3][3]) sram3[d_addr[3][$clog2(MEM_WORDS)+1:2]][31:24] <= d_wdata[3][31:24];
                end
              endcase
            end else begin
              case (k)
                0: d_rdata[0] <= sram0[d_addr[0][$clog2(MEM_WORDS)+1:2]];
                1: d_rdata[1] <= sram1[d_addr[1][$clog2(MEM_WORDS)+1:2]];
                2: d_rdata[2] <= sram2[d_addr[2][$clog2(MEM_WORDS)+1:2]];
                3: d_rdata[3] <= sram3[d_addr[3][$clog2(MEM_WORDS)+1:2]];
              endcase
            end
          end
        end
      end
    end
  end
endmodule
"""


def gen_fdsu_bg_c(seed: int, n_ops: int = 55) -> str:
    rng = random.Random(seed)
    rows = []
    # Order-10 Cholesky pattern: 10 SQRT + 45 DIV = 55 ops
    for idx in range(n_ops):
        is_sq = 1 if (idx % 6 == 0 and idx < 60) else 0
        x = (1 << 52) | rng.getrandbits(52)
        d = (1 << 52) | rng.getrandbits(52)
        odd = rng.getrandbits(1)
        rows.append(f"{{{x & 0xFFFFFFFF}u, {x >> 32}u, {d & 0xFFFFFFFF}u, {d >> 32}u, {(odd<<1)|is_sq}u}}")
    return f"""#include <stdint.h>
#define X_LO (*(volatile uint32_t*)0x20000000u)
#define X_HI (*(volatile uint32_t*)0x20000004u)
#define D_LO (*(volatile uint32_t*)0x20000008u)
#define D_HI (*(volatile uint32_t*)0x2000000Cu)
#define CTRL (*(volatile uint32_t*)0x20000010u)
#define STAT (*(volatile uint32_t*)0x20000014u)
#define Q_LO (*(volatile uint32_t*)0x20000018u)
#define Q_HI (*(volatile uint32_t*)0x2000001Cu)
#define CYC  (*(volatile uint32_t*)0x20000030u)
#define HASH (*(volatile uint32_t*)0x20000040u)
#define METR (*(volatile uint32_t*)0x20000044u)
#define DONE (*(volatile uint32_t*)0x20000048u)

struct Op {{ uint32_t xl, xh, dl, dh, ctrl; }};
static const struct Op OPS[{n_ops}] = {{ {", ".join(rows)} }};

int main(void) {{
  uint32_t h = 0x811c9dc5u;
  for (int i = 0; i < {n_ops}; i++) {{
    X_LO = OPS[i].xl; X_HI = OPS[i].xh;
    D_LO = OPS[i].dl; D_HI = OPS[i].dh;
    CTRL = OPS[i].ctrl;
    while (!(STAT & 1u)) {{}}
    h = (h ^ Q_LO) * 16777619u;
    h = (h ^ Q_HI) * 16777619u;
  }}
  METR = CYC;
  HASH = h;
  DONE = 1u;
  while (1) {{}}
  return 0;
}}
"""


def gen_fdsu_rt_c(seed: int, period: int, offset: int, n_ops: int = 36) -> str:
    rng = random.Random(seed)
    rows = []
    for idx in range(n_ops):
        is_sq = idx & 1
        x = (1 << 52) | rng.getrandbits(52)
        d = (1 << 52) | rng.getrandbits(52)
        odd = rng.getrandbits(1)
        rows.append(f"{{{x & 0xFFFFFFFF}u, {x >> 32}u, {d & 0xFFFFFFFF}u, {d >> 32}u, {(odd<<1)|is_sq}u}}")
    return f"""#include <stdint.h>
#define X_LO (*(volatile uint32_t*)0x20000000u)
#define X_HI (*(volatile uint32_t*)0x20000004u)
#define D_LO (*(volatile uint32_t*)0x20000008u)
#define D_HI (*(volatile uint32_t*)0x2000000Cu)
#define CTRL (*(volatile uint32_t*)0x20000010u)
#define STAT (*(volatile uint32_t*)0x20000014u)
#define Q_LO (*(volatile uint32_t*)0x20000018u)
#define Q_HI (*(volatile uint32_t*)0x2000001Cu)
#define CYC  (*(volatile uint32_t*)0x20000030u)
#define HASH (*(volatile uint32_t*)0x20000040u)
#define METR (*(volatile uint32_t*)0x20000044u)
#define DONE (*(volatile uint32_t*)0x20000048u)

struct Op {{ uint32_t xl, xh, dl, dh, ctrl; }};
static const struct Op OPS[{n_ops}] = {{ {", ".join(rows)} }};

int main(void) {{
  uint32_t h = 0x811c9dc5u, max_lat = 0, next_rel = {offset}u;
  for (int i = 0; i < {n_ops}; i++) {{
    while (CYC < next_rel) {{}}
    uint32_t t0 = next_rel;
    X_LO = OPS[i].xl; X_HI = OPS[i].xh;
    D_LO = OPS[i].dl; D_HI = OPS[i].dh;
    CTRL = OPS[i].ctrl;
    while (!(STAT & 1u)) {{}}
    uint32_t lat = CYC - t0;
    if (lat > max_lat) max_lat = lat;
    h = (h ^ Q_LO) * 16777619u;
    h = (h ^ Q_HI) * 16777619u;
    next_rel += {period}u;
  }}
  METR = max_lat;
  HASH = h;
  DONE = 1u;
  while (1) {{}}
  return 0;
}}
"""


QUAD_FDSU_TB = r"""#include <cstdint>
#include <cstdio>
#include "Vquad_cv32_fdsu_soc.h"
#include "verilated.h"

int main(int argc, char** argv) {
  Verilated::commandArgs(argc, argv);
  auto* dut = new Vquad_cv32_fdsu_soc;
  dut->rst_n = 0;
  for (int i = 0; i < 6; i++) { dut->clk = 0; dut->eval(); dut->clk = 1; dut->eval(); }
  dut->rst_n = 1;
  int cyc = 0;
  for (cyc = 0; cyc < 50000; cyc++) {
    dut->clk = 0; dut->eval();
    dut->clk = 1; dut->eval();
    if (dut->done_o == 0xF) break;
  }
  std::printf("{\"done\":%u,\"h0\":\"0x%08x\",\"h1\":\"0x%08x\",\"h2\":\"0x%08x\",\"h3\":\"0x%08x\","
              "\"c0_cyc\":%u,\"c1_cyc\":%u,\"c2_max_lat\":%u,\"c3_max_lat\":%u,"
              "\"preempts\":%u,\"mem_wr\":%u,\"mem_rd\":%u,\"sim_cyc\":%d}\n",
              dut->done_o, dut->hash0_o, dut->hash1_o, dut->hash2_o, dut->hash3_o,
              dut->cyc0_o, dut->cyc1_o, dut->lat2_o, dut->lat3_o,
              dut->preempt_cnt_o, dut->mem_wr_cnt_o, dut->mem_rd_cnt_o, cyc);
  delete dut;
  return 0;
}
"""


# =============================================================================
# PART B: 4-CORE 100 MHz 256-BIT NIST P-256 ECC CLUSTER
# =============================================================================
QUAD_ECC_SV = r"""// 4-Core OpenHW CV32E40P Mixed-Criticality Cluster + Shared 100 MHz 256-bit ECC Montgomery v2
// ARCH: 0=PRIVATE4, 1=DRAIN, 2=REPLAY, 3=L0 (548b), 4=L2_2S (258b streaming + two-sided)
module quad_cv32_ecc_soc #(
  parameter int ARCH      = 4,
  parameter int MEM_WORDS = 4096,
  parameter string HEX_C0 = "e0.hex",
  parameter string HEX_C1 = "e1.hex",
  parameter string HEX_C2 = "e2.hex",
  parameter string HEX_C3 = "e3.hex"
) (
  input  logic        clk,
  input  logic        rst_n,
  output logic [3:0]  done_o,
  output logic [31:0] hash0_o, hash1_o, hash2_o, hash3_o,
  output logic [31:0] cyc0_o,  cyc1_o,
  output logic [31:0] lat2_o,  lat3_o,
  output logic [31:0] preempt_cnt_o,
  output logic [31:0] mem_wr_cnt_o,
  output logic [31:0] mem_rd_cnt_o
);
  logic [31:0] g_cycle;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) g_cycle <= 32'b0;
    else        g_cycle <= g_cycle + 32'd1;
  end

  logic        i_req [0:3], i_rvalid [0:3];
  logic [31:0] i_addr [0:3], i_rdata [0:3];
  logic        d_req [0:3], d_we [0:3], d_rvalid [0:3];
  logic [3:0]  d_be  [0:3];
  logic [31:0] d_addr [0:3], d_wdata [0:3], d_rdata [0:3];

  genvar c;
  generate
    for (c = 0; c < 4; c++) begin : gen_core
      cv32e40p_core #(
        .PULP_XPULP(0), .PULP_CLUSTER(0), .FPU(0), .PULP_ZFINX(0), .NUM_MHPMCOUNTERS(1)
      ) u_cpu (
        .clk_i(clk), .rst_ni(rst_n), .pulp_clock_en_i(1'b1), .scan_cg_en_i(1'b1),
        .boot_addr_i(32'h0), .mtvec_addr_i(32'h0), .dm_halt_addr_i(32'h0),
        .hart_id_i(c[31:0]), .dm_exception_addr_i(32'h0),
        .instr_req_o(i_req[c]), .instr_gnt_i(i_req[c]), .instr_rvalid_i(i_rvalid[c]),
        .instr_addr_o(i_addr[c]), .instr_rdata_i(i_rdata[c]),
        .data_req_o(d_req[c]), .data_gnt_i(d_req[c]), .data_rvalid_i(d_rvalid[c]),
        .data_we_o(d_we[c]), .data_be_o(d_be[c]), .data_addr_o(d_addr[c]),
        .data_wdata_o(d_wdata[c]), .data_rdata_i(d_rdata[c]),
        .apu_req_o(), .apu_gnt_i(1'b0), .apu_operands_o(), .apu_op_o(), .apu_flags_o(),
        .apu_rvalid_i(1'b0), .apu_result_i(32'b0), .apu_flags_i(5'b0),
        .irq_i(32'b0), .irq_ack_o(), .irq_id_o(),
        .debug_req_i(1'b0), .debug_havereset_o(), .debug_running_o(), .debug_halted_o(),
        .fetch_enable_i(1'b1), .core_sleep_o()
      );
    end
  endgenerate

  logic [31:0] sram0 [0:MEM_WORDS-1], sram1 [0:MEM_WORDS-1];
  logic [31:0] sram2 [0:MEM_WORDS-1], sram3 [0:MEM_WORDS-1];
`ifndef SYNTHESIS
  initial begin
    for (int k = 0; k < MEM_WORDS; k++) begin
      sram0[k]=0; sram1[k]=0; sram2[k]=0; sram3[k]=0;
    end
    $readmemh(HEX_C0, sram0); $readmemh(HEX_C1, sram1);
    $readmemh(HEX_C2, sram2); $readmemh(HEX_C3, sram3);
  end
`endif

  // Hardwired NIST P-256 prime & minv (eliminates redundant MMIO writes per op, matches real crypto engines!)
  localparam logic [255:0] P256_M    = 256'hffffffff_00000001_00000000_00000000_00000000_ffffffff_ffffffff_ffffffff;
  localparam logic [15:0]  P256_MINV = 16'h0001;

  logic [31:0] reg_a [0:3][0:7], reg_b [0:3][0:7], reg_res [0:3][0:7];
  logic [3:0]  req_pend, res_ready;
  logic [31:0] hash_q [0:3], metric_q [0:3];
  assign hash0_o = hash_q[0]; assign hash1_o = hash_q[1];
  assign hash2_o = hash_q[2]; assign hash3_o = hash_q[3];
  assign cyc0_o  = metric_q[0]; assign cyc1_o = metric_q[1];
  assign lat2_o  = metric_q[2]; assign lat3_o = metric_q[3];

  logic [255:0] core_a [0:3], core_b [0:3];
  always_comb begin
    for (int k = 0; k < 4; k++) begin
      core_a[k] = {reg_a[k][7], reg_a[k][6], reg_a[k][5], reg_a[k][4],
                   reg_a[k][3], reg_a[k][2], reg_a[k][1], reg_a[k][0]};
      core_b[k] = {reg_b[k][7], reg_b[k][6], reg_b[k][5], reg_b[k][4],
                   reg_b[k][3], reg_b[k][2], reg_b[k][1], reg_b[k][0]};
    end
  end

  logic         acc_accept [0:3], acc_done [0:3];
  logic [255:0] acc_res [0:3];
  logic         sh_mem_wr, sh_mem_rd, sh_preempt;

  generate
    if (ARCH == 0) begin : gen_priv4
      assign sh_mem_wr = 1'b0; assign sh_mem_rd = 1'b0; assign sh_preempt = 1'b0;
      for (c = 0; c < 4; c++) begin : gen_pu
        logic rdy_c;
        assign acc_accept[c] = req_pend[c] && rdy_c;
        preemptible_mont_v2 #(.W_BITS(256), .MODE(3), .K_ABORT(0), .K_DRAIN(0), .TWO_SIDED(0)) u_p (
          .clk(clk), .rst_n(rst_n),
          .req_valid_i(req_pend[c]), .req_ready_o(rdy_c), .req_slot_i(2'd0),
          .req_a_i(core_a[c]), .req_b_i(core_b[c]), .req_m_i(P256_M), .req_minv_i(P256_MINV),
          .done_valid_o(acc_done[c]), .done_slot_o(), .done_res_o(acc_res[c]),
          .busy_o(), .active_slot_o(), .preempt_event_o(), .mem_wr_en_o(), .mem_rd_en_o()
        );
      end
    end else begin : gen_shared
      localparam int U_MODE = (ARCH == 1) ? 3 : (ARCH == 2) ? 2 : (ARCH == 3) ? 0 : 1;
      localparam int U_KAB  = (ARCH >= 3) ? 2 : 0;
      localparam int U_KDR  = (ARCH == 4) ? 2 : 0;
      localparam bit U_2S   = (ARCH == 4) ? 1'b1 : 1'b0;

      logic         sh_req_v, sh_rdy, sh_done_v;
      logic [1:0]   sh_req_s, sh_done_s;
      logic [255:0] sh_res;
      always_comb begin
        sh_req_v = 1'b0; sh_req_s = 2'd0;
        if      (req_pend[3]) begin sh_req_v = 1'b1; sh_req_s = 2'd3; end
        else if (req_pend[2]) begin sh_req_v = 1'b1; sh_req_s = 2'd2; end
        else if (req_pend[1]) begin sh_req_v = 1'b1; sh_req_s = 2'd1; end
        else if (req_pend[0]) begin sh_req_v = 1'b1; sh_req_s = 2'd0; end
        for (int k = 0; k < 4; k++) begin
          acc_accept[k] = sh_req_v && sh_rdy && (sh_req_s == k[1:0]);
          acc_done[k]   = sh_done_v && (sh_done_s == k[1:0]);
          acc_res[k]    = sh_res;
        end
      end

      preemptible_mont_v2 #(
        .W_BITS(256), .MODE(U_MODE), .K_ABORT(U_KAB), .K_DRAIN(U_KDR), .TWO_SIDED(U_2S)
      ) u_sh (
        .clk(clk), .rst_n(rst_n),
        .req_valid_i(sh_req_v), .req_ready_o(sh_rdy), .req_slot_i(sh_req_s),
        .req_a_i(core_a[sh_req_s]), .req_b_i(core_b[sh_req_s]), .req_m_i(P256_M), .req_minv_i(P256_MINV),
        .done_valid_o(sh_done_v), .done_slot_o(sh_done_s), .done_res_o(sh_res),
        .busy_o(), .active_slot_o(),
        .preempt_event_o(sh_preempt), .mem_wr_en_o(sh_mem_wr), .mem_rd_en_o(sh_mem_rd)
      );
    end
  endgenerate

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      preempt_cnt_o <= 32'b0; mem_wr_cnt_o <= 32'b0; mem_rd_cnt_o <= 32'b0;
      done_o <= 4'b0; req_pend <= 4'b0; res_ready <= 4'b0;
      for (int k = 0; k < 4; k++) begin
        i_rvalid[k] <= 1'b0; i_rdata[k] <= 32'b0;
        d_rvalid[k] <= 1'b0; d_rdata[k] <= 32'b0;
        hash_q[k] <= 32'b0; metric_q[k] <= 32'b0;
        for (int w = 0; w < 8; w++) begin reg_a[k][w] <= 0; reg_b[k][w] <= 0; reg_res[k][w] <= 0; end
      end
    end else begin
      if (sh_preempt) preempt_cnt_o <= preempt_cnt_o + 32'd1;
      if (sh_mem_wr)  mem_wr_cnt_o  <= mem_wr_cnt_o  + 32'd1;
      if (sh_mem_rd)  mem_rd_cnt_o  <= mem_rd_cnt_o  + 32'd1;

      for (int k = 0; k < 4; k++) begin
        if (acc_accept[k]) req_pend[k] <= 1'b0;
        if (acc_done[k]) begin
          res_ready[k] <= 1'b1;
          for (int w = 0; w < 8; w++) reg_res[k][w] <= acc_res[k][w*32 +: 32];
        end

        i_rvalid[k] <= i_req[k];
        if (i_req[k]) begin
          case (k)
            0: i_rdata[0] <= sram0[i_addr[0][$clog2(MEM_WORDS)+1:2]];
            1: i_rdata[1] <= sram1[i_addr[1][$clog2(MEM_WORDS)+1:2]];
            2: i_rdata[2] <= sram2[i_addr[2][$clog2(MEM_WORDS)+1:2]];
            3: i_rdata[3] <= sram3[i_addr[3][$clog2(MEM_WORDS)+1:2]];
          endcase
        end

        d_rvalid[k] <= d_req[k];
        if (d_req[k]) begin
          if (d_addr[k][31:28] == 4'h2) begin
            if (d_we[k]) begin
              if (d_addr[k][7:5] == 3'b000)      reg_a[k][d_addr[k][4:2]] <= d_wdata[k];
              else if (d_addr[k][7:5] == 3'b001) reg_b[k][d_addr[k][4:2]] <= d_wdata[k];
              else case (d_addr[k][7:0])
                8'h80: begin
                  // CMD=1: start with A,B; CMD=2: hardware chain-feedback (reg_a <= reg_res, start!)
                  if (d_wdata[k][1]) begin
                    for (int w = 0; w < 8; w++) reg_a[k][w] <= reg_res[k][w];
                  end
                  req_pend[k] <= 1'b1; res_ready[k] <= 1'b0;
                end
                8'h90: hash_q[k]   <= d_wdata[k];
                8'h94: metric_q[k] <= d_wdata[k];
                8'h98: done_o[k]   <= d_wdata[k][0];
                default: ;
              endcase
            end else begin
              if (d_addr[k][7:5] == 3'b010) d_rdata[k] <= reg_res[k][d_addr[k][4:2]];
              else case (d_addr[k][7:0])
                8'h84: d_rdata[k] <= {31'b0, res_ready[k]};
                8'h88: d_rdata[k] <= g_cycle;
                default: d_rdata[k] <= 32'b0;
              endcase
            end
          end else begin
            if (d_we[k]) begin
              case (k)
                0: begin
                  if (d_be[0][0]) sram0[d_addr[0][$clog2(MEM_WORDS)+1:2]][7:0]   <= d_wdata[0][7:0];
                  if (d_be[0][1]) sram0[d_addr[0][$clog2(MEM_WORDS)+1:2]][15:8]  <= d_wdata[0][15:8];
                  if (d_be[0][2]) sram0[d_addr[0][$clog2(MEM_WORDS)+1:2]][23:16] <= d_wdata[0][23:16];
                  if (d_be[0][3]) sram0[d_addr[0][$clog2(MEM_WORDS)+1:2]][31:24] <= d_wdata[0][31:24];
                end
                1: begin
                  if (d_be[1][0]) sram1[d_addr[1][$clog2(MEM_WORDS)+1:2]][7:0]   <= d_wdata[1][7:0];
                  if (d_be[1][1]) sram1[d_addr[1][$clog2(MEM_WORDS)+1:2]][15:8]  <= d_wdata[1][15:8];
                  if (d_be[1][2]) sram1[d_addr[1][$clog2(MEM_WORDS)+1:2]][23:16] <= d_wdata[1][23:16];
                  if (d_be[1][3]) sram1[d_addr[1][$clog2(MEM_WORDS)+1:2]][31:24] <= d_wdata[1][31:24];
                end
                2: begin
                  if (d_be[2][0]) sram2[d_addr[2][$clog2(MEM_WORDS)+1:2]][7:0]   <= d_wdata[2][7:0];
                  if (d_be[2][1]) sram2[d_addr[2][$clog2(MEM_WORDS)+1:2]][15:8]  <= d_wdata[2][15:8];
                  if (d_be[2][2]) sram2[d_addr[2][$clog2(MEM_WORDS)+1:2]][23:16] <= d_wdata[2][23:16];
                  if (d_be[2][3]) sram2[d_addr[2][$clog2(MEM_WORDS)+1:2]][31:24] <= d_wdata[2][31:24];
                end
                3: begin
                  if (d_be[3][0]) sram3[d_addr[3][$clog2(MEM_WORDS)+1:2]][7:0]   <= d_wdata[3][7:0];
                  if (d_be[3][1]) sram3[d_addr[3][$clog2(MEM_WORDS)+1:2]][15:8]  <= d_wdata[3][15:8];
                  if (d_be[3][2]) sram3[d_addr[3][$clog2(MEM_WORDS)+1:2]][23:16] <= d_wdata[3][23:16];
                  if (d_be[3][3]) sram3[d_addr[3][$clog2(MEM_WORDS)+1:2]][31:24] <= d_wdata[3][31:24];
                end
              endcase
            end else begin
              case (k)
                0: d_rdata[0] <= sram0[d_addr[0][$clog2(MEM_WORDS)+1:2]];
                1: d_rdata[1] <= sram1[d_addr[1][$clog2(MEM_WORDS)+1:2]];
                2: d_rdata[2] <= sram2[d_addr[2][$clog2(MEM_WORDS)+1:2]];
                3: d_rdata[3] <= sram3[d_addr[3][$clog2(MEM_WORDS)+1:2]];
              endcase
            end
          end
        end
      end
    end
  end
endmodule
"""


def gen_ecc_bg_c(seed: int, n_ops: int = 24) -> str:
    rng = random.Random(seed)
    a0 = rng.randrange(1, P256)
    b0 = rng.randrange(1, P256)
    aw = ", ".join(f"{(a0>>(32*i))&0xFFFFFFFF}u" for i in range(8))
    bw = ", ".join(f"{(b0>>(32*i))&0xFFFFFFFF}u" for i in range(8))
    return f"""#include <stdint.h>
#define REG_A(i) (*(volatile uint32_t*)(0x20000000u + 4u*(i)))
#define REG_B(i) (*(volatile uint32_t*)(0x20000020u + 4u*(i)))
#define REG_R(i) (*(volatile uint32_t*)(0x20000040u + 4u*(i)))
#define CMD      (*(volatile uint32_t*)0x20000080u)
#define STAT     (*(volatile uint32_t*)0x20000084u)
#define CYC      (*(volatile uint32_t*)0x20000088u)
#define HASH     (*(volatile uint32_t*)0x20000090u)
#define METR     (*(volatile uint32_t*)0x20000094u)
#define DONE     (*(volatile uint32_t*)0x20000098u)

static const uint32_t A0[8] = {{ {aw} }};
static const uint32_t B0[8] = {{ {bw} }};

int main(void) {{
  for (int i = 0; i < 8; i++) {{ REG_A(i) = A0[i]; REG_B(i) = B0[i]; }}
  CMD = 1u;
  while (!(STAT & 1u)) {{}}
  for (int k = 1; k < {n_ops}; k++) {{
    CMD = 2u; // 1-store hardware chain-feedback!
    while (!(STAT & 1u)) {{}}
  }}
  uint32_t h = 0x811c9dc5u;
  for (int i = 0; i < 8; i++) h = (h ^ REG_R(i)) * 16777619u;
  METR = CYC;
  HASH = h;
  DONE = 1u;
  while (1) {{}}
  return 0;
}}
"""


def gen_ecc_rt_c(seed: int, period: int, offset: int, n_ops: int = 24) -> str:
    rng = random.Random(seed)
    a0 = rng.randrange(1, P256)
    b0 = rng.randrange(1, P256)
    aw = ", ".join(f"{(a0>>(32*i))&0xFFFFFFFF}u" for i in range(8))
    bw = ", ".join(f"{(b0>>(32*i))&0xFFFFFFFF}u" for i in range(8))
    return f"""#include <stdint.h>
#define REG_A(i) (*(volatile uint32_t*)(0x20000000u + 4u*(i)))
#define REG_B(i) (*(volatile uint32_t*)(0x20000020u + 4u*(i)))
#define REG_R(i) (*(volatile uint32_t*)(0x20000040u + 4u*(i)))
#define CMD      (*(volatile uint32_t*)0x20000080u)
#define STAT     (*(volatile uint32_t*)0x20000084u)
#define CYC      (*(volatile uint32_t*)0x20000088u)
#define HASH     (*(volatile uint32_t*)0x20000090u)
#define METR     (*(volatile uint32_t*)0x20000094u)
#define DONE     (*(volatile uint32_t*)0x20000098u)

static const uint32_t A0[8] = {{ {aw} }};
static const uint32_t B0[8] = {{ {bw} }};

int main(void) {{
  for (int i = 0; i < 8; i++) {{ REG_A(i) = A0[i]; REG_B(i) = B0[i]; }}
  uint32_t max_lat = 0, next_rel = {offset}u;
  for (int k = 0; k < {n_ops}; k++) {{
    while (CYC < next_rel) {{}}
    uint32_t t0 = next_rel;
    CMD = (k == 0) ? 1u : 2u;
    while (!(STAT & 1u)) {{}}
    uint32_t lat = CYC - t0;
    if (lat > max_lat) max_lat = lat;
    next_rel += {period}u;
  }}
  uint32_t h = 0x811c9dc5u;
  for (int i = 0; i < 8; i++) h = (h ^ REG_R(i)) * 16777619u;
  METR = max_lat;
  HASH = h;
  DONE = 1u;
  while (1) {{}}
  return 0;
}}
"""


QUAD_ECC_TB = r"""#include <cstdint>
#include <cstdio>
#include "Vquad_cv32_ecc_soc.h"
#include "verilated.h"

int main(int argc, char** argv) {
  Verilated::commandArgs(argc, argv);
  auto* dut = new Vquad_cv32_ecc_soc;
  dut->rst_n = 0;
  for (int i = 0; i < 6; i++) { dut->clk = 0; dut->eval(); dut->clk = 1; dut->eval(); }
  dut->rst_n = 1;
  int cyc = 0;
  for (cyc = 0; cyc < 60000; cyc++) {
    dut->clk = 0; dut->eval();
    dut->clk = 1; dut->eval();
    if (dut->done_o == 0xF) break;
  }
  std::printf("{\"done\":%u,\"h0\":\"0x%08x\",\"h1\":\"0x%08x\",\"h2\":\"0x%08x\",\"h3\":\"0x%08x\","
              "\"c0_cyc\":%u,\"c1_cyc\":%u,\"c2_max_lat\":%u,\"c3_max_lat\":%u,"
              "\"preempts\":%u,\"mem_wr\":%u,\"mem_rd\":%u,\"sim_cyc\":%d}\n",
              dut->done_o, dut->hash0_o, dut->hash1_o, dut->hash2_o, dut->hash3_o,
              dut->cyc0_o, dut->cyc1_o, dut->lat2_o, dut->lat3_o,
              dut->preempt_cnt_o, dut->mem_wr_cnt_o, dut->mem_rd_cnt_o, cyc);
  delete dut;
  return 0;
}
"""


def main():
    require_cv32()
    t0 = time.time()
    WORK.mkdir(parents=True, exist_ok=True)
    (WORK / "crt0.S").write_text(CRT0_S)
    (WORK / "link.ld").write_text(LINK_LD)

    cv32_pkgs = [
        CV32_RTL / "include/cv32e40p_apu_core_pkg.sv",
        CV32_RTL / "include/cv32e40p_fpu_pkg.sv",
        CV32_RTL / "include/cv32e40p_pkg.sv",
    ]
    cv32_srcs = sorted(p for p in CV32_RTL.glob("*.sv") if p.name != "cv32e40p_register_file_latch.sv") + [
        CV32_BHV / "cv32e40p_sim_clock_gate.sv"
    ]
    vflags = [
        "verilator", "--cc", "--exe", "--build", "-O3", "-j", "4",
        "-I" + str(CV32_RTL / "include"),
        "-Wno-WIDTH", "-Wno-UNUSED", "-Wno-UNOPTFLAT", "-Wno-UNSIGNED",
        "-Wno-CASEINCOMPLETE", "-Wno-BLKANDNBLK", "-Wno-MULTIDRIVEN", "-Wno-LITENDIAN",
        "-Wno-COMBDLY", "-Wno-LATCH",
    ]

    # ---------------- PART A: 4-Core OpenC910 FP64 Cluster ----------------
    (WORK / "quad_cv32_fdsu_soc.sv").write_text(QUAD_FDSU_SV)
    (WORK / "tb_qfdsu.cpp").write_text(QUAD_FDSU_TB)
    c910_srcs = [
        C910_V2 / "gated_clk_cell.v",
        C910_V2 / "ct_vfdsu_srt_radix16_bound_table.v",
        C910_V2 / "ct_vfdsu_srt_radix16_preempt.v",
        C910_V2 / "c910_l2alg_codec_v2.sv",
        C910_V2 / "preemptible_c910_fdsu_v2.sv",
    ]
    fdsu_res = {}
    fdsu_scenarios = [("T83_97", 97, 83), ("T101_113", 113, 101)]
    fdsu_archs = [
        ("private4", 0), ("drain", 1), ("replay", 2),
        ("l0_b64", 3), ("l1_v2", 4), ("l2a_6dsp", 5), ("l2a_2dsp", 6),
    ]
    for sname, t2, t3 in fdsu_scenarios:
        h0 = compile_c_to_hex(gen_fdsu_bg_c(101, 55), f"f_{sname}_c0", WORK)
        h1 = compile_c_to_hex(gen_fdsu_bg_c(202, 55), f"f_{sname}_c1", WORK)
        h2 = compile_c_to_hex(gen_fdsu_rt_c(303, t2, 160, 36), f"f_{sname}_c2", WORK)
        h3 = compile_c_to_hex(gen_fdsu_rt_c(404, t3, 195, 40), f"f_{sname}_c3", WORK)
        fdsu_res[sname] = {}
        ref_hashes = None
        print(f"\n=== 4-CORE FP64 CLUSTER ({sname}: T2={t2}, T3={t3}) ===", flush=True)
        for aname, aid in fdsu_archs:
            bdir = WORK / f"obj_qf_{sname}_{aname}"
            cmd = vflags + [
                "--top-module", "quad_cv32_fdsu_soc",
                f"-GARCH={aid}",
                f"-GHEX_C0=\"{h0}\"", f"-GHEX_C1=\"{h1}\"",
                f"-GHEX_C2=\"{h2}\"", f"-GHEX_C3=\"{h3}\"",
                "--Mdir", str(bdir),
                *[str(p) for p in cv32_pkgs + cv32_srcs + c910_srcs],
                str(WORK / "quad_cv32_fdsu_soc.sv"), str(WORK / "tb_qfdsu.cpp"),
            ]
            r = subprocess.run(cmd, capture_output=True, text=True)
            if r.returncode != 0:
                print(f"BUILD FAIL qf {aname}:\n{r.stderr[-1500:]}", file=sys.stderr)
                sys.exit(1)
            rr = subprocess.run([str(bdir / "Vquad_cv32_fdsu_soc")], capture_output=True, text=True, check=True)
            d = json.loads(rr.stdout.strip())
            hashes = (d["h0"], d["h1"], d["h2"], d["h3"])
            if d["done"] != 15:
                raise RuntimeError(f"Incomplete run {sname}/{aname}: {d}")
            if ref_hashes is None:
                ref_hashes = hashes
            else:
                assert d["done"] == 15 and hashes == ref_hashes, f"HASH MISMATCH {sname}/{aname}: {d} vs {ref_hashes}"
            fdsu_res[sname][aname] = d
            print(f"  [{aname:10s}] C3_lat={d['c3_max_lat']:3d} C2_lat={d['c2_max_lat']:3d} "
                  f"C0_cyc={d['c0_cyc']:5d} C1_cyc={d['c1_cyc']:5d} pre={d['preempts']:3d} wr={d['mem_wr']:4d}", flush=True)

    # ---------------- PART B: 4-Core 100 MHz 256-bit ECC Cluster ----------------
    (WORK / "quad_cv32_ecc_soc.sv").write_text(QUAD_ECC_SV)
    (WORK / "tb_qecc.cpp").write_text(QUAD_ECC_TB)
    ecc_res = {}
    ecc_scenarios = [("T140_170", 170, 140), ("T180_220", 220, 180)]
    ecc_archs = [("private4", 0), ("drain", 1), ("replay", 2), ("l0", 3), ("l2_2s", 4)]
    for sname, t2, t3 in ecc_scenarios:
        h0 = compile_c_to_hex(gen_ecc_bg_c(501, 24), f"e_{sname}_c0", WORK)
        h1 = compile_c_to_hex(gen_ecc_bg_c(602, 24), f"e_{sname}_c1", WORK)
        h2 = compile_c_to_hex(gen_ecc_rt_c(703, t2, 240, 24), f"e_{sname}_c2", WORK)
        h3 = compile_c_to_hex(gen_ecc_rt_c(804, t3, 285, 24), f"e_{sname}_c3", WORK)
        ecc_res[sname] = {}
        ref_hashes = None
        print(f"\n=== 4-CORE 256b ECC CLUSTER ({sname}: T2={t2}, T3={t3}) ===", flush=True)
        for aname, aid in ecc_archs:
            bdir = WORK / f"obj_qe_{sname}_{aname}"
            cmd = vflags + [
                "--top-module", "quad_cv32_ecc_soc",
                f"-GARCH={aid}",
                f"-GHEX_C0=\"{h0}\"", f"-GHEX_C1=\"{h1}\"",
                f"-GHEX_C2=\"{h2}\"", f"-GHEX_C3=\"{h3}\"",
                "--Mdir", str(bdir),
                *[str(p) for p in cv32_pkgs + cv32_srcs],
                str(MONT_V2 / "preemptible_mont_v2.sv"),
                str(WORK / "quad_cv32_ecc_soc.sv"), str(WORK / "tb_qecc.cpp"),
            ]
            r = subprocess.run(cmd, capture_output=True, text=True)
            if r.returncode != 0:
                print(f"BUILD FAIL qe {aname}:\n{r.stderr[-1500:]}", file=sys.stderr)
                sys.exit(1)
            rr = subprocess.run([str(bdir / "Vquad_cv32_ecc_soc")], capture_output=True, text=True, check=True)
            d = json.loads(rr.stdout.strip())
            hashes = (d["h0"], d["h1"], d["h2"], d["h3"])
            if d["done"] != 15:
                raise RuntimeError(f"Incomplete run {sname}/{aname}: {d}")
            if ref_hashes is None:
                ref_hashes = hashes
            else:
                assert d["done"] == 15 and hashes == ref_hashes, f"HASH MISMATCH {sname}/{aname}: {d} vs {ref_hashes}"
            ecc_res[sname][aname] = d
            print(f"  [{aname:10s}] C3_lat={d['c3_max_lat']:3d} C2_lat={d['c2_max_lat']:3d} "
                  f"C0_cyc={d['c0_cyc']:5d} C1_cyc={d['c1_cyc']:5d} pre={d['preempts']:3d} wr={d['mem_wr']:4d}", flush=True)

    out = {
        "cluster": "4x Unmodified OpenHW CV32E40P (RV32IMC GCC 13.2 -O2)",
        "elapsed_s": round(time.time() - t0, 2),
        "fdsu_cluster": fdsu_res,
        "ecc_cluster": ecc_res,
    }
    RECEIPT.write_text(json.dumps(out, indent=2))
    print(f"\n4-CORE CLUSTER ALL DONE in {out['elapsed_s']}s -> {RECEIPT}")


if __name__ == "__main__":
    main()
