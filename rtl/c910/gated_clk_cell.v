module gated_clk_cell(
  input  wire clk_in,
  input  wire external_en,
  input  wire global_en,
  input  wire local_en,
  input  wire module_en,
  input  wire pad_yy_icg_scan_en,
  output wire clk_out
);
  assign clk_out = clk_in;
endmodule
