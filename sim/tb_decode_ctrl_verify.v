`timescale 1ns / 1ps

module tb_decode_ctrl_verify();

reg clk;
reg rst_n;
reg din_valid;

// Outputs
wire [15:0] layer_idx;
wire [7:0]  shift_val;
wire [15:0] llr_addr_rd;
wire [15:0] llr_addr_wr;
wire        llr_we;
wire        llr_rd_en;
wire [15:0] c2v_addr_rd;
wire [15:0] c2v_addr_wr;
wire        c2v_we;
wire        c2v_rd_en;
wire        update_en;
wire        phase_accum;
wire        row_start;
wire [3:0]  edge_idx;
wire        c2v_init;
wire        dout_valid;
wire        dout_head;
wire        rd_capture;
reg  [23:0] hd_word_in;

decode_ctrl #(
    .Z_SIZE(24),
    .MAX_ITER(20),
    .DEBUG_SKIP_ITER(0),
    .DEBUG_BYPASS_UPDATE(0)
) u_decode_ctrl (
    .clk(clk),
    .rst_n(rst_n),
    .din_valid(din_valid),
    .hd_word_in(hd_word_in),
    .layer_idx(layer_idx),
    .shift_val(shift_val),
    .llr_addr_rd(llr_addr_rd),
    .llr_addr_wr(llr_addr_wr),
    .llr_we(llr_we),
    .llr_rd_en(llr_rd_en),
    .c2v_addr_rd(c2v_addr_rd),
    .c2v_addr_wr(c2v_addr_wr),
    .c2v_we(c2v_we),
    .c2v_rd_en(c2v_rd_en),
    .update_en(update_en),
    .phase_accum(phase_accum),
    .row_start(row_start),
    .edge_idx(edge_idx),
    .c2v_init(c2v_init),
    .dout_valid(dout_valid),
    .dout_head(dout_head),
    .rd_capture(rd_capture)
);

// Clock generation
always #10 clk = ~clk;

// Test start signal
initial begin
    clk = 0;
    rst_n = 0;
    din_valid = 0;
    hd_word_in = 24'd0;
    #200;
    rst_n = 1;
    #100;
    din_valid = 1;
    #100;
    din_valid = 0;
    
    // Wait for OUTPUT stage to start
    #1000000;
    $finish;
end

endmodule
