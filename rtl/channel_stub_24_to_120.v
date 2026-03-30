`timescale 1ns / 1ps

module channel_stub_24_to_120 #(
    parameter Z_SIZE       = 24,
    parameter LLR_WIDTH    = 5,
    parameter BPSK_AMP     = 1,
    parameter SIGMA_W      = 12,
    parameter SIGMA_F      = 10,
    parameter KLLR_W       = 16,
    parameter KLLR_F       = 10,
    parameter NOISE_NORM_W = 10,
    parameter NOISE_NORM_F = 10,
    parameter NOISE_NORM_Q = 49
)(
    input                           clk,
    input                           rst_n,

    input       [Z_SIZE-1:0]        bits_in,
    input                           bits_in_valid,
    input                           bits_in_head,
    input       [5:0]               snr_idx,
    input       [NOISE_NORM_W-1:0]  noise_norm_q_in,

    output reg  [Z_SIZE*LLR_WIDTH-1:0] llr_out,
    output reg                      llr_out_valid,
    output reg                      llr_out_head,
    output                          busy
);

    reg [15:0] lfsr_state;
    reg [SIGMA_W-1:0] sigma_q;
    reg [KLLR_W-1:0]  kllr_q;

    integer k;
    integer idx;
    reg signed [LLR_WIDTH-1:0] llr_lane;
    reg [31:0] lfsr_ext;
    reg signed [6:0] noise_raw;
    reg signed [31:0] x_sym;
    reg signed [47:0] noise_mul_all;
    reg signed [31:0] noise_scaled;
    reg signed [31:0] y_sym;
    reg signed [63:0] llr_prod;
    reg signed [31:0] llr_tmp;
    reg               stage1_valid;
    reg               stage1_head;
    reg [KLLR_W-1:0]  kllr_q_d;
    reg signed [Z_SIZE*32-1:0] y_sym_pipe;
    reg [15:0] lfsr_state_n;

    assign busy = 1'b0;

    function [15:0] lfsr_next;
        input [15:0] s;
        begin
            lfsr_next = {s[14:0], s[15] ^ s[13] ^ s[12] ^ s[10]};
        end
    endfunction

    always @(*) begin
    case (snr_idx)
         0: begin sigma_q = 12'd1651; kllr_q = 16'd2521; end // Eb/N0=0.00 dB
         1: begin sigma_q = 12'd1604; kllr_q = 16'd2670; end // Eb/N0=0.25 dB
         2: begin sigma_q = 12'd1559; kllr_q = 16'd2828; end // Eb/N0=0.50 dB
         3: begin sigma_q = 12'd1515; kllr_q = 16'd2996; end // Eb/N0=0.75 dB
         4: begin sigma_q = 12'd1472; kllr_q = 16'd3173; end // Eb/N0=1.00 dB
         5: begin sigma_q = 12'd1430; kllr_q = 16'd3361; end // Eb/N0=1.25 dB
         6: begin sigma_q = 12'd1389; kllr_q = 16'd3560; end // Eb/N0=1.50 dB
         7: begin sigma_q = 12'd1350; kllr_q = 16'd3771; end // Eb/N0=1.75 dB
         8: begin sigma_q = 12'd1312; kllr_q = 16'd3995; end // Eb/N0=2.00 dB
         9: begin sigma_q = 12'd1274; kllr_q = 16'd4232; end // Eb/N0=2.25 dB
        10: begin sigma_q = 12'd1238; kllr_q = 16'd4482; end // Eb/N0=2.50 dB
        11: begin sigma_q = 12'd1203; kllr_q = 16'd4748; end // Eb/N0=2.75 dB
        12: begin sigma_q = 12'd1169; kllr_q = 16'd5029; end // Eb/N0=3.00 dB
        13: begin sigma_q = 12'd1136; kllr_q = 16'd5327; end // Eb/N0=3.25 dB
        14: begin sigma_q = 12'd1104; kllr_q = 16'd5643; end // Eb/N0=3.50 dB
        15: begin sigma_q = 12'd1072; kllr_q = 16'd5977; end // Eb/N0=3.75 dB
        16: begin sigma_q = 12'd1042; kllr_q = 16'd6331; end // Eb/N0=4.00 dB
        17: begin sigma_q = 12'd1012; kllr_q = 16'd6707; end // Eb/N0=4.25 dB
        18: begin sigma_q = 12'd984; kllr_q = 16'd7104; end // Eb/N0=4.50 dB
        19: begin sigma_q = 12'd956; kllr_q = 16'd7525; end // Eb/N0=4.75 dB
        20: begin sigma_q = 12'd929; kllr_q = 16'd7971; end // Eb/N0=5.00 dB
        default: begin sigma_q = 12'd1651; kllr_q = 16'd2521; end
    endcase
end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            llr_out       <= {(Z_SIZE*LLR_WIDTH){1'b0}};
            llr_out_valid <= 1'b0;
            llr_out_head  <= 1'b0;
            lfsr_state    <= 16'h1A2B;
            stage1_valid  <= 1'b0;
            stage1_head   <= 1'b0;
            kllr_q_d      <= {KLLR_W{1'b0}};
            y_sym_pipe    <= {(Z_SIZE*32){1'b0}};
        end else begin
            llr_out_valid <= stage1_valid;
            llr_out_head  <= stage1_valid & stage1_head;

            if (stage1_valid) begin
                for (k = 0; k < Z_SIZE; k = k + 1) begin
                    y_sym = $signed(y_sym_pipe[(k+1)*32-1 -: 32]);
                    llr_prod = y_sym * $signed({1'b0, kllr_q_d});
                    llr_tmp = llr_prod >>> (SIGMA_F + KLLR_F);

                    if (llr_tmp > 31'sd15)
                        llr_lane = 5'sd15;
                    else if (llr_tmp < -31'sd16)
                        llr_lane = -5'sd16;
                    else
                        llr_lane = llr_tmp[LLR_WIDTH-1:0];

                    llr_out[(k+1)*LLR_WIDTH-1 -: LLR_WIDTH] <= llr_lane;
                end
            end

            stage1_valid <= bits_in_valid;
            stage1_head  <= bits_in_head;

            if (bits_in_valid) begin
                lfsr_state_n = lfsr_next(lfsr_state);
                lfsr_state <= lfsr_state_n;
                lfsr_ext = {lfsr_state_n, lfsr_state_n};
                kllr_q_d <= kllr_q;

                for (k = 0; k < Z_SIZE; k = k + 1) begin
                    idx = (k * 3) % 16;
                    noise_raw = $signed({1'b0, lfsr_ext[idx +: 6]}) - 7'sd32;

                    if (bits_in[k])
                        x_sym = -(BPSK_AMP <<< SIGMA_F);
                    else
                        x_sym = (BPSK_AMP <<< SIGMA_F);

                    noise_mul_all = noise_raw * $signed({1'b0, sigma_q}) * $signed({1'b0, noise_norm_q_in});
                    noise_scaled = noise_mul_all >>> NOISE_NORM_F;

                    y_sym = x_sym + noise_scaled;
                    y_sym_pipe[(k+1)*32-1 -: 32] <= y_sym;
                end
            end
        end
    end

endmodule
