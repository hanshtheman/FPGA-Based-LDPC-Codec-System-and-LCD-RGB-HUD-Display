`timescale 1ns / 1ps

module tb_ldpc_chain_bram_compare;

    localparam integer CLK_PERIOD      = 10;
    localparam integer SRC_WIDTH       = 160;
    localparam integer SRC_HEIGHT      = 160;
    localparam integer TOTAL_WORDS     = SRC_WIDTH * SRC_HEIGHT; // 25600
    localparam integer INFO_WORDS      = 10;
    localparam integer CODE_WORDS      = 52;
    localparam integer TOTAL_FRAMES    = TOTAL_WORDS / INFO_WORDS; // 2560
    localparam integer RUN_FRAMES      = 10;
    localparam integer FRAME_TIMEOUT   = 200000;
    localparam [4:0]   TB_SNR_IDX      = 5'd10; // 2.0 dB
    localparam integer NOISE_Q_START   = 45;
    localparam integer NOISE_Q_END     = 55;
    localparam         TB_DECODE_EN    = 1'b1;
    localparam integer OUT_WORDS_EXPECT = CODE_WORDS;

    reg         clk;
    reg         rst_n;

    reg         enc_din_en;
    reg         enc_din_head;
    reg  [23:0] enc_din;

    wire [1247:0] enc_dout;
    wire          enc_dout_head;
    wire          enc_dout_en;

    wire          unpack_busy;
    wire [23:0]   unpack_word;
    wire          unpack_word_valid;
    wire          unpack_word_head;
    wire          unpack_frame_done;

    wire [119:0]  ch_llr_out;
    wire          ch_llr_valid;
    wire          ch_llr_head;

    wire [23:0]   dec_dout;
    wire          dec_dout_valid;
    wire          dec_dout_head;

    reg  [14:0]   src_addr;
    wire [23:0]   src_dout;

    reg           dst_we;
    reg  [14:0]   dst_addr;
    reg  [23:0]   dst_din;
    wire [23:0]   dst_dout;

    integer frame_idx;
    integer word_idx;
    integer out_cnt;
    integer cyc;
    reg     frame_done;

    integer same_count;
    integer diff_count;
    integer compare_words;
    integer addr_i;
    integer bit_err_count;
    integer total_bits;
    integer b;
    integer noise_q_idx;

    reg in_dec_frame;
    reg [9:0] tb_noise_norm_q;

    function automatic integer popcount24;
        input [23:0] v;
        integer j;
        begin
            popcount24 = 0;
            for (j = 0; j < 24; j = j + 1)
                popcount24 = popcount24 + v[j];
        end
    endfunction

    always #(CLK_PERIOD/2) clk = ~clk;

    ldpc_encoder u_enc (
        .clk      (clk),
        .rst_n    (rst_n),
        .din_en   (enc_din_en),
        .din_head (enc_din_head),
        .din      (enc_din),
        .dout     (enc_dout),
        .dout_head(enc_dout_head),
        .dout_en  (enc_dout_en)
    );

    frame_unpack_1248_to_24 u_unpack (
        .clk           (clk),
        .rst_n         (rst_n),
        .frame_in      (enc_dout),
        .frame_in_valid(enc_dout_en),
        .frame_in_head (enc_dout_head),
        .frame_in_busy (unpack_busy),
        .word_out      (unpack_word),
        .word_out_valid(unpack_word_valid),
        .word_out_head (unpack_word_head),
        .frame_out_done(unpack_frame_done)
    );

    channel_stub_24_to_120 u_ch_stub (
        .clk         (clk),
        .rst_n       (rst_n),
        .bits_in     (unpack_word),
        .bits_in_valid(unpack_word_valid),
        .bits_in_head(unpack_word_head),
        .snr_idx     (TB_SNR_IDX),
        .noise_norm_q_in(tb_noise_norm_q),
        .llr_out     (ch_llr_out),
        .llr_out_valid(ch_llr_valid),
        .llr_out_head(ch_llr_head),
        .busy        ()
    );

    ldpc_decoder #(
        .Z_SIZE(24),
        .LLR_WIDTH_IN(5),
        .LLR_WIDTH_OUT(8),
        .MAX_ITER(10),
        .DEBUG_SKIP_ITER(0)
    ) u_dec (
        .clk       (clk),
        .rst_n     (rst_n),
        .decode_en (TB_DECODE_EN),
        .din_valid (ch_llr_valid),
        .din       (ch_llr_out),
        .din_head  (ch_llr_head),
        .dout      (dec_dout),
        .dout_valid(dec_dout_valid),
        .dout_head (dec_dout_head)
    );

    blk_mem_gen_0 u_src_rom (
        .clka  (clk),
        .ena   (1'b1),
        .addra (src_addr),
        .douta (src_dout)
    );

    BRAM u_dst_ram (
        .clka  (clk),
        .ena   (1'b1),
        .wea   (dst_we),
        .addra (dst_addr),
        .dina  (dst_din),
        .clkb  (clk),
        .enb   (1'b1),
        .addrb (dst_addr),
        .doutb (dst_dout)
    );

    task automatic rom_read_word;
        input  [14:0] addr;
        output [23:0] data;
        begin
            src_addr = addr;
            @(posedge clk);
            @(posedge clk);
            data = src_dout;
        end
    endtask

    initial begin
        clk         = 1'b0;
        rst_n       = 1'b0;
        enc_din_en  = 1'b0;
        enc_din_head= 1'b0;
        enc_din     = 24'd0;
        src_addr    = 15'd0;
        dst_we      = 1'b0;
        dst_addr    = 15'd0;
        dst_din     = 24'd0;
        in_dec_frame= 1'b0;
        tb_noise_norm_q = NOISE_Q_START[9:0];

        $display("[TB] Start chain sweep: RUN_FRAMES=%0d, SNR_IDX=%0d, decode_en=%0d, NOISE_NORM_Q=%0d..%0d", RUN_FRAMES, TB_SNR_IDX, TB_DECODE_EN, NOISE_Q_START, NOISE_Q_END);

        for (noise_q_idx = NOISE_Q_START; noise_q_idx <= NOISE_Q_END; noise_q_idx = noise_q_idx + 1) begin
            tb_noise_norm_q = noise_q_idx[9:0];

            rst_n = 1'b0;
            #(CLK_PERIOD*20);
            rst_n = 1'b1;

            $display("\n[TB] ---- Sweep point: NOISE_NORM_Q=%0d ----", noise_q_idx);

            for (frame_idx = 0; frame_idx < RUN_FRAMES; frame_idx = frame_idx + 1) begin
                for (word_idx = 0; word_idx < INFO_WORDS; word_idx = word_idx + 1) begin
                    enc_din_en   = 1'b0;
                    enc_din_head = 1'b0;
                    rom_read_word(frame_idx*INFO_WORDS + word_idx, enc_din);

                    enc_din      = src_dout;
                    enc_din_head = (word_idx == 0);
                    enc_din_en   = 1'b1;
                    @(posedge clk);
                end

                enc_din_en   = 1'b0;
                enc_din_head = 1'b0;
                enc_din      = 24'd0;

                out_cnt = 0;
                in_dec_frame = 0;
                frame_done = 0;

                for (cyc = 0; cyc < FRAME_TIMEOUT; cyc = cyc + 1) begin
                    @(posedge clk);

                    dst_we = 1'b0;

                    if (dec_dout_valid) begin
                        if (dec_dout_head) begin
                            in_dec_frame = 1;
                            out_cnt = 0;
                        end

                        if (in_dec_frame) begin
                            if (out_cnt < INFO_WORDS) begin
                                dst_we   = 1'b1;
                                dst_addr = frame_idx*INFO_WORDS + out_cnt;
                                dst_din  = dec_dout;
                            end

                            if (out_cnt == OUT_WORDS_EXPECT-1) begin
                                in_dec_frame = 0;
                                frame_done = 1'b1;
                            end

                            out_cnt = out_cnt + 1;
                        end
                    end

                    if (cyc == FRAME_TIMEOUT-1 && !frame_done) begin
                        $display("[TB][WARN] frame %0d timeout waiting decoder output", frame_idx);
                    end

                    if (frame_done)
                        cyc = FRAME_TIMEOUT;
                end

                if (!frame_done) begin
                    $display("[TB][ERROR] frame %0d not completed", frame_idx);
                    $stop;
                end

                if ((frame_idx % 20) == 0)
                    $display("[TB] Frame %0d/%0d done", frame_idx, RUN_FRAMES);
            end

            @(posedge clk);
            dst_we = 1'b0;

            same_count = 0;
            diff_count = 0;
            bit_err_count = 0;

            compare_words = RUN_FRAMES * INFO_WORDS;
            total_bits = compare_words * 24;
            for (addr_i = 0; addr_i < compare_words; addr_i = addr_i + 1) begin
                src_addr = addr_i[14:0];
                dst_addr = addr_i[14:0];
                @(posedge clk); // 地址稳定
                @(posedge clk); // 数据输出

                // 写后延迟一拍再读，避免 collision
                @(posedge clk);

                if (src_dout === dst_dout)
                    same_count = same_count + 1;
                else
                    diff_count = diff_count + 1;

                bit_err_count = bit_err_count + popcount24(src_dout ^ dst_dout);
            end

            $display("[TB][RESULT] NOISE_NORM_Q=%0d compare_words=%0d same=%0d diff=%0d same_ratio=%f",
                 noise_q_idx, compare_words, same_count, diff_count, same_count * 1.0 / compare_words);
            $display("[TB][RESULT] NOISE_NORM_Q=%0d bit_err=%0d total_bits=%0d BER=%f",
                 noise_q_idx, bit_err_count, total_bits, bit_err_count * 1.0 / total_bits);
        end

        $stop;
    end

endmodule
