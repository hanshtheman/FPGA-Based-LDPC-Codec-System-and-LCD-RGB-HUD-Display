`timescale 1ns / 1ps

module tb_ldpc_decoder_simple;

    // Parameters
    parameter Z_SIZE = 24;
    parameter LLR_WIDTH_IN = 5;
    parameter LLR_WIDTH_OUT = 8;
    parameter CLK_PERIOD = 10;
    parameter TIMEOUT_CYCLES = 200000;
    localparam TB_DEBUG_SKIP_ITER = 0;
    localparam USE_AWGN = 1;
    localparam MAX_ITER = 10;
    localparam USE_FIXED_SEED = 0;
    localparam integer FIXED_SEED = 32'h1A2B3C4D;
    localparam real EBN0_DB_START = 0.0;
    localparam real EBN0_DB_STEP  = 0.25;
    localparam integer EBN0_NUM_CASES = 11; // 0:0.25:2.5
    localparam integer FRAMES_PER_CASE = 1;
    localparam real CODE_RATE = 240.0/1248.0;
    localparam real LLR_GAIN = 3.2;

    // Inputs
    reg clk;
    reg rst_n;
    reg din_valid;
    reg din_head;
    reg [Z_SIZE*LLR_WIDTH_IN-1:0] din;

    // Outputs
    wire [23:0] dout;
    wire        dout_valid;
    wire        dout_head;


    // Codeword (1248 bits)
    localparam [1247:0] CODEWORD =
        1248'hF60305F50204F40405F40405F30304F30304F40405F40405F30304F2020357BF8E8D89D675A94E49741D9331C72CCDD33BF20DD2F350E98E355B9A36276A1B0CB06FF24E6D063C0A61538B8BE6F4A34E088142446BD870E726AB2313340B77190F107F74EB5B8AC4AA20A00073463CD192ECCCB987C89B86BA54648DC052AFB0C1E557C5D328C2FE85BA3E14E64BC45302AF5CAC03CB143BE7B4FA86;
        // 1248'h0;
    // Expected first 10 hard-decision words
    reg [23:0] expected_words [0:9];
    real ebn0_lin;
    real sigma2;
    real sigma;
    integer rand_seed;

    // Instantiate the Unit Under Test (UUT)
    ldpc_decoder #(
        .Z_SIZE(Z_SIZE),
        .LLR_WIDTH_IN(LLR_WIDTH_IN),
        .LLR_WIDTH_OUT(LLR_WIDTH_OUT),
        .MAX_ITER(MAX_ITER),        
        .DEBUG_SKIP_ITER(TB_DEBUG_SKIP_ITER)
    ) uut (
        .clk        (clk),
        .rst_n      (rst_n),
        .decode_en  (1'b1),
        .din_valid  (din_valid),
        .din        (din),
        .din_head   (din_head),
        .dout       (dout),
        .dout_valid (dout_valid),
        .dout_head  (dout_head)
    );

    // Clock Generation
    initial begin
        clk = 0;
        forever #(CLK_PERIOD/2) clk = ~clk;
    end

    function automatic signed [LLR_WIDTH_IN-1:0] sat_i5;
        input integer v;
        begin
            if (v > 15)
                sat_i5 = 5'sd15;
            else if (v < -16)
                sat_i5 = -5'sd16;
            else
                sat_i5 = v[LLR_WIDTH_IN-1:0];
        end
    endfunction

    // Init expected data
    initial begin
        expected_words[0] = 
        // 24'h0;
        24'hF60305; 
        expected_words[1] = 
        // 24'h0;
        24'hF50204;
        expected_words[2] = 
        // 24'h0;
        24'hF40405;
        expected_words[3] = 
        // 24'h0;
        24'hF40405;
        expected_words[4] = 
        // 24'h0;
        24'hF30304;
        expected_words[5] = 
        // 24'h0;
        24'hF30304;
        expected_words[6] = 
        // 24'h0;
        24'hF40405;
        expected_words[7] = 
        // 24'h0;
        24'hF40405;
        expected_words[8] = 
        // 24'h0;
        24'hF30304;
        expected_words[9] = 
        // 24'h0;
        24'hF20203;
    end

    // Build one 24-bit word worth of LLRs
    task automatic build_llr_word;
        input  [23:0] bits;
        output [Z_SIZE*LLR_WIDTH_IN-1:0] llr_bus;
        integer k;
        reg signed [LLR_WIDTH_IN-1:0] llr_val;
        begin
            llr_bus = {Z_SIZE*LLR_WIDTH_IN{1'b0}};
            for (k = 0; k < Z_SIZE; k = k + 1) begin
                llr_val = bits[k] ? -5'sd7 : 5'sd7;
                llr_bus[(k+1)*LLR_WIDTH_IN-1 -: LLR_WIDTH_IN] = llr_val[LLR_WIDTH_IN-1:0];
            end
        end
    endtask

    task automatic build_llr_word_awgn;
        input  [23:0] bits;
        output [Z_SIZE*LLR_WIDTH_IN-1:0] llr_bus;
        integer k;
        integer m;
        integer q_int;
        real x;
        real y;
        real llr_real;
        real noise_norm;
        real u;
        reg signed [LLR_WIDTH_IN-1:0] llr_val;
        begin
            llr_bus = {Z_SIZE*LLR_WIDTH_IN{1'b0}};
            for (k = 0; k < Z_SIZE; k = k + 1) begin
                x = bits[k] ? -1.0 : 1.0;
                noise_norm = 0.0;
                for (m = 0; m < 12; m = m + 1) begin
                    u = ($itor($random(rand_seed) & 32'h7fffffff)) / 2147483648.0;
                    noise_norm = noise_norm + u;
                end
                noise_norm = noise_norm - 6.0;

                y = x + sigma * noise_norm;
                llr_real = (2.0 * y / sigma2) * LLR_GAIN;

                if (llr_real >= 0.0)
                    q_int = $rtoi(llr_real + 0.5);
                else
                    q_int = $rtoi(llr_real - 0.5);

                llr_val = sat_i5(q_int);
                llr_bus[(k+1)*LLR_WIDTH_IN-1 -: LLR_WIDTH_IN] = llr_val[LLR_WIDTH_IN-1:0];
            end
        end
    endtask

    function automatic [23:0] hard_decision_from_llr;
        input [Z_SIZE*LLR_WIDTH_IN-1:0] llr_bus;
        integer k;
        begin
            hard_decision_from_llr = 24'b0;
            for (k = 0; k < Z_SIZE; k = k + 1) begin
                hard_decision_from_llr[Z_SIZE-1-k] = llr_bus[(k+1)*LLR_WIDTH_IN-1];
            end
        end
    endfunction

    function automatic signed [LLR_WIDTH_IN-1:0] lane_val;
        input [Z_SIZE*LLR_WIDTH_IN-1:0] llr_bus;
        input integer idx;
        begin
            lane_val = llr_bus[(idx+1)*LLR_WIDTH_IN-1 -: LLR_WIDTH_IN];
        end
    endfunction

    function automatic signed [LLR_WIDTH_IN-1:0] lane_val_rev;
        input [Z_SIZE*LLR_WIDTH_IN-1:0] llr_bus;
        input integer idx;
        begin
            lane_val_rev = llr_bus[(Z_SIZE-idx)*LLR_WIDTH_IN-1 -: LLR_WIDTH_IN];
        end
    endfunction

    function automatic [LLR_WIDTH_IN-1:0] abs_lane;
        input signed [LLR_WIDTH_IN-1:0] val;
        begin
            abs_lane = val[LLR_WIDTH_IN-1] ? (~val + 1'b1) : val;
        end
    endfunction

    function automatic [Z_SIZE*LLR_WIDTH_IN-1:0] rotate_left;
        input [Z_SIZE*LLR_WIDTH_IN-1:0] llr_bus;
        input integer shift;
        integer n;
        reg [Z_SIZE*LLR_WIDTH_IN-1:0] tmp;
        begin
            tmp = {Z_SIZE*LLR_WIDTH_IN{1'b0}};
            for (n = 0; n < Z_SIZE; n = n + 1) begin
                tmp[(n+1)*LLR_WIDTH_IN-1 -: LLR_WIDTH_IN] = lane_val(llr_bus, (n + shift) % Z_SIZE);
            end
            rotate_left = tmp;
        end
    endfunction

    function automatic [Z_SIZE*LLR_WIDTH_IN-1:0] rotate_right;
        input [Z_SIZE*LLR_WIDTH_IN-1:0] llr_bus;
        input integer shift;
        integer n;
        reg [Z_SIZE*LLR_WIDTH_IN-1:0] tmp;
        begin
            tmp = {Z_SIZE*LLR_WIDTH_IN{1'b0}};
            for (n = 0; n < Z_SIZE; n = n + 1) begin
                tmp[(n+1)*LLR_WIDTH_IN-1 -: LLR_WIDTH_IN] = lane_val(llr_bus, (n + Z_SIZE - shift) % Z_SIZE);
            end
            rotate_right = tmp;
        end
    endfunction

    function automatic [Z_SIZE*LLR_WIDTH_IN-1:0] reverse_lanes;
        input [Z_SIZE*LLR_WIDTH_IN-1:0] llr_bus;
        integer n;
        reg [Z_SIZE*LLR_WIDTH_IN-1:0] tmp;
        begin
            tmp = {Z_SIZE*LLR_WIDTH_IN{1'b0}};
            for (n = 0; n < Z_SIZE; n = n + 1) begin
                tmp[(n+1)*LLR_WIDTH_IN-1 -: LLR_WIDTH_IN] = lane_val_rev(llr_bus, n);
            end
            reverse_lanes = tmp;
        end
    endfunction

    function automatic [23:0] circ_left24;
        input [23:0] d;
        input [5:0] s;
        begin
            if (s == 0) circ_left24 = d;
            else        circ_left24 = (d << s) | (d >> (24 - s));
        end
    endfunction

    function automatic [0:0] bit_at;
        input [23:0] d;
        input integer idx;
        begin
            bit_at = d[idx];
        end
    endfunction

    function automatic [0:0] bit_at_rev;
        input [23:0] d;
        input integer idx;
        begin
            bit_at_rev = d[23-idx];
        end
    endfunction

    integer i;
    integer case_idx;
    integer k;
    integer out_idx;
    integer errors;
    integer pre_bit_errors;
    integer post_bit_errors;
    integer bit_err_word;
    integer total_words_to_check;
    integer actual_stop_iter;
    integer frame_idx;
    integer total_pre_bit_errors;
    integer total_post_bit_errors;
    integer total_frame_errors;
    integer total_stop_iter;
    real    fer_case;
    real    ber_pre_case;
    real    ber_post_case;
    real    avg_stop_iter_case;
    reg [23:0] rx_hd_word;
    reg [23:0] exp_word;
    reg [Z_SIZE*LLR_WIDTH_IN-1:0] exp_llr;
    reg [23:0] cw_words [0:51];

    function automatic integer popcount24;
        input [23:0] v;
        integer b;
        begin
            popcount24 = 0;
            for (b = 0; b < 24; b = b + 1)
                popcount24 = popcount24 + v[b];
        end
    endfunction

    task automatic run_one_case;
        input real ebn0_db_case;
        input integer case_no;
        input integer frame_no;
        integer t;
        begin
            rst_n = 0;
            din_valid = 0;
            din_head = 0;
            din = 0;
            out_idx = 0;
            errors = 0;
            pre_bit_errors = 0;
            post_bit_errors = 0;
            actual_stop_iter = -1;
            if (USE_FIXED_SEED)
                rand_seed = FIXED_SEED;
            else
                rand_seed = 32'h1A2B3C4D + case_no * 32'h1001 + frame_no;

            ebn0_lin = 10.0 ** (ebn0_db_case / 10.0);
            sigma2 = 1.0 / (2.0 * CODE_RATE * ebn0_lin);
            sigma = $sqrt(sigma2);

            if (frame_no == 0) begin
                if (USE_AWGN)
                    $display("\n=== CASE%0d: AWGN enabled: Eb/N0=%.2f dB, R=%.6f, sigma2=%.6f, sigma=%.6f, LLR_GAIN=%.3f ===", case_no, ebn0_db_case, CODE_RATE, sigma2, sigma, LLR_GAIN);
                else
                    $display("\n=== CASE%0d: AWGN disabled: ideal channel ===", case_no);
                $display("Running %0d frames...", FRAMES_PER_CASE);
            end

            #(CLK_PERIOD*10);
            rst_n = 1;
            #(CLK_PERIOD*10);

            if (frame_no == 0)
                $display("Starting LDPC decoder test... TB_DEBUG_SKIP_ITER=%0d", TB_DEBUG_SKIP_ITER);

            for (i = 0; i < 52; i = i + 1) begin
                @(posedge clk);
                din_valid <= 1'b1;
                din_head  <= (i == 0);
                if (USE_AWGN) begin
                    build_llr_word_awgn(CODEWORD[1247 - i*24 -: 24], din);
                    rx_hd_word = 24'b0;
                    for (k = 0; k < 24; k = k + 1)
                        rx_hd_word[k] = din[(k+1)*LLR_WIDTH_IN-1];
                    pre_bit_errors = pre_bit_errors + popcount24(rx_hd_word ^ cw_words[i]);
                end else begin
                    build_llr_word(CODEWORD[1247 - i*24 -: 24], din);
                end
            end

            @(posedge clk);
            din_valid <= 1'b0;
            din_head <= 1'b0;
            din <= 0;

            total_words_to_check = USE_AWGN ? 52 : 10;

            for (t = 0; t < TIMEOUT_CYCLES; t = t + 1) begin
                @(posedge clk);
                if (dout_valid) begin
                    if (dout_head) begin
                        out_idx = 0;
                        if (actual_stop_iter < 0) begin
                            actual_stop_iter = uut.u_ctrl.iter_cnt + 1;
                        end
                    end

                    if (out_idx < total_words_to_check) begin
                        exp_word = cw_words[out_idx];
                        bit_err_word = popcount24(dout ^ exp_word);
                        post_bit_errors = post_bit_errors + bit_err_word;
                        if (dout !== exp_word) begin
                            if ((frame_no == 0) && (out_idx < 10))
                                $display("Mismatch at word %0d: expected %h, got %h, bit_err=%0d", out_idx, exp_word, dout, bit_err_word);
                            errors = errors + 1;
                        end else begin
                            if ((frame_no == 0) && (out_idx < 10))
                                $display("Match at word %0d: %h, bit_err=0", out_idx, dout);
                        end
                    end

                    out_idx = out_idx + 1;

                    if (out_idx == total_words_to_check) begin
                        total_pre_bit_errors = total_pre_bit_errors + pre_bit_errors;
                        total_post_bit_errors = total_post_bit_errors + post_bit_errors;
                        total_stop_iter = total_stop_iter + actual_stop_iter;
                        if (errors > 0)
                            total_frame_errors = total_frame_errors + 1;
                        disable run_one_case;
                    end
                end
            end

            $display("CASE%0d FRAME%0d TIMEOUT waiting for outputs", case_no, frame_no);
        end
    endtask

    // Test Sequence
    initial begin
        for (i = 0; i < 52; i = i + 1) begin
            cw_words[i] = CODEWORD[1247 - i*24 -: 24];
        end
        for (case_idx = 0; case_idx < EBN0_NUM_CASES; case_idx = case_idx + 1) begin
            total_pre_bit_errors = 0;
            total_post_bit_errors = 0;
            total_frame_errors = 0;
            total_stop_iter = 0;

            for (frame_idx = 0; frame_idx < FRAMES_PER_CASE; frame_idx = frame_idx + 1) begin
                run_one_case(EBN0_DB_START + case_idx * EBN0_DB_STEP, case_idx, frame_idx);
            end

            fer_case = total_frame_errors / (1.0 * FRAMES_PER_CASE);
            ber_pre_case = total_pre_bit_errors / (1.0 * FRAMES_PER_CASE * 1248.0);
            ber_post_case = total_post_bit_errors / (1.0 * FRAMES_PER_CASE * 1248.0);
            avg_stop_iter_case = total_stop_iter / (1.0 * FRAMES_PER_CASE);
            $display("[STAT] CASE%0d Eb/N0=%.2f dB | Frames=%0d | FER=%f | pre-BER=%f | post-BER=%f | avg_stop_iter=%f",
                case_idx, EBN0_DB_START + case_idx * EBN0_DB_STEP, FRAMES_PER_CASE, fer_case, ber_pre_case, ber_post_case, avg_stop_iter_case);
        end

        $display("\nAll Eb/N0 sweep cases finished: %.2f:%.2f:%.2f, frames/case=%0d", EBN0_DB_START, EBN0_DB_STEP, EBN0_DB_START + (EBN0_NUM_CASES-1)*EBN0_DB_STEP, FRAMES_PER_CASE);
        $stop;
    end

endmodule
