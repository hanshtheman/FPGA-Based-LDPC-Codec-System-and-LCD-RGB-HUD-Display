`timescale 1ns / 1ps

module tb_lcd_display_decode_bram_rx;

    localparam integer SRC_W = 160;
    localparam integer SRC_H = 160;
    localparam integer PIXELS = SRC_W * SRC_H;
    localparam integer CLK_PERIOD = 10;
    localparam integer INIT_TIMEOUT_CYCLES = 12000000;
    localparam integer TARGET_FRAMES = 10;
    localparam integer WORDS_PER_FRAME = 10;
    localparam integer TARGET_WRITES = TARGET_FRAMES * WORDS_PER_FRAME;
    localparam integer STALL_TIMEOUT_CYCLES = 600000;

    reg         lcd_pclk;
    reg         rst_n;
    reg  [4:0]  noise_scale;
    reg         ldpc_en;
    reg         key_flag;
    reg  [10:0] pixel_xpos;
    reg  [10:0] pixel_ypos;
    wire [23:0] pixel_data;

    integer i;
    integer timeout_cnt;

    integer dec_valid_cnt;
    integer dec_head_cnt;
    integer ram_write_cnt;
    integer ram_write_oob_cnt;
    integer ram_unique_write_cnt;
    integer sample_x_cnt;
    integer prev_dec_head_cnt;
    integer prev_ram_write_cnt;
    integer stall_cnt;

    reg written_map [0:PIXELS-1];
    reg [23:0] shadow_mem [0:PIXELS-1];

    lcd_display dut (
        .lcd_pclk   (lcd_pclk),
        .rst_n      (rst_n),
        .noise_scale(noise_scale),
        .ldpc_en    (ldpc_en),
        .key_flag   (key_flag),
        .pixel_xpos (pixel_xpos),
        .pixel_ypos (pixel_ypos),
        .pixel_data (pixel_data)
    );

    always #(CLK_PERIOD/2) lcd_pclk = ~lcd_pclk;

    always @(posedge lcd_pclk) begin
        if (rst_n) begin
            if (dut.dec_dout_valid)
                dec_valid_cnt = dec_valid_cnt + 1;

            if (dut.dec_dout_valid && dut.dec_dout_head)
                dec_head_cnt = dec_head_cnt + 1;

            if (dut.copy_ram_we) begin
                ram_write_cnt = ram_write_cnt + 1;

                if (dut.copy_ram_addr < PIXELS) begin
                    if (!written_map[dut.copy_ram_addr]) begin
                        written_map[dut.copy_ram_addr] = 1'b1;
                        ram_unique_write_cnt = ram_unique_write_cnt + 1;
                    end
                    shadow_mem[dut.copy_ram_addr] = dut.copy_ram_din;
                end else begin
                    ram_write_oob_cnt = ram_write_oob_cnt + 1;
                end
            end
        end
    end

    initial begin
        lcd_pclk    = 1'b0;
        rst_n       = 1'b0;
        noise_scale = 5'd8;
        ldpc_en     = 1'b1;
        key_flag    = 1'b0;
        pixel_xpos  = 11'd240;
        pixel_ypos  = 11'd80;

        dec_valid_cnt = 0;
        dec_head_cnt = 0;
        ram_write_cnt = 0;
        ram_write_oob_cnt = 0;
        ram_unique_write_cnt = 0;
        sample_x_cnt = 0;
        prev_dec_head_cnt = 0;
        prev_ram_write_cnt = 0;
        stall_cnt = 0;

        for (i = 0; i < PIXELS; i = i + 1) begin
            written_map[i] = 1'b0;
            shadow_mem[i] = 24'h000000;
        end

        #(CLK_PERIOD*20);
        rst_n = 1'b1;

        timeout_cnt = 0;
        while (((dec_head_cnt < TARGET_FRAMES) || (ram_unique_write_cnt < TARGET_WRITES))
               && (timeout_cnt < INIT_TIMEOUT_CYCLES)) begin
            @(posedge lcd_pclk);
            timeout_cnt = timeout_cnt + 1;
        end

        $display("\n[TB] ===== Decode->BRAM RX Check (First %0d Frames) =====", TARGET_FRAMES);
        $display("[TB] ldpc_en=%0d noise_scale=%0d", ldpc_en, noise_scale);
        $display("[TB] timeout_cnt=%0d init_done=%0d", timeout_cnt, dut.init_done);
        $display("[TB] dec_valid_cnt=%0d dec_head_cnt=%0d", dec_valid_cnt, dec_head_cnt);
        $display("[TB] ram_write_cnt=%0d unique_addr_cnt=%0d oob_cnt=%0d",
                 ram_write_cnt, ram_unique_write_cnt, ram_write_oob_cnt);

        if ((dec_head_cnt < TARGET_FRAMES) || (ram_unique_write_cnt < TARGET_WRITES)) begin
            $display("[TB][FAIL] ǰ%0d֡δ�ڳ�ʱǰ���: heads=%0d writes=%0d",
                     TARGET_FRAMES, dec_head_cnt, ram_unique_write_cnt);
            $stop;
        end

        if (dec_valid_cnt == 0 || dec_head_cnt == 0) begin
            $display("[TB][FAIL] �������δ�۲⵽��Ч����(dec_dout_valid/head)");
            $stop;
        end

        if (ram_write_cnt < TARGET_WRITES) begin
            $display("[TB][FAIL] BRAMд��������: ram_write_cnt=%0d < %0d",
                     ram_write_cnt, TARGET_WRITES);
            $stop;
        end

        if (ram_unique_write_cnt < TARGET_WRITES) begin
            $display("[TB][FAIL] BRAM��ַ���ǲ�����: unique=%0d expected_at_least=%0d",
                     ram_unique_write_cnt, TARGET_WRITES);
            $stop;
        end

        if (ram_write_oob_cnt != 0) begin
            $display("[TB][FAIL] BRAM out-of-bound write: oob_cnt=%0d", ram_write_oob_cnt);
            $stop;
        end

        $display("[TB] First-%0d-frames check passed. Continue to full init_done...", TARGET_FRAMES);

        prev_dec_head_cnt = dec_head_cnt;
        prev_ram_write_cnt = ram_write_cnt;
        stall_cnt = 0;

        while ((dut.init_done !== 1'b1) && (timeout_cnt < INIT_TIMEOUT_CYCLES) && (stall_cnt < STALL_TIMEOUT_CYCLES)) begin
            @(posedge lcd_pclk);
            timeout_cnt = timeout_cnt + 1;

            if ((dec_head_cnt != prev_dec_head_cnt) || (ram_write_cnt != prev_ram_write_cnt)) begin
                prev_dec_head_cnt = dec_head_cnt;
                prev_ram_write_cnt = ram_write_cnt;
                stall_cnt = 0;
            end else begin
                stall_cnt = stall_cnt + 1;
            end
        end

        $display("[TB] Full-run status: init_done=%0d timeout_cnt=%0d stall_cnt=%0d", dut.init_done, timeout_cnt, stall_cnt);
        $display("[TB] Progress: frame_base_addr=%0d dec_word_cnt=%0d dec_started=%0d state=%0d",
                 dut.frame_base_addr, dut.dec_word_cnt, dut.dec_started, dut.copy_state);
        $display("[TB] Counters: dec_valid_cnt=%0d dec_head_cnt=%0d ram_write_cnt=%0d unique=%0d",
                 dec_valid_cnt, dec_head_cnt, ram_write_cnt, ram_unique_write_cnt);

        if (dut.init_done !== 1'b1) begin
            if (stall_cnt >= STALL_TIMEOUT_CYCLES)
                $display("[TB][FAIL] Stalled before init_done: no new head/write for %0d cycles", STALL_TIMEOUT_CYCLES);
            else
                $display("[TB][FAIL] Timeout before init_done");
            $stop;
        end

        for (i = 0; i < 16; i = i + 1) begin
            if (!written_map[i])
                sample_x_cnt = sample_x_cnt + 1;

            if (^shadow_mem[i] === 1'bx)
                sample_x_cnt = sample_x_cnt + 1;
            $display("[TB] sample SHADOW_RAM[%0d] = 0x%06h (written=%0d)", i, shadow_mem[i], written_map[i]);
        end

        if (sample_x_cnt != 0) begin
            $display("[TB][FAIL] shadow sample has unwritten/X entries: issue_cnt=%0d", sample_x_cnt);
            $stop;
        end

        $display("[TB][PASS] ldpc_en=1: first-%0d-frames receive OK and full init_done reached.\n", TARGET_FRAMES);
        $stop;
    end

endmodule
