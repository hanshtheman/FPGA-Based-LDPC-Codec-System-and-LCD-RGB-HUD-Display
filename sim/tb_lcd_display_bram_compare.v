`timescale 1ns / 1ps

module tb_lcd_display_bram_compare;

    localparam integer SRC_W = 160;
    localparam integer SRC_H = 160;
    localparam integer PIXELS = SRC_W * SRC_H;
    localparam integer CLK_PERIOD = 10;
    localparam integer INIT_TIMEOUT_CYCLES = 5000000;

    reg         lcd_pclk;
    reg         rst_n;
    reg  [3:0]  noise_scale;
    reg         ldpc_en;
    reg         key_flag;
    reg  [10:0] pixel_xpos;
    reg  [10:0] pixel_ypos;
    wire [23:0] pixel_data;

    reg  [14:0] cmp_addr;
    wire [23:0] golden_rom_data;

    integer i;
    integer same_count;
    integer diff_count;
    integer timeout_cnt;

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

    blk_mem_gen_0 u_rom_golden (
        .clka  (lcd_pclk),
        .ena   (1'b1),
        .addra (cmp_addr),
        .douta (golden_rom_data)
    );

    always #(CLK_PERIOD/2) lcd_pclk = ~lcd_pclk;

    initial begin
        lcd_pclk    = 1'b0;
        rst_n       = 1'b0;
        noise_scale = 4'd0;
        ldpc_en     = 1'b1;
        key_flag    = 1'b0;
        pixel_xpos  = 11'd240;
        pixel_ypos  = 11'd80;
        cmp_addr    = 15'd0;

        #(CLK_PERIOD*20);
        rst_n = 1'b1;

        timeout_cnt = 0;
        while ((dut.init_done !== 1'b1) && (timeout_cnt < INIT_TIMEOUT_CYCLES)) begin
            @(posedge lcd_pclk);
            timeout_cnt = timeout_cnt + 1;
        end

        if (dut.init_done !== 1'b1) begin
            $display("[TB][ERROR] init_done timeout after %0d cycles", timeout_cnt);
            $stop;
        end

        $display("[TB] Copy finished after %0d cycles, start BRAM compare...", timeout_cnt);

        same_count = 0;
        diff_count = 0;

        for (i = 0; i < PIXELS; i = i + 1) begin
            cmp_addr = i[14:0];
            force dut.ram_addr = i[14:0];

            @(posedge lcd_pclk);
            @(posedge lcd_pclk);

            if (dut.ram_data_out === golden_rom_data)
                same_count = same_count + 1;
            else
                diff_count = diff_count + 1;
        end

        release dut.ram_addr;

        $display("[TB][RESULT] total=%0d same=%0d diff=%0d same_ratio=%f",
                 PIXELS, same_count, diff_count, same_count * 1.0 / PIXELS);

        $stop;
    end

endmodule
