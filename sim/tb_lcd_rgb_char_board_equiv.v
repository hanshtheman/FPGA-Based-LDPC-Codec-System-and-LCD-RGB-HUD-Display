`timescale 1ns / 1ps

module tb_lcd_display_one_frame_readback;

    localparam integer CLK_PERIOD = 10;
    localparam integer WAIT_WRITE_TIMEOUT = 120_000_000;
    localparam integer POST_MONITOR_CYCLES = 8_000_000;

    localparam integer PIC_X_START = 240;
    localparam integer PIC_Y_START = 80;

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
    integer cap_cnt;
    integer pix_mismatch_cnt;
    integer mon_total;
    integer mon_black;
    integer mon_bg;
    integer ram_mismatch_cnt;
    reg [23:0] ram_sample;

    reg [23:0] wr_shadow [0:9];
    reg [9:0]  wr_seen;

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

    initial begin
        lcd_pclk    = 1'b0;
        rst_n       = 1'b0;
        noise_scale = 5'd8;
        ldpc_en     = 1'b1;
        key_flag    = 1'b0;
        pixel_xpos  = PIC_X_START;
        pixel_ypos  = PIC_Y_START;

        wr_seen = 10'b0;
        for (i = 0; i < 10; i = i + 1)
            wr_shadow[i] = 24'h0;

        #(CLK_PERIOD*20);
        rst_n = 1'b1;

        // 1) 只等首帧前10像素写入
        timeout_cnt = 0;
        cap_cnt = 0;
        pix_mismatch_cnt = 0;
        ram_mismatch_cnt = 0;
        while ((cap_cnt < 10) && (timeout_cnt < WAIT_WRITE_TIMEOUT)) begin
            @(posedge lcd_pclk);
            timeout_cnt = timeout_cnt + 1;

            if (dut.copy_ram_we && (dut.copy_ram_addr < 10)) begin
                if (!wr_seen[dut.copy_ram_addr[3:0]]) begin
                    wr_seen[dut.copy_ram_addr[3:0]] = 1'b1;
                    wr_shadow[dut.copy_ram_addr[3:0]] = dut.copy_ram_din;
                    cap_cnt = cap_cnt + 1;
                    $display("[TB] CAPTURE wr[%0d]=0x%06h (cap_cnt=%0d)",
                             dut.copy_ram_addr[3:0], dut.copy_ram_din, cap_cnt);
                end
            end

            if ((timeout_cnt % 500000) == 0) begin
                $display("[TB][PROGRESS] wait first-frame writes... cnt=%0d cap_cnt=%0d state=%0d frame_base=%0d",
                         timeout_cnt, cap_cnt, dut.copy_state, dut.frame_base_addr);
            end
        end

        if (cap_cnt < 10) begin
            $display("[TB][WARN] first 10 writes timeout: cap_cnt=%0d timeout=%0d", cap_cnt, timeout_cnt);
        end

        $display("[TB] first 10 writes captured. Force display-read mode check...");

        // 2) 强制切到显示读模式（不等整图完成）
        force dut.init_done = 1'b1;

        // 3) 检查 RAM 读回与写入一致，并检查 pixel_data 跟随 ram_data_out
        for (i = 0; i < 10; i = i + 1) begin
            force dut.ram_addr = i[14:0];
            pixel_xpos = PIC_X_START + i[10:0];
            pixel_ypos = PIC_Y_START;

            // BRAM/显示路径给若干拍稳定
            @(posedge lcd_pclk);
            @(posedge lcd_pclk);
            @(posedge lcd_pclk);

            ram_sample = dut.ram_data_out;
            @(posedge lcd_pclk);

            $display("[TB] READ  idx=%0d wr=0x%06h ram=0x%06h pix=0x%06h (pix_cmp_to_prev_ram=0x%06h)",
                     i, wr_shadow[i], dut.ram_data_out, pixel_data, ram_sample);

            if (ram_sample !== wr_shadow[i]) begin
                ram_mismatch_cnt = ram_mismatch_cnt + 1;
                $display("[TB][WARN] RAM read mismatch at idx=%0d", i);
            end

            if (pixel_data !== ram_sample) begin
                pix_mismatch_cnt = pix_mismatch_cnt + 1;
                $display("[TB][WARN] pixel_data mismatch at idx=%0d", i);
            end
        end

        $display("[TB] one-frame compare done, pixel mismatch count=%0d", pix_mismatch_cnt);

        // 4) 延长仿真，专门观察显示链路输出稳定性
        mon_total = 0;
        mon_black = 0;
        mon_bg = 0;

        for (i = 0; i < POST_MONITOR_CYCLES; i = i + 1) begin
            @(posedge lcd_pclk);
            if (pixel_xpos < PIC_X_START + 11'd20)
                pixel_xpos = pixel_xpos + 1'b1;
            else
                pixel_xpos = PIC_X_START;
            pixel_ypos = PIC_Y_START;

            mon_total = mon_total + 1;
            if (pixel_data == 24'h000000)
                mon_black = mon_black + 1;
            if (pixel_data == 24'hF0E68C)
                mon_bg = mon_bg + 1;

            if ((i != 0) && (i % 500000 == 0)) begin
                $display("[TB][MON] i=%0d/%0d pix=0x%06h ram=0x%06h black=%0d bg=%0d",
                         i, POST_MONITOR_CYCLES, pixel_data, dut.ram_data_out, mon_black, mon_bg);
            end
        end

        release dut.ram_addr;
        release dut.init_done;

        $display("[TB] monitor summary: total=%0d black=%0d bg=%0d pixel_mismatch=%0d ram_mismatch=%0d",
                 mon_total, mon_black, mon_bg, pix_mismatch_cnt, ram_mismatch_cnt);
        $display("[TB][INFO] first-frame write/read and LCD monitor completed.");
        $finish;
    end

endmodule
