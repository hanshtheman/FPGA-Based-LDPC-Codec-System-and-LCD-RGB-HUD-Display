module lcd_display(
    input             lcd_pclk,     //时钟
    input             clk_100Mhz,
    input             rst_n,        //复位，低电平有效
    
    input      [5:0]  noise_scale,                
    input             ldpc_en,      
    input             key_flag,          
    input      [10:0] pixel_xpos,   //像素点横坐标
    input      [10:0] pixel_ypos,   //像素点纵坐标    
    output reg [23:0] pixel_data    //像素点数据,
);                                   
                                     
//parameter define                   
localparam SRC_WIDTH   = 11'd160;    // 源图宽度
localparam SRC_HEIGHT  = 11'd160;    // 源图高度
localparam SCALE       = 2;          // 放大倍数

localparam PIC_WIDTH   = SRC_WIDTH  * SCALE; // 显示宽度 320
localparam PIC_HEIGHT  = SRC_HEIGHT * SCALE; // 显示高度 320

localparam PIC_X_START = 11'd240;    // (800-320)/2 = 240
localparam PIC_Y_START = 11'd80;     // (480-320)/2 = 80

localparam CHAR_X_START= 11'd10;     //字符起始点横坐标
localparam CHAR_Y_START= 11'd120;    //字符起始点纵坐标
localparam CHAR_WIDTH  = 11'd128;    //字符宽度,4个字符:32*4
localparam CHAR_HEIGHT = 11'd32;     //字符高度
                       
localparam BACK_COLOR  = 24'h0D1117; // 背景色（赛博深色）
localparam CHAR_COLOR  = 24'h00FF41; // 静态文本色（矩阵绿）

//reg define
reg   [127:0] char[31:0];  //字符数组
reg   [14:0]  ram_addr  ;  //RAM地址 (用于显示)

// HUD 字模存储（每行 16bit，按行展开）
(* rom_style = "block" *) reg [15:0] font_system_title [0:255];
(* rom_style = "block" *) reg [15:0] font_5g_title     [0:447];
(* rom_style = "block" *) reg [15:0] font_ldpc         [0:159];
(* rom_style = "block" *) reg [15:0] font_ebn0         [0:191];
(* rom_style = "block" *) reg [15:0] font_iter         [0:159];
(* rom_style = "block" *) reg [15:0] font_metrics      [0:287];
(* rom_style = "block" *) reg [15:0] font_bit_err      [0:255];
(* rom_style = "block" *) reg [15:0] font_wrd_err      [0:255];
(* rom_style = "block" *) reg [15:0] font_rx_bits      [0:255];
(* rom_style = "block" *) reg [15:0] font_rx_wrds      [0:255];
(* rom_style = "block" *) reg [15:0] font_on           [0:63];
(* rom_style = "block" *) reg [15:0] font_off          [0:95];
(* rom_style = "block" *) reg [15:0] font_num          [0:351];

// 从 doc/font_mem 导入清洗后的字模数据（只保留 4 位十六进制行）
initial begin
    $readmemh("system_title.mem", font_system_title);
    $readmemh("5G_title.mem",     font_5g_title);
    $readmemh("LDPC.mem",         font_ldpc);
    $readmemh("EBN0.mem",         font_ebn0);
    $readmemh("ITER.mem",         font_iter);
    $readmemh("METRICS.mem",      font_metrics);
    $readmemh("BIT_ERR.mem",      font_bit_err);
    $readmemh("WRD_ERR.mem",      font_wrd_err);
    $readmemh("RX_BITS.mem",      font_rx_bits);
    $readmemh("RX_WRDS.mem",      font_rx_wrds);
    $readmemh("ON.mem",           font_on);
    $readmemh("OFF.mem",          font_off);
    $readmemh("num.mem",          font_num);
end

// Copy/LDPC 相关信号
reg   [14:0]  copy_addr;
reg   [14:0]  frame_base_addr;
reg   [2:0]   copy_state;
reg           init_done;
reg   [3:0]   frame_word_cnt;
reg   [5:0]   dec_word_cnt;
reg           dec_started;
reg   [14:0]  copy_rd_addr;
reg           copy_ram_we;
reg   [14:0]  copy_ram_addr;
reg   [23:0]  copy_ram_din;

reg           enc_din_en;
reg           enc_din_head;
reg   [23:0]  enc_din;
wire  [1247:0] enc_dout;
wire          enc_dout_en;
wire          enc_dout_head;
wire  [23:0]  unpack_word;
wire          unpack_word_valid;
wire          unpack_word_head;
wire  [119:0] ch_llr_out;
wire          ch_llr_valid;
wire          ch_llr_head;
wire  [23:0]  dec_dout;
wire          dec_dout_valid;
wire          dec_dout_head;
wire  [23:0]  rom_data_out; // 从 ROM 读出的原始数据
wire  [23:0]  ram_data_out; // 从 RAM 读出的处理后数据
// 状态机定义
localparam S_IDLE       = 3'd0;
localparam S_DIRECT_RD  = 3'd1;
localparam S_DIRECT_WR  = 3'd2;
localparam S_LDPC_RD    = 3'd3;
localparam S_LDPC_FEED  = 3'd4;
localparam S_LDPC_WAIT  = 3'd5;
localparam S_DONE       = 3'd6;

//wire define   
wire  [10:0]  x_cnt;       //横坐标计数器
wire  [10:0]  y_cnt;       //纵坐标计数器
wire          rom_rd_en ;  //ROM读使能信号
wire  [23:0]  rom_rd_data ;//ROM数据 



//*****************************************************
//**                    main code
//*****************************************************

assign  x_cnt = pixel_xpos + 1'b1  - CHAR_X_START; //像素点相对于字符区域起始点水平坐标
assign  y_cnt = pixel_ypos - CHAR_Y_START; //像素点相对于字符区域起始点垂直坐标
assign  rom_rd_en = 1'b1;                  //读使能拉高

//----------------------------------------------------------------//
// 状态机：上电后将 ROM 数据通过 P2S->S2P 搬运到 RAM
// 采用握手/等待模式，确保数据不丢失
//----------------------------------------------------------------//
reg [3:0] wait_cnt;
reg [5:0] current_noise_scale;
reg       current_ldpc_en;

// ----------------------------------------------------------------
// 跨时钟域处理 (CDC): 从 sys_clk 域的 noise_scale 到 lcd_pclk 域
// 增加两级寄存器打拍，消除亚稳态，彻底解决改参数导致不稳定的问题
// ----------------------------------------------------------------
reg [5:0] noise_scale_d1;
reg [5:0] noise_scale_sync;
reg       ldpc_en_d1;
reg       ldpc_en_sync;
reg       key_flag_d1;
reg       key_flag_sync;
reg       key_flag_sync_r;

// 误码统计（100MHz 域）
reg [23:0] ref_word_buf [0:9];
reg [23:0] bit_err_cnt_run;
reg [23:0] rx_bits_cnt_run;
reg [17:0] wrd_err_cnt_run;
reg [17:0] rx_wrds_cnt_run;
reg [23:0] bit_err_cnt_disp;
reg [23:0] rx_bits_cnt_disp;
reg [17:0] wrd_err_cnt_disp;
reg [17:0] rx_wrds_cnt_disp;
reg [23:0] bit_err_bcd_disp;
reg [23:0] rx_bits_bcd_disp;
reg [23:0] wrd_err_bcd_disp;
reg [23:0] rx_wrds_bcd_disp;
reg        init_done_d;
reg [3:0]  cmp_idx_stat;

function [5:0] popcount24;
    input [23:0] v;
    integer ii;
    begin
        popcount24 = 6'd0;
        for (ii = 0; ii < 24; ii = ii + 1)
            popcount24 = popcount24 + v[ii];
    end
endfunction

// 24-bit 二进制转 6 位 BCD（无除法/取模，节省 LUT）
function [23:0] bin24_to_bcd6;
    input [23:0] bin;
    reg [47:0] shift;
    integer i;
    integer d;
    begin
        shift = 48'd0;
        shift[23:0] = bin;
        for (i = 0; i < 24; i = i + 1) begin
            for (d = 0; d < 6; d = d + 1) begin
                if (shift[24 + d*4 +: 4] >= 4'd5)
                    shift[24 + d*4 +: 4] = shift[24 + d*4 +: 4] + 4'd3;
            end
            shift = shift << 1;
        end
        bin24_to_bcd6 = shift[47:24];
    end
endfunction

wire cfg_changed = (noise_scale_sync != current_noise_scale) || (ldpc_en_sync != current_ldpc_en);
wire key_event   = key_flag_sync & ~key_flag_sync_r;
wire restart_req = cfg_changed | key_event;
wire [5:0] stat_word_idx = dec_dout_head ? 6'd0 : dec_word_cnt;

always @(posedge clk_100Mhz or negedge rst_n) begin
    if(!rst_n) begin
        noise_scale_d1 <= 6'd0;
        noise_scale_sync <= 6'd0;
        ldpc_en_d1 <= 1'b0;
        ldpc_en_sync <= 1'b0;
        key_flag_d1 <= 1'b0;
        key_flag_sync <= 1'b0;
    end
    else begin
        noise_scale_d1 <= noise_scale;
        noise_scale_sync <= noise_scale_d1;
        ldpc_en_d1 <= ldpc_en;
        ldpc_en_sync <= ldpc_en_d1;
        key_flag_d1 <= key_flag;
        key_flag_sync <= key_flag_d1;
    end
end

// 统计写入参考字（编码输入端）并在译码输出端比对
always @(posedge clk_100Mhz or negedge rst_n) begin
    if (!rst_n) begin
        init_done_d      <= 1'b0;
        bit_err_cnt_run  <= 24'd0;
        rx_bits_cnt_run  <= 24'd0;
        wrd_err_cnt_run  <= 18'd0;
        rx_wrds_cnt_run  <= 18'd0;
        bit_err_cnt_disp <= 24'd0;
        rx_bits_cnt_disp <= 24'd0;
        wrd_err_cnt_disp <= 18'd0;
        rx_wrds_cnt_disp <= 18'd0;
        bit_err_bcd_disp <= 24'd0;
        rx_bits_bcd_disp <= 24'd0;
        wrd_err_bcd_disp <= 24'd0;
        rx_wrds_bcd_disp <= 24'd0;
    end else begin
        init_done_d <= init_done;

        if (restart_req) begin
            bit_err_cnt_run  <= 24'd0;
            rx_bits_cnt_run  <= 24'd0;
            wrd_err_cnt_run  <= 18'd0;
            rx_wrds_cnt_run  <= 18'd0;
            bit_err_cnt_disp <= 24'd0;
            rx_bits_cnt_disp <= 24'd0;
            wrd_err_cnt_disp <= 18'd0;
            rx_wrds_cnt_disp <= 18'd0;
            bit_err_bcd_disp <= 24'd0;
            rx_bits_bcd_disp <= 24'd0;
            wrd_err_bcd_disp <= 24'd0;
            rx_wrds_bcd_disp <= 24'd0;
        end else begin
            // 每帧 10 个 24bit 词，在 FEED 阶段保存参考数据
            if (copy_state == S_LDPC_FEED)
                ref_word_buf[frame_word_cnt] <= rom_data_out;

            // WAIT 阶段接收译码结果并统计误码
            if ((copy_state == S_LDPC_WAIT) && dec_dout_valid && (dec_started || dec_dout_head)) begin
                cmp_idx_stat <= stat_word_idx[3:0];
                if (stat_word_idx < 6'd10) begin
                    rx_bits_cnt_run <= rx_bits_cnt_run + 24'd24;
                    rx_wrds_cnt_run <= rx_wrds_cnt_run + 18'd1;
                    bit_err_cnt_run <= bit_err_cnt_run + popcount24(dec_dout ^ ref_word_buf[stat_word_idx[3:0]]);
                    if ((dec_dout ^ ref_word_buf[stat_word_idx[3:0]]) != 24'd0)
                        wrd_err_cnt_run <= wrd_err_cnt_run + 18'd1;
                end
            end

            // 一次传输完成后锁存到显示值，右侧 UI 刷新
            if (init_done && !init_done_d) begin
                bit_err_cnt_disp <= bit_err_cnt_run;
                rx_bits_cnt_disp <= rx_bits_cnt_run;
                wrd_err_cnt_disp <= wrd_err_cnt_run;
                rx_wrds_cnt_disp <= rx_wrds_cnt_run;
                bit_err_bcd_disp <= bin24_to_bcd6(bit_err_cnt_run);
                rx_bits_bcd_disp <= bin24_to_bcd6(rx_bits_cnt_run);
                wrd_err_bcd_disp <= bin24_to_bcd6({6'd0, wrd_err_cnt_run});
                rx_wrds_bcd_disp <= bin24_to_bcd6({6'd0, rx_wrds_cnt_run});
            end
        end
    end
end

always @(posedge clk_100Mhz or negedge rst_n) begin
    if(!rst_n) begin
        copy_state <= S_IDLE;
        copy_addr <= 15'd0;
        frame_base_addr <= 15'd0;
        init_done <= 1'b0;
        wait_cnt <= 4'd0;
        current_noise_scale <= 6'd0;
        current_ldpc_en <= 1'b0;
        frame_word_cnt <= 4'd0;
        dec_word_cnt <= 6'd0;
        dec_started <= 1'b0;
        key_flag_sync_r <= 1'b0;
        copy_rd_addr <= 15'd0;
        copy_ram_we <= 1'b0;
        copy_ram_addr <= 15'd0;
        copy_ram_din <= 24'd0;
        enc_din_en <= 1'b0;
        enc_din_head <= 1'b0;
        enc_din <= 24'd0;
    end
    else begin
        key_flag_sync_r <= key_flag_sync;
        copy_ram_we <= 1'b0;
        enc_din_en <= 1'b0;
        enc_din_head <= 1'b0;

        if (restart_req) begin
            copy_state <= S_IDLE;
            copy_addr <= 15'd0;
            frame_base_addr <= 15'd0;
            init_done <= 1'b0;
            wait_cnt <= 4'd0;
            current_noise_scale <= noise_scale_sync;
            current_ldpc_en <= ldpc_en_sync;
            frame_word_cnt <= 4'd0;
            dec_word_cnt <= 6'd0;
            dec_started <= 1'b0;
            copy_rd_addr <= 15'd0;
            copy_ram_addr <= 15'd0;
            copy_ram_din <= 24'd0;
            enc_din <= 24'd0;
        end else case(copy_state)
            S_IDLE: begin
                wait_cnt <= wait_cnt + 1'b1;
                if(wait_cnt == 4'd10) begin
                    copy_addr <= 15'd0;
                    frame_base_addr <= 15'd0;
                    current_noise_scale <= noise_scale_sync;
                    current_ldpc_en <= ldpc_en_sync;
                    copy_state <= S_LDPC_RD;
                end
            end
            S_DIRECT_RD: begin
                copy_rd_addr <= copy_addr;
                copy_state <= S_DIRECT_WR;
            end
            S_DIRECT_WR: begin
                copy_ram_we <= 1'b1;
                copy_ram_addr <= copy_addr;
                copy_ram_din <= rom_data_out;

                if (copy_addr == SRC_WIDTH * SRC_HEIGHT - 1) begin
                    copy_state <= S_DONE;
                    init_done <= 1'b1;
                end else begin
                    copy_addr <= copy_addr + 1'b1;
                    copy_state <= S_DIRECT_RD;
                end
            end
            S_LDPC_RD: begin
                copy_rd_addr <= frame_base_addr + frame_word_cnt;
                copy_state <= S_LDPC_FEED;
            end
            S_LDPC_FEED: begin
                enc_din <= rom_data_out;
                enc_din_en <= 1'b1;
                enc_din_head <= (frame_word_cnt == 4'd0);

                if (frame_word_cnt == 4'd9) begin
                    frame_word_cnt <= 4'd0;
                    dec_word_cnt <= 6'd0;
                    dec_started <= 1'b0;
                    copy_state <= S_LDPC_WAIT;
                end else begin
                    frame_word_cnt <= frame_word_cnt + 1'b1;
                    copy_state <= S_LDPC_RD;
                end
            end
            S_LDPC_WAIT: begin
                if (dec_dout_valid) begin
                    if (dec_dout_head) begin
                        dec_started <= 1'b1;
                        dec_word_cnt <= 6'd0;
                    end

                    if (dec_started || dec_dout_head) begin
                        if (dec_word_cnt < 6'd10) begin
                            copy_ram_we <= 1'b1;
                            copy_ram_addr <= frame_base_addr + dec_word_cnt[3:0];
                            copy_ram_din <= dec_dout;
                        end

                        if (dec_word_cnt == 6'd51) begin
                            if (frame_base_addr >= SRC_WIDTH * SRC_HEIGHT - 10) begin
                                copy_state <= S_DONE;
                                init_done <= 1'b1;
                            end else begin
                                frame_base_addr <= frame_base_addr + 15'd10;
                                frame_word_cnt <= 4'd0;
                                copy_state <= S_LDPC_RD;
                            end
                        end else begin
                            dec_word_cnt <= dec_word_cnt + 1'b1;
                        end
                    end
                end
            end
            S_DONE: begin
                init_done <= 1'b1;
            end
            default: copy_state <= S_IDLE;
        endcase
    end
end

ldpc_encoder u_ldpc_enc (
    .clk      (clk_100Mhz),
    .rst_n    (rst_n),
    .din_en   (enc_din_en),
    .din_head (enc_din_head),
    .din      (enc_din),
    .dout     (enc_dout),
    .dout_head(enc_dout_head),
    .dout_en  (enc_dout_en)
);

frame_unpack_1248_to_24 u_unpack (
    .clk            (clk_100Mhz),
    .rst_n          (rst_n),
    .frame_in       (enc_dout),
    .frame_in_valid (enc_dout_en),
    .frame_in_head  (enc_dout_head),
    .frame_in_busy  (),
    .word_out       (unpack_word),
    .word_out_valid (unpack_word_valid),
    .word_out_head  (unpack_word_head),
    .frame_out_done ()
);

channel_stub_24_to_120 #(
    .NOISE_NORM_Q(49)
) u_channel (
    .clk            (clk_100Mhz),
    .rst_n          (rst_n),
    .bits_in        (unpack_word),
    .bits_in_valid  (unpack_word_valid),
    .bits_in_head   (unpack_word_head),
    .snr_idx        (noise_scale_sync),
    .noise_norm_q_in(10'd49),
    .llr_out        (ch_llr_out),
    .llr_out_valid  (ch_llr_valid),
    .llr_out_head   (ch_llr_head),
    .busy           ()
);

ldpc_decoder #(
    .Z_SIZE(24),
    .LLR_WIDTH_IN(5),
    .LLR_WIDTH_OUT(8),
    .MAX_ITER(8),
    .DEBUG_SKIP_ITER(0)
) u_ldpc_dec (
    .clk        (clk_100Mhz),
    .rst_n      (rst_n),
    .decode_en  (ldpc_en_sync),   // 【修复】使用 CDC 同步后的信号，消除亚稳态风险
    .din_valid  (ch_llr_valid),
    .din        (ch_llr_out),
    .din_head   (ch_llr_head),
    .dout       (dec_dout),
    .dout_valid (dec_dout_valid),
    .dout_head  (dec_dout_head)
);



//----------------------------------------------------------------//
// 显示逻辑
//----------------------------------------------------------------//

// init_done CDC: 从 clk_100Mhz 域同步到 lcd_pclk 域
reg init_done_d1, init_done_sync;
always @(posedge lcd_pclk or negedge rst_n) begin
    if (!rst_n) begin
        init_done_d1   <= 1'b0;
        init_done_sync <= 1'b0;
    end else begin
        init_done_d1   <= init_done;
        init_done_sync <= init_done_d1;
    end
end

// HUD 配色
localparam HUD_TEXT_COLOR = 24'h00FF41;
localparam HUD_NUM_COLOR  = 24'h00FFFF;
localparam HUD_WARN_COLOR = 24'hFF003C;

// HUD 位置参数（避免魔法数字）
localparam SIDE_W         = PIC_X_START;           // 240
localparam RIGHT_SIDE_X   = PIC_X_START + PIC_WIDTH; // 560
localparam HUD_Y_TOP      = 11'd20;
localparam HUD_Y_TITLE    = 11'd56;
localparam HUD_Y_ROW1     = 11'd120;
localparam HUD_Y_ROW2     = 11'd184;
localparam HUD_Y_ROW3     = 11'd248;
localparam HUD_Y_ROW4     = 11'd312;
localparam L_UI_SHIFT     = 11'd16;
localparam TOP_5G_X       = 11'd288; // (800-224)/2

localparam L_SYS_X        = (SIDE_W - 11'd128) / 2; // 56, SYSTEM 128x32
localparam L_LDPC_X       = ((SIDE_W - 11'd80)  / 2) - L_UI_SHIFT; // 左移
localparam L_EBN0_X       = ((SIDE_W - 11'd96)  / 2) - L_UI_SHIFT; // 左移
localparam L_ITER_X       = ((SIDE_W - 11'd80)  / 2) - L_UI_SHIFT; // 左移
localparam L_VAL_X        = 11'd176 - L_UI_SHIFT;                  // 左侧动态数值起始 X

localparam R_MET_X        = RIGHT_SIDE_X + (SIDE_W - 11'd144) / 2; // 608, METRICS 144x32
localparam R_BIT_X        = RIGHT_SIDE_X + 11'd16; // 576, BIT_ERR 128x32
localparam R_RXB_X        = RIGHT_SIDE_X + 11'd16; // 576, RX_BITS 128x32
localparam R_WRD_X        = RIGHT_SIDE_X + 11'd16; // 576, WRD_ERR 128x32
localparam R_RXW_X        = RIGHT_SIDE_X + 11'd16; // 576, RX_WRDS 128x32
localparam R_VAL_X        = RIGHT_SIDE_X + 11'd144;// 704, 避免与 128 宽标签重叠

// 动态值
wire [6:0]  curr_iter_val    = 7'd8;

// EB/N0 索引: 0..20 -> 0.00..5.00 (步长 0.25)
wire [5:0] ebn0_idx = (noise_scale_sync > 6'd20) ? 6'd20 : noise_scale_sync;
wire [12:0] ebn0_x100 = ebn0_idx * 13'd25; // 0,25,50,...,500
wire [3:0] ebn0_int       = ebn0_x100 / 13'd100;
wire [3:0] ebn0_frac_tens = (ebn0_x100 % 13'd100) / 13'd10;
wire [3:0] ebn0_frac_ones =  ebn0_x100 % 13'd10;
wire [3:0] iter_tens = curr_iter_val / 7'd10;
wire [3:0] iter_ones = curr_iter_val % 7'd10;

// 6 位十进制拆分（来自锁存 BCD，像素路径无除法/取模）
wire [3:0] bit_err_d5 = bit_err_bcd_disp[23:20];
wire [3:0] bit_err_d4 = bit_err_bcd_disp[19:16];
wire [3:0] bit_err_d3 = bit_err_bcd_disp[15:12];
wire [3:0] bit_err_d2 = bit_err_bcd_disp[11:8];
wire [3:0] bit_err_d1 = bit_err_bcd_disp[7:4];
wire [3:0] bit_err_d0 = bit_err_bcd_disp[3:0];

wire [3:0] rx_bits_d5 = rx_bits_bcd_disp[23:20];
wire [3:0] rx_bits_d4 = rx_bits_bcd_disp[19:16];
wire [3:0] rx_bits_d3 = rx_bits_bcd_disp[15:12];
wire [3:0] rx_bits_d2 = rx_bits_bcd_disp[11:8];
wire [3:0] rx_bits_d1 = rx_bits_bcd_disp[7:4];
wire [3:0] rx_bits_d0 = rx_bits_bcd_disp[3:0];

wire [3:0] wrd_err_d5 = wrd_err_bcd_disp[23:20];
wire [3:0] wrd_err_d4 = wrd_err_bcd_disp[19:16];
wire [3:0] wrd_err_d3 = wrd_err_bcd_disp[15:12];
wire [3:0] wrd_err_d2 = wrd_err_bcd_disp[11:8];
wire [3:0] wrd_err_d1 = wrd_err_bcd_disp[7:4];
wire [3:0] wrd_err_d0 = wrd_err_bcd_disp[3:0];

wire [3:0] rx_wrds_d5 = rx_wrds_bcd_disp[23:20];
wire [3:0] rx_wrds_d4 = rx_wrds_bcd_disp[19:16];
wire [3:0] rx_wrds_d3 = rx_wrds_bcd_disp[15:12];
wire [3:0] rx_wrds_d2 = rx_wrds_bcd_disp[11:8];
wire [3:0] rx_wrds_d1 = rx_wrds_bcd_disp[7:4];
wire [3:0] rx_wrds_d0 = rx_wrds_bcd_disp[3:0];

function [3:0] low4;
    input [10:0] v;
    begin
        low4 = v[3:0];
    end
endfunction

function [4:0] low5;
    input [10:0] v;
    begin
        low5 = v[4:0];
    end
endfunction

// HUD 同步读取：本拍产生地址，下拍输出数据
localparam HUD_NONE     = 4'd0;
localparam HUD_SYS      = 4'd1;
localparam HUD_LDPC     = 4'd2;
localparam HUD_EBN0     = 4'd3;
localparam HUD_ITER     = 4'd4;
localparam HUD_METRICS  = 4'd5;
localparam HUD_BITERR   = 4'd6;
localparam HUD_RXBITS   = 4'd7;
localparam HUD_WRDERR   = 4'd8;
localparam HUD_RXWRDS   = 4'd9;
localparam HUD_ON       = 4'd10;
localparam HUD_OFF      = 4'd11;
localparam HUD_NUM      = 4'd12;
localparam HUD_5G       = 4'd13;

reg [3:0]  hud_sel;
reg [8:0]  hud_addr;
reg [3:0]  hud_bit;
reg [23:0] hud_color;
reg        hud_in_main;

reg [3:0]  hud_sel_q;
reg [3:0]  hud_bit_q;
reg [23:0] hud_color_q;
reg        hud_in_main_q;
reg        init_done_sync_q;
reg [15:0] hud_word_q;

always @(*) begin
    hud_sel     = HUD_NONE;
    hud_addr    = 9'd0;
    hud_bit     = 4'd0;
    hud_color   = HUD_TEXT_COLOR;
    hud_in_main = (pixel_xpos >= PIC_X_START - 1'b1) && (pixel_xpos < PIC_X_START + PIC_WIDTH - 1'b1) &&
                  (pixel_ypos >= PIC_Y_START) && (pixel_ypos < PIC_Y_START + PIC_HEIGHT);

    if (!hud_in_main) begin
        if ((pixel_xpos >= TOP_5G_X) && (pixel_xpos < TOP_5G_X + 11'd224) &&
            (pixel_ypos >= HUD_Y_TOP) && (pixel_ypos < HUD_Y_TOP + 11'd32)) begin
            hud_sel   = HUD_5G;
            hud_addr  = (pixel_ypos - HUD_Y_TOP) * 11'd14 + ((pixel_xpos - TOP_5G_X) >> 4);
            hud_bit   = 4'd15 - low4(pixel_xpos - TOP_5G_X);
            hud_color = HUD_NUM_COLOR;
        end else if ((pixel_xpos >= L_SYS_X) && (pixel_xpos < L_SYS_X + 11'd128) &&
            (pixel_ypos >= HUD_Y_TITLE) && (pixel_ypos < HUD_Y_TITLE + 11'd32)) begin
            hud_sel   = HUD_SYS;
            hud_addr  = (pixel_ypos - HUD_Y_TITLE) * 11'd8 + ((pixel_xpos - L_SYS_X) >> 4);
            hud_bit   = 4'd15 - low4(pixel_xpos - L_SYS_X);
            hud_color = HUD_TEXT_COLOR;
        end else if ((pixel_xpos >= L_LDPC_X) && (pixel_xpos < L_LDPC_X + 11'd80) &&
                     (pixel_ypos >= HUD_Y_ROW1) && (pixel_ypos < HUD_Y_ROW1 + 11'd32)) begin
            hud_sel   = HUD_LDPC;
            hud_addr  = (pixel_ypos - HUD_Y_ROW1) * 11'd5 + ((pixel_xpos - L_LDPC_X) >> 4);
            hud_bit   = 4'd15 - low4(pixel_xpos - L_LDPC_X);
            hud_color = HUD_TEXT_COLOR;
        end else if (ldpc_en_sync && (pixel_xpos >= L_VAL_X) && (pixel_xpos < L_VAL_X + 11'd32) &&
                     (pixel_ypos >= HUD_Y_ROW1) && (pixel_ypos < HUD_Y_ROW1 + 11'd32)) begin
            hud_sel   = HUD_ON;
            hud_addr  = (pixel_ypos - HUD_Y_ROW1) * 11'd2 + ((pixel_xpos - L_VAL_X) >> 4);
            hud_bit   = 4'd15 - low4(pixel_xpos - L_VAL_X);
            hud_color = HUD_TEXT_COLOR;
        end else if ((!ldpc_en_sync) && (pixel_xpos >= L_VAL_X) && (pixel_xpos < L_VAL_X + 11'd48) &&
                     (pixel_ypos >= HUD_Y_ROW1) && (pixel_ypos < HUD_Y_ROW1 + 11'd32)) begin
            hud_sel   = HUD_OFF;
            hud_addr  = (pixel_ypos - HUD_Y_ROW1) * 11'd3 + ((pixel_xpos - L_VAL_X) >> 4);
            hud_bit   = 4'd15 - low4(pixel_xpos - L_VAL_X);
            hud_color = HUD_WARN_COLOR;
        end else if ((pixel_xpos >= L_EBN0_X) && (pixel_xpos < L_EBN0_X + 11'd96) &&
                     (pixel_ypos >= HUD_Y_ROW2) && (pixel_ypos < HUD_Y_ROW2 + 11'd32)) begin
            hud_sel   = HUD_EBN0;
            hud_addr  = (pixel_ypos - HUD_Y_ROW2) * 11'd6 + ((pixel_xpos - L_EBN0_X) >> 4);
            hud_bit   = 4'd15 - low4(pixel_xpos - L_EBN0_X);
            hud_color = HUD_TEXT_COLOR;
        end else if ((pixel_xpos >= L_VAL_X) && (pixel_xpos < L_VAL_X + 11'd16) &&
                     (pixel_ypos >= HUD_Y_ROW2) && (pixel_ypos < HUD_Y_ROW2 + 11'd32)) begin
            hud_sel   = HUD_NUM;
            hud_addr  = {ebn0_int, low5(pixel_ypos - HUD_Y_ROW2)};
            hud_bit   = 4'd15 - low4(pixel_xpos - L_VAL_X);
            hud_color = HUD_NUM_COLOR;
        end else if ((pixel_xpos >= L_VAL_X + 11'd16) && (pixel_xpos < L_VAL_X + 11'd32) &&
                     (pixel_ypos >= HUD_Y_ROW2) && (pixel_ypos < HUD_Y_ROW2 + 11'd32)) begin
            hud_sel   = HUD_NUM;
            hud_addr  = {4'd10, low5(pixel_ypos - HUD_Y_ROW2)};
            hud_bit   = 4'd15 - low4(pixel_xpos - (L_VAL_X + 11'd16));
            hud_color = HUD_NUM_COLOR;
        end else if ((pixel_xpos >= L_VAL_X + 11'd32) && (pixel_xpos < L_VAL_X + 11'd48) &&
                     (pixel_ypos >= HUD_Y_ROW2) && (pixel_ypos < HUD_Y_ROW2 + 11'd32)) begin
            hud_sel   = HUD_NUM;
            hud_addr  = {ebn0_frac_tens, low5(pixel_ypos - HUD_Y_ROW2)};
            hud_bit   = 4'd15 - low4(pixel_xpos - (L_VAL_X + 11'd32));
            hud_color = HUD_NUM_COLOR;
        end else if ((pixel_xpos >= L_VAL_X + 11'd48) && (pixel_xpos < L_VAL_X + 11'd64) &&
                     (pixel_ypos >= HUD_Y_ROW2) && (pixel_ypos < HUD_Y_ROW2 + 11'd32)) begin
            hud_sel   = HUD_NUM;
            hud_addr  = {ebn0_frac_ones, low5(pixel_ypos - HUD_Y_ROW2)};
            hud_bit   = 4'd15 - low4(pixel_xpos - (L_VAL_X + 11'd48));
            hud_color = HUD_NUM_COLOR;
        end else if ((pixel_xpos >= L_ITER_X) && (pixel_xpos < L_ITER_X + 11'd80) &&
                     (pixel_ypos >= HUD_Y_ROW3) && (pixel_ypos < HUD_Y_ROW3 + 11'd32)) begin
            hud_sel   = HUD_ITER;
            hud_addr  = (pixel_ypos - HUD_Y_ROW3) * 11'd5 + ((pixel_xpos - L_ITER_X) >> 4);
            hud_bit   = 4'd15 - low4(pixel_xpos - L_ITER_X);
            hud_color = HUD_TEXT_COLOR;
        end else if ((pixel_xpos >= L_VAL_X) && (pixel_xpos < L_VAL_X + 11'd16) &&
                     (pixel_ypos >= HUD_Y_ROW3) && (pixel_ypos < HUD_Y_ROW3 + 11'd32)) begin
            hud_sel   = HUD_NUM;
            hud_addr  = {iter_tens, low5(pixel_ypos - HUD_Y_ROW3)};
            hud_bit   = 4'd15 - low4(pixel_xpos - L_VAL_X);
            hud_color = HUD_NUM_COLOR;
        end else if ((pixel_xpos >= L_VAL_X + 11'd16) && (pixel_xpos < L_VAL_X + 11'd32) &&
                     (pixel_ypos >= HUD_Y_ROW3) && (pixel_ypos < HUD_Y_ROW3 + 11'd32)) begin
            hud_sel   = HUD_NUM;
            hud_addr  = {iter_ones, low5(pixel_ypos - HUD_Y_ROW3)};
            hud_bit   = 4'd15 - low4(pixel_xpos - (L_VAL_X + 11'd16));
            hud_color = HUD_NUM_COLOR;
        end else if ((pixel_xpos >= R_MET_X) && (pixel_xpos < R_MET_X + 11'd144) &&
                     (pixel_ypos >= HUD_Y_TITLE) && (pixel_ypos < HUD_Y_TITLE + 11'd32)) begin
            hud_sel   = HUD_METRICS;
            hud_addr  = (pixel_ypos - HUD_Y_TITLE) * 11'd9 + ((pixel_xpos - R_MET_X) >> 4);
            hud_bit   = 4'd15 - low4(pixel_xpos - R_MET_X);
            hud_color = HUD_TEXT_COLOR;
        end else if ((pixel_xpos >= R_BIT_X) && (pixel_xpos < R_BIT_X + 11'd128) &&
                     (pixel_ypos >= HUD_Y_ROW1) && (pixel_ypos < HUD_Y_ROW1 + 11'd32)) begin
            hud_sel   = HUD_BITERR;
            hud_addr  = (pixel_ypos - HUD_Y_ROW1) * 11'd8 + ((pixel_xpos - R_BIT_X) >> 4);
            hud_bit   = 4'd15 - low4(pixel_xpos - R_BIT_X);
            hud_color = HUD_TEXT_COLOR;
        end else if ((pixel_xpos >= R_RXB_X) && (pixel_xpos < R_RXB_X + 11'd128) &&
                     (pixel_ypos >= HUD_Y_ROW2) && (pixel_ypos < HUD_Y_ROW2 + 11'd32)) begin
            hud_sel   = HUD_RXBITS;
            hud_addr  = (pixel_ypos - HUD_Y_ROW2) * 11'd8 + ((pixel_xpos - R_RXB_X) >> 4);
            hud_bit   = 4'd15 - low4(pixel_xpos - R_RXB_X);
            hud_color = HUD_TEXT_COLOR;
        end else if ((pixel_xpos >= R_WRD_X) && (pixel_xpos < R_WRD_X + 11'd128) &&
                     (pixel_ypos >= HUD_Y_ROW3) && (pixel_ypos < HUD_Y_ROW3 + 11'd32)) begin
            hud_sel   = HUD_WRDERR;
            hud_addr  = (pixel_ypos - HUD_Y_ROW3) * 11'd8 + ((pixel_xpos - R_WRD_X) >> 4);
            hud_bit   = 4'd15 - low4(pixel_xpos - R_WRD_X);
            hud_color = HUD_TEXT_COLOR;
        end else if ((pixel_xpos >= R_RXW_X) && (pixel_xpos < R_RXW_X + 11'd128) &&
                     (pixel_ypos >= HUD_Y_ROW4) && (pixel_ypos < HUD_Y_ROW4 + 11'd32)) begin
            hud_sel   = HUD_RXWRDS;
            hud_addr  = (pixel_ypos - HUD_Y_ROW4) * 11'd8 + ((pixel_xpos - R_RXW_X) >> 4);
            hud_bit   = 4'd15 - low4(pixel_xpos - R_RXW_X);
            hud_color = HUD_TEXT_COLOR;
        end else if ((pixel_xpos >= R_VAL_X) && (pixel_xpos < R_VAL_X + 11'd96)) begin
            // 右侧四行 6 位数字（统一走 NUM ROM）
            hud_sel   = HUD_NUM;
            hud_color = HUD_NUM_COLOR;
            hud_bit   = 4'd15 - low4(pixel_xpos - (R_VAL_X + (((pixel_xpos - R_VAL_X) >> 4) * 11'd16)));
            if ((pixel_ypos >= HUD_Y_ROW1) && (pixel_ypos < HUD_Y_ROW1 + 11'd32)) begin
                case ((pixel_xpos - R_VAL_X) >> 4)
                    0: hud_addr = {bit_err_d5, low5(pixel_ypos - HUD_Y_ROW1)};
                    1: hud_addr = {bit_err_d4, low5(pixel_ypos - HUD_Y_ROW1)};
                    2: hud_addr = {bit_err_d3, low5(pixel_ypos - HUD_Y_ROW1)};
                    3: hud_addr = {bit_err_d2, low5(pixel_ypos - HUD_Y_ROW1)};
                    4: hud_addr = {bit_err_d1, low5(pixel_ypos - HUD_Y_ROW1)};
                    default: hud_addr = {bit_err_d0, low5(pixel_ypos - HUD_Y_ROW1)};
                endcase
            end else if ((pixel_ypos >= HUD_Y_ROW2) && (pixel_ypos < HUD_Y_ROW2 + 11'd32)) begin
                case ((pixel_xpos - R_VAL_X) >> 4)
                    0: hud_addr = {rx_bits_d5, low5(pixel_ypos - HUD_Y_ROW2)};
                    1: hud_addr = {rx_bits_d4, low5(pixel_ypos - HUD_Y_ROW2)};
                    2: hud_addr = {rx_bits_d3, low5(pixel_ypos - HUD_Y_ROW2)};
                    3: hud_addr = {rx_bits_d2, low5(pixel_ypos - HUD_Y_ROW2)};
                    4: hud_addr = {rx_bits_d1, low5(pixel_ypos - HUD_Y_ROW2)};
                    default: hud_addr = {rx_bits_d0, low5(pixel_ypos - HUD_Y_ROW2)};
                endcase
            end else if ((pixel_ypos >= HUD_Y_ROW3) && (pixel_ypos < HUD_Y_ROW3 + 11'd32)) begin
                case ((pixel_xpos - R_VAL_X) >> 4)
                    0: hud_addr = {wrd_err_d5, low5(pixel_ypos - HUD_Y_ROW3)};
                    1: hud_addr = {wrd_err_d4, low5(pixel_ypos - HUD_Y_ROW3)};
                    2: hud_addr = {wrd_err_d3, low5(pixel_ypos - HUD_Y_ROW3)};
                    3: hud_addr = {wrd_err_d2, low5(pixel_ypos - HUD_Y_ROW3)};
                    4: hud_addr = {wrd_err_d1, low5(pixel_ypos - HUD_Y_ROW3)};
                    default: hud_addr = {wrd_err_d0, low5(pixel_ypos - HUD_Y_ROW3)};
                endcase
            end else if ((pixel_ypos >= HUD_Y_ROW4) && (pixel_ypos < HUD_Y_ROW4 + 11'd32)) begin
                case ((pixel_xpos - R_VAL_X) >> 4)
                    0: hud_addr = {rx_wrds_d5, low5(pixel_ypos - HUD_Y_ROW4)};
                    1: hud_addr = {rx_wrds_d4, low5(pixel_ypos - HUD_Y_ROW4)};
                    2: hud_addr = {rx_wrds_d3, low5(pixel_ypos - HUD_Y_ROW4)};
                    3: hud_addr = {rx_wrds_d2, low5(pixel_ypos - HUD_Y_ROW4)};
                    4: hud_addr = {rx_wrds_d1, low5(pixel_ypos - HUD_Y_ROW4)};
                    default: hud_addr = {rx_wrds_d0, low5(pixel_ypos - HUD_Y_ROW4)};
                endcase
            end else begin
                hud_sel = HUD_NONE;
            end
        end
    end
end

always @(posedge lcd_pclk or negedge rst_n) begin
    if (!rst_n) begin
        hud_sel_q       <= HUD_NONE;
        hud_bit_q       <= 4'd0;
        hud_color_q     <= BACK_COLOR;
        hud_in_main_q   <= 1'b0;
        init_done_sync_q<= 1'b0;
        hud_word_q      <= 16'd0;
    end else begin
        hud_sel_q        <= hud_sel;
        hud_bit_q        <= hud_bit;
        hud_color_q      <= hud_color;
        hud_in_main_q    <= hud_in_main;
        init_done_sync_q <= init_done_sync;

        case (hud_sel)
            HUD_5G:      hud_word_q <= font_5g_title[hud_addr];
            HUD_SYS:     hud_word_q <= font_system_title[hud_addr];
            HUD_LDPC:    hud_word_q <= font_ldpc[hud_addr];
            HUD_EBN0:    hud_word_q <= font_ebn0[hud_addr];
            HUD_ITER:    hud_word_q <= font_iter[hud_addr];
            HUD_METRICS: hud_word_q <= font_metrics[hud_addr];
            HUD_BITERR:  hud_word_q <= font_bit_err[hud_addr];
            HUD_RXBITS:  hud_word_q <= font_rx_bits[hud_addr];
            HUD_WRDERR:  hud_word_q <= font_wrd_err[hud_addr];
            HUD_RXWRDS:  hud_word_q <= font_rx_wrds[hud_addr];
            HUD_ON:      hud_word_q <= font_on[hud_addr];
            HUD_OFF:     hud_word_q <= font_off[hud_addr];
            HUD_NUM:     hud_word_q <= font_num[hud_addr];
            default:     hud_word_q <= 16'd0;
        endcase
    end
end

always @(posedge lcd_pclk or negedge rst_n) begin
    if (!rst_n)
        pixel_data <= BACK_COLOR;
    else if (hud_in_main_q)
        pixel_data <= init_done_sync_q ? ram_data_out : BACK_COLOR;
    else if ((hud_sel_q != HUD_NONE) && hud_word_q[hud_bit_q])
        pixel_data <= hud_color_q;
    else
        pixel_data <= BACK_COLOR;
end

//----------------------------------------------------------------//
// 显示逻辑 (2x 放大模式)
//----------------------------------------------------------------//

// 恢复预读取坐标逻辑
wire [10:0] lookahead_x = pixel_xpos + 2'd2;
wire [10:0] rel_x = (lookahead_x >= PIC_X_START) ? (lookahead_x - PIC_X_START) : 11'd0;
wire [10:0] rel_y = (pixel_ypos >= PIC_Y_START) ? (pixel_ypos - PIC_Y_START) : 11'd0;

// 2x 放大：每个源像素映射到 2x2 显示像素
wire [10:0] src_x = rel_x >> 1;
wire [10:0] src_y = rel_y >> 1;

always @(posedge lcd_pclk or negedge rst_n) begin
    if (!rst_n)
        ram_addr <= 15'd0;
    else if ((pixel_ypos >= PIC_Y_START) && (pixel_ypos < PIC_Y_START + PIC_HEIGHT) &&
             (pixel_xpos >= PIC_X_START - 2'd2) && (pixel_xpos < PIC_X_START + PIC_WIDTH - 2'd2)) begin
        // 地址 = src_y * 160 + src_x
        ram_addr <= (src_y * 15'd160) + src_x;
    end else
        ram_addr <= 15'd0;
end

// ROM 地址 MUX：初始化时由 copy_rd_addr 控制，完成后固定为 0 (或者不关心)
wire [14:0] rom_addr_mux = (init_done) ? 15'd0 : copy_rd_addr;

// // RAM 地址 MUX：初始化时由 copy engine 控制，完成后由 ram_addr (显示扫描) 控制
// wire [14:0] ram_addr_mux = (init_done) ? ram_addr : copy_ram_addr;

// // RAM 写使能 MUX
// wire        ram_we_mux   = (init_done) ? 1'b0 : copy_ram_we;

// // RAM 写数据 MUX
// wire [23:0] ram_din_mux  = copy_ram_din; 

//ROM：存储原始图片 (只读)
blk_mem_gen_0  u_rom_source (
  .clka  (clk_100Mhz),    // input wire clka
  .ena   (1'b1),        // input wire ena
  .addra (rom_addr_mux),// input wire [14 : 0] addra
  .douta (rom_data_out) // output wire [23 : 0] douta
);

//RAM：存储处理后的图片 (读写)
// BRAM  u_ram_dest (
//   .clka  (clk_100Mhz),    // input wire clka
//   .ena   (1'b1),        // input wire ena
//   .wea   (ram_we_mux),  // input wire [0 : 0] wea
//   .addra (ram_addr_mux),// input wire [14 : 0] addra
//   .dina  (ram_din_mux), // input wire [23 : 0] dina
//   .douta (ram_data_out) // output wire [23 : 0] douta
// );
BRAM u_ram_dest (
  .clka(clk_100Mhz),    // input wire clka
  .ena(1'b1),      // input wire ena
  .wea(copy_ram_we),      // input wire [0 : 0] wea
  .addra(copy_ram_addr),  // input wire [14 : 0] addra
  .dina(copy_ram_din),    // input wire [23 : 0] dina
  .clkb(lcd_pclk),    // input wire clkb
  .enb(1'b1),      // input wire enb
  .addrb(ram_addr),  // input wire [14 : 0] addrb
  .doutb(ram_data_out)  // output wire [23 : 0] doutb
);
endmodule