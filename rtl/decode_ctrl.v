`timescale 1ns / 1ps

module decode_ctrl #(
    parameter Z_SIZE = 24,
    parameter MAX_ITER = 10,       // 默认�?10 次迭�?
    parameter EARLY_STOP_EN = 1,
    parameter DEBUG_SKIP_ITER = 0,
    parameter DEBUG_BYPASS_UPDATE = 0
)(
    input             clk,
    input             rst_n,
    input             din_valid,      // 外部输入有效信号
    input      [23:0] hd_word_in,
    
    output reg [15:0] layer_idx,
    output reg [7:0]  shift_val,      // 输出�?Update Engine 用的移位�?
    
    // LLR RAM 控制
    output reg [15:0] llr_addr_rd,
    output reg [15:0] llr_addr_wr,
    output reg        llr_we,
    output reg        llr_rd_en,
    
    // C2V RAM 控制
    output reg [15:0] c2v_addr_rd,
    output reg [15:0] c2v_addr_wr,
    output reg        c2v_we,
    output reg        c2v_rd_en,
    
    // Update Engine 控制
    output reg        update_en,
    output reg        phase_accum,
    output reg        row_start,
    output reg [3:0]  edge_idx,       // 当前层正在处理第几个非零�?
    output reg        c2v_init,
    
    // 输出判决控制
    output reg        dout_valid,
    output reg        dout_head,
    
    // 兼容原有顶层接口
    output reg        rd_capture
);

    // =========================================================
    // 状态机定义
    // =========================================================
    localparam S_IDLE       = 4'd0;
    localparam S_LOAD       = 4'd1;
    localparam S_INIT_C2V   = 4'd2;
    localparam S_P1_ADDR    = 4'd3;
    localparam S_P1_WAIT    = 4'd4;
    localparam S_P1_DATA    = 4'd5;
    localparam S_P2_REQ     = 4'd6;
    localparam S_P2_WAIT    = 4'd7;
    localparam S_P2_WRITE   = 4'd8;
    localparam S_OUT_ADDR   = 4'd9;
    localparam S_OUT_DATA   = 4'd10;
    localparam S_ES_ADDR    = 4'd11;
    localparam S_ES_WAIT    = 4'd12;
    localparam S_ES_DATA    = 4'd13;
    localparam S_ES_SYN_EDGE = 4'd14;
    localparam S_ES_SYN_NEXT = 4'd15;

    reg [3:0]  state;
    reg [4:0]  iter_cnt;
    reg [15:0] c2v_base_addr; // 记录当前 Layer �?C2V RAM 中的起始地址
    reg [7:0]  c2v_init_cnt;
    reg [5:0]  out_cnt;
    reg [5:0]  es_cnt;
    reg [15:0] syn_layer;
    reg [4:0]  syn_j;
    reg [3:0]  syn_edge;
    reg        syn_parity_plus;
    reg        syn_parity_minus;
    reg        syn_nz_found_plus;
    reg        syn_nz_found_minus;
    reg [23:0] hd_curr [0:51];

    // 参数
    localparam NUM_LAYERS = 42; 
    localparam TOTAL_VNS  = 52; 
    localparam C2V_DEPTH  = 197; 

    // =========================================================
    // ROM 查表逻辑 (完全保留你原来的 MATLAB 生成代码)
    // =========================================================
    reg [4:0] row_degree;
    reg [7:0] rom_col_idx_0, rom_col_idx_1, rom_col_idx_2, rom_col_idx_3, rom_col_idx_4;
    reg [7:0] rom_col_idx_5, rom_col_idx_6, rom_col_idx_7, rom_col_idx_8, rom_col_idx_9;
    reg [7:0] rom_shift_0, rom_shift_1, rom_shift_2, rom_shift_3, rom_shift_4;
    reg [7:0] rom_shift_5, rom_shift_6, rom_shift_7, rom_shift_8, rom_shift_9;
    wire in_syn_eval;
    wire [15:0] active_layer;
    wire [3:0]  active_edge;

    assign in_syn_eval = (state == S_ES_SYN_EDGE) || (state == S_ES_SYN_NEXT);
    assign active_layer = in_syn_eval ? syn_layer : layer_idx;
    assign active_edge = in_syn_eval ? syn_edge : edge_idx;

    always @(*) begin
        row_degree = 0;
        rom_col_idx_0 = 0; rom_shift_0 = 0;
        rom_col_idx_1 = 0; rom_shift_1 = 0;
        rom_col_idx_2 = 0; rom_shift_2 = 0;
        rom_col_idx_3 = 0; rom_shift_3 = 0;
        rom_col_idx_4 = 0; rom_shift_4 = 0;
        rom_col_idx_5 = 0; rom_shift_5 = 0;
        rom_col_idx_6 = 0; rom_shift_6 = 0;
        rom_col_idx_7 = 0; rom_shift_7 = 0;
        rom_col_idx_8 = 0; rom_shift_8 = 0;
        rom_col_idx_9 = 0; rom_shift_9 = 0;

        case(active_layer)
            16'd0: begin 
                row_degree = 5'd8;
                rom_col_idx_0 = 8'd0; rom_shift_0 = 8'd6;
                rom_col_idx_1 = 8'd1; rom_shift_1 = 8'd1;
                rom_col_idx_2 = 8'd2; rom_shift_2 = 8'd22;
                rom_col_idx_3 = 8'd3; rom_shift_3 = 8'd18;
                rom_col_idx_4 = 8'd6; rom_shift_4 = 8'd23;
                rom_col_idx_5 = 8'd9; rom_shift_5 = 8'd4;
                rom_col_idx_6 = 8'd10; rom_shift_6 = 8'd0;
                rom_col_idx_7 = 8'd11; rom_shift_7 = 8'd0;
            end
            16'd1: begin 
                row_degree = 5'd10;
                rom_col_idx_0 = 8'd0; rom_shift_0 = 8'd3;
                rom_col_idx_1 = 8'd3; rom_shift_1 = 8'd12;
                rom_col_idx_2 = 8'd4; rom_shift_2 = 8'd0;
                rom_col_idx_3 = 8'd5; rom_shift_3 = 8'd20;
                rom_col_idx_4 = 8'd6; rom_shift_4 = 8'd7;
                rom_col_idx_5 = 8'd7; rom_shift_5 = 8'd19;
                rom_col_idx_6 = 8'd8; rom_shift_6 = 8'd17;
                rom_col_idx_7 = 8'd9; rom_shift_7 = 8'd3;
                rom_col_idx_8 = 8'd11; rom_shift_8 = 8'd0;
                rom_col_idx_9 = 8'd12; rom_shift_9 = 8'd0;
            end
            16'd2: begin 
                row_degree = 5'd8;
                rom_col_idx_0 = 8'd0; rom_shift_0 = 8'd1;
                rom_col_idx_1 = 8'd1; rom_shift_1 = 8'd18;
                rom_col_idx_2 = 8'd3; rom_shift_2 = 8'd21;
                rom_col_idx_3 = 8'd4; rom_shift_3 = 8'd14;
                rom_col_idx_4 = 8'd8; rom_shift_4 = 8'd18;
                rom_col_idx_5 = 8'd10; rom_shift_5 = 8'd1;
                rom_col_idx_6 = 8'd12; rom_shift_6 = 8'd0;
                rom_col_idx_7 = 8'd13; rom_shift_7 = 8'd0;
            end
            16'd3: begin 
                row_degree = 5'd10;
                rom_col_idx_0 = 8'd1; rom_shift_0 = 8'd16;
                rom_col_idx_1 = 8'd2; rom_shift_1 = 8'd7;
                rom_col_idx_2 = 8'd4; rom_shift_2 = 8'd17;
                rom_col_idx_3 = 8'd5; rom_shift_3 = 8'd0;
                rom_col_idx_4 = 8'd6; rom_shift_4 = 8'd3;
                rom_col_idx_5 = 8'd7; rom_shift_5 = 8'd22;
                rom_col_idx_6 = 8'd8; rom_shift_6 = 8'd4;
                rom_col_idx_7 = 8'd9; rom_shift_7 = 8'd18;
                rom_col_idx_8 = 8'd10; rom_shift_8 = 8'd0;
                rom_col_idx_9 = 8'd13; rom_shift_9 = 8'd0;
            end
            16'd4: begin 
                row_degree = 5'd4;
                rom_col_idx_0 = 8'd0; rom_shift_0 = 8'd0;
                rom_col_idx_1 = 8'd1; rom_shift_1 = 8'd2;
                rom_col_idx_2 = 8'd11; rom_shift_2 = 8'd5;
                rom_col_idx_3 = 8'd14; rom_shift_3 = 8'd0;
            end
            16'd5: begin 
                row_degree = 5'd6;
                rom_col_idx_0 = 8'd0; rom_shift_0 = 8'd10;
                rom_col_idx_1 = 8'd1; rom_shift_1 = 8'd20;
                rom_col_idx_2 = 8'd5; rom_shift_2 = 8'd1;
                rom_col_idx_3 = 8'd7; rom_shift_3 = 8'd8;
                rom_col_idx_4 = 8'd11; rom_shift_4 = 8'd0;
                rom_col_idx_5 = 8'd15; rom_shift_5 = 8'd0;
            end
            16'd6: begin 
                row_degree = 5'd6;
                rom_col_idx_0 = 8'd0; rom_shift_0 = 8'd9;
                rom_col_idx_1 = 8'd5; rom_shift_1 = 8'd20;
                rom_col_idx_2 = 8'd7; rom_shift_2 = 8'd4;
                rom_col_idx_3 = 8'd9; rom_shift_3 = 8'd1;
                rom_col_idx_4 = 8'd11; rom_shift_4 = 8'd16;
                rom_col_idx_5 = 8'd16; rom_shift_5 = 8'd0;
            end
            16'd7: begin 
                row_degree = 5'd6;
                rom_col_idx_0 = 8'd1; rom_shift_0 = 8'd8;
                rom_col_idx_1 = 8'd5; rom_shift_1 = 8'd18;
                rom_col_idx_2 = 8'd7; rom_shift_2 = 8'd16;
                rom_col_idx_3 = 8'd11; rom_shift_3 = 8'd6;
                rom_col_idx_4 = 8'd13; rom_shift_4 = 8'd23;
                rom_col_idx_5 = 8'd17; rom_shift_5 = 8'd0;
            end
            16'd8: begin 
                row_degree = 5'd4;
                rom_col_idx_0 = 8'd0; rom_shift_0 = 8'd22;
                rom_col_idx_1 = 8'd1; rom_shift_1 = 8'd22;
                rom_col_idx_2 = 8'd12; rom_shift_2 = 8'd8;
                rom_col_idx_3 = 8'd18; rom_shift_3 = 8'd0;
            end
            16'd9: begin 
                row_degree = 5'd5;
                rom_col_idx_0 = 8'd1; rom_shift_0 = 8'd4;
                rom_col_idx_1 = 8'd8; rom_shift_1 = 8'd12;
                rom_col_idx_2 = 8'd10; rom_shift_2 = 8'd17;
                rom_col_idx_3 = 8'd11; rom_shift_3 = 8'd10;
                rom_col_idx_4 = 8'd19; rom_shift_4 = 8'd0;
            end
            16'd10: begin 
                row_degree = 5'd5;
                rom_col_idx_0 = 8'd0; rom_shift_0 = 8'd11;
                rom_col_idx_1 = 8'd1; rom_shift_1 = 8'd8;
                rom_col_idx_2 = 8'd6; rom_shift_2 = 8'd22;
                rom_col_idx_3 = 8'd7; rom_shift_3 = 8'd4;
                rom_col_idx_4 = 8'd20; rom_shift_4 = 8'd0;
            end
            16'd11: begin 
                row_degree = 5'd5;
                rom_col_idx_0 = 8'd0; rom_shift_0 = 8'd8;
                rom_col_idx_1 = 8'd7; rom_shift_1 = 8'd20;
                rom_col_idx_2 = 8'd9; rom_shift_2 = 8'd6;
                rom_col_idx_3 = 8'd13; rom_shift_3 = 8'd10;
                rom_col_idx_4 = 8'd21; rom_shift_4 = 8'd0;
            end
            16'd12: begin 
                row_degree = 5'd4;
                rom_col_idx_0 = 8'd1; rom_shift_0 = 8'd15;
                rom_col_idx_1 = 8'd3; rom_shift_1 = 8'd21;
                rom_col_idx_2 = 8'd11; rom_shift_2 = 8'd11;
                rom_col_idx_3 = 8'd22; rom_shift_3 = 8'd0;
            end
            16'd13: begin 
                row_degree = 5'd5;
                rom_col_idx_0 = 8'd0; rom_shift_0 = 8'd1;
                rom_col_idx_1 = 8'd1; rom_shift_1 = 8'd5;
                rom_col_idx_2 = 8'd8; rom_shift_2 = 8'd11;
                rom_col_idx_3 = 8'd13; rom_shift_3 = 8'd22;
                rom_col_idx_4 = 8'd23; rom_shift_4 = 8'd0;
            end
            16'd14: begin 
                row_degree = 5'd5;
                rom_col_idx_0 = 8'd1; rom_shift_0 = 8'd19;
                rom_col_idx_1 = 8'd6; rom_shift_1 = 8'd22;
                rom_col_idx_2 = 8'd11; rom_shift_2 = 8'd21;
                rom_col_idx_3 = 8'd13; rom_shift_3 = 8'd19;
                rom_col_idx_4 = 8'd24; rom_shift_4 = 8'd0;
            end
            16'd15: begin 
                row_degree = 5'd4;
                rom_col_idx_0 = 8'd0; rom_shift_0 = 8'd20;
                rom_col_idx_1 = 8'd10; rom_shift_1 = 8'd15;
                rom_col_idx_2 = 8'd11; rom_shift_2 = 8'd9;
                rom_col_idx_3 = 8'd25; rom_shift_3 = 8'd0;
            end
            16'd16: begin 
                row_degree = 5'd5;
                rom_col_idx_0 = 8'd1; rom_shift_0 = 8'd15;
                rom_col_idx_1 = 8'd9; rom_shift_1 = 8'd9;
                rom_col_idx_2 = 8'd11; rom_shift_2 = 8'd15;
                rom_col_idx_3 = 8'd12; rom_shift_3 = 8'd16;
                rom_col_idx_4 = 8'd26; rom_shift_4 = 8'd0;
            end
            16'd17: begin 
                row_degree = 5'd5;
                rom_col_idx_0 = 8'd1; rom_shift_0 = 8'd14;
                rom_col_idx_1 = 8'd5; rom_shift_1 = 8'd23;
                rom_col_idx_2 = 8'd11; rom_shift_2 = 8'd9;
                rom_col_idx_3 = 8'd12; rom_shift_3 = 8'd6;
                rom_col_idx_4 = 8'd27; rom_shift_4 = 8'd0;
            end
            16'd18: begin 
                row_degree = 5'd4;
                rom_col_idx_0 = 8'd0; rom_shift_0 = 8'd18;
                rom_col_idx_1 = 8'd6; rom_shift_1 = 8'd6;
                rom_col_idx_2 = 8'd7; rom_shift_2 = 8'd22;
                rom_col_idx_3 = 8'd28; rom_shift_3 = 8'd0;
            end
            16'd19: begin 
                row_degree = 5'd4;
                rom_col_idx_0 = 8'd0; rom_shift_0 = 8'd10;
                rom_col_idx_1 = 8'd1; rom_shift_1 = 8'd18;
                rom_col_idx_2 = 8'd10; rom_shift_2 = 8'd12;
                rom_col_idx_3 = 8'd29; rom_shift_3 = 8'd0;
            end
            16'd20: begin 
                row_degree = 5'd4;
                rom_col_idx_0 = 8'd1; rom_shift_0 = 8'd4;
                rom_col_idx_1 = 8'd4; rom_shift_1 = 8'd13;
                rom_col_idx_2 = 8'd11; rom_shift_2 = 8'd9;
                rom_col_idx_3 = 8'd30; rom_shift_3 = 8'd0;
            end
            16'd21: begin 
                row_degree = 5'd4;
                rom_col_idx_0 = 8'd0; rom_shift_0 = 8'd13;
                rom_col_idx_1 = 8'd8; rom_shift_1 = 8'd7;
                rom_col_idx_2 = 8'd13; rom_shift_2 = 8'd19;
                rom_col_idx_3 = 8'd31; rom_shift_3 = 8'd0;
            end
            16'd22: begin 
                row_degree = 5'd3;
                rom_col_idx_0 = 8'd1; rom_shift_0 = 8'd20;
                rom_col_idx_1 = 8'd2; rom_shift_1 = 8'd4;
                rom_col_idx_2 = 8'd32; rom_shift_2 = 8'd0;
            end
            16'd23: begin 
                row_degree = 5'd4;
                rom_col_idx_0 = 8'd0; rom_shift_0 = 8'd10;
                rom_col_idx_1 = 8'd3; rom_shift_1 = 8'd14;
                rom_col_idx_2 = 8'd5; rom_shift_2 = 8'd23;
                rom_col_idx_3 = 8'd33; rom_shift_3 = 8'd0;
            end
            16'd24: begin 
                row_degree = 5'd4;
                rom_col_idx_0 = 8'd1; rom_shift_0 = 8'd14;
                rom_col_idx_1 = 8'd2; rom_shift_1 = 8'd9;
                rom_col_idx_2 = 8'd9; rom_shift_2 = 8'd16;
                rom_col_idx_3 = 8'd34; rom_shift_3 = 8'd0;
            end
            16'd25: begin 
                row_degree = 5'd3;
                rom_col_idx_0 = 8'd0; rom_shift_0 = 8'd21;
                rom_col_idx_1 = 8'd5; rom_shift_1 = 8'd21;
                rom_col_idx_2 = 8'd35; rom_shift_2 = 8'd0;
            end
            16'd26: begin 
                row_degree = 5'd5;
                rom_col_idx_0 = 8'd2; rom_shift_0 = 8'd19;
                rom_col_idx_1 = 8'd7; rom_shift_1 = 8'd17;
                rom_col_idx_2 = 8'd12; rom_shift_2 = 8'd7;
                rom_col_idx_3 = 8'd13; rom_shift_3 = 8'd13;
                rom_col_idx_4 = 8'd36; rom_shift_4 = 8'd0;
            end
            16'd27: begin 
                row_degree = 5'd3;
                rom_col_idx_0 = 8'd0; rom_shift_0 = 8'd7;
                rom_col_idx_1 = 8'd6; rom_shift_1 = 8'd2;
                rom_col_idx_2 = 8'd37; rom_shift_2 = 8'd0;
            end
            16'd28: begin 
                row_degree = 5'd4;
                rom_col_idx_0 = 8'd1; rom_shift_0 = 8'd22;
                rom_col_idx_1 = 8'd2; rom_shift_1 = 8'd15;
                rom_col_idx_2 = 8'd5; rom_shift_2 = 8'd0;
                rom_col_idx_3 = 8'd38; rom_shift_3 = 8'd0;
            end
            16'd29: begin 
                row_degree = 5'd3;
                rom_col_idx_0 = 8'd0; rom_shift_0 = 8'd14;
                rom_col_idx_1 = 8'd4; rom_shift_1 = 8'd17;
                rom_col_idx_2 = 8'd39; rom_shift_2 = 8'd0;
            end
            16'd30: begin 
                row_degree = 5'd5;
                rom_col_idx_0 = 8'd2; rom_shift_0 = 8'd0;
                rom_col_idx_1 = 8'd5; rom_shift_1 = 8'd10;
                rom_col_idx_2 = 8'd7; rom_shift_2 = 8'd4;
                rom_col_idx_3 = 8'd9; rom_shift_3 = 8'd8;
                rom_col_idx_4 = 8'd40; rom_shift_4 = 8'd0;
            end
            16'd31: begin 
                row_degree = 5'd3;
                rom_col_idx_0 = 8'd1; rom_shift_0 = 8'd3;
                rom_col_idx_1 = 8'd13; rom_shift_1 = 8'd2;
                rom_col_idx_2 = 8'd41; rom_shift_2 = 8'd0;
            end
            16'd32: begin 
                row_degree = 5'd4;
                rom_col_idx_0 = 8'd0; rom_shift_0 = 8'd12;
                rom_col_idx_1 = 8'd5; rom_shift_1 = 8'd8;
                rom_col_idx_2 = 8'd12; rom_shift_2 = 8'd17;
                rom_col_idx_3 = 8'd42; rom_shift_3 = 8'd0;
            end
            16'd33: begin 
                row_degree = 5'd4;
                rom_col_idx_0 = 8'd2; rom_shift_0 = 8'd21;
                rom_col_idx_1 = 8'd7; rom_shift_1 = 8'd11;
                rom_col_idx_2 = 8'd10; rom_shift_2 = 8'd4;
                rom_col_idx_3 = 8'd43; rom_shift_3 = 8'd0;
            end
            16'd34: begin 
                row_degree = 5'd4;
                rom_col_idx_0 = 8'd0; rom_shift_0 = 8'd5;
                rom_col_idx_1 = 8'd12; rom_shift_1 = 8'd9;
                rom_col_idx_2 = 8'd13; rom_shift_2 = 8'd12;
                rom_col_idx_3 = 8'd44; rom_shift_3 = 8'd0;
            end
            16'd35: begin 
                row_degree = 5'd4;
                rom_col_idx_0 = 8'd1; rom_shift_0 = 8'd5;
                rom_col_idx_1 = 8'd5; rom_shift_1 = 8'd16;
                rom_col_idx_2 = 8'd11; rom_shift_2 = 8'd18;
                rom_col_idx_3 = 8'd45; rom_shift_3 = 8'd0;
            end
            16'd36: begin 
                row_degree = 5'd4;
                rom_col_idx_0 = 8'd0; rom_shift_0 = 8'd1;
                rom_col_idx_1 = 8'd2; rom_shift_1 = 8'd7;
                rom_col_idx_2 = 8'd7; rom_shift_2 = 8'd2;
                rom_col_idx_3 = 8'd46; rom_shift_3 = 8'd0;
            end
            16'd37: begin 
                row_degree = 5'd3;
                rom_col_idx_0 = 8'd10; rom_shift_0 = 8'd13;
                rom_col_idx_1 = 8'd13; rom_shift_1 = 8'd7;
                rom_col_idx_2 = 8'd47; rom_shift_2 = 8'd0;
            end
            16'd38: begin 
                row_degree = 5'd4;
                rom_col_idx_0 = 8'd1; rom_shift_0 = 8'd12;
                rom_col_idx_1 = 8'd5; rom_shift_1 = 8'd7;
                rom_col_idx_2 = 8'd11; rom_shift_2 = 8'd22;
                rom_col_idx_3 = 8'd48; rom_shift_3 = 8'd0;
            end
            16'd39: begin 
                row_degree = 5'd4;
                rom_col_idx_0 = 8'd0; rom_shift_0 = 8'd21;
                rom_col_idx_1 = 8'd7; rom_shift_1 = 8'd12;
                rom_col_idx_2 = 8'd12; rom_shift_2 = 8'd9;
                rom_col_idx_3 = 8'd49; rom_shift_3 = 8'd0;
            end
            16'd40: begin 
                row_degree = 5'd4;
                rom_col_idx_0 = 8'd2; rom_shift_0 = 8'd7;
                rom_col_idx_1 = 8'd10; rom_shift_1 = 8'd11;
                rom_col_idx_2 = 8'd13; rom_shift_2 = 8'd19;
                rom_col_idx_3 = 8'd50; rom_shift_3 = 8'd0;
            end
            16'd41: begin 
                row_degree = 5'd4;
                rom_col_idx_0 = 8'd1; rom_shift_0 = 8'd3;
                rom_col_idx_1 = 8'd5; rom_shift_1 = 8'd7;
                rom_col_idx_2 = 8'd11; rom_shift_2 = 8'd12;
                rom_col_idx_3 = 8'd51; rom_shift_3 = 8'd0;
            end
            default: begin row_degree = 0; end
        endcase
    end

    // 组合逻辑提取当前 edge 对应的列地址和移位�?
    reg [7:0] cur_col;
    reg [7:0] cur_shift;
    always @(*) begin
        case(active_edge)
            0: begin cur_col = rom_col_idx_0; cur_shift = rom_shift_0; end
            1: begin cur_col = rom_col_idx_1; cur_shift = rom_shift_1; end
            2: begin cur_col = rom_col_idx_2; cur_shift = rom_shift_2; end
            3: begin cur_col = rom_col_idx_3; cur_shift = rom_shift_3; end
            4: begin cur_col = rom_col_idx_4; cur_shift = rom_shift_4; end
            5: begin cur_col = rom_col_idx_5; cur_shift = rom_shift_5; end
            6: begin cur_col = rom_col_idx_6; cur_shift = rom_shift_6; end
            7: begin cur_col = rom_col_idx_7; cur_shift = rom_shift_7; end
            8: begin cur_col = rom_col_idx_8; cur_shift = rom_shift_8; end
            9: begin cur_col = rom_col_idx_9; cur_shift = rom_shift_9; end
            default: begin cur_col = 0; cur_shift = 0; end
        endcase
    end

    // =========================================================
    // 显式多周期主状态机 (彻底解决同步读RAM错位问题)
    // =========================================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state <= S_IDLE;
            layer_idx <= 0;
            iter_cnt <= 0;
            edge_idx <= 0;
            c2v_base_addr <= 0;
            c2v_init_cnt <= 0;
            out_cnt <= 0;
            es_cnt <= 0;
            syn_layer <= 0;
            syn_j <= 0;
            syn_edge <= 0;
            syn_parity_plus <= 0;
            syn_parity_minus <= 0;
            syn_nz_found_plus <= 0;
            syn_nz_found_minus <= 0;
            
            llr_we <= 0; llr_rd_en <= 0;
            c2v_we <= 0; c2v_rd_en <= 0;
            update_en <= 0; phase_accum <= 0;
            row_start <= 0; c2v_init <= 0;
            dout_valid <= 0; dout_head <= 0;
            rd_capture <= 0; 
            
            llr_addr_rd <= 0; llr_addr_wr <= 0;
            c2v_addr_rd <= 0; c2v_addr_wr <= 0;
            shift_val <= 0;
        end else begin
            // 【关键保护】默认在每拍的起始清除脉冲控制信号，防止误触�?
            llr_we <= 0;
            llr_rd_en <= 0;
            c2v_we <= 0;
            c2v_rd_en <= 0;
            update_en <= 0;
            c2v_init <= 0;
            dout_valid <= 0;
            dout_head <= 0;
            rd_capture <= 0;
            
            case (state)
                S_IDLE: begin
                    if (din_valid) begin
                        state <= S_LOAD;
                    end
                end
                
                S_LOAD: begin
                    // 等待外部把所有初始 LLR 灌入 LLR_processor
                    if (!din_valid) begin
                        state <= S_INIT_C2V;
                        c2v_init_cnt <= 0;
                    end
                end

                S_INIT_C2V: begin
                    // 迭代开始前，将 C2V 历史记录清零
                    c2v_we <= 1;
                    c2v_addr_wr <= c2v_init_cnt;
                    c2v_init <= 1;

                    if (c2v_init_cnt == C2V_DEPTH - 1) begin
                        state <= S_P1_ADDR;
                        layer_idx <= 0;
                        edge_idx <= 0;
                        c2v_base_addr <= 0;
                        iter_cnt <= 0;
                    end else begin
                        c2v_init_cnt <= c2v_init_cnt + 1;
                    end
                end
                
                // ===============================================
                // Phase 1: 读取数据，求最小�?(3个时钟周�?
                // ===============================================
                S_P1_ADDR: begin
                    // 节拍1：给 BRAM 发送读地址
                    llr_rd_en <= 1;
                    c2v_rd_en <= 1;
                    llr_addr_rd <= cur_col;
                    c2v_addr_rd <= c2v_base_addr + edge_idx;
                    
                    state <= S_P1_WAIT;
                end
                
                S_P1_WAIT: begin
                    // 节拍2：同步读 BRAM 数据正在路上，准备锁存到寄存�?
                    rd_capture <= 1; 
                    
                    // 为下一个节拍的 update_engine 提前准备好配置参�?
                    update_en <= 1;
                    phase_accum <= 1;
                    row_start <= (edge_idx == 0);
                    shift_val <= cur_shift;
                    
                    state <= S_P1_DATA;
                end
                
                S_P1_DATA: begin
                    // 节拍3：锁存器数据已稳，update_en 本拍正好�?1，数据顺利被吞入计算�?
                    if (edge_idx == row_degree - 1) begin
                        // 这一行所有数据收集完毕，去找最小�?
                        edge_idx <= 0;
                        state <= S_P2_REQ;
                    end else begin
                        // 继续收集这一行的下一个数�?
                        edge_idx <= edge_idx + 1;
                        state <= S_P1_ADDR;
                    end
                end
                
                // ===============================================
                // Phase 2: 分配结果并写�?(3个时钟周�?
                // ===============================================
                S_P2_REQ: begin
                    // 节拍1：请�?update_engine 进行下半场的计算
                    update_en <= 1;
                    phase_accum <= 0;
                    shift_val <= cur_shift;
                    state <= S_P2_WAIT;
                end
                
                S_P2_WAIT: begin
                    // 节拍2：update_engine 内部进行组合逻辑结算，并在本拍末尾刷新寄存器
                    state <= S_P2_WRITE;
                end
                
                S_P2_WRITE: begin
                    // 节拍3：新数据稳稳地停留在 update_engine 输出端，直接写回 RAM
                    llr_we <= 1;
                    c2v_we <= 1;
                    llr_addr_wr <= cur_col;
                    c2v_addr_wr <= c2v_base_addr + edge_idx;
                    
                    if (edge_idx == row_degree - 1) begin
                        // 这一�?(Layer) 处理�?
                        edge_idx <= 0;
                        if (layer_idx == NUM_LAYERS - 1) begin
                            // 所�?42 层都处理完了，检查迭代次�?
                            layer_idx <= 0;
                            c2v_base_addr <= 0;
                            if (iter_cnt == MAX_ITER - 1) begin
                                state <= S_OUT_ADDR;
                                out_cnt <= 0;
                            end else if (EARLY_STOP_EN) begin
                                state <= S_ES_ADDR;
                                es_cnt <= 0;
                            end else begin
                                iter_cnt <= iter_cnt + 1;
                                state <= S_P1_ADDR;
                            end
                        end else begin
                            // 换下一层继续处�?
                            layer_idx <= layer_idx + 1;
                            c2v_base_addr <= c2v_base_addr + row_degree;
                            state <= S_P1_ADDR;
                        end
                    end else begin
                        edge_idx <= edge_idx + 1;
                        state <= S_P2_REQ;
                    end
                end

                // ===============================================
                // Early-stop: 每轮结束读取硬判决并做 syndrome 检查
                // 判据：若 plus/minus 任一方向 syndrome 全 0，则提前通过
                // ===============================================
                S_ES_ADDR: begin
                    llr_rd_en <= 1;
                    llr_addr_rd <= es_cnt;
                    state <= S_ES_WAIT;
                end

                S_ES_WAIT: begin
                    // 同步 BRAM 读延迟等待一拍，下一拍 hd_word_in 有效
                    state <= S_ES_DATA;
                end

                S_ES_DATA: begin
                    hd_curr[es_cnt] <= hd_word_in;
                    if (es_cnt == TOTAL_VNS - 1) begin
                        syn_layer <= 0;
                        syn_j <= 0;
                        syn_edge <= 0;
                        syn_parity_plus <= 1'b0;
                        syn_parity_minus <= 1'b0;
                        syn_nz_found_plus <= 1'b0;
                        syn_nz_found_minus <= 1'b0;
                        state <= S_ES_SYN_EDGE;
                    end else begin
                        es_cnt <= es_cnt + 1;
                        state <= S_ES_ADDR;
                    end
                end

                S_ES_SYN_EDGE: begin
                    syn_parity_plus  <= syn_parity_plus  ^ hd_curr[cur_col][(syn_j + cur_shift) % Z_SIZE];
                    syn_parity_minus <= syn_parity_minus ^ hd_curr[cur_col][(syn_j + Z_SIZE - cur_shift) % Z_SIZE];
                    if (syn_edge == row_degree - 1) begin
                        state <= S_ES_SYN_NEXT;
                    end else begin
                        syn_edge <= syn_edge + 1;
                    end
                end

                S_ES_SYN_NEXT: begin
                    if (syn_parity_plus)
                        syn_nz_found_plus <= 1'b1;
                    if (syn_parity_minus)
                        syn_nz_found_minus <= 1'b1;

                    syn_parity_plus <= 1'b0;
                    syn_parity_minus <= 1'b0;
                    syn_edge <= 0;

                    if (syn_j == Z_SIZE - 1) begin
                        if (syn_layer == NUM_LAYERS - 1) begin
                            if (!(syn_nz_found_plus || syn_parity_plus) || !(syn_nz_found_minus || syn_parity_minus)) begin
                                state <= S_OUT_ADDR;
                                out_cnt <= 0;
                            end else begin
                                iter_cnt <= iter_cnt + 1;
                                layer_idx <= 0;
                                c2v_base_addr <= 0;
                                edge_idx <= 0;
                                state <= S_P1_ADDR;
                            end
                        end else begin
                            syn_layer <= syn_layer + 1;
                            syn_j <= 0;
                            state <= S_ES_SYN_EDGE;
                        end
                    end else begin
                        syn_j <= syn_j + 1;
                        state <= S_ES_SYN_EDGE;
                    end
                end
                
                // ===============================================
                // 硬判决结果输�?
                // ===============================================
                S_OUT_ADDR: begin
                    // 节拍1：给 BRAM 读地址
                    llr_rd_en <= 1;
                    llr_addr_rd <= out_cnt;
                    state <= S_OUT_DATA;
                end
                
                S_OUT_DATA: begin
                    // 节拍2：数据出来，结合组合逻辑产生 valid 脉冲
                    dout_valid <= 1;
                    dout_head <= (out_cnt == 0);
                    
                    if (out_cnt == TOTAL_VNS - 1) begin
                        state <= S_IDLE; // 所有结果输出完毕，收工
                    end else begin
                        out_cnt <= out_cnt + 1;
                        state <= S_OUT_ADDR;
                    end
                end
                
                default: state <= S_IDLE;
            endcase
        end
    end

endmodule