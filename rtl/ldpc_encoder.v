`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 2026/01/29
// Design Name: 
// Module Name: ldpc_encoder
// Project Name: 
// Target Devices: 
// Tool Versions: 
// Description: LDPC 编码器 - 流水线结构 
// 
// Dependencies: 
// 
// Revision:
// Revision 0.01 - File Created
// Additional Comments:
// 
//////////////////////////////////////////////////////////////////////////////////

module ldpc_encoder #(
    parameter Z_SIZE = 24 // 提升因子 Z=24
)(
    input               clk,
    input               rst_n,

    // 输入接口
    input               din_en,     // 输入数据使能
    input               din_head,   // 输入帧头指示 (指示第一个 24-bit 数据)
    input      [23:0]   din,        // 输入数据 (每次 24 bits, 共 10 次构成 240 bits)

    // 输出接口
    output reg [1247:0] dout,       // 编码输出 (1248 bits 并行输出)
    output reg          dout_head,  // 输出帧头 (与 dout 同步有效)
    output reg          dout_en     // 输出使能/有效信号
);

    //==========================================================
    // 参数定义
    //==========================================================
    localparam K_BITS = 10 * Z_SIZE; // 信息位长度 240 bits
    localparam N_BITS = 52 * Z_SIZE; // 码字长度 1248 bits
    localparam LOAD_CYCLES = 10;     // 需要 10 个周期加载 240 bits

    //==========================================================
    // 内部信号定义
    //==========================================================
    reg [K_BITS-1:0]    data_in_buffer;     // 输入移位寄存器/缓存
    reg [3:0]           cnt_in;             // 输入计数器 (0-9)
    reg                 data_in_full;       // 输入收集完成标志

    reg [N_BITS-1:0]    encoded_codeword;   // 组合逻辑编码结果

    //==========================================================
    // 1. 输入数据接收逻辑 (串行转并行)
    //==========================================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            data_in_buffer <= {K_BITS{1'b0}};
            cnt_in         <= 0;
            data_in_full   <= 0;
        end else begin
            data_in_full <= 0; // 默认为0，仅在完成时刻置1 (脉冲)

            if (din_en) begin
                if (din_head) begin
                    // 帧头到达，复位计数器并加载第一组数据
                    // 假设高位先入 (Big-Endian) 或者根据需求存放
                    // 这里放置在最高 24 位: [239:216]
                    cnt_in <= 1; 
                    data_in_buffer[K_BITS-1 -: 24] <= din;
                end else begin
                    // 后续数据
                    if (cnt_in < LOAD_CYCLES) begin
                        cnt_in <= cnt_in + 1;
                        // 动态索引存放: data_in_buffer[239 - 24*cnt_in -: 24] <= din;
                        // 但综合器对动态索引支持不佳，推荐使用移位或者 CASE 语句
                        // 这里使用 Case 语句映射，确保时序收敛
                        case(cnt_in)
                            1: data_in_buffer[215 : 192] <= din;
                            2: data_in_buffer[191 : 168] <= din;
                            3: data_in_buffer[167 : 144] <= din;
                            4: data_in_buffer[143 : 120] <= din;
                            5: data_in_buffer[119 :  96] <= din;
                            6: data_in_buffer[ 95 :  72] <= din;
                            7: data_in_buffer[ 71 :  48] <= din;
                            8: data_in_buffer[ 47 :  24] <= din;
                            9: begin
                               data_in_buffer[ 23 :   0] <= din;
                               data_in_full <= 1; // 接收完最后一组，标记完成
                            end
                            default: ;
                        endcase
                    end
                end
            end
        end
    end

    //==========================================================
    // 2. LDPC 编码组合逻辑 (矩阵乘法 / 异或树)
    //==========================================================
    
    // -------------- A. 信号拆分 --------------
    // 将 240-bit 输入拆分为 10 个 24-bit 的信息块 (Variable Nodes)
    wire [23:0] u [0:9];
    // 定义 42 个 24-bit 的校验块 (Check Nodes) (Total 52 - 10 = 42)
    wire [23:0] p [0:41];

    genvar k;
    generate
        for (k=0; k<10; k=k+1) begin : split_input
            // 假设 data_in_buffer 高位是 u0 (u0, u1, ... u9)
            assign u[k] = data_in_buffer[ (10-k)*24 - 1 : (10-k-1)*24 ];
        end
    endgenerate

    // -------------- B. 循环移位函数 (Cyclic Shift) --------------
    // 5G NR 标准通常使用左循环移位 (Circular Left Shift)
    // 功能：将 24bit 数据 d 向左循环移位 s 位
    function [23:0] circ_sh;
        input [23:0] d; // data
        input [5:0]  s; // shift amount (0~23)
        begin
            if (s == 0) circ_sh = d;
            // (Data << s) | (Data >> (24-s))
            else        circ_sh = (d << s) | (d >> (24 - s));
        end
    endfunction

    // -------------- C. 编码方程  --------------
    // =========================================================
    // Generated LDPC Encoding Logic for Z=24
    // Copy from here to "End of Generated Logic" into ldpc_encoder.v
// =========================================================

    // Step 1: Calculate "temp_sum" (Sum of Rows 1-4 on Message)
    wire [23:0] temp_sum;
    assign temp_sum = 
          circ_sh(u[0], 6) ^ circ_sh(u[1], 1) ^ circ_sh(u[2], 22) ^ circ_sh(u[3], 18) ^ circ_sh(u[6], 23) ^ circ_sh(u[9], 4)
        ^ circ_sh(u[0], 3) ^ circ_sh(u[3], 12) ^ circ_sh(u[4], 0) ^ circ_sh(u[5], 20) ^ circ_sh(u[6], 7) ^ circ_sh(u[7], 19) ^ circ_sh(u[8], 17) ^ circ_sh(u[9], 3)
        ^ circ_sh(u[0], 1) ^ circ_sh(u[1], 18) ^ circ_sh(u[3], 21) ^ circ_sh(u[4], 14) ^ circ_sh(u[8], 18)
        ^ circ_sh(u[1], 16) ^ circ_sh(u[2], 7) ^ circ_sh(u[4], 17) ^ circ_sh(u[5], 0) ^ circ_sh(u[6], 3) ^ circ_sh(u[7], 22) ^ circ_sh(u[8], 4) ^ circ_sh(u[9], 18)
    ;

    // Step 2: Calculate p[0] (p1)
    assign p[0] = circ_sh(temp_sum, 23);

    // Step 3: Calculate p[1], p[2], p[3] (Double Diagonal Back-substitution)
    assign p[1] = 
        circ_sh(u[0], 6) ^ circ_sh(u[1], 1) ^ circ_sh(u[2], 22) ^ circ_sh(u[3], 18) ^ circ_sh(u[6], 23) ^ circ_sh(u[9], 4) ^ circ_sh(p[0], 0);
    assign p[2] = 
        circ_sh(u[0], 3) ^ circ_sh(u[3], 12) ^ circ_sh(u[4], 0) ^ circ_sh(u[5], 20) ^ circ_sh(u[6], 7) ^ circ_sh(u[7], 19) ^ circ_sh(u[8], 17) ^ circ_sh(u[9], 3) ^ circ_sh(p[1], 0);
    assign p[3] = 
        circ_sh(u[0], 1) ^ circ_sh(u[1], 18) ^ circ_sh(u[3], 21) ^ circ_sh(u[4], 14) ^ circ_sh(u[8], 18) ^ circ_sh(p[0], 1) ^ circ_sh(p[2], 0);

    // Step 4: Calculate remaining parities p[4]..p[41]
    assign p[4] = 
        circ_sh(u[0], 0) ^ circ_sh(u[1], 2) ^ circ_sh(p[1], 5);
    assign p[5] = 
        circ_sh(u[0], 10) ^ circ_sh(u[1], 20) ^ circ_sh(u[5], 1) ^ circ_sh(u[7], 8) ^ circ_sh(p[1], 0);
    assign p[6] = 
        circ_sh(u[0], 9) ^ circ_sh(u[5], 20) ^ circ_sh(u[7], 4) ^ circ_sh(u[9], 1) ^ circ_sh(p[1], 16);
    assign p[7] = 
        circ_sh(u[1], 8) ^ circ_sh(u[5], 18) ^ circ_sh(u[7], 16) ^ circ_sh(p[1], 6) ^ circ_sh(p[3], 23);
    assign p[8] = 
        circ_sh(u[0], 22) ^ circ_sh(u[1], 22) ^ circ_sh(p[2], 8);
    assign p[9] = 
        circ_sh(u[1], 4) ^ circ_sh(u[8], 12) ^ circ_sh(p[0], 17) ^ circ_sh(p[1], 10);
    assign p[10] = 
        circ_sh(u[0], 11) ^ circ_sh(u[1], 8) ^ circ_sh(u[6], 22) ^ circ_sh(u[7], 4);
    assign p[11] = 
        circ_sh(u[0], 8) ^ circ_sh(u[7], 20) ^ circ_sh(u[9], 6) ^ circ_sh(p[3], 10);
    assign p[12] = 
        circ_sh(u[1], 15) ^ circ_sh(u[3], 21) ^ circ_sh(p[1], 11);
    assign p[13] = 
        circ_sh(u[0], 1) ^ circ_sh(u[1], 5) ^ circ_sh(u[8], 11) ^ circ_sh(p[3], 22);
    assign p[14] = 
        circ_sh(u[1], 19) ^ circ_sh(u[6], 22) ^ circ_sh(p[1], 21) ^ circ_sh(p[3], 19);
    assign p[15] = 
        circ_sh(u[0], 20) ^ circ_sh(p[0], 15) ^ circ_sh(p[1], 9);
    assign p[16] = 
        circ_sh(u[1], 15) ^ circ_sh(u[9], 9) ^ circ_sh(p[1], 15) ^ circ_sh(p[2], 16);
    assign p[17] = 
        circ_sh(u[1], 14) ^ circ_sh(u[5], 23) ^ circ_sh(p[1], 9) ^ circ_sh(p[2], 6);
    assign p[18] = 
        circ_sh(u[0], 18) ^ circ_sh(u[6], 6) ^ circ_sh(u[7], 22);
    assign p[19] = 
        circ_sh(u[0], 10) ^ circ_sh(u[1], 18) ^ circ_sh(p[0], 12);
    assign p[20] = 
        circ_sh(u[1], 4) ^ circ_sh(u[4], 13) ^ circ_sh(p[1], 9);
    assign p[21] = 
        circ_sh(u[0], 13) ^ circ_sh(u[8], 7) ^ circ_sh(p[3], 19);
    assign p[22] = 
        circ_sh(u[1], 20) ^ circ_sh(u[2], 4);
    assign p[23] = 
        circ_sh(u[0], 10) ^ circ_sh(u[3], 14) ^ circ_sh(u[5], 23);
    assign p[24] = 
        circ_sh(u[1], 14) ^ circ_sh(u[2], 9) ^ circ_sh(u[9], 16);
    assign p[25] = 
        circ_sh(u[0], 21) ^ circ_sh(u[5], 21);
    assign p[26] = 
        circ_sh(u[2], 19) ^ circ_sh(u[7], 17) ^ circ_sh(p[2], 7) ^ circ_sh(p[3], 13);
    assign p[27] = 
        circ_sh(u[0], 7) ^ circ_sh(u[6], 2);
    assign p[28] = 
        circ_sh(u[1], 22) ^ circ_sh(u[2], 15) ^ circ_sh(u[5], 0);
    assign p[29] = 
        circ_sh(u[0], 14) ^ circ_sh(u[4], 17);
    assign p[30] = 
        circ_sh(u[2], 0) ^ circ_sh(u[5], 10) ^ circ_sh(u[7], 4) ^ circ_sh(u[9], 8);
    assign p[31] = 
        circ_sh(u[1], 3) ^ circ_sh(p[3], 2);
    assign p[32] = 
        circ_sh(u[0], 12) ^ circ_sh(u[5], 8) ^ circ_sh(p[2], 17);
    assign p[33] = 
        circ_sh(u[2], 21) ^ circ_sh(u[7], 11) ^ circ_sh(p[0], 4);
    assign p[34] = 
        circ_sh(u[0], 5) ^ circ_sh(p[2], 9) ^ circ_sh(p[3], 12);
    assign p[35] = 
        circ_sh(u[1], 5) ^ circ_sh(u[5], 16) ^ circ_sh(p[1], 18);
    assign p[36] = 
        circ_sh(u[0], 1) ^ circ_sh(u[2], 7) ^ circ_sh(u[7], 2);
    assign p[37] = 
        circ_sh(p[0], 13) ^ circ_sh(p[3], 7);
    assign p[38] = 
        circ_sh(u[1], 12) ^ circ_sh(u[5], 7) ^ circ_sh(p[1], 22);
    assign p[39] = 
        circ_sh(u[0], 21) ^ circ_sh(u[7], 12) ^ circ_sh(p[2], 9);
    assign p[40] = 
        circ_sh(u[2], 7) ^ circ_sh(p[0], 11) ^ circ_sh(p[3], 19);
    assign p[41] = 
        circ_sh(u[1], 3) ^ circ_sh(u[5], 7) ^ circ_sh(p[1], 12);

// --- End of Generated Logic ---

    // -------------- D. 组装输出 --------------
    integer i;
    always @(*) begin
        // 1. 系统位 (Systematic Part): 直接拷贝输入
        encoded_codeword[N_BITS-1 -: K_BITS] = data_in_buffer;
        
        // 2. 校验位 (Parity Part): 拼接 p0 到 p41
        // p0 在前 (高位)，p41 在后
        for (i=0; i<42; i=i+1) begin
            encoded_codeword[N_BITS-K_BITS-1 - i*24 -: 24] = p[i];
        end
    end

    //==========================================================
    // 3. 输出寄存逻辑 (并行输出)
    //==========================================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            dout      <= 1248'd0;
            dout_en   <= 1'b0;
            dout_head <= 1'b0;
        end else begin
            // 当输入收集完成 (data_in_full) 的下一个周期，输出编码结果
            // 这里形成了简单的流水线
            if (data_in_full) begin
                dout      <= encoded_codeword;
                dout_en   <= 1'b1;
                dout_head <= 1'b1; // 这里作为一个并行的帧起始标志
            end else begin
                // 根据下级模块需求，可以保持数据，或者拉低 EN
                // 这里选择仅输出一个周期的脉冲有效，因为是并行总线
                dout_en   <= 1'b0; 
                dout_head <= 1'b0;
                // dout <= 0; // 可选：清零数据总线
            end
        end
    end

endmodule