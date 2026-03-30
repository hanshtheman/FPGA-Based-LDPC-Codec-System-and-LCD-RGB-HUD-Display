`timescale 1ns / 1ps

module ldpc_decoder #(
    parameter Z_SIZE = 24,
    parameter LLR_WIDTH_IN = 5,
    parameter LLR_WIDTH_OUT = 8,
    parameter MAX_ITER = 2,
    parameter DEBUG_SKIP_ITER = 0,
    parameter DEBUG_BYPASS_UPDATE = 0
)(
    input                       clk,
    input                       rst_n,
    input                       decode_en,
    
    // 外部接口
    input                       din_valid,
    input [Z_SIZE*LLR_WIDTH_IN-1:0] din,         // 接收�?组并�? LLR (例如 24�?)
    input                       din_head,     // 帧头
    
    output [23 : 0]             dout,         // 硬判决输�?
    output                      dout_valid,
    output                      dout_head
);

    //==========================================================
    // 内部信号定义
    //==========================================================
    // Control Signals
    wire [15:0] layer_idx;      // 当前层索�? (Base Matrix Row)
    wire [15:0] col_idx_base;   // 当前处理的列基地�?
    wire        update_en;      // 触发更新使能
    wire        phase_accum;
    wire        row_start;
    wire [3:0]  edge_idx;
    wire        c2v_init;
    wire        rd_capture;
    wire [7:0]  shift_val;      // 循环移位�?
    wire [5:0]  hold_out_cnt;   // 输出阶段的字计数�?
    
    // LLR Processor Signals
    wire [Z_SIZE*LLR_WIDTH_OUT-1:0] llr_rd_data;      // 发给 Update 模块的旧 LLR
    wire [Z_SIZE*LLR_WIDTH_OUT-1:0] llr_wr_data;      // Update 模块计算回来的新 LLR
    wire [15:0]                 llr_addr_rd;
    wire [15:0]                 llr_addr_wr;
    wire                        llr_we;
    wire                        llr_rd_en;
    wire [23:0]                 llr_dout_word;
    
    // C2V RAM Signals
    wire [Z_SIZE*LLR_WIDTH_OUT-1:0] c2v_rd_data;      // 旧的校验节点信息
    wire [Z_SIZE*LLR_WIDTH_OUT-1:0] c2v_wr_data;      // 新的校验节点信息
    wire [15:0]                 c2v_addr_rd;
    wire [15:0]                 c2v_addr_wr;
    wire                        c2v_we;
    wire                        c2v_rd_en;
    wire [Z_SIZE*LLR_WIDTH_OUT-1:0] c2v_wr_data_mux;
    reg  [Z_SIZE*LLR_WIDTH_OUT-1:0] llr_rd_hold;
    reg  [Z_SIZE*LLR_WIDTH_OUT-1:0] c2v_rd_hold;

    wire ctrl_dout_valid;
    wire ctrl_dout_head;

    reg [23:0] bypass_dout;
    reg        bypass_dout_valid;
    reg        bypass_dout_head;

    function [23:0] hard_word_from_din;
        input [Z_SIZE*LLR_WIDTH_IN-1:0] din_bus;
        integer ii;
        begin
            hard_word_from_din = 24'd0;
            for (ii = 0; ii < Z_SIZE; ii = ii + 1)
                hard_word_from_din[ii] = din_bus[(ii+1)*LLR_WIDTH_IN-1];
        end
    endfunction
    
    //==========================================================
    // 1. Decode Controller (decode_ctrl)
    // 功能：控制迭代次数�?�产生行列地�?、控制读写时�?
    //==========================================================
    decode_ctrl #(
        .Z_SIZE(Z_SIZE),
        .MAX_ITER(MAX_ITER),
        .EARLY_STOP_EN(1),
        .DEBUG_SKIP_ITER(DEBUG_SKIP_ITER),
        .DEBUG_BYPASS_UPDATE(DEBUG_BYPASS_UPDATE)
    ) u_ctrl (
        .clk            (clk),
        .rst_n          (rst_n),
        .din_valid      (decode_en ? din_valid : 1'b0), // 用于启动状�?�机
        .hd_word_in     (llr_dout_word),
        
        // 控制信号输出
        .layer_idx      (layer_idx),
        .llr_addr_rd    (llr_addr_rd),
        .llr_addr_wr    (llr_addr_wr),
        .llr_we         (llr_we),
        .llr_rd_en      (llr_rd_en),
        .c2v_addr_rd    (c2v_addr_rd),
        .c2v_addr_wr    (c2v_addr_wr),
        .c2v_we         (c2v_we),
        .c2v_rd_en      (c2v_rd_en),
        .update_en      (update_en),
        .phase_accum    (phase_accum),
        .row_start      (row_start),
        .edge_idx       (edge_idx),
        .c2v_init       (c2v_init),
        .shift_val      (shift_val),
        
        .dout_valid     (ctrl_dout_valid),
        .dout_head      (ctrl_dout_head),
        .rd_capture     (rd_capture)
    );

    //==========================================================
    // 2. LLR Processor
    // 功能：存储信�? LLR，并在解码过程中作为变量节点 (VN) 存储�?
    //       支持 Ping-Pong 输入以便流水线处�? (可�?�，此处先实现基�?�?)
    //==========================================================
    llr_processor #(
        .Z_SIZE(Z_SIZE),
        .LLR_WIDTH_IN(LLR_WIDTH_IN),
        .LLR_WIDTH_OUT(LLR_WIDTH_OUT)
    ) u_llr_proc (
        .clk            (clk),
        .rst_n          (rst_n),
        .din            (din),
        .din_valid      (din_valid),
        .din_head       (din_head),
        
        // �? Update 交互
        .rd_addr        (llr_addr_rd), // 来自 Ctrl
        .rd_en          (decode_en ? llr_rd_en : 1'b0),
        .rd_data        (llr_rd_data), // 输出�? Update
        
        .wr_addr        (llr_addr_wr), // 来自 Ctrl
        .wr_en          (decode_en ? llr_we : 1'b0),
        .wr_data        (llr_wr_data), // 来自 Update 的新结果

        // 输出判决
        .dout           (llr_dout_word)
    );

    //==========================================================
    // 3. RAM C2V
    // 功能：存储校验节点到变量节点的信�? (R message)
    //==========================================================
    ram_c2v #(
        .Z_SIZE(Z_SIZE),
        .LLR_WIDTH(LLR_WIDTH_OUT)
    ) u_ram_c2v (
        .clk            (clk),
        .we             (decode_en ? c2v_we : 1'b0),
        .addr_rd        (c2v_addr_rd),
        .rd_en          (decode_en ? c2v_rd_en : 1'b0),
        .addr_wr        (c2v_addr_wr),
        .din            (c2v_wr_data_mux), // 来自 Update 或初始化
        .dout           (c2v_rd_data)  // 输出�? Update
    );

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            llr_rd_hold <= {Z_SIZE*LLR_WIDTH_OUT{1'b0}};
            c2v_rd_hold <= {Z_SIZE*LLR_WIDTH_OUT{1'b0}};
        end else if (decode_en && rd_capture) begin
            llr_rd_hold <= llr_rd_data;
            c2v_rd_hold <= c2v_rd_data;
        end
    end

    //==========================================================
    // 4. Update Engine
    // 功能：执行分层译码算法的核心算术逻辑 (Min-Sum)
    //       L_new = L_old - R_old + R_new
    //==========================================================
    update_engine #(
        .Z_SIZE(Z_SIZE),
        .LLR_WIDTH(LLR_WIDTH_OUT)
    ) u_update (
        .clk            (clk),
        .rst_n          (rst_n),
        .en             (decode_en ? update_en : 1'b0), 
        .phase_accum    (phase_accum),
        .row_start      (row_start),
        .edge_idx       (edge_idx),
        
        .shift_val      (shift_val),
        
        // Inputs
        .llr_in         (llr_rd_data), 
        .c2v_in         (c2v_rd_data), 
        
        // Outputs
        .llr_out        (llr_wr_data), // L_new -> 写回 LLR Processor
        .c2v_out        (c2v_wr_data)  // R_new -> 写回 RAM C2V
    );

    assign c2v_wr_data_mux = c2v_init ? {Z_SIZE*LLR_WIDTH_OUT{1'b0}} : c2v_wr_data;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            bypass_dout       <= 24'd0;
            bypass_dout_valid <= 1'b0;
            bypass_dout_head  <= 1'b0;
        end else begin
            bypass_dout_valid <= 1'b0;
            bypass_dout_head  <= 1'b0;

            if (!decode_en) begin
                if (din_valid) begin
                    bypass_dout       <= hard_word_from_din(din);
                    bypass_dout_valid <= 1'b1;
                    bypass_dout_head  <= din_head;
                end
            end else begin
                bypass_dout       <= 24'd0;
                bypass_dout_valid <= 1'b0;
                bypass_dout_head  <= 1'b0;
            end
        end
    end

    assign dout       = decode_en ? llr_dout_word   : bypass_dout;
    assign dout_valid = decode_en ? ctrl_dout_valid : bypass_dout_valid;
    assign dout_head  = decode_en ? ctrl_dout_head  : bypass_dout_head;

endmodule