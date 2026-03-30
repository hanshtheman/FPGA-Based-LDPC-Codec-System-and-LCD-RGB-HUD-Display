module llr_processor #(
    parameter Z_SIZE = 24,
    parameter LLR_WIDTH_IN = 5 ,
    parameter LLR_WIDTH_OUT = 8
)(
    input             clk,
    input             rst_n,
    
    // ==========================================
    // 接口 1：输入数据流 (用于译码前加载初始 LLR)
    // ==========================================
    input [Z_SIZE*LLR_WIDTH_IN-1:0] din,       // 从信道接收的初始 120-bit LLR
    input             din_valid,            // 输入数据有效信号
    input             din_head,             // 帧头指示信号 (拉高代表新的一帧开始)
    
    // ==========================================
    // 接口 2：迭代更新接口 (与 decode_ctrl / update_engine 交互)
    // ==========================================
    input  [15:0]     rd_addr,              // 读地址 (对应 H 矩阵的列索引)
    input             rd_en,                // 读使能
    output [Z_SIZE*LLR_WIDTH_OUT-1:0] rd_data,  // 读出的 192-bit 数据 (送往 update_engine)
    
    input  [15:0]     wr_addr,              // 写地址 (更新后的列索引)
    input             wr_en,                // 写使能
    input [Z_SIZE*LLR_WIDTH_OUT-1:0] wr_data,   // 更新后的 192-bit LLR (来自 update_engine)
    
    // ==========================================
    // 接口 3：输出接口
    // ==========================================
    output [Z_SIZE-1 : 0] dout              // 24-bit 硬判决输出 (0 或 1)
);

    localparam TOTAL_VNS = 52; // BG2 的变量节点列数: N = 52 * Z

    // ==========================================
    // 逻辑 1: 初始输入加载地址计数器
    // ==========================================
    reg [5:0] input_cnt;
    wire [5:0] current_input_addr;

    // 当遇到帧头时，当前写入地址强制为 0；否则使用计数器地址
    assign current_input_addr = (din_valid && din_head) ? 6'd0 : input_cnt;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            input_cnt <= 6'd0;
        end else if (din_valid) begin
            if (din_head)
                input_cnt <= 6'd1; // 遇到帧头，下一次准备写地址 1
            else
                input_cnt <= input_cnt + 6'd1; // 正常累加
        end
    end

    // ==========================================
    // 逻辑 2: BRAM Port A (写端口) 的时分复用控制
    // ==========================================
    // 因为 BRAM 只有一个写端口，我们需要根据当前状态决定是谁在写 RAM：
    // 优先级：外部输入加载 (din_valid) > 内部迭代更新 (wr_en)
    wire                        llr_wea;
    wire [5:0]                  llr_addra;
    wire [Z_SIZE*LLR_WIDTH_OUT-1:0] llr_dina;
    wire [Z_SIZE*LLR_WIDTH_OUT-1:0] din_ext;

    assign llr_wea   = din_valid ? 1'b1               : wr_en;
    assign llr_addra = din_valid ? current_input_addr : wr_addr[5:0];
    assign llr_dina  = din_valid ? din_ext            : wr_data;

    // Expand 5-bit signed LLRs to 8-bit for BRAM storage
    genvar di;
    generate
        for (di = 0; di < Z_SIZE; di = di + 1) begin : gen_din_ext
            wire [LLR_WIDTH_IN-1:0] din_lane;
            assign din_lane = din[(di+1)*LLR_WIDTH_IN-1 -: LLR_WIDTH_IN];
            assign din_ext[(di+1)*LLR_WIDTH_OUT-1 -: LLR_WIDTH_OUT] =
                {{(LLR_WIDTH_OUT-LLR_WIDTH_IN){din_lane[LLR_WIDTH_IN-1]}}, din_lane};
        end
    endgenerate

    // ==========================================
    // 逻辑 3: BRAM 核心例化 (Simple Dual Port RAM)
    // ==========================================
    wire [Z_SIZE*LLR_WIDTH_OUT-1:0] llr_doutb;

    LLR u_llr_bram (
        // Port A: 专职写入 (复用了初始加载和迭代更新)
        .clka (clk),
        .ena  (1'b1),        // 始终使能，靠 wea 控制写入
        .wea  (llr_wea),
        .addra(llr_addra),
        .dina (llr_dina),
        
        // Port B: 专职读取 (供 update_engine 提取旧的 LLR)
        .clkb (clk),
        .enb  (rd_en),
        .addrb(rd_addr[5:0]),
        .doutb(llr_doutb)
    );

    // ==========================================
    // 逻辑 4: 读数据输出分配
    // ==========================================
    // BRAM 读出的数据直接连到模块的输出端口
    assign rd_data = llr_doutb;

    // ==========================================
    // 逻辑 5: 硬判决逻辑 (Hard Decision)
    // ==========================================
    // 在 5-bit 补码表示中，最高位(MSB)就是符号位：
    // 0 代表正数 (原比特更有可能是 0)
    // 1 代表负数 (原比特更有可能是 1)
    // 所以，直接提取每个 5-bit LLR 的最高位，就是完美的硬判决结果！
    genvar i;
    generate
        for (i = 0; i < Z_SIZE; i = i + 1) begin : gen_hard_decision
            // 从 120-bit 总线上，每隔 5 位抽取一次最高位
            // 例如：i=0 时抽 bit 4；i=1 时抽 bit 9...
            assign dout[i] = llr_doutb[i*LLR_WIDTH_OUT + LLR_WIDTH_OUT - 1]; 
        end
    endgenerate

endmodule