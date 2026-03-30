module update_engine #(
    parameter Z_SIZE = 24,
    parameter LLR_WIDTH = 8
)(
    input  clk,
    input  rst_n,
    input  en,
    input  phase_accum, // 【核心控制信号】1: 上半场(摸牌/找最小)； 0: 下半场(发牌/算新值)
    input  row_start,   // 标志一行的开始 (用于Debug输出)
    input  [3:0] edge_idx, // 【计数器】当前正在处理这一行里的第几个非零块 (0 到 MAX_DEGREE-1)
    input  [7:0] shift_val, // 循环移位值 (从ROM读出来的)
    
    input  [Z_SIZE*LLR_WIDTH-1:0] llr_in, // 从 LLR RAM 读出的 192-bit 旧 L
    input  [Z_SIZE*LLR_WIDTH-1:0] c2v_in, // 从 C2V RAM 读出的 192-bit 旧 R
    
    output reg [Z_SIZE*LLR_WIDTH-1:0] llr_out, // 算好的 120-bit 新 L，准备写回 LLR RAM
    output reg [Z_SIZE*LLR_WIDTH-1:0] c2v_out  // 算好的 120-bit 新 R，准备写回 C2V RAM
);

    // ==============================================
    // 常量与饱和截断函数定义
    // ==============================================
    localparam MAX_DEGREE = 10; // 支持的最大行重 (最大非零块个数)
    localparam signed [LLR_WIDTH-1:0] SAT_MAX = {1'b0, {(LLR_WIDTH-1){1'b1}}}; // 5-bit最大正数: 15
    localparam signed [LLR_WIDTH-1:0] SAT_MIN = {1'b1, {(LLR_WIDTH-1){1'b0}}}; // 5-bit最小负数: -16

    // 饱和截断函数：防止加减法溢出引起符号翻转
    function automatic signed [LLR_WIDTH-1:0] sat_signed;
        input signed [LLR_WIDTH:0] val;
        begin
            if (val > SAT_MAX) sat_signed = SAT_MAX;
            else if (val < SAT_MIN) sat_signed = SAT_MIN;
            else sat_signed = val[LLR_WIDTH-1:0];
        end
    endfunction

    // 绝对值计算函数
    function automatic [LLR_WIDTH-1:0] abs_mag;
        input signed [LLR_WIDTH-1:0] val;
        begin
            abs_mag = val[LLR_WIDTH-1] ? (~val + 1'b1) : val;
        end
    endfunction

    // ==============================================
    // 步骤 1: 数据解包与循环移位对齐
    // ==============================================
    wire signed [LLR_WIDTH-1:0] llr_unpacked [0:Z_SIZE-1];
    wire signed [LLR_WIDTH-1:0] c2v_unpacked [0:Z_SIZE-1];
    
    // 把 120-bit 的长向量切成 24 个 5-bit 的数组，方便后续处理
    genvar k;
    generate
        for (k=0; k<Z_SIZE; k=k+1) begin : unpack
            assign llr_unpacked[k] = llr_in[(Z_SIZE-k)*LLR_WIDTH-1 -: LLR_WIDTH];
            assign c2v_unpacked[k] = c2v_in[(Z_SIZE-k)*LLR_WIDTH-1 -: LLR_WIDTH];
        end
    endgenerate

    reg signed [LLR_WIDTH-1:0] llr_shifted_in [0:Z_SIZE-1];
    reg signed [LLR_WIDTH-1:0] c2v_shifted_in [0:Z_SIZE-1];
    reg signed [LLR_WIDTH-1:0] llr_shifted_back [0:Z_SIZE-1];
    reg signed [LLR_WIDTH-1:0] c2v_shifted_back [0:Z_SIZE-1];
    
    integer i, j;
    always @(*) begin
        for (j=0; j<Z_SIZE; j=j+1) begin
            // 根据 shift_val 进行循环移位。
            // 译码计算必须把错位的数据对齐后才能算。
            llr_shifted_in[j] = llr_unpacked[(j + shift_val) % Z_SIZE];
            c2v_shifted_in[j] = c2v_unpacked[(j + shift_val) % Z_SIZE];
        end
    end

    // (这部分用于Debug时的变量打包输出，省略中文注释)
    reg [Z_SIZE*LLR_WIDTH-1:0] llr_shifted_in_packed;
    // ... packed 信号省略说明 ...

    // ==============================================
    // 步骤 2: 计算暂存值 Q (即 L_temp = L - R)
    // ==============================================
    wire signed [LLR_WIDTH-1:0] q_vn [0:Z_SIZE-1];
    generate
        for (k=0; k<Z_SIZE; k=k+1) begin : q_calc
            // 24路并行计算: 暂存值 Q = 当前L - 旧的R
            wire signed [LLR_WIDTH:0] q_tmp =
                $signed({llr_shifted_in[k][LLR_WIDTH-1], llr_shifted_in[k]}) -
                $signed({c2v_shifted_in[k][LLR_WIDTH-1], c2v_shifted_in[k]});
            assign q_vn[k] = sat_signed(q_tmp); // 必须做饱和截断
        end
    endgenerate

    // ==============================================
    // 步骤 3: 找最小值与历史账本管理 (核心状态机)
    // ==============================================
    // q_buf 是“小本本”，存下这一行里最多10个块的 Q 值，留给下半场用。
    reg signed [LLR_WIDTH-1:0] q_buf [0:MAX_DEGREE-1][0:Z_SIZE-1]; 
    reg                        sign_buf [0:MAX_DEGREE-1][0:Z_SIZE-1];
    
    // min1, min2 存全场最小值和次小值
    reg [LLR_WIDTH-1:0]        min1 [0:Z_SIZE-1];
    reg [LLR_WIDTH-1:0]        min2 [0:Z_SIZE-1];
    reg                        sign_all [0:Z_SIZE-1]; // 存总符号(XOR)
    
    reg [LLR_WIDTH-1:0]        min1_next [0:Z_SIZE-1];
    reg [LLR_WIDTH-1:0]        min2_next [0:Z_SIZE-1];
    reg                        sign_all_next [0:Z_SIZE-1];

    always @(*) begin
        for (i=0; i<Z_SIZE; i=i+1) begin
            // 如果是上半场的第一拍 (edge_idx == 0)，初始化最小值为最大(全1)
            if (phase_accum && (edge_idx == 0)) begin
                min1_next[i] = {LLR_WIDTH{1'b1}}; 
                min2_next[i] = {LLR_WIDTH{1'b1}};
                sign_all_next[i] = 1'b0;
            end else begin
                // 否则，继承上一拍找出的最小值
                min1_next[i] = min1[i];
                min2_next[i] = min2[i];
                sign_all_next[i] = sign_all[i];
            end

            // 更新符号位异或结果
            sign_all_next[i] = sign_all_next[i] ^ q_vn[i][LLR_WIDTH-1];

            // 拿着当前算出的 Q 绝对值，去打擂台
            if (abs_mag(q_vn[i]) <= min1_next[i]) begin
                min2_next[i] = min1_next[i];   // 原来的最小变成老二
                min1_next[i] = abs_mag(q_vn[i]); // 当前变成老大
            end else if (abs_mag(q_vn[i]) < min2_next[i]) begin
                min2_next[i] = abs_mag(q_vn[i]); // 只能做老二
            end
        end
    end

    integer m, n;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (i=0; i<Z_SIZE; i=i+1) begin
                min1[i] <= {LLR_WIDTH{1'b1}};
                min2[i] <= {LLR_WIDTH{1'b1}};
                sign_all[i] <= 1'b0;
            end
            for (m=0; m<MAX_DEGREE; m=m+1) begin
                for (n=0; n<Z_SIZE; n=n+1) begin
                    q_buf[m][n] <= {LLR_WIDTH{1'b0}};
                    sign_buf[m][n] <= 1'b0;
                end
            end
        end else if (en && phase_accum) begin
            // 在上半场 (phase_accum = 1) 时钟上升沿打拍
            for (i=0; i<Z_SIZE; i=i+1) begin
                // 把当前的 Q 存进小本本的第 edge_idx 维里
                q_buf[edge_idx][i] <= q_vn[i];
                sign_buf[edge_idx][i] <= q_vn[i][LLR_WIDTH-1];
                
                // 寄存器正式更新最小值记录
                min1[i] <= min1_next[i];
                min2[i] <= min2_next[i];
                sign_all[i] <= sign_all_next[i];
            end
        end
    end

    // ==============================================
    // 步骤 4: 下半场 - 结算新 R 和 新 L
    // ==============================================
    reg [LLR_WIDTH-1:0]        abs_q [0:Z_SIZE-1];
    reg [LLR_WIDTH-1:0]        use_min [0:Z_SIZE-1];
    reg signed [LLR_WIDTH:0]   r_tmp [0:Z_SIZE-1];
    reg signed [LLR_WIDTH-1:0] r_new_aligned [0:Z_SIZE-1];
    reg signed [LLR_WIDTH-1:0] l_new_aligned [0:Z_SIZE-1];
    
    always @(*) begin
        for (i=0; i<Z_SIZE; i=i+1) begin
            // 从小本本翻出之前的历史账单 Q
            abs_q[i] = abs_mag(q_buf[edge_idx][i]);
            
            // 判断当前这个 Q 是不是就是全局最小。如果是，就只能用次小值(min2)
            use_min[i] = (abs_q[i] == min1[i]) ? min2[i] : min1[i];
            
            // 恢复符号：全局符号 XOR 自己原来的符号 = 其他所有人的符号乘积
            // 正确代码：条件为1(负)时给负值，条件为0(正)时给正值
            r_tmp[i] = (sign_all[i] ^ sign_buf[edge_idx][i]) ? -$signed({1'b0, use_min[i]}) :
                                                    $signed({1'b0, use_min[i]});
            r_new_aligned[i] = sat_signed(r_tmp[i]);
            
            // 计算新的 L = 暂存的 Q + 新生成的 R
            l_new_aligned[i] = sat_signed(
                $signed({q_buf[edge_idx][i][LLR_WIDTH-1], q_buf[edge_idx][i]}) +
                $signed({r_new_aligned[i][LLR_WIDTH-1], r_new_aligned[i]})
            );
        end

        // 算完之后，反向循环移位回去，准备写回 RAM
        for (j=0; j<Z_SIZE; j=j+1) begin
            llr_shifted_back[j] = l_new_aligned[(j + Z_SIZE - shift_val) % Z_SIZE];
            c2v_shifted_back[j] = r_new_aligned[(j + Z_SIZE - shift_val) % Z_SIZE];
        end
    end

    // ==============================================
    // 步骤 5: 打包输出 (仅在下半场 phase_accum=0 时更新输出)
    // ==============================================
    generate
        for (k=0; k<Z_SIZE; k=k+1) begin : pack
            always @(posedge clk or negedge rst_n) begin
                if (!rst_n) begin
                    // 【修复】reset 索引必须和 active 路径一致，否则同一 bit 被
                    //         两个 always block 驱动 (multi-driven net)，综合后
                    //         llr_out 恒为 0 —— 这就是"开启解码就全黑"的根因！
                    llr_out[(Z_SIZE-k)*LLR_WIDTH-1 -: LLR_WIDTH] <= {LLR_WIDTH{1'b0}};
                    c2v_out[(Z_SIZE-k)*LLR_WIDTH-1 -: LLR_WIDTH] <= {LLR_WIDTH{1'b0}};
                end else if (en && !phase_accum) begin
                    // 下半场时，每个时钟周期吐出一个块的 120-bit 结果
                    llr_out[(Z_SIZE-k)*LLR_WIDTH-1 -: LLR_WIDTH] <= llr_shifted_back[k];
                    c2v_out[(Z_SIZE-k)*LLR_WIDTH-1 -: LLR_WIDTH] <= c2v_shifted_back[k];
                end
            end
        end
    endgenerate

    // Debug 部分省略...
endmodule