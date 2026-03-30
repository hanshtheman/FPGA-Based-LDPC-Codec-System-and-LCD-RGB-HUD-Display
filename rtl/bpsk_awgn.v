module bpsk_awgn (
    input             clk,
    input             rst_n,
    
    // 数据流输入 (24-bit 并行)
    input      [23:0] data_in,
    input             data_in_valid,
    
    // 噪声控制 
    input      [3:0]  noise_scale, 
    
    // 数据流输出
    output reg [23:0] data_out,
    output reg        data_out_valid,
    
    // LLR 输出: 24个 5-bit LLR 拼接 = 120 bits
    // High bits corresponding to data_in[23], Low bits corresponding to data_in[0]
    output reg [119:0] llr_out,
    output reg         llr_out_valid 
);

    //---------------------------------------------------------
    // 1. 噪声源读取 (ROM)
    //---------------------------------------------------------
    reg [119:0] noise_mem [0:4095]; 
    reg [11:0]  rom_addr;

    initial begin
        $readmemh(NOISE_FILE, noise_mem);
    end

    // 地址控制：每来一个有效数据，就读下一行噪声
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rom_addr <= 0;
        end else begin
            if (data_in_valid) begin
                rom_addr <= rom_addr + 1;
            end
        end
    end

    // 取出当前行噪声 (120 bits)
    // 仿真模型中简单处理：直接组合逻辑读取
    wire [119:0] current_noise_line = noise_mem[rom_addr];

    //---------------------------------------------------------
    // 2. 并行处理 24 个通道 (Generate Loop)
    //---------------------------------------------------------
    localparam SIGN_AMP = 12'sd24; // Q3.1 Format base magnitude
    
    // 用于收集结果的临时变量
    reg [23:0]  v_data_out;
    reg [119:0] v_llr_out;
    
    integer i;

    // 临时变量定义 (移出 always 块以兼容 Verilog 语法)
    reg signed [4:0]  noise_5bit;
    reg signed [11:0] noise_12bit;
    reg signed [11:0] tx_symbol;
    reg signed [12:0] rx_symbol;
    reg signed [4:0]  final_llr;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            data_out       <= 0;
            data_out_valid <= 0;
            llr_out        <= 0;
            llr_out_valid  <= 0;
        end else begin
            data_out_valid <= data_in_valid;
            llr_out_valid  <= data_in_valid;
            
            if (data_in_valid) begin
                for (i = 0; i < 24; i = i + 1) begin
                    // ---- Step A: 提取噪声 ----
                    // 我们约定: data_in[23] 对应 noise[119:115] (文件左边第一个)
                    // data_in[i] 对应 noise[ 5*(i+1)-1 : 5*i ]

                    // 1. Extract Noise
                    noise_5bit  = current_noise_line[5*(i+1)-1 -: 5];
                    noise_12bit = {{7{noise_5bit[4]}}, noise_5bit}; // Sign extend
                    
                    // 2. BPSK Modulation
                    // 0 -> +24, 1 -> -24
                    tx_symbol = (data_in[i] == 1'b0) ? SIGN_AMP : -SIGN_AMP;
                    
                    // 3. AWGN Add
                    rx_symbol = tx_symbol + noise_12bit;
                    
                    // 4. Hard Decision
                    if (rx_symbol >= 0)
                        v_data_out[i] = 1'b0;
                    else
                        v_data_out[i] = 1'b1;
                        
                    // 5. Soft LLR (Saturate & Quantize)
                    if (rx_symbol > 13'sd30)
                        final_llr = 5'sd15;
                    else if (rx_symbol < -13'sd32)
                        final_llr = -5'sd16;
                    else
                        final_llr = rx_symbol[5:1]; // Divide by 2
                        
                    // Limit assignment scope
                    v_llr_out[5*(i+1)-1 -: 5] = final_llr;
                end
                
                // Update Registers
                data_out <= v_data_out;
                llr_out  <= v_llr_out;
            end
        end
    end

endmodule
