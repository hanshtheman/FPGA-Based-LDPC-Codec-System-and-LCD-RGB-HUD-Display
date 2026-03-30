`timescale 1ns / 1ps

module tb_ldpc_encoder_file_io;

    // 参数
    parameter Z_SIZE = 24;
    parameter K_BITS = 10 * Z_SIZE; // 240
    parameter N_BITS = 52 * Z_SIZE; // 1248
    parameter CLK_PERIOD = 10;

    // 文件路径 - 根据你的仿真环境调整这些路径
    // 注意：在 Vivado 仿真中，绝对路径通常更安全
    parameter INPUT_FILE  = "e:/BaiduNetdiskDownload/ZYNQ_7010_FPGA/22_lcd_rgb_char/doc/ldpc_input_240b.txt";
    parameter EXPECTED_FILE = "e:/BaiduNetdiskDownload/ZYNQ_7010_FPGA/22_lcd_rgb_char/doc/ldpc_output_encoded.txt";

    // 信号
    reg clk;
    reg rst_n;
    reg din;
    reg din_valid;
    wire ready;
    wire dout;
    wire dout_valid;
    wire busy;

    // Testbench 变量
    integer file_in, file_exp; // 文件句柄
    integer scan_in, scan_exp; // 扫描状态
    reg [8*1024:1] line_buffer_in; // 用于读取行的缓冲区（足够大）
    reg [8*1024:1] line_buffer_exp;
    
    // 用于存储位向量的数组
    reg [K_BITS-1:0] input_vector;
    reg [N_BITS-1:0] expected_vector;
    reg [N_BITS-1:0] captured_vector;
    
    integer i, frame_cnt, bit_idx;
    integer error_cnt;

    // 实例化被测单元 (UUT)
    ldpc_encoder #(
        .Z_SIZE(Z_SIZE)
    ) uut (
        .clk(clk), 
        .rst_n(rst_n), 
        .din(din), 
        .din_valid(din_valid), 
        .ready(ready), 
        .dout(dout), 
        .dout_valid(dout_valid), 
        .busy(busy)
    );

    // 时钟生成
    initial begin
        clk = 0;
        forever #(CLK_PERIOD/2) clk = ~clk;
    end

    // 主测试流程
    initial begin
        // 初始化输入
        rst_n = 0;
        din = 0;
        din_valid = 0;
        frame_cnt = 0;
        error_cnt = 0;

        // 打开文件
        file_in = $fopen(INPUT_FILE, "r");
        file_exp = $fopen(EXPECTED_FILE, "r");

        if (file_in == 0 || file_exp == 0) begin
            $display("ERROR: Could not open input or expected output files.");
            $stop;
        end

        // 等待全局复位
        #(CLK_PERIOD*10);
        rst_n = 1;
        #(CLK_PERIOD*10);

        $display("Starting Simulation...");

        // 循环直到文件结束
        while (!$feof(file_in) && !$feof(file_exp)) begin
            // 1. 从输入文件读取一行（十六进制字符串）
            // 注意：$fscanf 使用 %s 读取字符串。我们假设没有空格。
            scan_in = $fscanf(file_in, "%s\n", line_buffer_in);
            scan_exp = $fscanf(file_exp, "%s\n", line_buffer_exp);

            if (scan_in != 1 || scan_exp != 1) begin
                // 处理文件末尾的空行
                if ($feof(file_in)) break;
                $display("WARNING: Failed to read line from file.");
                continue;
            end
            
            // 将十六进制字符串转换为位向量
            // 我们的十六进制字符串在打印时是大端模式（第一个字符是最高有效位）？
            // 通常，"F6..." 意味着 F 是第一个半字节。
            // 让我们将读取的第一个字符解释为最高有效 *字节* 或 *半字节*
            // 这取决于我们想要如何输入它。
            // 假设文本文件表示比特流顺序：
            // 最左边的字符 = 第一组比特。
            // 对于串行传输，我们要么先发送 MSB，要么先发送 LSB。
            // 让我们确认解析方式：标准 Verilog 十六进制解析。
            
            // 我们可以使用带 %h 的 $sscanf，但如果是可变长度，严格确定大小会很棘手。
            // 但是，我们知道长度：240 位 = 60 个十六进制字符。
            // 1248 位 = 312 个十六进制字符。
            
            if (!$sscanf(line_buffer_in, "%h", input_vector)) begin 
                 $display("Error parsing hex input"); 
            end
            if (!$sscanf(line_buffer_exp, "%h", expected_vector)) begin
                 $display("Error parsing hex expected output");
            end

            $display("Processing Frame %0d", frame_cnt);

            // 2. 发送数据封装
            send_frame(input_vector);

            // 3. 接收和检查在并行块中发生，或者如果是阻塞的，我们要在这里等待吗？
            // 编码器可能有延迟。我们需要收集输出。
            // 因为这是一个单进程，如果 send_frame 阻塞，我们不能既在这里阻塞又收集输出。
            // 但我们可以生成一个收集任务或使 send_frame 非阻塞。
            // 更好：使用 fork-join。
        end

        // 关闭文件
        $fclose(file_in);
        $fclose(file_exp); // 修正了此处的拼写错误（原本是 file_in）
        
        $display("Simulation Finished. Total Frames: %0d, Errors: %0d", frame_cnt, error_cnt);
        $stop;
    end
    
    // 收集输出的独立进程
    // 这完全并行运行，只是将位推入缓冲区
    reg [N_BITS-1:0] collected_bits;
    integer out_bit_idx;
    reg collecting;
    
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            collected_bits <= 0;
            out_bit_idx <= 0;
            collecting <= 0;
        end else begin
            if (dout_valid) begin
                // 假设 dout 移出是 MSB 优先还是 LSB 优先以匹配输入？
                // 通常我们要么从 MSB 向下填充，要么从 LSB 向上填充。
                // 让我们先填充 MSB 以匹配将第一个字符放入 MSB 的 %h 解析。
                collected_bits[N_BITS - 1 - out_bit_idx] <= dout;
                out_bit_idx <= out_bit_idx + 1;
                collecting <= 1;
            end
            
            // 检查帧是否完成（粗略检查，或使用信号）
            if (out_bit_idx == N_BITS && collecting) begin
                // 比较事件
                // （理想情况下，我们从主循环触发此比较以保持同步，但这更简单）
                // 我们需要与主循环协调。
            end
        end
    end

    // 发送数据的任务
    task send_frame;
        input [K_BITS-1:0] data;
        integer k;
        begin
            // 重置此帧的输出收集指针
            // 等待编码器准备就绪
            wait(ready);
            
            // 我们需要同步收集逻辑。
            // 让我们作弊一下：在这里显式重置收集器索引？
            // 如果是流水线则有风险。假设是停止并等待协议。
            out_bit_idx = 0; 
            collected_bits = 0;

            // 发送位
            // 发送 MSB 优先以匹配 "input_vector" 解析
            for (k = 0; k < K_BITS; k = k + 1) begin
                @(posedge clk);
                while (!ready) @(posedge clk); // 流控制
                din_valid <= 1;
                din <= data[K_BITS - 1 - k]; // 先发送 MSB
            end
            @(posedge clk);
            din_valid <= 0;

            // 等待输出完成
            // 我们知道期望 N_BITS 输出
            wait (out_bit_idx == N_BITS);
            
            // 允许几个周期的安全裕量
            #(CLK_PERIOD*5);
            
            // 比较
            if (collected_bits !== expected_vector) begin
                $display("Mismatch at Frame %0d", frame_cnt);
                $display("Expected: %h", expected_vector);
                $display("Got     : %h", collected_bits);
                error_cnt = error_cnt + 1;
            end else begin
                $display("Frame %0d PASS", frame_cnt);
            end
            
            frame_cnt = frame_cnt + 1;
        end
    endtask

endmodule
