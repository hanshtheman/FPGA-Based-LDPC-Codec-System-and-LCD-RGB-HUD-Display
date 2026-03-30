`timescale 1ns / 1ps

module tb_ldpc_encoder_simple;

    // Parameters
    parameter Z_SIZE = 24;
    parameter CLK_PERIOD = 10;

    // Inputs
    reg clk;
    reg rst_n;
    reg din_en;
    reg din_head;
    reg [23:0] din;

    // Outputs
    wire [1247:0] dout;
    wire dout_head;
    wire dout_en;

    // Expected Data
    // F60305F50204F40405F40405F30304F30304F40405F40405F30304F20203...
    localparam [1247:0] EXPECTED_DOUT = 1248'hF60305F50204F40405F40405F30304F30304F40405F40405F30304F2020357BF8E8D89D675A94E49741D9331C72CCDD33BF20DD2F350E98E355B9A36276A1B0CB06FF24E6D063C0A61538B8BE6F4A34E088142446BD870E726AB2313340B77190F107F74EB5B8AC4AA20A00073463CD192ECCCB987C89B86BA54648DC052AFB0C1E557C5D328C2FE85BA3E14E64BC45302AF5CAC03CB143BE7B4FA86;

    // Instantiate the Unit Under Test (UUT)
    ldpc_encoder #(
        .Z_SIZE(Z_SIZE)
    ) uut (
        .clk(clk), 
        .rst_n(rst_n), 
        .din_en(din_en), 
        .din_head(din_head), 
        .din(din), 
        .dout(dout), 
        .dout_head(dout_head), 
        .dout_en(dout_en)
    );

    // Clock Generation
    initial begin
        clk = 0;
        forever #(CLK_PERIOD/2) clk = ~clk;
    end

    // Input Data Array
    reg [23:0] input_data [0:9];
    initial begin
        input_data[0] = 24'hF60305;
        input_data[1] = 24'hF50204;
        input_data[2] = 24'hF40405;
        input_data[3] = 24'hF40405;
        input_data[4] = 24'hF30304;
        input_data[5] = 24'hF30304;
        input_data[6] = 24'hF40405;
        input_data[7] = 24'hF40405;
        input_data[8] = 24'hF30304;
        input_data[9] = 24'hF20203;
    end

    integer i;

    // Test Sequence
    initial begin
        // Initialize Inputs
        rst_n = 0;
        din_en = 0;
        din_head = 0;
        din = 0;

        // Wait for Global Reset
        #(CLK_PERIOD*10);
        rst_n = 1;
        #(CLK_PERIOD*10);

        $display("Starting Single Frame Test...");

        // Send Frame
        for (i = 0; i < 10; i = i + 1) begin
            @(posedge clk); // Align with clock edge
            
            din_en <= 1;
            din <= input_data[i];
            
            if (i == 0)
                din_head <= 1;
            else
                din_head <= 0;
        end
        
        // End of input
        @(posedge clk);
        din_en <= 0;
        din <= 0;
        din_head <= 0;

        // Wait for Output
        // Since it's pipelined, output should appear right after input is full
        // wait(dout_en); // Issue: wait() is level sensitive and blocks if condition isn't met exactly when evaluated
        
        // Better way to wait for a signal edge or level with timeout/polling
        fork : wait_for_output
            begin
                wait(dout_en);
            end
            begin
                // Timeout to prevent infinite hang if logic is wrong
                repeat(100) @(posedge clk);
                disable wait_for_output;
                $display("TIMEOUT waiting for dout_en!");
            end
        join

        @(negedge clk); // Check on falling edge to be safe or just use the captured value

        // Compare
        if (dout === EXPECTED_DOUT) begin
            $display("Test PASSED!");
            $display("Expected: %h", EXPECTED_DOUT);
            $display("Got     : %h", dout);
        end else begin
            $display("Test FAILED!");
            $display("Expected: %h", EXPECTED_DOUT);
            $display("Got     : %h", dout);
            
            // Check Systematic Part
            if (dout[1247:1248-240] == EXPECTED_DOUT[1247:1248-240])
                $display("Systematic Part: MATCH");
            else
                $display("Systematic Part: MISMATCH");
                
             // Check Parity Part
            if (dout[1248-240-1:0] == EXPECTED_DOUT[1248-240-1:0])
                $display("Parity Part: MATCH");
            else
                $display("Parity Part: MISMATCH");
        end

        #(CLK_PERIOD*20);
        $stop;
    end

endmodule
