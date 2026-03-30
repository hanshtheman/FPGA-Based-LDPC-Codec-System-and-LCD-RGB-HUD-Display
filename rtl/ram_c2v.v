
module ram_c2v #(
    parameter Z_SIZE = 24,
    parameter LLR_WIDTH = 8
)(
    input             clk,
    
    input             we,
    input  [15:0]     addr_rd,
    input             rd_en,
    input  [15:0]     addr_wr,
    input  [Z_SIZE*LLR_WIDTH-1:0] din,
    output  [Z_SIZE*LLR_WIDTH-1:0] dout
);

    wire [Z_SIZE*LLR_WIDTH-1:0] bram_doutb;

    R_RAM u_r_ram (
        .clka (clk),
        .ena  (1'b1),
        .wea  (we),
        .addra(addr_wr[7:0]),
        .dina (din),
        .clkb (clk),
        .enb  (rd_en),
        .addrb(addr_rd[7:0]),
        .doutb(bram_doutb)
    );

    assign dout = bram_doutb;

endmodule
