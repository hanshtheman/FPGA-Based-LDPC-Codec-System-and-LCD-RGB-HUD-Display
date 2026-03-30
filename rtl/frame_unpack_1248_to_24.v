`timescale 1ns / 1ps

module frame_unpack_1248_to_24 #(
    parameter WORD_WIDTH   = 24,
    parameter FRAME_WORDS  = 52,
    parameter FRAME_WIDTH  = WORD_WIDTH * FRAME_WORDS
)(
    input                       clk,
    input                       rst_n,

    input  [FRAME_WIDTH-1:0]    frame_in,
    input                       frame_in_valid,
    input                       frame_in_head,
    output                      frame_in_busy,

    output reg [WORD_WIDTH-1:0] word_out,
    output reg                  word_out_valid,
    output reg                  word_out_head,
    output reg                  frame_out_done
);

    reg [FRAME_WIDTH-1:0] frame_buf;
    reg [5:0]             word_cnt;
    reg                   sending;

    assign frame_in_busy = sending;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            frame_buf      <= {FRAME_WIDTH{1'b0}};
            word_cnt       <= 6'd0;
            sending        <= 1'b0;
            word_out       <= {WORD_WIDTH{1'b0}};
            word_out_valid <= 1'b0;
            word_out_head  <= 1'b0;
            frame_out_done <= 1'b0;
        end else begin
            word_out_valid <= 1'b0;
            word_out_head  <= 1'b0;
            frame_out_done <= 1'b0;

            if (!sending) begin
                if (frame_in_valid && frame_in_head) begin
                    frame_buf      <= frame_in;
                    sending        <= 1'b1;
                    word_cnt       <= 6'd1;
                    word_out       <= frame_in[FRAME_WIDTH-1 -: WORD_WIDTH];
                    word_out_valid <= 1'b1;
                    word_out_head  <= 1'b1;

                    if (FRAME_WORDS == 1) begin
                        sending        <= 1'b0;
                        word_cnt       <= 6'd0;
                        frame_out_done <= 1'b1;
                    end
                end
            end else begin
                word_out       <= frame_buf[FRAME_WIDTH-1 - word_cnt*WORD_WIDTH -: WORD_WIDTH];
                word_out_valid <= 1'b1;
                word_out_head  <= 1'b0;

                if (word_cnt == FRAME_WORDS-1) begin
                    sending        <= 1'b0;
                    word_cnt       <= 6'd0;
                    frame_out_done <= 1'b1;
                end else begin
                    word_cnt <= word_cnt + 1'b1;
                end
            end
        end
    end

endmodule
