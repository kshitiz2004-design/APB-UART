`timescale 1ns / 1ps

module uart_baud_gen (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        enable,
    input  wire [15:0] baud_div,
    output reg         baud_tick_16x,
    output reg         baud_tick_1x
);

    reg [15:0] div_cnt;
    reg [3:0]  oversample_cnt;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            div_cnt        <= 16'd0;
            oversample_cnt <= 4'd0;
            baud_tick_16x  <= 1'b0;
            baud_tick_1x   <= 1'b0;
        end else if (!enable) begin
            div_cnt        <= 16'd0;
            oversample_cnt <= 4'd0;
            baud_tick_16x  <= 1'b0;
            baud_tick_1x   <= 1'b0;
        end else begin
            if (div_cnt >= baud_div) begin
                div_cnt       <= 16'd0;
                baud_tick_16x <= 1'b1;

                if (oversample_cnt == 4'd15) begin
                    oversample_cnt <= 4'd0;
                    baud_tick_1x   <= 1'b1;
                end else begin
                    oversample_cnt <= oversample_cnt + 4'd1;
                    baud_tick_1x   <= 1'b0;
                end
            end else begin
                div_cnt       <= div_cnt + 16'd1;
                baud_tick_16x <= 1'b0;
                baud_tick_1x   <= 1'b0;
            end
        end
    end

endmodule