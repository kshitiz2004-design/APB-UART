`timescale 1ns / 1ps

module uart_rx (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       rx_en,
    input  wire       baud_tick_16x,
    input  wire [1:0] data_bits,    // 00:5, 01:6, 10:7, 11:8
    input  wire [1:0] parity_mode,  // 00:None, 01:Odd, 10:Even
    input  wire       uart_rx,
    input  wire       fifo_full,
    output reg        fifo_wr_en,
    output reg  [9:0] fifo_din,     // {frame_err, parity_err, data[7:0]}
    output reg        overrun_err,
    output wire       rx_busy
);

    localparam [2:0] RX_IDLE   = 3'd0,
                     RX_START  = 3'd1,
                     RX_DATA   = 3'd2,
                     RX_PARITY = 3'd3,
                     RX_STOP   = 3'd4;

    reg [2:0] state;
    reg [3:0] tick_cnt;
    reg [2:0] bit_cnt;
    reg [7:0] shift_reg;
    reg       parity_err_reg;

    // 2-Flip-Flop Synchronizer for asynchronous uart_rx input
    reg rx_sync_1, rx_sync_2;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_sync_1 <= 1'b1;
            rx_sync_2 <= 1'b1;
        end else begin
            rx_sync_1 <= uart_rx;
            rx_sync_2 <= rx_sync_1;
        end
    end

    wire [2:0] max_data_bits = {1'b1, data_bits}; // 4, 5, 6, or 7
    assign rx_busy = (state != RX_IDLE);

    // Align shifted data to LSB for 5, 6, 7, or 8 data bits
    reg [7:0] aligned_data;
    always @(*) begin
        case (data_bits)
            2'b00:   aligned_data = {3'b000, shift_reg[7:3]};
            2'b01:   aligned_data = {2'b00,  shift_reg[7:2]};
            2'b10:   aligned_data = {1'b0,   shift_reg[7:1]};
            default: aligned_data = shift_reg;
        endcase
    end

    wire expected_parity = (parity_mode == 2'b01) ? ~(^aligned_data) : (^aligned_data);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state          <= RX_IDLE;
            tick_cnt       <= 4'd0;
            bit_cnt        <= 3'd0;
            shift_reg      <= 8'd0;
            parity_err_reg <= 1'b0;
            fifo_wr_en     <= 1'b0;
            fifo_din       <= 10'd0;
            overrun_err    <= 1'b0;
        end else begin
            fifo_wr_en  <= 1'b0;
            overrun_err <= 1'b0;

            if (!rx_en) begin
                state    <= RX_IDLE;
                tick_cnt <= 4'd0;
            end else begin
                case (state)
                    RX_IDLE: begin
                        if (rx_sync_2 == 1'b0) begin
                            tick_cnt <= 4'd0;
                            state    <= RX_START;
                        end
                    end

                    RX_START: begin
                        if (baud_tick_16x) begin
                            if (tick_cnt == 4'd7) begin
                                if (rx_sync_2 == 1'b0) begin
                                    // Valid start bit center confirmed
                                    tick_cnt       <= 4'd0;
                                    bit_cnt        <= 3'd0;
                                    shift_reg      <= 8'd0;
                                    parity_err_reg <= 1'b0;
                                    state          <= RX_DATA;
                                end else begin
                                    // Noise glitch; abort back to IDLE
                                    state <= RX_IDLE;
                                end
                            end else begin
                                tick_cnt <= tick_cnt + 4'd1;
                            end
                        end
                    end

                    RX_DATA: begin
                        if (baud_tick_16x) begin
                            if (tick_cnt == 4'd15) begin
                                tick_cnt  <= 4'd0;
                                shift_reg <= {rx_sync_2, shift_reg[7:1]};
                                if (bit_cnt == max_data_bits) begin
                                    if (parity_mode == 2'b01 || parity_mode == 2'b10)
                                        state <= RX_PARITY;
                                    else
                                        state <= RX_STOP;
                                end else begin
                                    bit_cnt <= bit_cnt + 3'd1;
                                end
                            end else begin
                                tick_cnt <= tick_cnt + 4'd1;
                            end
                        end
                    end

                    RX_PARITY: begin
                        if (baud_tick_16x) begin
                            if (tick_cnt == 4'd15) begin
                                tick_cnt       <= 4'd0;
                                parity_err_reg <= (rx_sync_2 != expected_parity);
                                state          <= RX_STOP;
                            end else begin
                                tick_cnt <= tick_cnt + 4'd1;
                            end
                        end
                    end

                    RX_STOP: begin
                        if (baud_tick_16x) begin
                            if (tick_cnt == 4'd15) begin
                                tick_cnt <= 4'd0;
                                if (!fifo_full) begin
                                    fifo_wr_en <= 1'b1;
                                    // {frame_err, parity_err, aligned_data}
                                    fifo_din   <= {(rx_sync_2 == 1'b0), parity_err_reg, aligned_data};
                                end else begin
                                    overrun_err <= 1'b1;
                                end
                                state <= RX_IDLE;
                            end else begin
                                tick_cnt <= tick_cnt + 4'd1;
                            end
                        end
                    end

                    default: state <= RX_IDLE;
                endcase
            end
        end
    end

endmodule