`timescale 1ns / 1ps

module uart_tx (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       tx_en,
    input  wire       baud_tick_1x,
    input  wire [1:0] data_bits,    // 00:5, 01:6, 10:7, 11:8
    input  wire [1:0] parity_mode,  // 00:None, 01:Odd, 10:Even
    input  wire       stop_bits,    // 0:1 stop bit, 1:2 stop bits
    input  wire [7:0] fifo_dout,
    input  wire       fifo_empty,
    output reg        fifo_rd_en,
    output reg        uart_tx,
    output wire       tx_busy
);

    localparam [2:0] TX_IDLE   = 3'd0,
                     TX_START  = 3'd1,
                     TX_DATA   = 3'd2,
                     TX_PARITY = 3'd3,
                     TX_STOP   = 3'd4;

    reg [2:0] state;
    reg [7:0] shift_reg;
    reg [2:0] bit_cnt;
    reg       parity_bit;
    reg       stop_cnt;

    // Decode target number of data bits (5 to 8)
    wire [2:0] max_data_bits = {1'b1, data_bits}; // 4, 5, 6, or 7 (0-indexed count)

    assign tx_busy = (state != TX_IDLE);

    // Mask unused upper bits for 5/6/7-bit modes before parity calculation
    reg [7:0] masked_data;
    always @(*) begin
        case (data_bits)
            2'b00:   masked_data = {3'b000, fifo_dout[4:0]};
            2'b01:   masked_data = {2'b00,  fifo_dout[5:0]};
            2'b10:   masked_data = {1'b0,   fifo_dout[6:0]};
            default: masked_data = fifo_dout;
        endcase
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state      <= TX_IDLE;
            shift_reg  <= 8'd0;
            bit_cnt    <= 3'd0;
            parity_bit <= 1'b0;
            stop_cnt   <= 1'b0;
            fifo_rd_en <= 1'b0;
            uart_tx    <= 1'b1;
        end else begin
            fifo_rd_en <= 1'b0; // Default single-cycle pulse

            if (!tx_en) begin
                state   <= TX_IDLE;
                uart_tx <= 1'b1;
            end else begin
                case (state)
                    TX_IDLE: begin
                        uart_tx <= 1'b1;
                        if (!fifo_empty) begin
                            shift_reg  <= masked_data;
                            fifo_rd_en <= 1'b1;
                            // Odd parity = ~(^data), Even parity = ^data
                            parity_bit <= (parity_mode == 2'b01) ? ~(^masked_data) : (^masked_data);
                            state      <= TX_START;
                        end
                    end

                    TX_START: begin
                        uart_tx <= 1'b0; // Start bit
                        if (baud_tick_1x) begin
                            bit_cnt <= 3'd0;
                            state   <= TX_DATA;
                        end
                    end

                    TX_DATA: begin
                        uart_tx <= shift_reg[0];
                        if (baud_tick_1x) begin
                            shift_reg <= {1'b0, shift_reg[7:1]};
                            if (bit_cnt == max_data_bits) begin
                                if (parity_mode == 2'b01 || parity_mode == 2'b10)
                                    state <= TX_PARITY;
                                else begin
                                    stop_cnt <= 1'b0;
                                    state    <= TX_STOP;
                                end
                            end else begin
                                bit_cnt <= bit_cnt + 3'd1;
                            end
                        end
                    end

                    TX_PARITY: begin
                        uart_tx <= parity_bit;
                        if (baud_tick_1x) begin
                            stop_cnt <= 1'b0;
                            state    <= TX_STOP;
                        end
                    end

                    TX_STOP: begin
                        uart_tx <= 1'b1; // Stop bit
                        if (baud_tick_1x) begin
                            if (stop_bits && !stop_cnt) begin
                                stop_cnt <= 1'b1; // Wait for 2nd stop bit
                            end else begin
                                state <= TX_IDLE;
                            end
                        end
                    end

                    default: state <= TX_IDLE;
                endcase
            end
        end
    end

endmodule