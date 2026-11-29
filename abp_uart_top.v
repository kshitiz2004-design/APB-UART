`timescale 1ns / 1ps

module apb_uart_top #(
    parameter FIFO_DEPTH = 16
)(
    // System Signals
    input  wire        PCLK,
    input  wire        PRESETn,

    // APB3 Slave Interface
    input  wire [4:0]  PADDR,
    input  wire        PSEL,
    input  wire        PENABLE,
    input  wire        PWRITE,
    input  wire [31:0] PWDATA,
    output reg  [31:0] PRDATA,
    output wire        PREADY,
    output wire        PSLVERR,

    // UART External Serial Pins
    output wire        uart_tx,
    input  wire        uart_rx,

    // Interrupt Output
    output wire        irq
);

    // Register Offsets (Byte-aligned)
    localparam [4:0] ADDR_CTRL    = 5'h00,
                     ADDR_BAUDDIV = 5'h04,
                     ADDR_STATUS  = 5'h08,
                     ADDR_TXDATA  = 5'h0C,
                     ADDR_RXDATA  = 5'h10;

    // APB Handshake Strobes (ACCESS phase)
    assign PREADY  = 1'b1;
    assign PSLVERR = 1'b0;

    wire apb_write = PSEL && PENABLE && PWRITE;
    wire apb_read  = PSEL && PENABLE && !PWRITE;

    // Configuration Registers
    reg [8:0]  ctrl_reg;     // [8]:LOOPBACK, [7]:STOP, [6:5]:PARITY, [4:3]:DATA_BITS, [2]:RX_EN, [1]:TX_EN, [0]:UART_EN
    reg [15:0] bauddiv_reg;  // 16-bit baud divisor

    wire       uart_en     = ctrl_reg[0];
    wire       tx_en       = ctrl_reg[1] && uart_en;
    wire       rx_en       = ctrl_reg[2] && uart_en;
    wire [1:0] data_bits   = ctrl_reg[4:3];
    wire [1:0] parity_mode = ctrl_reg[6:5];
    wire       stop_bits   = ctrl_reg[7];
    wire       loopback_en = ctrl_reg[8];

    // Sticky Error Status Bits (Write-1-to-Clear)
    reg overrun_err_sticky;
    reg parity_err_sticky;
    reg frame_err_sticky;

    // Baud Rate Generator Signals
    wire baud_tick_16x;
    wire baud_tick_1x;

    // TX FIFO & TX Engine Signals
    wire       tx_fifo_wr_en = apb_write && (PADDR == ADDR_TXDATA);
    wire [7:0] tx_fifo_dout;
    wire       tx_fifo_full;
    wire       tx_fifo_empty;
    wire       tx_fifo_rd_en;
    wire       tx_busy;

    // RX FIFO & RX Engine Signals
    wire       rx_fifo_wr_en;
    wire [9:0] rx_fifo_din;
    wire [9:0] rx_fifo_dout;
    wire       rx_fifo_full;
    wire       rx_fifo_empty;
    wire       rx_fifo_rd_en = apb_read && (PADDR == ADDR_RXDATA);
    wire       rx_overrun_pulse;
    wire       rx_busy;

    // Internal Loopback Mux
    wire rx_serial_in = loopback_en ? uart_tx : uart_rx;

    // Interrupt generation (active when RX data available or any sticky error set)
    assign irq = (!rx_fifo_empty) || overrun_err_sticky || parity_err_sticky || frame_err_sticky;

    
    uart_baud_gen u_baud_gen (
        .clk           (PCLK),
        .rst_n         (PRESETn),
        .enable        (uart_en),
        .baud_div      (bauddiv_reg),
        .baud_tick_16x (baud_tick_16x),
        .baud_tick_1x  (baud_tick_1x)
    );

    
    sync_fifo #(
        .DATA_WIDTH (8),
        .FIFO_DEPTH (FIFO_DEPTH)
    ) u_tx_fifo (
        .clk   (PCLK),
        .rst_n (PRESETn),
        .wr_en (tx_fifo_wr_en),
        .din   (PWDATA[7:0]),
        .rd_en (tx_fifo_rd_en),
        .dout  (tx_fifo_dout),
        .full  (tx_fifo_full),
        .empty (tx_fifo_empty)
    );

    
    uart_tx u_uart_tx (
        .clk          (PCLK),
        .rst_n        (PRESETn),
        .tx_en        (tx_en),
        .baud_tick_1x (baud_tick_1x),
        .data_bits    (data_bits),
        .parity_mode  (parity_mode),
        .stop_bits    (stop_bits),
        .fifo_dout    (tx_fifo_dout),
        .fifo_empty   (tx_fifo_empty),
        .fifo_rd_en   (tx_fifo_rd_en),
        .uart_tx      (uart_tx),
        .tx_busy      (tx_busy)
    );

   
    uart_rx u_uart_rx (
        .clk           (PCLK),
        .rst_n         (PRESETn),
        .rx_en         (rx_en),
        .baud_tick_16x (baud_tick_16x),
        .data_bits     (data_bits),
        .parity_mode   (parity_mode),
        .uart_rx       (rx_serial_in),
        .fifo_full     (rx_fifo_full),
        .fifo_wr_en    (rx_fifo_wr_en),
        .fifo_din      (rx_fifo_din),
        .overrun_err   (rx_overrun_pulse),
        .rx_busy       (rx_busy)
    );

   
    sync_fifo #(
        .DATA_WIDTH (10),
        .FIFO_DEPTH (FIFO_DEPTH)
    ) u_rx_fifo (
        .clk   (PCLK),
        .rst_n (PRESETn),
        .wr_en (rx_fifo_wr_en),
        .din   (rx_fifo_din),
        .rd_en (rx_fifo_rd_en),
        .dout  (rx_fifo_dout),
        .full  (rx_fifo_full),
        .empty (rx_fifo_empty)
    );

  
    always @(posedge PCLK or negedge PRESETn) begin
        if (!PRESETn) begin
            ctrl_reg           <= 9'd0;
            bauddiv_reg        <= 16'd0;
            overrun_err_sticky <= 1'b0;
            parity_err_sticky  <= 1'b0;
            frame_err_sticky   <= 1'b0;
        end else begin
            // Capture hardware error events
            if (rx_overrun_pulse)
                overrun_err_sticky <= 1'b1;
            if (rx_fifo_wr_en && rx_fifo_din[8])
                parity_err_sticky  <= 1'b1;
            if (rx_fifo_wr_en && rx_fifo_din[9])
                frame_err_sticky   <= 1'b1;

            // APB Register Writes
            if (apb_write) begin
                case (PADDR)
                    ADDR_CTRL:    ctrl_reg    <= PWDATA[8:0];
                    ADDR_BAUDDIV: bauddiv_reg <= PWDATA[15:0];
                    ADDR_STATUS: begin
                        // Write-1-to-Clear (W1C) error flags
                        if (PWDATA[6]) overrun_err_sticky <= 1'b0;
                        if (PWDATA[7]) parity_err_sticky  <= 1'b0;
                        if (PWDATA[8]) frame_err_sticky   <= 1'b0;
                    end
                    default: ; // TXDATA handled directly by TX FIFO wr_en
                endcase
            end
        end
    end

    always @(*) begin
        PRDATA = 32'd0;
        if (apb_read) begin
            case (PADDR)
                ADDR_CTRL:    PRDATA = {23'd0, ctrl_reg};
                ADDR_BAUDDIV: PRDATA = {16'd0, bauddiv_reg};
                ADDR_STATUS:  PRDATA = {23'd0,
                                        frame_err_sticky,
                                        parity_err_sticky,
                                        overrun_err_sticky,
                                        rx_busy,
                                        tx_busy,
                                        rx_fifo_empty,
                                        rx_fifo_full,
                                        tx_fifo_empty,
                                        tx_fifo_full};
                ADDR_RXDATA:  PRDATA = {22'd0, rx_fifo_dout}; // {frame_err, parity_err, data[7:0]}
                default:      PRDATA = 32'd0;
            endcase
        end
    end

endmodule