`timescale 1ns / 1ps

module tb_baud_fifo;

    reg        clk;
    reg        rst_n;

    // Baud gen signals
    reg        baud_en;
    reg [15:0] baud_div;
    wire       tick_16x;
    wire       tick_1x;

    // FIFO signals
    reg        wr_en;
    reg  [7:0] din;
    reg        rd_en;
    wire [7:0] dout;
    wire       full;
    wire       empty;

    integer tick16_count;
    integer i;

    uart_baud_gen u_baud (
        .clk           (clk),
        .rst_n         (rst_n),
        .enable        (baud_en),
        .baud_div      (baud_div),
        .baud_tick_16x (tick_16x),
        .baud_tick_1x  (tick_1x)
    );

    sync_fifo #(
        .DATA_WIDTH (8),
        .FIFO_DEPTH (8)
    ) u_fifo (
        .clk   (clk),
        .rst_n (rst_n),
        .wr_en (wr_en),
        .din   (din),
        .rd_en (rd_en),
        .dout  (dout),
        .full  (full),
        .empty (empty)
    );

    // 50 MHz clock (20 ns period)
    always #10 clk = ~clk;

    // Count 16x ticks between 1x ticks
    always @(posedge clk) begin
        if (!rst_n) begin
            tick16_count <= 0;
        end else if (tick_16x) begin
            if (tick_1x) begin
                $display("[%0t] baud_tick_1x fired after %0d 16x ticks", $time, tick16_count + 1);
                tick16_count <= 0;
            end else begin
                tick16_count <= tick16_count + 1;
            end
        end
    end

    initial begin
        clk      = 0;
        rst_n    = 0;
        baud_en  = 0;
        baud_div = 16'd3; // Pulse 16x tick every 4 clocks
        wr_en    = 0;
        din      = 8'd0;
        rd_en    = 0;

        #50 rst_n = 1;

        // Test 1: Baud Generator
        $display("--- Testing Baud Rate Generator ---");
        @(posedge clk);
        baud_en = 1;
        repeat (140) @(posedge clk);
        baud_en = 0;

        // Test 2: Synchronous FIFO
        $display("--- Testing Synchronous FIFO ---");
        // Write 8 items (0xA0 to 0xA7)
        for (i = 0; i < 8; i = i + 1) begin
            @(posedge clk);
            wr_en = 1;
            din   = 8'hA0 + i[7:0];
        end
        @(posedge clk);
        wr_en = 0;
        #1;
        $display("After 8 writes: full=%b (expected 1), empty=%b (expected 0)", full, empty);

        // Read 8 items back
        for (i = 0; i < 8; i = i + 1) begin
            @(posedge clk);
            $display("Read[%0d]: dout=0x%0h (expected 0x%0h)", i, dout, 8'hA0 + i[7:0]);
            rd_en = 1;
        end
        @(posedge clk);
        rd_en = 0;
        #1;
        $display("After 8 reads: full=%b (expected 0), empty=%b (expected 1)", full, empty);

        #40 $finish;
    end

endmodule