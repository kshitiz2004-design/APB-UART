`timescale 1ns / 1ps

module tb_apb_uart_sv;

    // -------------------------------------------------------------------------
    // Clock, Reset & DUT Signals
    // -------------------------------------------------------------------------
    logic        PCLK;
    logic        PRESETn;
    logic [4:0]  PADDR;
    logic        PSEL;
    logic        PENABLE;
    logic        PWRITE;
    logic [31:0] PWDATA;
    wire  [31:0] PRDATA;
    wire         PREADY;
    wire         PSLVERR;

    wire         uart_tx;
    logic        uart_rx;
    wire         irq;

    // Register Offsets
    localparam [4:0] ADDR_CTRL    = 5'h00,
                     ADDR_BAUDDIV = 5'h04,
                     ADDR_STATUS  = 5'h08,
                     ADDR_TXDATA  = 5'h0C,
                     ADDR_RXDATA  = 5'h10;

    // DUT Instantiation
    apb_uart_top #(
        .FIFO_DEPTH (16)
    ) dut (
        .PCLK    (PCLK),
        .PRESETn (PRESETn),
        .PADDR   (PADDR),
        .PSEL    (PSEL),
        .PENABLE (PENABLE),
        .PWRITE  (PWRITE),
        .PWDATA  (PWDATA),
        .PRDATA  (PRDATA),
        .PREADY  (PREADY),
        .PSLVERR (PSLVERR),
        .uart_tx (uart_tx),
        .uart_rx (uart_rx),
        .irq     (irq)
    );

    // 50 MHz System Clock (20 ns period)
    initial PCLK = 1'b0;
    always #10 PCLK = ~PCLK;

    // -------------------------------------------------------------------------
    // 1. SystemVerilog Assertions (SVA) for APB3 Protocol Compliance
    // -------------------------------------------------------------------------
    // When PSEL rises without PENABLE (SETUP phase), next cycle must enter ACCESS
    // phase (PSEL && PENABLE) with PADDR, PWRITE, and PWDATA held stable.
    property p_apb_setup_to_access;
        @(posedge PCLK) disable iff (!PRESETn)
        (PSEL && !PENABLE) |=> (PSEL && PENABLE &&
                                $stable(PADDR) &&
                                $stable(PWRITE) &&
                                (!PWRITE || $stable(PWDATA)));
    endproperty

    assert property (p_apb_setup_to_access)
        else $error("[SVA FAIL] APB Setup-to-Access protocol violation at %0t", $time);

    // PREADY and PSLVERR must never be unknown (X/Z) during active transfer
    property p_apb_known_response;
        @(posedge PCLK) disable iff (!PRESETn)
        (PSEL && PENABLE) |-> (!$isunknown(PREADY) && !$isunknown(PSLVERR));
    endproperty

    assert property (p_apb_known_response)
        else $error("[SVA FAIL] Unknown PREADY/PSLVERR during APB access at %0t", $time);

    // -------------------------------------------------------------------------
    // 2. Functional Coverage Model
    // -------------------------------------------------------------------------
    logic [1:0] cov_data_bits;
    logic [1:0] cov_parity_mode;
    logic       cov_stop_bits;
    logic [2:0] cov_errors; // {frame_err, parity_err, overrun_err}
    logic       cov_tx_full;
    logic       cov_rx_full;

    covergroup cg_uart_verification @(posedge PCLK);
        cp_data_bits: coverpoint cov_data_bits {
            bins bits_5 = {2'b00};
            bins bits_6 = {2'b01};
            bins bits_7 = {2'b10};
            bins bits_8 = {2'b11};
        }
        cp_parity: coverpoint cov_parity_mode {
            bins no_parity   = {2'b00};
            bins odd_parity  = {2'b01};
            bins even_parity = {2'b10};
        }
        cp_stop: coverpoint cov_stop_bits {
            bins stop_1 = {1'b0};
            bins stop_2 = {1'b1};
        }
        cp_errors: coverpoint cov_errors {
            bins no_err      = {3'b000};
            bins overrun_err = {3'b001};
            bins parity_err  = {3'b010};
            bins frame_err   = {3'b100};
        }
        cp_fifo_bounds: coverpoint {cov_tx_full, cov_rx_full} {
            bins neither_full = {2'b00};
            bins tx_fifo_full = {2'b10};
            bins rx_fifo_full = {2'b01};
        }
        // Cross coverage: every data width tested with every parity mode
        cx_format: cross cp_data_bits, cp_parity, cp_stop;
    endgroup

    cg_uart_verification cg_inst = new();

    // Continuously mirror internal status into coverage sampling variables
    always @(posedge PCLK) begin
        if (PRESETn) begin
            cov_data_bits   <= dut.data_bits;
            cov_parity_mode <= dut.parity_mode;
            cov_stop_bits   <= dut.stop_bits;
            cov_errors      <= {dut.frame_err_sticky, dut.parity_err_sticky, dut.overrun_err_sticky};
            cov_tx_full     <= dut.tx_fifo_full;
            cov_rx_full     <= dut.rx_fifo_full;
        end
    end

    // -------------------------------------------------------------------------
    // 3. APB Bus Master Driver Tasks
    // -------------------------------------------------------------------------
    task automatic apb_write(input [4:0] addr, input [31:0] data);
        begin
            @(posedge PCLK);
            PSEL    <= 1'b1;
            PENABLE <= 1'b0;
            PWRITE  <= 1'b1;
            PADDR   <= addr;
            PWDATA  <= data;

            @(posedge PCLK);
            PENABLE <= 1'b1;

            @(posedge PCLK);
            while (!PREADY) @(posedge PCLK);
            PSEL    <= 1'b0;
            PENABLE <= 1'b0;
            PWRITE  <= 1'b0;
        end
    endtask

    task automatic apb_read(input [4:0] addr, output [31:0] data);
        begin
            @(posedge PCLK);
            PSEL    <= 1'b1;
            PENABLE <= 1'b0;
            PWRITE  <= 1'b0;
            PADDR   <= addr;

            @(posedge PCLK);
            PENABLE <= 1'b1;

            @(posedge PCLK);
            while (!PREADY) @(posedge PCLK);
            data    = PRDATA;
            PSEL    <= 1'b0;
            PENABLE <= 1'b0;
        end
    endtask

    // -------------------------------------------------------------------------
    // 4. External Serial Bit-Banger Task (for Error & Corner-Case Injection)
    // -------------------------------------------------------------------------
    task automatic send_external_uart_frame(
        input [7:0] data_byte,
        input [15:0] baud_div,
        input        corrupt_parity,
        input        corrupt_stop
    );
        integer bit_idx;
        integer bit_clocks;
        reg     p_bit;
        begin
            // 1 bit period = 16 oversample ticks * (baud_div + 1) PCLK cycles
            bit_clocks = 16 * (baud_div + 1);
            p_bit = (^data_byte); // Even parity reference
            if (corrupt_parity) p_bit = ~p_bit;

            // Start bit (0)
            uart_rx = 1'b0;
            repeat (bit_clocks) @(posedge PCLK);

            // 8 Data bits (LSB first)
            for (bit_idx = 0; bit_idx < 8; bit_idx = bit_idx + 1) begin
                uart_rx = data_byte[bit_idx];
                repeat (bit_clocks) @(posedge PCLK);
            end

            // Even Parity bit
            uart_rx = p_bit;
            repeat (bit_clocks) @(posedge PCLK);

            // Stop bit (1 = valid, 0 = framing error)
            uart_rx = corrupt_stop ? 1'b0 : 1'b1;
            repeat (bit_clocks) @(posedge PCLK);

            // Return line to idle high
            uart_rx = 1'b1;
            repeat (bit_clocks) @(posedge PCLK);
        end
    endtask

    // -------------------------------------------------------------------------
    // 5. Self-Checking Scoreboard & Main Test Sequence
    // -------------------------------------------------------------------------
    byte expected_q[$];
    int  pass_count = 0;
    int  fail_count = 0;

    function automatic byte mask_by_width(input byte raw, input [1:0] d_bits);
        case (d_bits)
            2'b00:   return {3'b000, raw[4:0]};
            2'b01:   return {2'b00,  raw[5:0]};
            2'b10:   return {1'b0,   raw[6:0]};
            default: return raw;
        endcase
    endfunction

    initial begin
        logic [31:0] rdata;
        logic [1:0]  rand_dbits;
        logic [1:0]  rand_pmode;
        logic        rand_stop;
        logic [15:0] rand_div;
        byte         rand_byte;
        byte         exp_byte;
        int          cfg_iter, burst_iter;

        // Initialize signals
        PRESETn = 1'b0;
        PADDR   = 5'd0;
        PSEL    = 1'b0;
        PENABLE = 1'b0;
        PWRITE  = 1'b0;
        PWDATA  = 32'd0;
        uart_rx = 1'b1;

        repeat (5) @(posedge PCLK);
        PRESETn = 1'b1;
        repeat (2) @(posedge PCLK);

        $display("==========================================================");
        $display(" PHASE 1: Constrained-Random Loopback & FIFO Burst Tests");
        $display("==========================================================");

        // Exhaustively sweep all 24 frame combinations (4 widths x 3 parity x 2 stop)
        // with randomized baud divisors and multi-byte FIFO bursts
        for (int d = 0; d < 4; d++) begin
            for (int p = 0; p < 3; p++) begin
                for (int s = 0; s < 2; s++) begin
                    rand_dbits = d[1:0];
                    rand_pmode = p[1:0];
                    rand_stop  = s[0];
                    rand_div   = 16'($urandom_range(1, 4)); // Fast sim divisors

                    // Disable UART while reconfiguring frame format
                    apb_write(ADDR_CTRL, 32'd0);
                    apb_write(ADDR_BAUDDIV, {16'd0, rand_div});
                    // Enable UART(0), TX(1), RX(2), and LOOPBACK(8)
                    apb_write(ADDR_CTRL, {23'd0, 1'b1, rand_stop, rand_pmode, rand_dbits, 3'b111});

                    // Push 4 random bytes back-to-back into TX FIFO
                    for (burst_iter = 0; burst_iter < 4; burst_iter++) begin
                        rand_byte = 8'($urandom_range(0, 255));
                        apb_write(ADDR_TXDATA, {24'd0, rand_byte});
                        expected_q.push_back(mask_by_width(rand_byte, rand_dbits));
                    end

                    // Wait until TX finishes and RX FIFO receives all 4 bytes
                    do begin
                        apb_read(ADDR_STATUS, rdata);
                    end while (rdata[4] || rdata[5] || rdata[3]); // TX_BUSY || RX_BUSY || RX_EMPTY

                    // Pop and verify all 4 bytes from RXDATA
                    while (expected_q.size() > 0) begin
                        apb_read(ADDR_STATUS, rdata);
                        if (rdata[3]) break; // RX_EMPTY
                        apb_read(ADDR_RXDATA, rdata);
                        exp_byte = expected_q.pop_front();

                        if (rdata[7:0] === exp_byte && rdata[9:8] === 2'b00) begin
                            pass_count++;
                        end else begin
                            $error("[FAIL] Format(d=%0d,p=%0d,s=%0d): Got 0x%02h (err=%b), Expected 0x%02h",
                                   d, p, s, rdata[7:0], rdata[9:8], exp_byte);
                            fail_count++;
                        end
                    end
                end
            end
        end
        $display("[INFO] Completed 96 randomized loopback frames across all 24 frame configs.");

        $display("==========================================================");
        $display(" PHASE 2: TX FIFO Full Boundary Check");
        $display("==========================================================");
        // Disable TX engine temporarily so TX FIFO fills up to all 16 entries
        apb_write(ADDR_CTRL, 32'h0000_0001); // Only UART_EN=1, TX_EN=0
        for (int k = 0; k < 16; k++) begin
            apb_write(ADDR_TXDATA, 32'h50 + k);
        end
        apb_read(ADDR_STATUS, rdata);
        if (rdata[0] === 1'b1) begin
            $display("[PASS] TX_FULL flag asserted cleanly after 16 writes.");
            pass_count++;
        end else begin
            $error("[FAIL] TX_FULL did not assert after 16 writes!");
            fail_count++;
        end
        // Drain TX FIFO by enabling TX_EN
        apb_write(ADDR_CTRL, 32'h0000_0003);
        do begin
            apb_read(ADDR_STATUS, rdata);
        end while (!rdata[1] || rdata[4]); // Wait for TX_EMPTY && !TX_BUSY

        $display("==========================================================");
        $display(" PHASE 3: Protocol Corner Cases & Error Injection");
        $display("==========================================================");
        // Configure 8-bit, Even Parity (2'b10), 1 Stop Bit, External RX (LOOPBACK=0), BAUDDIV=2
        apb_write(ADDR_CTRL, 32'd0);
        apb_write(ADDR_BAUDDIV, 32'd2);
        apb_write(ADDR_CTRL, {23'd0, 1'b0, 1'b0, 2'b10, 2'b11, 3'b111});

        // Corner Case 3A: Start-Bit Noise Glitch (< 7 oversample ticks)
        uart_rx = 1'b0;
        repeat (3 * 3) @(posedge PCLK); // Only 3 oversample ticks
        uart_rx = 1'b1;
        repeat (20 * 3) @(posedge PCLK);
        apb_read(ADDR_STATUS, rdata);
        if (rdata[3] === 1'b1) begin
            $display("[PASS] Start-bit noise glitch rejected cleanly (RX FIFO remained empty).");
            pass_count++;
        end else begin
            $error("[FAIL] Start-bit glitch falsely triggered a byte reception!");
            fail_count++;
        end

        // Corner Case 3B: Parity Error Injection
        send_external_uart_frame(8'hA5, 16'd2, 1'b1, 1'b0); // corrupt_parity = 1
        apb_read(ADDR_RXDATA, rdata);
        if (rdata[8] === 1'b1 && rdata[7:0] === 8'hA5) begin
            $display("[PASS] Parity error detected on RXDATA[8] for byte 0xA5.");
            pass_count++;
        end else begin
            $error("[FAIL] Parity error missed! rdata=0x%03h", rdata[9:0]);
            fail_count++;
        end
        // Clear sticky parity error (W1C bit 7)
        apb_write(ADDR_STATUS, 32'h0000_0080);

        // Corner Case 3C: Framing Error Injection (missing stop bit)
        send_external_uart_frame(8'h3C, 16'd2, 1'b0, 1'b1); // corrupt_stop = 1
        apb_read(ADDR_RXDATA, rdata);
        if (rdata[9] === 1'b1 && rdata[7:0] === 8'h3C) begin
            $display("[PASS] Framing error detected on RXDATA[9] for byte 0x3C.");
            pass_count++;
        end else begin
            $error("[FAIL] Framing error missed! rdata=0x%03h", rdata[9:0]);
            fail_count++;
        end
        // Clear sticky framing error (W1C bit 8)
        apb_write(ADDR_STATUS, 32'h0000_0100);

        // Corner Case 3D: RX FIFO Overrun (send 17 bytes without reading)
        for (int m = 0; m < 17; m++) begin
            send_external_uart_frame(8'(m), 16'd2, 1'b0, 1'b0);
        end
        apb_read(ADDR_STATUS, rdata);
        if (rdata[2] === 1'b1 && rdata[6] === 1'b1) begin
            $display("[PASS] RX_FULL and OVERRUN_ERR asserted on 17th unread byte.");
            pass_count++;
        end else begin
            $error("[FAIL] Overrun error check failed! STATUS=0x%03h", rdata[8:0]);
            fail_count++;
        end
        // Clear sticky overrun error (W1C bit 6)
        apb_write(ADDR_STATUS, 32'h0000_0040);

        repeat (10) @(posedge PCLK);
        $display("==========================================================");
        $display(" VERIFICATION SUMMARY");
        $display("   Checks Passed       : %0d", pass_count);
        $display("   Checks Failed       : %0d", fail_count);
        $display("   Functional Coverage : %0.2f%%", cg_inst.get_inst_coverage());
        $display("==========================================================");

        if (fail_count == 0)
            $display(" ALL TESTS PASSED SUCCESSFULLY!");
        else
            $display(" SOME TESTS FAILED - CHECK LOGS ABOVE.");

        $finish;
    end

endmodule
