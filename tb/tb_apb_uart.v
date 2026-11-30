// =============================================================================
// Testbench: tb_apb_uart
// Description: Self-checking verification suite for AMBA APB3 UART IP Core.
//              Covers:
//                1. Reset defaults, RW registers, and PSLVERR on invalid addr
//                2. Internal loopback: single byte & full 16-byte FIFO burst
//                3. External pin loopback: 8E1, 8O1, and 8N2 frame formats
//                4. Error injection: false-start glitch rejection, parity error,
//                   framing error, RX FIFO overrun, and W1C clearing
//                5. Interrupt generation & masking + FIFO soft flush
//                6. Randomized 32-byte burst stress test
// =============================================================================
`timescale 1ns/1ps

module tb_apb_uart;

    // Register offsets
    localparam [7:0] ADDR_CTRL     = 8'h00,
                     ADDR_BAUD_DIV = 8'h04,
                     ADDR_STATUS   = 8'h08,
                     ADDR_TX_DATA  = 8'h0C,
                     ADDR_RX_DATA  = 8'h10,
                     ADDR_IRQ_EN   = 8'h14,
                     ADDR_IRQ_STAT = 8'h18;

    // Clock & Reset (50 MHz -> 20 ns period)
    reg         pclk;
    reg         presetn;
    reg         psel;
    reg         penable;
    reg         pwrite;
    reg  [7:0]  paddr;
    reg  [31:0] pwdata;
    wire [31:0] prdata;
    wire        pready;
    wire        pslverr;

    wire        uart_tx;
    reg         uart_rx_ext;
    reg         ext_loopback;
    wire        uart_rx_pin = ext_loopback ? uart_tx : uart_rx_ext;
    wire        irq;

    // Test accounting
    integer pass_cnt = 0;
    integer fail_cnt = 0;

    // DUT instantiation
    apb_uart #(
        .FIFO_ADDR_WIDTH (4)
    ) dut (
        .pclk    (pclk),
        .presetn (presetn),
        .psel    (psel),
        .penable (penable),
        .pwrite  (pwrite),
        .paddr   (paddr),
        .pwdata  (pwdata),
        .prdata  (prdata),
        .pready  (pready),
        .pslverr (pslverr),
        .uart_tx (uart_tx),
        .uart_rx (uart_rx_pin),
        .irq     (irq)
    );

    // 50 MHz clock
    initial pclk = 1'b0;
    always #10 pclk = ~pclk;

    // =========================================================================
    // Helper Tasks: Check Assertion & APB3 Bus Functional Model (BFM)
    // =========================================================================
    task check;
        input         cond;
        input [511:0] msg;
        begin
            if (cond) begin
                pass_cnt = pass_cnt + 1;
                $display("  [PASS] %0s", msg);
            end else begin
                fail_cnt = fail_cnt + 1;
                $display("  [FAIL] %0s (time=%0t)", msg, $time);
            end
        end
    endtask

    task apb_write;
        input  [7:0]  addr;
        input  [31:0] data;
        output        err;
        begin
            @(negedge pclk);
            psel    = 1'b1;
            penable = 1'b0;
            pwrite  = 1'b1;
            paddr   = addr;
            pwdata  = data;

            @(negedge pclk);
            penable = 1'b1;

            @(posedge pclk);
            err = pslverr;

            @(negedge pclk);
            psel    = 1'b0;
            penable = 1'b0;
            pwrite  = 1'b0;
        end
    endtask

    task apb_read;
        input  [7:0]  addr;
        output [31:0] data;
        output        err;
        begin
            @(negedge pclk);
            psel    = 1'b1;
            penable = 1'b0;
            pwrite  = 1'b0;
            paddr   = addr;

            @(negedge pclk);
            penable = 1'b1;

            // Sample PRDATA/PSLVERR at posedge pclk (before NBA updates)
            @(posedge pclk);
            data = prdata;
            err  = pslverr;

            @(negedge pclk);
            psel    = 1'b0;
            penable = 1'b0;
        end
    endtask

    // Wait for N bit periods given baud_div (each bit = 16 * (baud_div + 1) pclk)
    task wait_uart_bits;
        input integer num_bits;
        input integer bdiv;
        integer total_clks;
        begin
            total_clks = num_bits * 16 * (bdiv + 1);
            repeat (total_clks) @(posedge pclk);
        end
    endtask

    // External serial bit-banger on uart_rx_ext (LSB first)
    task send_ext_frame;
        input [7:0]   byte_val;
        input         use_parity;
        input         parity_bit_val;
        input         stop_bit_val;
        input integer bdiv;
        integer i;
        begin
            // Start bit (0)
            uart_rx_ext = 1'b0;
            wait_uart_bits(1, bdiv);

            // 8 Data bits (LSB first)
            for (i = 0; i < 8; i = i + 1) begin
                uart_rx_ext = byte_val[i];
                wait_uart_bits(1, bdiv);
            end

            // Optional parity bit
            if (use_parity) begin
                uart_rx_ext = parity_bit_val;
                wait_uart_bits(1, bdiv);
            end

            // Stop bit
            uart_rx_ext = stop_bit_val;
            wait_uart_bits(1, bdiv);

            // Return line to idle HIGH
            uart_rx_ext = 1'b1;
            wait_uart_bits(1, bdiv);
        end
    endtask

    // =========================================================================
    // Main Verification Sequence
    // =========================================================================
    reg [31:0] rdata;
    reg        err;
    reg [7:0]  exp_mem [0:31];
    integer    i;
    integer    bdiv;
    integer    seed;
    reg        burst_ok;

    initial begin
        $dumpfile("apb_uart.vcd");
        $dumpvars(0, tb_apb_uart);

        // Initialize signals
        presetn      = 1'b0;
        psel         = 1'b0;
        penable      = 1'b0;
        pwrite       = 1'b0;
        paddr        = 8'd0;
        pwdata       = 32'd0;
        uart_rx_ext  = 1'b1;
        ext_loopback = 1'b0;
        bdiv         = 2;  // Fast simulation: 16 * 3 = 48 pclk cycles per bit
        seed         = 32'h2026_1130;

        // Hold reset
        repeat (5) @(posedge pclk);
        presetn = 1'b1;
        repeat (2) @(posedge pclk);

        // ---------------------------------------------------------------------
        // TEST 1: Reset Defaults, Register RW & PSLVERR
        // ---------------------------------------------------------------------
        $display("\n=== TEST 1: Reset Defaults, Register RW & PSLVERR ===");
        apb_read(ADDR_CTRL, rdata, err);
        check(!err && rdata == 32'h0, "CTRL reset value == 0");

        apb_read(ADDR_STATUS, rdata, err);
        check(!err && rdata[0] == 1'b1 && rdata[2] == 1'b1 && rdata[4] == 1'b0 && rdata[5] == 1'b0,
              "STATUS reset: TX_EMPTY=1, RX_EMPTY=1, BUSY=0");

        apb_write(ADDR_BAUD_DIV, 32'h0000_0123, err);
        apb_read(ADDR_BAUD_DIV, rdata, err);
        check(!err && rdata == 32'h0000_0123, "BAUD_DIV write/readback");

        apb_read(8'hFC, rdata, err);
        check(err == 1'b1, "Invalid address read asserts PSLVERR");

        apb_write(8'hFC, 32'hDEAD_BEEF, err);
        check(err == 1'b1, "Invalid address write asserts PSLVERR");

        // ---------------------------------------------------------------------
        // TEST 2: Internal Loopback (8N1) - Single Byte & Full 16-Byte Burst
        // ---------------------------------------------------------------------
        $display("\n=== TEST 2: Internal Loopback (8N1) Single & 16-Byte Burst ===");
        apb_write(ADDR_BAUD_DIV, bdiv, err);
        // UART_EN=1, TX_EN=1, RX_EN=1, LOOPBACK_EN=1 -> 0x47
        apb_write(ADDR_CTRL, 32'h0000_0047, err);

        // Single byte 0xA5
        apb_write(ADDR_TX_DATA, 32'h0000_00A5, err);
        wait_uart_bits(13, bdiv);

        apb_read(ADDR_STATUS, rdata, err);
        check(rdata[2] == 1'b0 && rdata[20:16] == 5'd1, "Single byte received (RX_COUNT=1)");

        apb_read(ADDR_RX_DATA, rdata, err);
        check(rdata[7:0] == 8'hA5, "Single byte data == 0xA5");

        apb_read(ADDR_STATUS, rdata, err);
        check(rdata[2] == 1'b1 && rdata[20:16] == 5'd0, "RX FIFO empty after pop");

        // Disable TX briefly so we can fill all 16 TX FIFO entries and verify TX_FULL
        apb_write(ADDR_CTRL, 32'h0000_0045, err); // UART_EN=1, TX_EN=0, RX_EN=1, LOOPBACK=1
        for (i = 0; i < 16; i = i + 1) begin
            apb_write(ADDR_TX_DATA, 32'h10 + i, err);
        end
        apb_read(ADDR_STATUS, rdata, err);
        check(rdata[1] == 1'b1 && rdata[12:8] == 5'd16, "TX FIFO full (TX_FULL=1, TX_COUNT=16)");

        // Enable TX and let all 16 bytes transmit into RX FIFO
        apb_write(ADDR_CTRL, 32'h0000_0047, err);
        wait_uart_bits(16 * 12, bdiv);

        apb_read(ADDR_STATUS, rdata, err);
        check(rdata[0] == 1'b1 && rdata[3] == 1'b1 && rdata[20:16] == 5'd16,
              "All 16 bytes transferred (TX_EMPTY=1, RX_FULL=1, RX_COUNT=16)");

        burst_ok = 1'b1;
        for (i = 0; i < 16; i = i + 1) begin
            apb_read(ADDR_RX_DATA, rdata, err);
            if (rdata[7:0] !== (8'h10 + i[7:0])) burst_ok = 1'b0;
        end
        check(burst_ok, "16-byte FIFO burst order & data integrity");

        // ---------------------------------------------------------------------
        // TEST 3: External Pin Loopback - 8E1, 8O1, and 8N2
        // ---------------------------------------------------------------------
        $display("\n=== TEST 3: External Pin Loopback (8E1, 8O1, 8N2) ===");
        ext_loopback = 1'b1;

        // 8E1: UART_EN=1, TX_EN=1, RX_EN=1, PARITY_EN=1, PARITY_ODD=0 -> 0x0F
        apb_write(ADDR_CTRL, 32'h0000_000F, err);
        apb_write(ADDR_TX_DATA, 32'h5A, err);
        apb_write(ADDR_TX_DATA, 32'h3C, err);
        wait_uart_bits(26, bdiv);

        apb_read(ADDR_RX_DATA, rdata, err);
        check(rdata[7:0] == 8'h5A, "8E1 byte 0 == 0x5A");
        apb_read(ADDR_RX_DATA, rdata, err);
        check(rdata[7:0] == 8'h3C, "8E1 byte 1 == 0x3C");
        apb_read(ADDR_IRQ_STAT, rdata, err);
        check(rdata[4:2] == 3'b000, "8E1 zero error flags");

        // 8O1: UART_EN=1, TX_EN=1, RX_EN=1, PARITY_EN=1, PARITY_ODD=1 -> 0x1F
        apb_write(ADDR_CTRL, 32'h0000_001F, err);
        apb_write(ADDR_TX_DATA, 32'hF1, err);
        wait_uart_bits(14, bdiv);

        apb_read(ADDR_RX_DATA, rdata, err);
        check(rdata[7:0] == 8'hF1, "8O1 byte == 0xF1");
        apb_read(ADDR_IRQ_STAT, rdata, err);
        check(rdata[4:2] == 3'b000, "8O1 zero error flags");

        // 8N2: UART_EN=1, TX_EN=1, RX_EN=1, STOP_2BIT=1 -> 0x27
        apb_write(ADDR_CTRL, 32'h0000_0027, err);
        apb_write(ADDR_TX_DATA, 32'h99, err);
        wait_uart_bits(15, bdiv);

        apb_read(ADDR_RX_DATA, rdata, err);
        check(rdata[7:0] == 8'h99, "8N2 byte == 0x99");
        apb_read(ADDR_IRQ_STAT, rdata, err);
        check(rdata[4:2] == 3'b000, "8N2 zero error flags");

        // ---------------------------------------------------------------------
        // TEST 4: Error Injection (Glitch, Parity, Framing, Overrun) & W1C
        // ---------------------------------------------------------------------
        $display("\n=== TEST 4: Error Injection & W1C Interrupt Clearing ===");
        ext_loopback = 1'b0;
        uart_rx_ext  = 1'b1;

        // Enable RX with even parity (8E1): 0x0F
        apb_write(ADDR_CTRL, 32'h0000_000F, err);
        // Enable all error IRQs: FRAME(2), PARITY(3), OVERRUN(4) -> 0x1C
        apb_write(ADDR_IRQ_EN, 32'h0000_001C, err);
        wait_uart_bits(2, bdiv);

        // 4a. False-start glitch (LOW for 3 ticks < midpoint 7)
        uart_rx_ext = 1'b0;
        repeat (3 * (bdiv + 1)) @(posedge pclk);
        uart_rx_ext = 1'b1;
        wait_uart_bits(12, bdiv);

        apb_read(ADDR_STATUS, rdata, err);
        check(rdata[2] == 1'b1 && irq == 1'b0, "False-start glitch rejected cleanly");

        // 4b. Parity error injection (0x55 has even parity 0; inject 1)
        send_ext_frame(8'h55, 1'b1, 1'b1, 1'b1, bdiv);
        apb_read(ADDR_IRQ_STAT, rdata, err);
        check(rdata[3] == 1'b1 && irq == 1'b1, "Parity error detected & IRQ asserted");
        // W1C clear parity error
        apb_write(ADDR_IRQ_STAT, 32'h0000_0008, err);
        apb_read(ADDR_IRQ_STAT, rdata, err);
        check(rdata[3] == 1'b0 && irq == 1'b0, "Parity error cleared via W1C & IRQ deasserted");
        apb_read(ADDR_RX_DATA, rdata, err); // drain byte

        // 4c. Framing error injection (stop bit = 0)
        send_ext_frame(8'hAA, 1'b1, 1'b0, 1'b0, bdiv);
        apb_read(ADDR_IRQ_STAT, rdata, err);
        check(rdata[2] == 1'b1 && irq == 1'b1, "Framing error detected & IRQ asserted");
        // W1C clear framing error
        apb_write(ADDR_IRQ_STAT, 32'h0000_0004, err);
        apb_read(ADDR_IRQ_STAT, rdata, err);
        check(rdata[2] == 1'b0 && irq == 1'b0, "Framing error cleared via W1C");
        apb_read(ADDR_RX_DATA, rdata, err); // drain byte

        // 4d. RX FIFO Overrun (17 frames sent without reading)
        apb_write(ADDR_CTRL, 32'h0000_0007, err); // 8N1
        for (i = 0; i < 17; i = i + 1) begin
            send_ext_frame(i[7:0], 1'b0, 1'b0, 1'b1, bdiv);
        end
        apb_read(ADDR_IRQ_STAT, rdata, err);
        check(rdata[4] == 1'b1 && irq == 1'b1, "RX FIFO overrun detected & IRQ asserted");
        apb_write(ADDR_IRQ_STAT, 32'h0000_0010, err);
        apb_read(ADDR_IRQ_STAT, rdata, err);
        check(rdata[4] == 1'b0 && irq == 1'b0, "RX FIFO overrun cleared via W1C");

        // ---------------------------------------------------------------------
        // TEST 5: FIFO Soft Flush & Live IRQ Masking
        // ---------------------------------------------------------------------
        $display("\n=== TEST 5: FIFO Soft Flush & Live IRQ Masking ===");
        // Flush both TX and RX FIFOs via CTRL[8:7]
        apb_write(ADDR_CTRL, 32'h0000_01C7, err); // TX_FIFO_CLR=1, RX_FIFO_CLR=1, LOOPBACK=1
        @(posedge pclk);
        apb_read(ADDR_STATUS, rdata, err);
        check(rdata[0] == 1'b1 && rdata[2] == 1'b1 && rdata[20:16] == 5'd0,
              "FIFO soft flush cleared RX FIFO to empty");

        // Test TX_EMPTY_IE (bit 0) and RX_NOT_EMPTY_IE (bit 1)
        apb_write(ADDR_IRQ_EN, 32'h0000_0001, err); // TX_EMPTY_IE=1
        @(posedge pclk);
        check(irq == 1'b1, "TX_EMPTY IRQ asserts when TX FIFO is empty");

        apb_write(ADDR_IRQ_EN, 32'h0000_0002, err); // RX_NOT_EMPTY_IE=1
        @(posedge pclk);
        check(irq == 1'b0, "RX_NOT_EMPTY IRQ low when RX FIFO is empty");

        apb_write(ADDR_TX_DATA, 32'h7E, err);
        wait_uart_bits(13, bdiv);
        check(irq == 1'b1, "RX_NOT_EMPTY IRQ asserts on received byte");
        apb_read(ADDR_RX_DATA, rdata, err);
        @(posedge pclk);
        check(rdata[7:0] == 8'h7E && irq == 1'b0, "RX_NOT_EMPTY IRQ clears after pop");

        // ---------------------------------------------------------------------
        // TEST 6: Randomized 32-Byte Burst Stress Test
        // ---------------------------------------------------------------------
        $display("\n=== TEST 6: Randomized 32-Byte Stress Test ===");
        apb_write(ADDR_IRQ_EN, 32'h0, err);
        apb_write(ADDR_CTRL, 32'h0000_004F, err); // 8E1 internal loopback

        for (i = 0; i < 32; i = i + 1) begin
            exp_mem[i] = $random(seed) & 8'hFF;
        end

        burst_ok = 1'b1;
        // Send in 4 chunks of 8 bytes
        for (i = 0; i < 32; i = i + 8) begin
            apb_write(ADDR_TX_DATA, exp_mem[i + 0], err);
            apb_write(ADDR_TX_DATA, exp_mem[i + 1], err);
            apb_write(ADDR_TX_DATA, exp_mem[i + 2], err);
            apb_write(ADDR_TX_DATA, exp_mem[i + 3], err);
            apb_write(ADDR_TX_DATA, exp_mem[i + 4], err);
            apb_write(ADDR_TX_DATA, exp_mem[i + 5], err);
            apb_write(ADDR_TX_DATA, exp_mem[i + 6], err);
            apb_write(ADDR_TX_DATA, exp_mem[i + 7], err);

            wait_uart_bits(8 * 13, bdiv);

            apb_read(ADDR_RX_DATA, rdata, err); if (rdata[7:0] !== exp_mem[i + 0]) burst_ok = 1'b0;
            apb_read(ADDR_RX_DATA, rdata, err); if (rdata[7:0] !== exp_mem[i + 1]) burst_ok = 1'b0;
            apb_read(ADDR_RX_DATA, rdata, err); if (rdata[7:0] !== exp_mem[i + 2]) burst_ok = 1'b0;
            apb_read(ADDR_RX_DATA, rdata, err); if (rdata[7:0] !== exp_mem[i + 3]) burst_ok = 1'b0;
            apb_read(ADDR_RX_DATA, rdata, err); if (rdata[7:0] !== exp_mem[i + 4]) burst_ok = 1'b0;
            apb_read(ADDR_RX_DATA, rdata, err); if (rdata[7:0] !== exp_mem[i + 5]) burst_ok = 1'b0;
            apb_read(ADDR_RX_DATA, rdata, err); if (rdata[7:0] !== exp_mem[i + 6]) burst_ok = 1'b0;
            apb_read(ADDR_RX_DATA, rdata, err); if (rdata[7:0] !== exp_mem[i + 7]) burst_ok = 1'b0;
        end
        apb_read(ADDR_IRQ_STAT, rdata, err);
        check(burst_ok && rdata[4:2] == 3'b000, "32 randomized bytes verified with zero errors");

        // ---------------------------------------------------------------------
        // Final Summary
        // ---------------------------------------------------------------------
        $display("\n=============================================");
        $display("  APB-UART VERIFICATION SUMMARY: %0d/%0d PASSED", pass_cnt, pass_cnt + fail_cnt);
        $display("=============================================");
        if (fail_cnt != 0) begin
            $display("  STATUS: FAILED (%0d failures)", fail_cnt);
            $fatal(1, "Verification failed");
        end else begin
            $display("  STATUS: ALL TESTS PASSED");
        end
        $finish;
    end

endmodule
