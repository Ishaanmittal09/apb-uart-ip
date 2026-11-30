// =============================================================================
// Module: apb_uart
// Description: Synthesizable AMBA APB3 UART Controller with TX/RX FIFOs.
//
// Register Map (32-bit word-aligned, byte offsets):
//   0x00 CTRL     (RW)  : [0] UART_EN, [1] TX_EN, [2] RX_EN, [3] PARITY_EN,
//                         [4] PARITY_ODD, [5] STOP_2BIT, [6] LOOPBACK_EN,
//                         [7] TX_FIFO_CLR (self-clearing),
//                         [8] RX_FIFO_CLR (self-clearing)
//   0x04 BAUD_DIV (RW)  : [15:0] 16x oversampling divider
//   0x08 STATUS   (RO)  : [0] TX_EMPTY, [1] TX_FULL, [2] RX_EMPTY, [3] RX_FULL,
//                         [4] TX_BUSY, [5] RX_BUSY,
//                         [12:8] TX_COUNT, [20:16] RX_COUNT
//   0x0C TX_DATA  (WO)  : [7:0] Push byte to TX FIFO
//   0x10 RX_DATA  (RO)  : [7:0] Pop byte from RX FIFO
//   0x14 IRQ_EN   (RW)  : [0] TX_EMPTY_IE, [1] RX_NOT_EMPTY_IE,
//                         [2] FRAME_ERR_IE, [3] PARITY_ERR_IE, [4] OVERRUN_IE
//   0x18 IRQ_STAT (R/W1C): [0] TX_EMPTY (live), [1] RX_NOT_EMPTY (live),
//                          [2] FRAME_ERR (W1C), [3] PARITY_ERR (W1C),
//                          [4] OVERRUN_ERR (W1C)
// =============================================================================
`timescale 1ns/1ps

module apb_uart #(
    parameter FIFO_ADDR_WIDTH = 4  // 16-entry TX and RX FIFOs
) (
    // AMBA APB3 Slave Interface
    input  wire        pclk,
    input  wire        presetn,
    input  wire        psel,
    input  wire        penable,
    input  wire        pwrite,
    input  wire [7:0]  paddr,
    input  wire [31:0] pwdata,
    output reg  [31:0] prdata,
    output wire        pready,
    output reg         pslverr,

    // UART Physical Interface
    output wire        uart_tx,
    input  wire        uart_rx,

    // Interrupt Output
    output wire        irq
);
    // Register byte offsets
    localparam [7:0] ADDR_CTRL     = 8'h00,
                     ADDR_BAUD_DIV = 8'h04,
                     ADDR_STATUS   = 8'h08,
                     ADDR_TX_DATA  = 8'h0C,
                     ADDR_RX_DATA  = 8'h10,
                     ADDR_IRQ_EN   = 8'h14,
                     ADDR_IRQ_STAT = 8'h18;

    // Control & configuration registers
    reg        uart_en;
    reg        tx_en;
    reg        rx_en;
    reg        parity_en;
    reg        parity_odd;
    reg        stop_2bit;
    reg        loopback_en;
    reg [15:0] baud_div;
    reg [4:0]  irq_en;

    // Sticky W1C error flags
    reg        frame_err_sticky;
    reg        parity_err_sticky;
    reg        overrun_err_sticky;

    // Single-cycle FIFO clear pulses
    reg        tx_fifo_clr;
    reg        rx_fifo_clr;

    // APB transaction strobes (zero-wait-state APB3)
    wire apb_access = psel && penable;
    wire apb_write  = apb_access && pwrite;
    wire apb_read   = apb_access && !pwrite;

    assign pready = 1'b1;

    // Baud generator signals
    wire tick_16x;

    // TX FIFO <-> UART TX signals
    wire                        tx_fifo_wr_en;
    wire                        tx_fifo_rd_en;
    wire [7:0]                  tx_fifo_rd_data;
    wire                        tx_fifo_full;
    wire                        tx_fifo_empty;
    wire [FIFO_ADDR_WIDTH:0]    tx_fifo_count;
    wire                        tx_busy;

    // UART RX <-> RX FIFO signals
    wire [7:0]                  rx_byte;
    wire                        rx_valid;
    wire                        rx_parity_err;
    wire                        rx_frame_err;
    wire                        rx_busy;
    wire                        rx_fifo_rd_en;
    wire [7:0]                  rx_fifo_rd_data;
    wire                        rx_fifo_full;
    wire                        rx_fifo_empty;
    wire [FIFO_ADDR_WIDTH:0]    rx_fifo_count;

    // Loopback mux
    wire rx_line_mux = loopback_en ? uart_tx : uart_rx;

    // TX FIFO push on APB write to TX_DATA
    assign tx_fifo_wr_en = apb_write && (paddr == ADDR_TX_DATA);

    // RX FIFO pop on APB read from RX_DATA
    assign rx_fifo_rd_en = apb_read && (paddr == ADDR_RX_DATA);

    // Interrupt status vector & masked IRQ output
    wire [4:0] irq_stat = {
        overrun_err_sticky,
        parity_err_sticky,
        frame_err_sticky,
        !rx_fifo_empty,
        tx_fifo_empty
    };
    assign irq = |(irq_stat & irq_en);

    // =========================================================================
    // Submodule Instantiations
    // =========================================================================
    uart_baud_gen u_baud_gen (
        .clk      (pclk),
        .rst_n    (presetn),
        .enable   (uart_en),
        .baud_div (baud_div),
        .tick_16x (tick_16x)
    );

    sync_fifo #(
        .DATA_WIDTH (8),
        .ADDR_WIDTH (FIFO_ADDR_WIDTH)
    ) u_tx_fifo (
        .clk     (pclk),
        .rst_n   (presetn),
        .clear   (tx_fifo_clr),
        .wr_en   (tx_fifo_wr_en),
        .wr_data (pwdata[7:0]),
        .rd_en   (tx_fifo_rd_en),
        .rd_data (tx_fifo_rd_data),
        .full    (tx_fifo_full),
        .empty   (tx_fifo_empty),
        .count   (tx_fifo_count)
    );

    uart_tx u_uart_tx (
        .clk           (pclk),
        .rst_n         (presetn),
        .tx_en         (uart_en && tx_en),
        .tick_16x      (tick_16x),
        .parity_en     (parity_en),
        .parity_odd    (parity_odd),
        .stop_2bit     (stop_2bit),
        .tx_data       (tx_fifo_rd_data),
        .tx_fifo_empty (tx_fifo_empty),
        .tx_fifo_rd    (tx_fifo_rd_en),
        .tx_out        (uart_tx),
        .tx_busy       (tx_busy)
    );

    uart_rx u_uart_rx (
        .clk        (pclk),
        .rst_n      (presetn),
        .rx_en      (uart_en && rx_en),
        .tick_16x   (tick_16x),
        .parity_en  (parity_en),
        .parity_odd (parity_odd),
        .stop_2bit  (stop_2bit),
        .rx_in      (rx_line_mux),
        .rx_data    (rx_byte),
        .rx_valid   (rx_valid),
        .parity_err (rx_parity_err),
        .frame_err  (rx_frame_err),
        .rx_busy    (rx_busy)
    );

    sync_fifo #(
        .DATA_WIDTH (8),
        .ADDR_WIDTH (FIFO_ADDR_WIDTH)
    ) u_rx_fifo (
        .clk     (pclk),
        .rst_n   (presetn),
        .clear   (rx_fifo_clr),
        .wr_en   (rx_valid),
        .wr_data (rx_byte),
        .rd_en   (rx_fifo_rd_en),
        .rd_data (rx_fifo_rd_data),
        .full    (rx_fifo_full),
        .empty   (rx_fifo_empty),
        .count   (rx_fifo_count)
    );

    // =========================================================================
    // APB Register Write & Sticky Flag Logic
    // =========================================================================
    always @(posedge pclk or negedge presetn) begin
        if (!presetn) begin
            uart_en            <= 1'b0;
            tx_en              <= 1'b0;
            rx_en              <= 1'b0;
            parity_en          <= 1'b0;
            parity_odd         <= 1'b0;
            stop_2bit          <= 1'b0;
            loopback_en        <= 1'b0;
            baud_div           <= 16'd0;
            irq_en             <= 5'd0;
            frame_err_sticky   <= 1'b0;
            parity_err_sticky  <= 1'b0;
            overrun_err_sticky <= 1'b0;
            tx_fifo_clr        <= 1'b0;
            rx_fifo_clr        <= 1'b0;
        end else begin
            // Self-clearing FIFO flush strobes
            tx_fifo_clr <= 1'b0;
            rx_fifo_clr <= 1'b0;

            // Latch hardware error events
            if (rx_frame_err) begin
                frame_err_sticky <= 1'b1;
            end
            if (rx_parity_err) begin
                parity_err_sticky <= 1'b1;
            end
            if (rx_valid && rx_fifo_full) begin
                overrun_err_sticky <= 1'b1;
            end

            // APB write decoding
            if (apb_write) begin
                case (paddr)
                    ADDR_CTRL: begin
                        uart_en     <= pwdata[0];
                        tx_en       <= pwdata[1];
                        rx_en       <= pwdata[2];
                        parity_en   <= pwdata[3];
                        parity_odd  <= pwdata[4];
                        stop_2bit   <= pwdata[5];
                        loopback_en <= pwdata[6];
                        tx_fifo_clr <= pwdata[7];
                        rx_fifo_clr <= pwdata[8];
                    end

                    ADDR_BAUD_DIV: begin
                        baud_div <= pwdata[15:0];
                    end

                    ADDR_IRQ_EN: begin
                        irq_en <= pwdata[4:0];
                    end

                    ADDR_IRQ_STAT: begin
                        // Write-1-to-Clear (W1C) for sticky error flags
                        if (pwdata[2]) frame_err_sticky   <= 1'b0;
                        if (pwdata[3]) parity_err_sticky  <= 1'b0;
                        if (pwdata[4]) overrun_err_sticky <= 1'b0;
                    end

                    default: begin
                        // TX_DATA handled by tx_fifo_wr_en; RO/invalid ignored
                    end
                endcase
            end
        end
    end

    // =========================================================================
    // APB Read Mux & Error Decoding
    // =========================================================================
    reg [4:0] tx_cnt_pad;
    reg [4:0] rx_cnt_pad;

    always @(*) begin
        tx_cnt_pad = 5'd0;
        rx_cnt_pad = 5'd0;
        tx_cnt_pad[FIFO_ADDR_WIDTH:0] = tx_fifo_count;
        rx_cnt_pad[FIFO_ADDR_WIDTH:0] = rx_fifo_count;
    end

    always @(*) begin
        prdata  = 32'd0;
        pslverr = 1'b0;

        if (apb_access) begin
            case (paddr)
                ADDR_CTRL: begin
                    prdata = {25'd0, loopback_en, stop_2bit, parity_odd,
                              parity_en, rx_en, tx_en, uart_en};
                end

                ADDR_BAUD_DIV: begin
                    prdata = {16'd0, baud_div};
                end

                ADDR_STATUS: begin
                    prdata = {11'd0, rx_cnt_pad, 3'd0, tx_cnt_pad, 2'd0,
                              rx_busy, tx_busy, rx_fifo_full, rx_fifo_empty,
                              tx_fifo_full, tx_fifo_empty};
                end

                ADDR_TX_DATA: begin
                    prdata = 32'd0;  // Write-only register
                end

                ADDR_RX_DATA: begin
                    prdata = rx_fifo_empty ? 32'd0 : {24'd0, rx_fifo_rd_data};
                end

                ADDR_IRQ_EN: begin
                    prdata = {27'd0, irq_en};
                end

                ADDR_IRQ_STAT: begin
                    prdata = {27'd0, irq_stat};
                end

                default: begin
                    prdata  = 32'd0;
                    pslverr = 1'b1;  // Invalid register address
                end
            endcase
        end
    end

endmodule
