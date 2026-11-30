// =============================================================================
// Module: uart_tx
// Description: Synthesizable UART Transmitter FSM (16x oversampled timing).
//              Supports 8 data bits (LSB first), optional even/odd parity,
//              and 1 or 2 stop bits. Interfaces directly with FWFT TX FIFO.
// =============================================================================
`timescale 1ns/1ps

module uart_tx (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       tx_en,
    input  wire       tick_16x,
    input  wire       parity_en,
    input  wire       parity_odd,
    input  wire       stop_2bit,
    input  wire [7:0] tx_data,
    input  wire       tx_fifo_empty,
    output reg        tx_fifo_rd,
    output reg        tx_out,
    output wire       tx_busy
);
    localparam [2:0] S_IDLE   = 3'd0,
                     S_START  = 3'd1,
                     S_DATA   = 3'd2,
                     S_PARITY = 3'd3,
                     S_STOP   = 3'd4;

    reg [2:0] state;
    reg [3:0] tick_cnt;
    reg [2:0] bit_idx;
    reg [7:0] shift_reg;
    reg       parity_bit;
    reg       stop_bit_idx;

    assign tx_busy = (state != S_IDLE);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state        <= S_IDLE;
            tick_cnt     <= 4'd0;
            bit_idx      <= 3'd0;
            shift_reg    <= 8'd0;
            parity_bit   <= 1'b0;
            stop_bit_idx <= 1'b0;
            tx_fifo_rd   <= 1'b0;
            tx_out       <= 1'b1;  // UART line idles HIGH
        end else begin
            tx_fifo_rd <= 1'b0;    // Default: single-cycle pulse

            case (state)
                S_IDLE: begin
                    tx_out       <= 1'b1;
                    tick_cnt     <= 4'd0;
                    bit_idx      <= 3'd0;
                    stop_bit_idx <= 1'b0;

                    if (tx_en && !tx_fifo_empty) begin
                        shift_reg  <= tx_data;
                        // Even parity: XOR of all data bits; Odd parity: inverted
                        parity_bit <= parity_odd ? ~(^tx_data) : (^tx_data);
                        tx_fifo_rd <= 1'b1;
                        tx_out     <= 1'b0;  // Drive start bit immediately
                        state      <= S_START;
                    end
                end

                S_START: begin
                    tx_out <= 1'b0;
                    if (tick_16x) begin
                        if (tick_cnt == 4'd15) begin
                            tick_cnt <= 4'd0;
                            bit_idx  <= 3'd0;
                            tx_out   <= shift_reg[0];
                            state    <= S_DATA;
                        end else begin
                            tick_cnt <= tick_cnt + 4'd1;
                        end
                    end
                end

                S_DATA: begin
                    tx_out <= shift_reg[0];
                    if (tick_16x) begin
                        if (tick_cnt == 4'd15) begin
                            tick_cnt  <= 4'd0;
                            shift_reg <= {1'b0, shift_reg[7:1]};
                            if (bit_idx == 3'd7) begin
                                if (parity_en) begin
                                    tx_out <= parity_bit;
                                    state  <= S_PARITY;
                                end else begin
                                    tx_out       <= 1'b1;
                                    stop_bit_idx <= 1'b0;
                                    state        <= S_STOP;
                                end
                            end else begin
                                bit_idx <= bit_idx + 3'd1;
                                tx_out  <= shift_reg[1];
                            end
                        end else begin
                            tick_cnt <= tick_cnt + 4'd1;
                        end
                    end
                end

                S_PARITY: begin
                    tx_out <= parity_bit;
                    if (tick_16x) begin
                        if (tick_cnt == 4'd15) begin
                            tick_cnt     <= 4'd0;
                            stop_bit_idx <= 1'b0;
                            tx_out       <= 1'b1;
                            state        <= S_STOP;
                        end else begin
                            tick_cnt <= tick_cnt + 4'd1;
                        end
                    end
                end

                S_STOP: begin
                    tx_out <= 1'b1;
                    if (tick_16x) begin
                        if (tick_cnt == 4'd15) begin
                            tick_cnt <= 4'd0;
                            if (stop_2bit && !stop_bit_idx) begin
                                stop_bit_idx <= 1'b1;
                            end else begin
                                state <= S_IDLE;
                            end
                        end else begin
                            tick_cnt <= tick_cnt + 4'd1;
                        end
                    end
                end

                default: begin
                    state  <= S_IDLE;
                    tx_out <= 1'b1;
                end
            endcase
        end
    end

endmodule
