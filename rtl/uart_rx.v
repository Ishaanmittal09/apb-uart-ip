// =============================================================================
// Module: uart_rx
// Description: Synthesizable UART Receiver FSM with 2-FF input synchronizer
//              and 16x oversampling midpoint sampling.
//              Detects false start glitches, parity errors, and framing errors.
// =============================================================================
`timescale 1ns/1ps

module uart_rx (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       rx_en,
    input  wire       tick_16x,
    input  wire       parity_en,
    input  wire       parity_odd,
    input  wire       stop_2bit,
    input  wire       rx_in,
    output reg  [7:0] rx_data,
    output reg        rx_valid,
    output reg        parity_err,
    output reg        frame_err,
    output wire       rx_busy
);
    localparam [2:0] S_IDLE   = 3'd0,
                     S_START  = 3'd1,
                     S_DATA   = 3'd2,
                     S_PARITY = 3'd3,
                     S_STOP   = 3'd4;

    // 2-FF synchronizer for asynchronous rx_in
    reg rx_sync1;
    reg rx_sync2;
    reg rx_prev;

    wire rx_falling = rx_prev && !rx_sync2;

    reg [2:0] state;
    reg [3:0] tick_cnt;
    reg [2:0] bit_idx;
    reg [7:0] shift_reg;
    reg       parity_err_lat;
    reg       stop_bit_idx;

    assign rx_busy = (state != S_IDLE);

    // Input synchronizer (reset to 1 because UART line idles HIGH)
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_sync1 <= 1'b1;
            rx_sync2 <= 1'b1;
            rx_prev  <= 1'b1;
        end else begin
            rx_sync1 <= rx_in;
            rx_sync2 <= rx_sync1;
            rx_prev  <= rx_sync2;
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state          <= S_IDLE;
            tick_cnt       <= 4'd0;
            bit_idx        <= 3'd0;
            shift_reg      <= 8'd0;
            parity_err_lat <= 1'b0;
            stop_bit_idx   <= 1'b0;
            rx_data        <= 8'd0;
            rx_valid       <= 1'b0;
            parity_err     <= 1'b0;
            frame_err      <= 1'b0;
        end else begin
            rx_valid   <= 1'b0;
            parity_err <= 1'b0;
            frame_err  <= 1'b0;

            case (state)
                S_IDLE: begin
                    tick_cnt       <= 4'd0;
                    bit_idx        <= 3'd0;
                    parity_err_lat <= 1'b0;
                    stop_bit_idx   <= 1'b0;

                    if (rx_en && rx_falling) begin
                        state <= S_START;
                    end
                end

                S_START: begin
                    if (tick_16x) begin
                        if (tick_cnt == 4'd7) begin
                            // Midpoint of start bit: verify line is still LOW
                            if (rx_sync2 == 1'b0) begin
                                tick_cnt <= 4'd0;
                                bit_idx  <= 3'd0;
                                state    <= S_DATA;
                            end else begin
                                // False start glitch -> abort back to IDLE
                                state <= S_IDLE;
                            end
                        end else begin
                            tick_cnt <= tick_cnt + 4'd1;
                        end
                    end
                end

                S_DATA: begin
                    if (tick_16x) begin
                        if (tick_cnt == 4'd15) begin
                            tick_cnt  <= 4'd0;
                            shift_reg <= {rx_sync2, shift_reg[7:1]};
                            if (bit_idx == 3'd7) begin
                                if (parity_en) begin
                                    state <= S_PARITY;
                                end else begin
                                    stop_bit_idx <= 1'b0;
                                    state        <= S_STOP;
                                end
                            end else begin
                                bit_idx <= bit_idx + 3'd1;
                            end
                        end else begin
                            tick_cnt <= tick_cnt + 4'd1;
                        end
                    end
                end

                S_PARITY: begin
                    if (tick_16x) begin
                        if (tick_cnt == 4'd15) begin
                            tick_cnt <= 4'd0;
                            // Expected parity bit
                            if (rx_sync2 != (parity_odd ? ~(^shift_reg) : (^shift_reg))) begin
                                parity_err_lat <= 1'b1;
                            end
                            stop_bit_idx <= 1'b0;
                            state        <= S_STOP;
                        end else begin
                            tick_cnt <= tick_cnt + 4'd1;
                        end
                    end
                end

                S_STOP: begin
                    if (tick_16x) begin
                        if (tick_cnt == 4'd15) begin
                            tick_cnt <= 4'd0;
                            if (stop_2bit && !stop_bit_idx) begin
                                // Check first stop bit, then wait for second
                                if (rx_sync2 == 1'b0) begin
                                    frame_err <= 1'b1;
                                end
                                stop_bit_idx <= 1'b1;
                            end else begin
                                rx_data    <= shift_reg;
                                rx_valid   <= 1'b1;
                                parity_err <= parity_err_lat;
                                if (rx_sync2 == 1'b0) begin
                                    frame_err <= 1'b1;
                                end
                                state <= S_IDLE;
                            end
                        end else begin
                            tick_cnt <= tick_cnt + 4'd1;
                        end
                    end
                end

                default: begin
                    state <= S_IDLE;
                end
            endcase
        end
    end

endmodule
