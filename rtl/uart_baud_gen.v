// =============================================================================
// Module: uart_baud_gen
// Description: Programmable 16x oversampling baud-rate tick generator.
//              Generates a single-cycle clock-enable pulse (tick_16x) every
//              (baud_div + 1) clock cycles:
//                  baud_rate = f_clk / (16 * (baud_div + 1))
//              Uses clock-enable pulses (no gated clocks) for clean synthesis.
// =============================================================================
`timescale 1ns/1ps

module uart_baud_gen (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        enable,
    input  wire [15:0] baud_div,
    output reg         tick_16x
);
    reg [15:0] counter;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            counter  <= 16'd0;
            tick_16x <= 1'b0;
        end else if (!enable) begin
            counter  <= 16'd0;
            tick_16x <= 1'b0;
        end else begin
            if (counter >= baud_div) begin
                counter  <= 16'd0;
                tick_16x <= 1'b1;
            end else begin
                counter  <= counter + 16'd1;
                tick_16x <= 1'b0;
            end
        end
    end

endmodule
