// Conversion scheduler and 2^n averaging.
//   conversion period = (rate_div + 1) * CLKS_PER_BASE clk cycles,
//   clamped to MIN_PERIOD. With 100 MHz clk and CLKS_PER_BASE = 50 the base
//   rate is 2 Msps, matching the host-side RATE_DIV definition.
//   One output sample = arithmetic mean of 2^avg_log2 conversions.
module sample_proc #(
    parameter integer CLKS_PER_BASE = 50,
    parameter integer MIN_PERIOD    = 80
) (
    input  wire               clk,
    input  wire               rst,
    input  wire               run,
    input  wire               clear,       // restart averaging and sequence
    input  wire [15:0]        rate_div,
    input  wire [3:0]         avg_log2,    // 0..8
    // ADC interface
    output reg                conv_start,
    input  wire               conv_valid,
    input  wire signed [15:0] in0,
    input  wire signed [15:0] in1,
    input  wire signed [15:0] in2,
    input  wire signed [15:0] in3,
    // Averaged output
    output reg                out_valid,
    output reg [31:0]         out_seq,
    output reg signed [15:0]  out0,
    output reg signed [15:0]  out1,
    output reg signed [15:0]  out2,
    output reg signed [15:0]  out3
);
    reg [31:0] period_counter;
    reg [31:0] seq;
    reg [8:0]  avg_count;
    reg signed [24:0] acc0, acc1, acc2, acc3;

    wire [31:0] raw_period = (rate_div + 32'd1) * CLKS_PER_BASE;
    wire [31:0] period = (raw_period < MIN_PERIOD) ? MIN_PERIOD : raw_period;
    wire [3:0]  avg_n = (avg_log2 > 4'd8) ? 4'd8 : avg_log2;
    wire [8:0]  avg_target = 9'd1 << avg_n;

    wire signed [24:0] sum0 = acc0 + in0;
    wire signed [24:0] sum1 = acc1 + in1;
    wire signed [24:0] sum2 = acc2 + in2;
    wire signed [24:0] sum3 = acc3 + in3;

    always @(posedge clk) begin
        if (rst || clear) begin
            period_counter <= 32'd0;
            seq            <= 32'd0;
            avg_count      <= 9'd0;
            acc0 <= 0; acc1 <= 0; acc2 <= 0; acc3 <= 0;
            conv_start     <= 1'b0;
            out_valid      <= 1'b0;
            out_seq        <= 32'd0;
            out0 <= 0; out1 <= 0; out2 <= 0; out3 <= 0;
        end else begin
            conv_start <= 1'b0;
            out_valid  <= 1'b0;

            if (run) begin
                if (period_counter == 32'd0) begin
                    conv_start     <= 1'b1;
                    period_counter <= period - 1'b1;
                end else begin
                    period_counter <= period_counter - 1'b1;
                end
            end else begin
                period_counter <= 32'd0;
            end

            if (conv_valid) begin
                if (avg_count + 1'b1 == avg_target) begin
                    out0      <= sum0 >>> avg_n;
                    out1      <= sum1 >>> avg_n;
                    out2      <= sum2 >>> avg_n;
                    out3      <= sum3 >>> avg_n;
                    out_seq   <= seq;
                    out_valid <= 1'b1;
                    seq       <= seq + 1'b1;
                    avg_count <= 9'd0;
                    acc0 <= 0; acc1 <= 0; acc2 <= 0; acc3 <= 0;
                end else begin
                    acc0 <= sum0; acc1 <= sum1; acc2 <= sum2; acc3 <= sum3;
                    avg_count <= avg_count + 1'b1;
                end
            end
        end
    end
endmodule
