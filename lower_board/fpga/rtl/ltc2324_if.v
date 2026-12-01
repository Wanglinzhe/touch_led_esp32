// LTC2324-12 CMOS serial interface (four SDO lanes, one per channel).
//
// Sequence per conversion (all in clk cycles):
//   CNV high for CNV_HIGH_CYCLES -> wait CONV_WAIT_CYCLES -> SCK_BITS SCK pulses
//   (SCK = clk / 2) -> idle until the next period tick.
// Data convention used here: the ADC presents the MSB before the first SCK
// rising edge and changes SDO after each SCK falling edge, so the FPGA samples
// SDO on the SCK rising edge. Confirm this against the LTC2324-12 timing
// diagram during bring-up; for long traces switch to CLKOUT-based capture.
//
// With a 100 MHz clk: 4 + 50 + 24 = 78 cycles, so the fastest period is about
// 1.28 Msps. Full 2 Msps needs a faster SCK (e.g. 200 MHz clk or DDR capture).
module ltc2324_if #(
    parameter integer CNV_HIGH_CYCLES  = 4,
    parameter integer CONV_WAIT_CYCLES = 50,
    parameter integer SCK_BITS         = 12
) (
    input  wire               clk,
    input  wire               rst,
    input  wire               start,        // one-cycle pulse, ignored while busy
    output reg                adc_cnv,
    output reg                adc_sck,
    input  wire [3:0]         adc_sdo,
    output reg                sample_valid, // one-cycle pulse
    output reg signed [15:0]  ch0,
    output reg signed [15:0]  ch1,
    output reg signed [15:0]  ch2,
    output reg signed [15:0]  ch3,
    output wire               busy
);
    localparam [1:0] S_IDLE = 2'd0, S_CNV = 2'd1, S_WAIT = 2'd2, S_SHIFT = 2'd3;

    reg [1:0]  state;
    reg [7:0]  count;
    reg [4:0]  bit_index;
    reg [SCK_BITS-1:0] shift0, shift1, shift2, shift3;

    assign busy = (state != S_IDLE);

    always @(posedge clk) begin
        if (rst) begin
            state        <= S_IDLE;
            count        <= 8'd0;
            bit_index    <= 5'd0;
            adc_cnv      <= 1'b0;
            adc_sck      <= 1'b0;
            sample_valid <= 1'b0;
            shift0 <= 0; shift1 <= 0; shift2 <= 0; shift3 <= 0;
            ch0 <= 16'sd0; ch1 <= 16'sd0; ch2 <= 16'sd0; ch3 <= 16'sd0;
        end else begin
            sample_valid <= 1'b0;
            case (state)
            S_IDLE: begin
                adc_sck <= 1'b0;
                if (start) begin
                    adc_cnv <= 1'b1;
                    count   <= CNV_HIGH_CYCLES - 1;
                    state   <= S_CNV;
                end
            end
            S_CNV: begin
                if (count == 0) begin
                    adc_cnv <= 1'b0;
                    count   <= CONV_WAIT_CYCLES - 1;
                    state   <= S_WAIT;
                end else begin
                    count <= count - 1'b1;
                end
            end
            S_WAIT: begin
                if (count == 0) begin
                    bit_index <= 5'd0;
                    state     <= S_SHIFT;
                end else begin
                    count <= count - 1'b1;
                end
            end
            S_SHIFT: begin
                if (!adc_sck) begin
                    // Rising edge: sample all four lanes.
                    adc_sck <= 1'b1;
                    shift0  <= {shift0[SCK_BITS-2:0], adc_sdo[0]};
                    shift1  <= {shift1[SCK_BITS-2:0], adc_sdo[1]};
                    shift2  <= {shift2[SCK_BITS-2:0], adc_sdo[2]};
                    shift3  <= {shift3[SCK_BITS-2:0], adc_sdo[3]};
                end else begin
                    adc_sck <= 1'b0;
                    if (bit_index == SCK_BITS - 1) begin
                        // Two's complement, sign-extend to 16 bits.
                        ch0 <= {{(16-SCK_BITS){shift0[SCK_BITS-1]}}, shift0};
                        ch1 <= {{(16-SCK_BITS){shift1[SCK_BITS-1]}}, shift1};
                        ch2 <= {{(16-SCK_BITS){shift2[SCK_BITS-1]}}, shift2};
                        ch3 <= {{(16-SCK_BITS){shift3[SCK_BITS-1]}}, shift3};
                        sample_valid <= 1'b1;
                        state        <= S_IDLE;
                    end else begin
                        bit_index <= bit_index + 1'b1;
                    end
                end
            end
            endcase
        end
    end
endmodule
