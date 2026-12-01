// Lower board FPGA top: LTC2324-12 capture -> averaging -> FIFO -> I2C slave.
// The PM_* inputs come from the Cortex-M3 (battery gauge / charger status)
// through an APB register block that is vendor-SDK specific and not included.
module lower_top #(
    parameter [6:0] I2C_ADDR = 7'h42,
    parameter integer FIFO_ADDR_BITS = 10
) (
    input  wire        clk,          // 100 MHz from PLL
    input  wire        rst_n,
    // LTC2324-12 (CMOS mode, OVDD bank 2.5 V)
    output wire        adc_cnv,
    output wire        adc_sck,
    input  wire [3:0]  adc_sdo,
    // Host I2C (3.3 V bank). Top-level IO: assign sda = sda_oe ? 1'b0 : 1'bz;
    input  wire        i2c_scl,
    input  wire        i2c_sda_in,
    output wire        i2c_sda_oe,
    output wire        host_drdy_n,  // open drain, active low
    // From M3 power management
    input  wire [15:0] pm_vbat_mv,
    input  wire [7:0]  pm_soc,
    input  wire [7:0]  pm_charge_state,
    input  wire [7:0]  pm_temperature,
    input  wire [7:0]  pm_flags,
    input  wire        pm_low_battery,
    input  wire        adc_fault
);
    reg [1:0] rst_sync;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) rst_sync <= 2'b11;
        else        rst_sync <= {rst_sync[0], 1'b0};
    end
    wire rst = rst_sync[1];

    wire        ctrl_run, ctrl_tunnel, fifo_clear_pulse, soft_reset_pulse;
    wire [15:0] rate_div;
    wire [3:0]  avg_log2;
    wire [7:0]  drdy_threshold;
    wire [79:0] fifo_rd_data;
    wire [FIFO_ADDR_BITS:0] fifo_count;
    wire        fifo_pop, fifo_overflow;

    // Soft reset restarts the datapath only, so the I2C transaction that
    // requested it still completes with an ACK.
    wire dp_rst   = rst | soft_reset_pulse;
    wire dp_clear = fifo_clear_pulse;

    wire conv_start, conv_valid;
    wire signed [15:0] adc0, adc1, adc2, adc3;
    wire        avg_valid;
    wire [31:0] avg_seq;
    wire signed [15:0] avg0, avg1, avg2, avg3;

    ltc2324_if u_adc (
        .clk(clk), .rst(dp_rst), .start(conv_start),
        .adc_cnv(adc_cnv), .adc_sck(adc_sck), .adc_sdo(adc_sdo),
        .sample_valid(conv_valid),
        .ch0(adc0), .ch1(adc1), .ch2(adc2), .ch3(adc3),
        .busy()
    );

    sample_proc u_proc (
        .clk(clk), .rst(dp_rst), .run(ctrl_run), .clear(dp_clear),
        .rate_div(rate_div), .avg_log2(avg_log2),
        .conv_start(conv_start), .conv_valid(conv_valid),
        .in0(adc0), .in1(adc1), .in2(adc2), .in3(adc3),
        .out_valid(avg_valid), .out_seq(avg_seq),
        .out0(avg0), .out1(avg1), .out2(avg2), .out3(avg3)
    );

    sync_fifo #(.WIDTH(80), .ADDR_BITS(FIFO_ADDR_BITS)) u_fifo (
        .clk(clk), .rst(dp_rst), .clear(dp_clear),
        .wr_en(avg_valid),
        .wr_data({avg3, avg2, avg1, avg0, avg_seq[15:0]}),
        .rd_en(fifo_pop), .rd_data(fifo_rd_data),
        .count(fifo_count), .overflow(fifo_overflow)
    );

    reg        overflow_sticky;
    reg [31:0] latest_seq;
    reg [63:0] latest_ch;
    always @(posedge clk) begin
        if (dp_rst || dp_clear) begin
            overflow_sticky <= 1'b0;
            latest_seq <= 32'd0;
            latest_ch  <= 64'd0;
        end else begin
            if (fifo_overflow) overflow_sticky <= 1'b1;
            if (avg_valid) begin
                latest_seq <= avg_seq;
                latest_ch  <= {avg3, avg2, avg1, avg0};
            end
        end
    end

    // DRDY: active low once the FIFO holds at least DRDY_TH records.
    assign host_drdy_n = !((drdy_threshold != 0) &&
                           (fifo_count >= {{(FIFO_ADDR_BITS-7){1'b0}}, drdy_threshold}));

    i2c_slave_regs #(.I2C_ADDR(I2C_ADDR)) u_i2c (
        .clk(clk), .rst(rst),
        .scl_in(i2c_scl), .sda_in(i2c_sda_in), .sda_oe(i2c_sda_oe),
        .ctrl_run(ctrl_run), .ctrl_tunnel(ctrl_tunnel),
        .fifo_clear_pulse(fifo_clear_pulse), .soft_reset_pulse(soft_reset_pulse),
        .rate_div(rate_div), .avg_log2(avg_log2), .drdy_threshold(drdy_threshold),
        .fifo_data(fifo_rd_data), .fifo_count(fifo_count[10:0]), .fifo_pop(fifo_pop),
        .fifo_overflow_sticky(overflow_sticky),
        .latest_seq(latest_seq), .latest_ch(latest_ch),
        .adc_fault(adc_fault),
        .pm_vbat_mv(pm_vbat_mv), .pm_soc(pm_soc), .pm_charge_state(pm_charge_state),
        .pm_temperature(pm_temperature), .pm_flags(pm_flags),
        .pm_low_battery(pm_low_battery)
    );
endmodule
