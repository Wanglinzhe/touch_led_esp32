`timescale 1ns/1ps
// Self-checking testbench: LTC2324 behavioral model + I2C master BFM (400 kHz)
// against lower_top. Run: see lower_board/fpga/sim/run_sim.sh
module tb_lower_top;
    reg clk = 1'b0;
    always #5 clk = ~clk;          // 100 MHz

    reg rst_n = 1'b0;

    // ---------------- I2C bus (open drain with pull-up) ----------------
    reg  m_scl = 1'b1;
    reg  m_sda_oe = 1'b0;
    wire s_sda_oe;
    wire sda = !(m_sda_oe || s_sda_oe);

    // ---------------- ADC model ----------------
    wire adc_cnv, adc_sck;
    reg  [3:0] adc_sdo = 4'b0;
    integer conv_idx = 0;
    integer bit_ptr = 11;
    reg [11:0] code [0:3];
    integer k;

    function [11:0] model_code;
        input integer conv;
        input integer ch;
        integer base;
        begin
            base = ((conv * 7) % 1800) - 900;
            model_code = base + ch * 100;
        end
    endfunction

    always @(posedge adc_cnv) begin
        for (k = 0; k < 4; k = k + 1) code[k] = model_code(conv_idx, k);
        conv_idx = conv_idx + 1;
        bit_ptr = 11;
        for (k = 0; k < 4; k = k + 1) adc_sdo[k] = code[k][11];
    end
    always @(negedge adc_sck) begin
        if (bit_ptr > 0) begin
            bit_ptr = bit_ptr - 1;
            for (k = 0; k < 4; k = k + 1) adc_sdo[k] = code[k][bit_ptr];
        end
    end

    wire drdy_n;

    lower_top dut (
        .clk(clk), .rst_n(rst_n),
        .adc_cnv(adc_cnv), .adc_sck(adc_sck), .adc_sdo(adc_sdo),
        .i2c_scl(m_scl), .i2c_sda_in(sda), .i2c_sda_oe(s_sda_oe),
        .host_drdy_n(drdy_n),
        .pm_vbat_mv(16'd3912), .pm_soc(8'd77), .pm_charge_state(8'd1),
        .pm_temperature(8'hFD), .pm_flags(8'h5A), .pm_low_battery(1'b0),
        .adc_fault(1'b0)
    );

    // ---------------- I2C master BFM ----------------
    localparam QP = 625;           // quarter period for 400 kHz
    integer errors = 0;

    task i2c_start;
        begin
            m_sda_oe = 1'b0; m_scl = 1'b1; #(QP);
            m_sda_oe = 1'b1; #(QP);         // SDA falls while SCL high
            m_scl = 1'b0; #(QP);
        end
    endtask

    task i2c_repeated_start;
        begin
            m_sda_oe = 1'b0; #(QP);
            m_scl = 1'b1; #(QP);
            m_sda_oe = 1'b1; #(QP);
            m_scl = 1'b0; #(QP);
        end
    endtask

    task i2c_stop;
        begin
            m_sda_oe = 1'b1; #(QP);
            m_scl = 1'b1; #(QP);
            m_sda_oe = 1'b0; #(2*QP);       // SDA rises while SCL high
        end
    endtask

    task i2c_write_byte;
        input  [7:0] data;
        output       acked;
        integer i;
        begin
            for (i = 7; i >= 0; i = i - 1) begin
                m_sda_oe = !data[i]; #(QP);
                m_scl = 1'b1; #(2*QP);
                m_scl = 1'b0; #(QP);
            end
            m_sda_oe = 1'b0; #(QP);
            m_scl = 1'b1; #(QP);
            acked = !sda;
            #(QP);
            m_scl = 1'b0; #(QP);
        end
    endtask

    task i2c_read_byte;
        input        send_ack;
        output [7:0] data;
        integer i;
        begin
            m_sda_oe = 1'b0;
            for (i = 7; i >= 0; i = i - 1) begin
                #(QP);
                m_scl = 1'b1; #(QP);
                data[i] = sda;
                #(QP);
                m_scl = 1'b0; #(QP);
            end
            m_sda_oe = send_ack; #(QP);
            m_scl = 1'b1; #(2*QP);
            m_scl = 1'b0; #(QP);
            m_sda_oe = 1'b0;
        end
    endtask

    reg [7:0] rx [0:700];

    task reg_write;
        input [7:0] reg_addr;
        input integer count;     // bytes taken from tx_buf
        integer i;
        reg ack;
        begin
            i2c_start();
            i2c_write_byte({7'h42, 1'b0}, ack);
            if (!ack) begin $display("ERROR: no ACK on write address"); errors = errors + 1; end
            i2c_write_byte(reg_addr, ack);
            for (i = 0; i < count; i = i + 1) begin
                i2c_write_byte(tx_buf[i], ack);
                if (!ack) begin $display("ERROR: no ACK on data byte %0d", i); errors = errors + 1; end
            end
            i2c_stop();
        end
    endtask

    reg [7:0] tx_buf [0:15];

    // Write `prefix_len` bytes (reg + args), repeated start, read `count` bytes.
    task reg_read;
        input integer prefix_len;
        input integer count;
        integer i;
        reg ack;
        reg [7:0] b;
        begin
            i2c_start();
            i2c_write_byte({7'h42, 1'b0}, ack);
            if (!ack) begin $display("ERROR: no ACK on address"); errors = errors + 1; end
            for (i = 0; i < prefix_len; i = i + 1) i2c_write_byte(tx_buf[i], ack);
            i2c_repeated_start();
            i2c_write_byte({7'h42, 1'b1}, ack);
            if (!ack) begin $display("ERROR: no ACK on read address"); errors = errors + 1; end
            for (i = 0; i < count; i = i + 1) begin
                i2c_read_byte(i != count - 1, b);
                rx[i] = b;
            end
            i2c_stop();
        end
    endtask

    function [15:0] crc16;
        input integer length;
        integer i, j;
        reg [15:0] c;
        begin
            c = 16'hFFFF;
            for (i = 0; i < length; i = i + 1) begin
                c = c ^ {rx[i], 8'h00};
                for (j = 0; j < 8; j = j + 1)
                    c = c[15] ? ((c << 1) ^ 16'h1021) : (c << 1);
            end
            crc16 = c;
        end
    endfunction

    task check_crc;
        input integer body_len;
        input [8*16-1:0] what;
        reg [15:0] crc_expected;
        begin
            crc_expected = crc16(body_len);
            if ({rx[body_len], rx[body_len + 1]} !== crc_expected) begin
                $display("ERROR: %0s CRC got %h%h expected %h", what, rx[body_len],
                         rx[body_len + 1], crc_expected);
                errors = errors + 1;
            end
        end
    endtask

    function integer s16;
        input [15:0] v;
        begin
            s16 = (v[15]) ? (v - 65536) : v;
        end
    endfunction

    // Verify one burst: returns valid count, checks CRC, padding, data relations.
    integer next_seq;
    task check_burst;
        input integer requested;
        input integer expect_min;
        input integer averaged;
        integer n, r, base, seq, c0, c1, c2, c3, prev_c0, diff;
        begin
            check_crc(1 + requested * 10, "burst");
            n = rx[0];
            if (n < expect_min || n > requested) begin
                $display("ERROR: burst count %0d not in [%0d,%0d]", n, expect_min, requested);
                errors = errors + 1;
            end
            prev_c0 = 0;
            for (r = 0; r < requested; r = r + 1) begin
                base = 1 + r * 10;
                seq = {rx[base + 1], rx[base]};
                c0 = s16({rx[base + 3], rx[base + 2]});
                c1 = s16({rx[base + 5], rx[base + 4]});
                c2 = s16({rx[base + 7], rx[base + 6]});
                c3 = s16({rx[base + 9], rx[base + 8]});
                if (r < n) begin
                    if (seq != (next_seq & 16'hFFFF)) begin
                        $display("ERROR: seq %0d expected %0d", seq, next_seq);
                        errors = errors + 1;
                    end
                    next_seq = next_seq + 1;
                    if (c1 != c0 + 100 || c2 != c0 + 200 || c3 != c0 + 300) begin
                        $display("ERROR: channel relation broken: %0d %0d %0d %0d", c0, c1, c2, c3);
                        errors = errors + 1;
                    end
                    if (!averaged && r > 0) begin
                        diff = c0 - prev_c0;
                        if (diff != 7 && diff != 7 - 1800) begin
                            $display("ERROR: ch0 step %0d (prev %0d now %0d)", diff, prev_c0, c0);
                            errors = errors + 1;
                        end
                    end
                    prev_c0 = c0;
                end else if (seq != 0 || c0 != 0 || c1 != 0 || c2 != 0 || c3 != 0) begin
                    $display("ERROR: padding record %0d not zero", r);
                    errors = errors + 1;
                end
            end
            $display("burst: requested=%0d valid=%0d next_seq=%0d", requested, n, next_seq);
        end
    endtask

    integer count_now;

    initial begin
        $timeformat(-6, 1, " us", 10);
        #200 rst_n = 1'b1;
        #2000;

        // 1. WHO_AM_I + FW_VER
        tx_buf[0] = 8'h00;
        reg_read(1, 2);
        if (rx[0] !== 8'hA7 || rx[1] !== 8'h10) begin
            $display("ERROR: WHO_AM_I/FW_VER = %h %h", rx[0], rx[1]); errors = errors + 1;
        end else $display("WHO_AM_I ok");

        // 2. RATE_DIV = 199 (10 kS/s), AVG = 0, DRDY_TH = 8
        tx_buf[0] = 8'd199; tx_buf[1] = 8'd0; tx_buf[2] = 8'd0; tx_buf[3] = 8'd8;
        reg_write(8'h04, 4);
        tx_buf[0] = 8'h04;
        reg_read(1, 4);
        if (rx[0] !== 8'd199 || rx[1] !== 8'd0 || rx[2] !== 8'd0 || rx[3] !== 8'd8) begin
            $display("ERROR: settings readback %h %h %h %h", rx[0], rx[1], rx[2], rx[3]);
            errors = errors + 1;
        end

        // 3. RUN + FIFO_CLEAR
        if (drdy_n !== 1'b1) begin $display("ERROR: DRDY low before run"); errors = errors + 1; end
        tx_buf[0] = 8'h03;
        reg_write(8'h03, 1);
        #(1000_000);    // 1 ms -> about 10 samples

        // 4. STATUS + FIFO_COUNT
        tx_buf[0] = 8'h02;
        reg_read(1, 8);
        count_now = {rx[7], rx[6]};
        $display("status=%h fifo_count=%0d drdy_n=%b", rx[0], count_now, drdy_n);
        if ((rx[0] & 8'h05) != 8'h05 || count_now < 8) begin
            $display("ERROR: status/count unexpected"); errors = errors + 1;
        end
        if (drdy_n !== 1'b0) begin $display("ERROR: DRDY not asserted"); errors = errors + 1; end

        // 5/6. Two bursts of 8, sequence continues
        next_seq = 0;
        tx_buf[0] = 8'h20; tx_buf[1] = 8'd8;
        reg_read(2, 1 + 8 * 10 + 2);
        check_burst(8, 8, 0);
        reg_read(2, 1 + 8 * 10 + 2);
        check_burst(8, 8, 0);

        // 7. Large burst with fewer records available -> zero padding
        tx_buf[0] = 8'h20; tx_buf[1] = 8'd64;
        reg_read(2, 1 + 64 * 10 + 2);
        check_burst(64, 1, 0);

        // 8. LATEST with CRC
        tx_buf[0] = 8'h10;
        reg_read(1, 14);
        check_crc(12, "latest");
        if (s16({rx[7], rx[6]}) != s16({rx[5], rx[4]}) + 100) begin
            $display("ERROR: latest channels inconsistent"); errors = errors + 1;
        end

        // 9. POWER with CRC
        tx_buf[0] = 8'h30;
        reg_read(1, 8);
        check_crc(6, "power");
        if ({rx[1], rx[0]} != 16'd3912 || rx[2] != 77 || rx[3] != 1 ||
            rx[4] != 8'hFD || rx[5] != 8'h5A) begin
            $display("ERROR: power fields %h %h %h %h %h %h",
                     rx[0], rx[1], rx[2], rx[3], rx[4], rx[5]);
            errors = errors + 1;
        end

        // 10. Averaging x4, restart sequence
        tx_buf[0] = 8'd2;
        reg_write(8'h06, 1);
        tx_buf[0] = 8'h03;
        reg_write(8'h03, 1);
        #(2000_000);    // 2 ms -> 20 conversions / 4 = about 5 samples
        next_seq = 0;
        tx_buf[0] = 8'h20; tx_buf[1] = 8'd4;
        reg_read(2, 1 + 4 * 10 + 2);
        check_burst(4, 4, 1);

        // 11. Wrong address must be NACKed
        begin : nack_test
            reg ack;
            i2c_start();
            i2c_write_byte({7'h43, 1'b0}, ack);
            i2c_stop();
            if (ack) begin $display("ERROR: foreign address ACKed"); errors = errors + 1; end
        end

        // 12. STOP sampling, FIFO clear, count must stay 0
        tx_buf[0] = 8'h02;
        reg_write(8'h03, 1);   // CTRL = FIFO_CLEAR, RUN = 0
        #(500_000);
        tx_buf[0] = 8'h02;
        reg_read(1, 8);
        if ({rx[7], rx[6]} != 0 || (rx[0] & 8'h04)) begin
            $display("ERROR: not stopped, status=%h count=%0d", rx[0], {rx[7], rx[6]});
            errors = errors + 1;
        end

        if (errors == 0) $display("TB PASS");
        else             $display("TB FAIL: %0d error(s)", errors);
        $finish;
    end

    initial begin
        #(50_000_000);
        $display("TB FAIL: timeout");
        $finish;
    end
endmodule
