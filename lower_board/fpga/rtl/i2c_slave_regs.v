// I2C slave + register file for the lower board (protocol: main/lower_link_protocol.h).
//
// - 7-bit address I2C_ADDR, standard/fast mode, no clock stretching.
// - SCL/SDA are oversampled by clk (>= 50 MHz recommended) through a 3-stage
//   synchronizer and a GLITCH_CYCLES majority filter (~50 ns spike rejection).
// - Every read transaction snapshots STATUS/FIFO_COUNT/LATEST/POWER at the
//   address phase so multi-byte values are coherent.
// - CRC16-CCITT-FALSE is accumulated over the bytes sent in the current read
//   transaction. LATEST (start at 0x10) and POWER (start at 0x30) therefore
//   carry a valid CRC only when the read starts at those registers, which is
//   what the host driver does.
// - FIFO burst: write [0x20, N], repeated-start read 1 + 10*N + 2 bytes.
// - TUNNEL_TX/RX are reserved for the M3 firmware path; this RTL returns
//   len = 0 on TUNNEL_RX and ignores TUNNEL_TX writes.
module i2c_slave_regs #(
    parameter [6:0] I2C_ADDR      = 7'h42,
    parameter [7:0] WHO_AM_I      = 8'hA7,
    parameter [7:0] FW_VER        = 8'h10,
    parameter integer GLITCH_CYCLES = 5
) (
    input  wire        clk,
    input  wire        rst,
    // I2C pins (open drain: drive low when sda_oe = 1)
    input  wire        scl_in,
    input  wire        sda_in,
    output reg         sda_oe,
    // Control outputs
    output reg         ctrl_run,
    output reg         ctrl_tunnel,
    output reg         fifo_clear_pulse,
    output reg         soft_reset_pulse,
    output reg  [15:0] rate_div,
    output reg  [3:0]  avg_log2,
    output reg  [7:0]  drdy_threshold,
    // FIFO (show-ahead), record = {ch3, ch2, ch1, ch0, seq16}
    input  wire [79:0] fifo_data,
    input  wire [10:0] fifo_count,
    output reg         fifo_pop,
    input  wire        fifo_overflow_sticky,
    // Latest sample
    input  wire [31:0] latest_seq,
    input  wire [63:0] latest_ch,     // {ch3, ch2, ch1, ch0}
    // Status / power, written by the M3 through its register port
    input  wire        adc_fault,
    input  wire [15:0] pm_vbat_mv,
    input  wire [7:0]  pm_soc,
    input  wire [7:0]  pm_charge_state,
    input  wire [7:0]  pm_temperature,
    input  wire [7:0]  pm_flags,
    input  wire        pm_low_battery
);
    // ------------------------------------------------------------------
    // Register addresses
    // ------------------------------------------------------------------
    localparam [7:0] R_WHO_AM_I   = 8'h00, R_FW_VER = 8'h01, R_STATUS = 8'h02,
                     R_CTRL       = 8'h03, R_RATE_L = 8'h04, R_RATE_H = 8'h05,
                     R_AVG        = 8'h06, R_DRDY_TH = 8'h07,
                     R_COUNT_L    = 8'h08, R_COUNT_H = 8'h09,
                     R_LATEST     = 8'h10, R_LATEST_CRC_H = 8'h1C, R_LATEST_CRC_L = 8'h1D,
                     R_FIFO_DATA  = 8'h20,
                     R_POWER      = 8'h30, R_POWER_CRC_H = 8'h36, R_POWER_CRC_L = 8'h37,
                     R_TUNNEL_TX  = 8'h70, R_TUNNEL_RX = 8'h71;
    localparam [7:0] MAX_BURST = 8'd64;

    // ------------------------------------------------------------------
    // Synchronizer + glitch filter
    // ------------------------------------------------------------------
    reg [2:0] scl_sync, sda_sync;
    reg [3:0] scl_cnt, sda_cnt;
    reg scl_f, sda_f, scl_prev, sda_prev;

    always @(posedge clk) begin
        if (rst) begin
            scl_sync <= 3'b111; sda_sync <= 3'b111;
            scl_cnt <= 0; sda_cnt <= 0;
            scl_f <= 1'b1; sda_f <= 1'b1;
            scl_prev <= 1'b1; sda_prev <= 1'b1;
        end else begin
            scl_sync <= {scl_sync[1:0], scl_in};
            sda_sync <= {sda_sync[1:0], sda_in};
            if (scl_sync[2] != scl_f) begin
                if (scl_cnt == GLITCH_CYCLES - 1) begin scl_f <= scl_sync[2]; scl_cnt <= 0; end
                else scl_cnt <= scl_cnt + 1'b1;
            end else scl_cnt <= 0;
            if (sda_sync[2] != sda_f) begin
                if (sda_cnt == GLITCH_CYCLES - 1) begin sda_f <= sda_sync[2]; sda_cnt <= 0; end
                else sda_cnt <= sda_cnt + 1'b1;
            end else sda_cnt <= 0;
            scl_prev <= scl_f;
            sda_prev <= sda_f;
        end
    end

    wire scl_rise  = scl_f && !scl_prev;
    wire scl_fall  = !scl_f && scl_prev;
    wire start_det = scl_f && scl_prev && sda_prev && !sda_f;
    wire stop_det  = scl_f && scl_prev && !sda_prev && sda_f;

    // ------------------------------------------------------------------
    // CRC16-CCITT-FALSE, one byte per call
    // ------------------------------------------------------------------
    function [15:0] crc16_byte;
        input [15:0] crc_in;
        input [7:0]  data;
        integer i;
        reg [15:0] c;
        begin
            c = crc_in ^ {data, 8'h00};
            for (i = 0; i < 8; i = i + 1)
                c = c[15] ? ((c << 1) ^ 16'h1021) : (c << 1);
            crc16_byte = c;
        end
    endfunction

    // ------------------------------------------------------------------
    // Snapshot taken at the address phase of each read
    // ------------------------------------------------------------------
    reg [7:0]  snap_status;
    reg [15:0] snap_count;
    reg [31:0] snap_seq;
    reg [63:0] snap_ch;
    reg [15:0] snap_vbat;
    reg [7:0]  snap_soc, snap_chg, snap_temp, snap_flags;

    wire [7:0] live_status = {2'b00, adc_fault, pm_low_battery,
                              (pm_charge_state == 8'd1), ctrl_run,
                              fifo_overflow_sticky, (fifo_count != 0)};

    // ------------------------------------------------------------------
    // Protocol state
    // ------------------------------------------------------------------
    localparam [2:0] ST_IDLE = 3'd0, ST_ADDR = 3'd1, ST_ADDR_ACK = 3'd2,
                     ST_WRITE = 3'd3, ST_WRITE_ACK = 3'd4,
                     ST_READ = 3'd5, ST_READ_ACK = 3'd6;

    reg [2:0]  state;
    reg [3:0]  bit_count;
    reg [7:0]  shift;
    reg        rw;
    reg        first_write_byte;
    reg [7:0]  pointer;
    reg [7:0]  burst_req;      // N from the last [0x20, N] write
    reg        master_ack;
    reg [15:0] crc;
    reg [15:0] crc_hold;

    // FIFO burst read state
    reg [1:0]  burst_phase;    // 0 count, 1 records, 2 crc hi, 3 crc lo/done
    reg [7:0]  burst_n;        // valid records in this burst
    reg [7:0]  burst_total;    // requested records N
    reg [7:0]  burst_rec;
    reg [3:0]  burst_off;
    reg        burst_done;

    // Byte source for normal registers
    reg [7:0] reg_byte;
    always @(*) begin
        case (pointer)
        R_WHO_AM_I: reg_byte = WHO_AM_I;
        R_FW_VER:   reg_byte = FW_VER;
        R_STATUS:   reg_byte = snap_status;
        R_CTRL:     reg_byte = {5'd0, ctrl_tunnel, 1'b0, ctrl_run};
        R_RATE_L:   reg_byte = rate_div[7:0];
        R_RATE_H:   reg_byte = rate_div[15:8];
        R_AVG:      reg_byte = {4'd0, avg_log2};
        R_DRDY_TH:  reg_byte = drdy_threshold;
        R_COUNT_L:  reg_byte = snap_count[7:0];
        R_COUNT_H:  reg_byte = snap_count[15:8];
        8'h10: reg_byte = snap_seq[7:0];
        8'h11: reg_byte = snap_seq[15:8];
        8'h12: reg_byte = snap_seq[23:16];
        8'h13: reg_byte = snap_seq[31:24];
        8'h14: reg_byte = snap_ch[7:0];
        8'h15: reg_byte = snap_ch[15:8];
        8'h16: reg_byte = snap_ch[23:16];
        8'h17: reg_byte = snap_ch[31:24];
        8'h18: reg_byte = snap_ch[39:32];
        8'h19: reg_byte = snap_ch[47:40];
        8'h1A: reg_byte = snap_ch[55:48];
        8'h1B: reg_byte = snap_ch[63:56];
        R_LATEST_CRC_H: reg_byte = crc[15:8];
        R_LATEST_CRC_L: reg_byte = crc_hold[7:0];
        8'h30: reg_byte = snap_vbat[7:0];
        8'h31: reg_byte = snap_vbat[15:8];
        8'h32: reg_byte = snap_soc;
        8'h33: reg_byte = snap_chg;
        8'h34: reg_byte = snap_temp;
        8'h35: reg_byte = snap_flags;
        R_POWER_CRC_H: reg_byte = crc[15:8];
        R_POWER_CRC_L: reg_byte = crc_hold[7:0];
        R_TUNNEL_RX:   reg_byte = 8'h00;   // no frame pending (M3 path)
        default:       reg_byte = 8'hFF;
        endcase
    end

    // Byte source for FIFO burst
    reg [7:0] fifo_byte;
    always @(*) begin
        case (burst_off)
        4'd0: fifo_byte = fifo_data[7:0];
        4'd1: fifo_byte = fifo_data[15:8];
        4'd2: fifo_byte = fifo_data[23:16];
        4'd3: fifo_byte = fifo_data[31:24];
        4'd4: fifo_byte = fifo_data[39:32];
        4'd5: fifo_byte = fifo_data[47:40];
        4'd6: fifo_byte = fifo_data[55:48];
        4'd7: fifo_byte = fifo_data[63:56];
        4'd8: fifo_byte = fifo_data[71:64];
        default: fifo_byte = fifo_data[79:72];
        endcase
    end

    reg [7:0] burst_byte;
    always @(*) begin
        if (burst_done)                   burst_byte = 8'hFF;
        else if (burst_phase == 2'd0)     burst_byte = burst_n;
        else if (burst_phase == 2'd1)     burst_byte = (burst_rec < burst_n) ? fifo_byte : 8'h00;
        else if (burst_phase == 2'd2)     burst_byte = crc[15:8];
        else                              burst_byte = crc_hold[7:0];
    end

    wire       in_burst = (pointer == R_FIFO_DATA);
    wire [7:0] next_tx  = in_burst ? burst_byte : reg_byte;

    // Load `next_tx` into the shift register and advance the byte source.
    task load_next_byte;
        begin
            shift  <= next_tx;
            sda_oe <= ~next_tx[7];
            if (in_burst) begin
                if (!burst_done) begin
                    case (burst_phase)
                    2'd0: begin
                        crc <= crc16_byte(crc, next_tx);
                        burst_phase <= (burst_total == 0) ? 2'd2 : 2'd1;
                        burst_rec <= 0;
                        burst_off <= 0;
                    end
                    2'd1: begin
                        crc <= crc16_byte(crc, next_tx);
                        if (burst_off == 4'd9) begin
                            burst_off <= 0;
                            if (burst_rec < burst_n) fifo_pop <= 1'b1;
                            if (burst_rec + 1'b1 == burst_total) burst_phase <= 2'd2;
                            burst_rec <= burst_rec + 1'b1;
                        end else begin
                            burst_off <= burst_off + 1'b1;
                        end
                    end
                    2'd2: begin
                        crc_hold <= crc;
                        burst_phase <= 2'd3;
                    end
                    default: burst_done <= 1'b1;
                    endcase
                end
            end else begin
                if (pointer == R_LATEST_CRC_H || pointer == R_POWER_CRC_H)
                    crc_hold <= crc;
                else if (pointer != R_LATEST_CRC_L && pointer != R_POWER_CRC_L)
                    crc <= crc16_byte(crc, next_tx);
                if (pointer != R_TUNNEL_RX)
                    pointer <= pointer + 1'b1;
            end
        end
    endtask

    // Register write side effects
    task write_register;
        input [7:0] addr;
        input [7:0] data;
        begin
            case (addr)
            R_CTRL: begin
                ctrl_run         <= data[0];
                fifo_clear_pulse <= data[1];
                ctrl_tunnel      <= data[2];
                soft_reset_pulse <= data[7];
            end
            R_RATE_L:  rate_div[7:0]  <= data;
            R_RATE_H:  rate_div[15:8] <= data;
            R_AVG:     avg_log2 <= (data[3:0] > 4'd8) ? 4'd8 : data[3:0];
            R_DRDY_TH: drdy_threshold <= data;
            default: ;
            endcase
        end
    endtask

    always @(posedge clk) begin
        if (rst) begin
            state <= ST_IDLE;
            bit_count <= 0;
            shift <= 0;
            rw <= 1'b0;
            first_write_byte <= 1'b0;
            pointer <= 8'h00;
            burst_req <= 8'd1;
            master_ack <= 1'b0;
            sda_oe <= 1'b0;
            crc <= 16'hFFFF;
            crc_hold <= 16'hFFFF;
            burst_phase <= 0; burst_n <= 0; burst_total <= 0;
            burst_rec <= 0; burst_off <= 0; burst_done <= 1'b0;
            ctrl_run <= 1'b0;
            ctrl_tunnel <= 1'b0;
            fifo_clear_pulse <= 1'b0;
            soft_reset_pulse <= 1'b0;
            rate_div <= 16'd155;
            avg_log2 <= 4'd3;
            drdy_threshold <= 8'd32;
            fifo_pop <= 1'b0;
            snap_status <= 0; snap_count <= 0; snap_seq <= 0; snap_ch <= 0;
            snap_vbat <= 0; snap_soc <= 0; snap_chg <= 0; snap_temp <= 0; snap_flags <= 0;
        end else begin
            fifo_pop <= 1'b0;
            fifo_clear_pulse <= 1'b0;
            soft_reset_pulse <= 1'b0;

            if (start_det) begin
                state <= ST_ADDR;
                bit_count <= 0;
                sda_oe <= 1'b0;
            end else if (stop_det) begin
                state <= ST_IDLE;
                sda_oe <= 1'b0;
            end else begin
                case (state)
                ST_ADDR, ST_WRITE: begin
                    if (scl_rise) begin
                        shift <= {shift[6:0], sda_f};
                        bit_count <= bit_count + 1'b1;
                    end else if (scl_fall && bit_count == 4'd8) begin
                        bit_count <= 0;
                        if (state == ST_ADDR) begin
                            if (shift[7:1] == I2C_ADDR) begin
                                rw <= shift[0];
                                sda_oe <= 1'b1;            // ACK
                                state <= ST_ADDR_ACK;
                                if (shift[0]) begin
                                    // Read: snapshot and prepare byte sources.
                                    snap_status <= live_status;
                                    snap_count  <= {5'd0, fifo_count};
                                    snap_seq    <= latest_seq;
                                    snap_ch     <= latest_ch;
                                    snap_vbat   <= pm_vbat_mv;
                                    snap_soc    <= pm_soc;
                                    snap_chg    <= pm_charge_state;
                                    snap_temp   <= pm_temperature;
                                    snap_flags  <= pm_flags;
                                    crc         <= 16'hFFFF;
                                    burst_phase <= 2'd0;
                                    burst_rec   <= 0;
                                    burst_off   <= 0;
                                    burst_done  <= 1'b0;
                                    burst_total <= burst_req;
                                    burst_n     <= ({3'd0, burst_req} < fifo_count) ?
                                                   burst_req : fifo_count[7:0];
                                end else begin
                                    first_write_byte <= 1'b1;
                                end
                            end else begin
                                state <= ST_IDLE;          // not addressed
                            end
                        end else begin
                            // Data byte written by the master.
                            sda_oe <= 1'b1;                // ACK
                            state <= ST_WRITE_ACK;
                            if (first_write_byte) begin
                                pointer <= shift;
                                first_write_byte <= 1'b0;
                            end else if (pointer == R_FIFO_DATA) begin
                                burst_req <= (shift == 0) ? 8'd1 :
                                             (shift > MAX_BURST) ? MAX_BURST : shift;
                            end else if (pointer == R_TUNNEL_TX) begin
                                // Reserved for the M3 tunnel path.
                            end else begin
                                write_register(pointer, shift);
                                pointer <= pointer + 1'b1;
                            end
                        end
                    end
                end
                ST_ADDR_ACK: begin
                    if (scl_fall) begin
                        if (rw) begin
                            state <= ST_READ;
                            bit_count <= 0;
                            load_next_byte();
                        end else begin
                            sda_oe <= 1'b0;
                            state <= ST_WRITE;
                        end
                    end
                end
                ST_WRITE_ACK: begin
                    if (scl_fall) begin
                        sda_oe <= 1'b0;
                        state <= ST_WRITE;
                    end
                end
                ST_READ: begin
                    if (scl_fall) begin
                        if (bit_count == 4'd7) begin
                            sda_oe <= 1'b0;                // release for master ACK
                            state <= ST_READ_ACK;
                        end else begin
                            bit_count <= bit_count + 1'b1;
                            sda_oe <= ~shift[6 - bit_count];
                        end
                    end
                end
                ST_READ_ACK: begin
                    if (scl_rise) begin
                        master_ack <= !sda_f;
                    end else if (scl_fall) begin
                        if (master_ack) begin
                            state <= ST_READ;
                            bit_count <= 0;
                            load_next_byte();
                        end else begin
                            state <= ST_IDLE;              // NACK: wait for STOP
                        end
                    end
                end
                default: sda_oe <= 1'b0;
                endcase
            end
        end
    end
endmodule
