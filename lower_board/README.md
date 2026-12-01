# Lower board: LTC2324-12 + HME-H7P20 (I2C slave 0x42)

## Structure

| File | Role |
| --- | --- |
| `fpga/rtl/ltc2324_if.v` | LTC2324-12 CMOS serial interface: CNV pulse, conversion wait, 12 SCK bits, 4 channels (SDO1..4) |
| `fpga/rtl/sample_proc.v` | Rate divider (`period = (RATE_DIV+1)*50` clk, min 80), 2^n averaging, 32-bit sequence |
| `fpga/rtl/sync_fifo.v` | 1024 × 80-bit show-ahead FIFO (seq16 + 4 × int16) |
| `fpga/rtl/i2c_slave_regs.v` | Oversampled I2C slave and register file, on-the-fly CRC16, FIFO burst, tunnel stub |
| `fpga/rtl/lower_top.v` | Top level; DRDY (active low), power-management registers fed by the M3 core |
| `fpga/sim/tb_lower_top.v` | Self-checking testbench with ADC model and I2C master |

## Simulation

```text
sudo apt-get install -y iverilog
cd fpga/sim && ./run_sim.sh      # expect "TB PASS"
```

Covered: WHO_AM_I, register readback, STATUS/DRDY, FIFO bursts (8/8/64 with zero padding), LATEST/POWER CRC, ×4 averaging, NACK on foreign address, stop + FIFO clear.

## Register map (summary)

| Addr | Name | Notes |
| --- | --- | --- |
| 0x00 | WHO_AM_I | `0xA7` |
| 0x01 | FW_VER | |
| 0x02 | STATUS | running / FIFO overflow / DRDY / power flags |
| 0x03 | CTRL | b0 RUN, b1 FIFO_CLEAR, b2 TUNNEL, b7 SOFT_RESET |
| 0x04-05 | RATE_DIV | LE16 |
| 0x06 | AVG_LOG2 | 0..8 → 1..256 samples |
| 0x07 | DRDY_TH | FIFO level that asserts DRDY |
| 0x08-09 | FIFO_COUNT | LE16 |
| 0x10 | LATEST | 14 B: seq32, ch1..4 int16, CRC16 |
| 0x20 | FIFO_DATA | write `[0x20, N]`, read `1 + 10N + 2`: `[n][seq16, ch×4]…[pad][crc16]` |
| 0x30 | POWER | 8 B: vbat_mv, soc, chg, temp, flags, CRC16 |
| 0x70/0x71 | TUNNEL | reserved; currently returns length 0 |

All multi-byte values little-endian; CRC16-CCITT-FALSE (poly 0x1021, init 0xFFFF) sent high byte first. The authoritative definition is `main/lower_link_protocol.h` in the host project.

## Bring-up caveats

* Verify the SDO bit timing (MSB after CNV falling edge vs. first SCK edge) against the LTC2324-12 datasheet timing diagram; adjust `ltc2324_if.v` if the first bit is presented before the first SCK.
* At a 100 MHz fabric clock the interface reaches ≈1.28 Msps; the full 2 Msps needs a faster SCK (≥ 110 MHz) or DDR clocking.
* OVDD of the LTC2324-12 is 1.71–2.5 V: put the FPGA bank wired to it at 1.8 V or 2.5 V.
* The I2C slave is implemented in fabric to avoid depending on M3 I2C-slave support of the vendor SDK. The M3 core only handles power management (MAX17048 gauge, BQ24074 status, low-battery shutdown) and writes the POWER registers.
* Confirm the exact package/ordering code (`S0H1` vs. `S1H1`) before pin assignment.
