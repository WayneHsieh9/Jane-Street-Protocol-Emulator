# ChronoWire Protocol Catalog

Complete catalog of all **18 protocol programs** (8 original + 10 new frozen-RTL sprint protocols) plus **1 dual-SM second-use demo** (`fault_fuzz_ts.asm`) — all implemented with **zero changes to `src/`** and all fitting inside the active **64×16 IMEM** (`cw_imem` in `tt_um_wayne_protocol_emulator.sv`).

---

## 1. Original Protocols (Baseline Suite, `test/test.py`)

| Protocol | Firmware File | Words | 60 MHz Timing | 40 MHz Timing | Primitives Used | Verification | Notes / Limitations |
|---|---|---:|---|---|---|---|---|
| UART TX (8N1) | [`uart_tx.asm`](file:///firmware/uart_tx.asm) | 8 | `clkdiv=64` (115,385 baud, +0.16%) | `clkdiv=42` (116,279 baud, +0.78%) | Sequencer, `OUT PINS` | RTL `cocotb` (`UartBFM`) + ISS | 8 SM ticks/bit, LSB-first |
| UART RX (8N1) | [`uart_rx.asm`](file:///firmware/uart_rx.asm) | 7 | `clkdiv=64` (115,385 baud) | `clkdiv=42` (116,279 baud) | Sequencer, `WAIT PIN`, `IN PINS` | RTL `cocotb` (`UartBFM`) + ISS | Mid-bit start-edge sync |
| SPI Mode 0 Ctrl | [`spi_mode0_ctrl.asm`](file:///firmware/spi_mode0_ctrl.asm) | 6 | `clkdiv=0..N` (`f_clk/(4*(div+1))`) | same formula | `sideset=2` (`CS_n, SCK`) | RTL `cocotb` (`SpiTargetBFM`, 10 ns pad delay) + ISS | Full-duplex, MSB-first |
| SPI Mode 1 Ctrl | [`spi_mode1_ctrl.asm`](file:///firmware/spi_mode1_ctrl.asm) | 6 | `clkdiv=0..N` (`f_clk/(4*(div+1))`) | same formula | `sideset=2` (`CS_n, SCK`) | ISS + ASM round-trip | CPHA=1 variant |
| I2C Write (OD) | [`i2c_write_byte.asm`](file:///firmware/i2c_write_byte.asm) | 14 | `clkdiv=14` (~100 kHz) | `clkdiv=9` (~100 kHz) | `od_en=1`, `sideset=1`, `WAIT GPIO` | RTL `cocotb` (`I2cTargetBFM`) + ISS | Verified ACK/NACK, clock stretching, 0 OD violations |
| WS2812B LED TX | [`ws2812b_tx.asm`](file:///firmware/ws2812b_tx.asm) | 7 | `clkdiv=4` (800 kHz, 1.25 µs/bit) | `clkdiv=2` (~889 kHz) | `sideset=1`, asymmetric delay | RTL `cocotb` + ISS | Exact 25/50 clk pulses @ 60 MHz |
| USB Low-Speed TX | [`usb_ls_tx_sketch.asm`](file:///firmware/usb_ls_tx_sketch.asm) | 28 | `fe_period=0x0280` (40 cyc/bit, 1.5 Mbps) | `fe_period=0x01AA` (~26.6 cyc/bit) | FE NRZI, `stuff_n=6`, diff D+/D−, SE0, CRC-16/USB | RTL `cocotb` loopback (`test_usb_ls_fe_loopback`) | Full-chip TX→DPLL RX loopback + CRC-16 `0xB4C8` |
| 10BASE-T TX | [`eth_10baset_tx_sketch.asm`](file:///firmware/eth_10baset_tx_sketch.asm) | 40 | `fe_period=0x0060` (6 cyc/bit, 10 Mbps) | `fe_period=0x0040` (4 cyc/bit) | FE Manchester, diff TD+/TD−, barrel wheel `0x88` | RTL `cocotb` loopback (`test_eth_10baset_fe_loopback`) | Exact 3/6 clk half-bit runs @ 60 MHz |

---

## 2. New Protocols — Frozen-RTL Flexibility Sprint (`test/flex/test_flex_protocols.py`)

Zero lines of `src/` modified. Every program assembles cleanly, round-trips through `disasm()`, fits inside the active **64×16 IMEM**, and passes full-chip `cocotb` + `iverilog` simulation against untouched `tt_um_wayne_protocol_emulator`.

| # | Protocol | Firmware File | Words | 60 MHz Timing Formula | 40 MHz Timing Formula | Primitives Used | RTL Verification Result | Honest Caveats / Limitations |
|---|---|---|---:|---|---|---|---|---|
| 1 | Dallas 1-Wire (Reset + Presence + Write) | [`onewire_tx.asm`](file:///firmware/onewire_tx.asm) | 21 | `clkdiv=599` (10 µs/tick, 100 kHz) | `clkdiv=399` (10 µs/tick) | `od_en=1`, `IN PINS`, `PUSH` | **PASS** — reset 49T LOW, presence=0 sampled, exact 1T/6T write slots (`0xA5`) | Write + reset/presence; read-slot sampling uses a similar short variant |
| 2 | PS/2 Frame RX (11-bit) | [`ps2_rx.asm`](file:///firmware/ps2_rx.asm) | 17 | `clkdiv=149` (400 kHz oversample) | `clkdiv=99` (400 kHz oversample) | `WAIT PIN`, `in_right=1`, `IN NULL` | **PASS** — decoded `0x1C`, `0xF0` + `{stop, odd_parity}` status | Device-clocked (10–16.7 kHz); RX only |
| 3 | JTAG TAP Shift | [`jtag_shift.asm`](file:///firmware/jtag_shift.asm) | 6 | `clkdiv=0` (12 MHz TCK, 5 ticks/TCK) | `clkdiv=0` (8 MHz TCK) | `out_cnt=2` (`TMS,TDI`), `sideset=1` (`TCK`) | **PASS** — 4 `{TMS,TDI}` pairs + exact 4-bit `TDO=0xB` readback | 4 shifts packed per TX/RX byte; covers arbitrary TAP transitions |
| 4 | ARM SWD Write Header + TRN + ACK | [`swd_write.asm`](file:///firmware/swd_write.asm) | 13 | `clkdiv=2` (5 MHz SWCLK, 4 ticks/clk) | `clkdiv=1` (5 MHz SWCLK) | `SET PINDIRS` Hi-Z turnaround, `sideset=1` | **PASS** — header `0xA5`, TRN1 Hi-Z verified, `ACK=OK(0x01)`, TRN2 reclaimed | Request + turnaround + 3b ACK phase; WDATA/parity streams separately |
| 5 | DMX512-A Lighting TX | [`dmx512_tx.asm`](file:///firmware/dmx512_tx.asm) | 17 | `clkdiv=59` (250 kbaud exact, 0.00% err) | `clkdiv=39` (250 kbaud exact, 0.00% err) | `OUT PINS`, delay loops | **PASS** — Break 92T (≥88T), MAB 12T (≥8T), exact 8N2 slot | 1–3 slots per 4-byte TX FIFO burst (host streams larger universes) |
| 6 | NEC IR Baseband Envelope TX | [`nec_ir_tx.asm`](file:///firmware/nec_ir_tx.asm) | 15 | `clkdiv=8437` (`0.25T=140.625 µs`, -0.006%) | `clkdiv=5624` (`0.25T=140.625 µs`, 0.000%) | `sideset=1`, `JMP !OSRE` | **PASS** — exact `64H/32L` leader, all 32 bits (`4H+4L`/`4H+12L`), `4H` stop burst | Outputs baseband envelope (gate externally or via SM1 for 38 kHz carrier) |
| 7 | Philips I2S Stereo Audio TX | [`i2s_tx.asm`](file:///firmware/i2s_tx.asm) | 8 | `clkdiv=19` (46.875 kHz @ 8b/ch) | `clkdiv=12` (48.08 kHz @ 8b/ch) | `sideset=2` (`LRCLK,BCLK`), MSB-first | **PASS** — classic 1-BCLK delayed `L=0xA5`, `R=0x3C` | 8-bit/ch demo (change `SET X, 7`→`15` for 16-bit/ch) |
| 8 | HDLC / AX.25 Payload TX (FE) | [`hdlc_tx.asm`](file:///firmware/hdlc_tx.asm) | 10 | `fe_period=0x03C0` (1 Mbps) | `fe_period=0x0280` (1 Mbps) | FE NRZI, `stuff_n=5, stuff_pol=1`, `diff_en=1`, CRC-16/X.25 | **PASS** — FE loopback `['0x00','0xff','0xa3']`, CRC-16/X.25 `0x906E` | **(1)** `0x7E` flags must be unstuffed (clear `stuff_n=0` around flags). **(2)** Frozen `tt_um_wayne_protocol_emulator.sv` routes `fe_out_val` (const `1`) when `diff_en=0 && od_en=0`, so HDLC FE runs with `diff_en=1` (RS-422 pair). |
| 9 | DShot Digital ESC Frame TX | [`dshot_tx.asm`](file:///firmware/dshot_tx.asm) | 14 | `clkdiv=24` (DShot300, 0.00% err); `clkdiv=11` (DShot600, +4.1%) | `clkdiv=9` (DShot500, 0.00% err); `clkdiv=7` (DShot600, +4.1%) | `sideset=1`, 8-tick PWM | **PASS** — frame `0x7D1B`, exact `3H/5L` (37.5%) & `6H/2L` (75.0%) duty | Zero duty-cycle error on all 16 bits |
| 10 | CAN 2.0A Frame + CRC-15/CAN | [`can_crc15_demo.asm`](file:///firmware/can_crc15_demo.asm) | 30 | `clkdiv=29` (500 kbps, 4 ticks/bit) | `clkdiv=19` (500 kbps, 4 ticks/bit) | `OUT CRC, 1`, `IN CRC_LO, 15`, `cw_crc_lfsr` | **PASS** — live SOF+data CRC-15=`0x056B`, golden `"123456789"`=`0x059E` | **HONEST LIMITATION:** ISO 11898 CAN requires **dual-polarity bit stuffing (`BOTH_POL`)**, inserting a stuff bit after 5 consecutive `0`s **OR** 5 consecutive `1`s. Untouched `cw_front_end` only supports single-polarity `stuff_pol` (`0` **or** `1`), so the wire output is unstuffed while CRC-15/CAN is exact in hardware. |

---

## 3. Second-Use Demo: Hardware Protocol Fuzzer + Timestamped Edge Sniffer

| Demo | Firmware File | Words (Dual-SM) | Loopback | Primitives Combined | Verification Result |
|---|---|---:|---|---|---|
| Protocol Fuzzer + Timestamped Edge-Interval Sniffer | [`fault_fuzz_ts.asm`](file:///firmware/fault_fuzz_ts.asm) | **45 / 64** (SM0: `0..21`, SM1: `32..44`) | Internal `SM0 uio[0] → SM1 GPIO 11` (`GLB_CTRL[4]=1`, `GLB_LOOP_MAP=0x00`) | `cw_crc_lfsr` `fault_mask` XOR bit-flip injection + `CTRL TS_RST` / `CTRL TS_SNAP` / `IN TS, 8` cycle-delta capture | **PASS** — clean CRC-8 `0x81`, `deltas=[11, 23, 8, 8]` (2-bit run `23` > 1-bit run `8`/`11`); `fault_mask=0xFF` injects `0x7E` with zero firmware reload and zero external jumper wires |

### Subtle Silicon Findings Documented (Zero `src/` Changes)
1. **Single-ended FE TX overlay (`tt_um_wayne_protocol_emulator.sv`):** when `fe_tx_en=1, diff_en=0, od_en=0`, `out_bus_drv[p0]` is driven from `fe_out_val` (always `1'b1`) rather than `fe_out_dp`. Using `diff_en=1` (as in USB LS, 10BASE-T, and `hdlc_tx.asm`) drives the true `fe_out_dp`/`fe_out_dm` waveform.
2. **Single-polarity bit stuffer (`cw_front_end.sv`):** `stuff_pol` matches a single polarity (`0` or `1`), covering USB (`N=6, pol=1`) and HDLC (`N=5, pol=1`) natively, while ISO 11898 CAN requires dual-polarity `BOTH_POL` stuffing (not present in frozen v1.0 RTL).
3. **Internal loopback source (`tt_um_wayne_protocol_emulator.sv`):** `loop_bit_0` taps registered `out_bus_q[map]` (direct SM `SET`/`OUT`/`SIDE-SET` writes), not the combinational `out_bus_drv` FE overlay.
4. **Shared file-wide `.jmp_base` (`tools/asm.py`):** dual-SM single-file programs (like `fault_fuzz_ts.asm`) keep `.jmp_base 0` for SM0 and use `.wrap_bot`/`.wrap_top` for SM1's loop.

---

## 4. Reproducing Verification

```bash
# Python assembly, 64-word IMEM fit, disasm round-trip, and golden CRC checks
python3 -m unittest tests_py/test_asm_iss.py tests_py/test_rp2350_loader.py tests_py/test_flex_asm.py -v

# Full-chip cocotb + Icarus Verilog suite for all 10 new protocols + second-use demo
source /Users/waynehsieh/oss-cad-suite/environment
cd test/flex && make
```
