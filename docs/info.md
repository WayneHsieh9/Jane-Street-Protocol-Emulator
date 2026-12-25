## How it works

**ChronoWire** is a general-purpose, reprogrammable protocol emulator ASIC designed for the **Jane Street Protocol Emulator ASIC Challenge** (Tiny Tapeout IHP 130 nm CMOS5L, **8×4 tiles**, **60 MHz** RP2350 demo-board target).

Instead of hardcoding fixed UART/SPI/I2C blocks or building a bare RP2040 PIO clone, ChronoWire splits protocol emulation into two orthogonal, composable layers:

1. **Dual 16-bit PIO+ Sequencer Cores (`SM0`, `SM1`)**  
   Compact cycle-accurate state machines with inline delay/side-set (`0..3` side-set bits), `JMP` (8 conditions), `WAIT` (`GPIO`/`PIN`/`IRQ`/`FE_EVENT` with immediate side-set during stalls for I2C clock stretching), `IN`/`OUT` (MSB-first or LSB-first, autopush/autopull), `PUSH`/`PULL`, `MOV` (`NONE`/`INV`/`BITREV`), `IRQ`/`CTRL`, and `SET`. Both SMs share a 128×16-bit flip-flop instruction memory (`cw_imem`, wrapped behind an SRAM-ready interface for future IHP CMOS5L SRAM macro expansion) and boot cleanly from their own `jmp_base` offset on soft reset.
2. **Composable Bit-Conditioning & Math Fabric**  
   - **Programmable Line Codec** (`cw_front_end`): `RAW`, `NRZI`, or IEEE 802.3 `MANCHESTER`, with `SINGLE`, `OPEN_DRAIN` (`uio_oe = ~val`), or `DIFF_PAIR` (D+/D− + SE0/EOP forcing) drivers.
   - **Programmable Bit-Stuffer / Destuffer:** `"after N consecutive match bits, insert/expect stuff bit"` (`N = 0..7`) — covers USB (`N=6`), CAN (`N=5`), and HDLC (`N=5`).
   - **Micro-DPLL Clock Recovery:** Q8.4 fractional phase accumulator with edge phase-nudge gain and IEEE 802.3 Manchester false-start recovery.
   - **Shared GF(2) CRC / LFSR / PRBS Engine (`cw_crc_lfsr`):** arbitrary width `1..32`, polynomial, init, reflection, XOR-out, autonomous LFSR mode, and a `fault_mask` XOR register for hardware fuzzing / fault injection.

Extra debugging & reverse-engineering features:
- **Zero-CDC Host SPI Slave (`cw_host_spi`):** Mode 0 MSB-first interface oversampled in the 60 MHz `clk` domain (≤ 12 MHz SCK). Supports full IMEM/CSR/CRC readback, TX/RX FIFO streaming, and **single-step execution** (`CTRL[2]`).
- **Internal Loopback & Cross-Trigger Matrix:** lets `SM0` and `SM1` talk directly on-chip or synchronize via 8 global IRQ flags.
- **Timestamped Edge Capture:** `TS_RST`/`TS_SNAP` + `IN TIMESTAMP` lets an SM act as a lightweight protocol sniffer.

### Pinout Summary
| Pins | Signal | Purpose |
|---|---|---|
| `ui[0:2]` | `host_mosi`, `host_sck`, `host_cs_n` | Host SPI Mode 0 programming/readback interface |
| `ui[3]` | `host_mode` | Reserved (`0` = normal SPI framing) |
| `ui[4]` | `emul_en` | Global hardware enable gate for SM execution |
| `ui[7:5]` | `proto_in[2:0]` | Extra dedicated digital inputs |
| `uo[0]` | `host_miso` | Host SPI readback when `host_cs_n=0` (else `out_bus[8]` if `GLB_CTRL[6]=1`) |
| `uo[7:1]` | `proto_out[6:0]` | Programmable fast outputs (`out_bus[15:9]`) |
| `uio[7:0]` | `pio[7:0]` | Bidirectional programmable pins with per-pin OE (open-drain, half-duplex, diff pair) |

## How to test

1. Drive `rst_n = 0` for ≥ 10 clock cycles at 60 MHz (`uio_oe` resets to `8'h00`, safe Hi-Z).
2. Release `rst_n = 1` and hold `emul_en` (`ui[4]`) high.
3. Use the Tiny Tapeout RP2350 demo board (or any SPI Mode 0 host up to ~12 MHz) on `ui[0:2]` / `uo[0]` to:
   - Assemble firmware with `python3 tools/asm.py firmware/<name>.asm --format hex`.
   - Load IMEM (`CMD 0x01`), configure per-SM CSRs (`CMD 0x03`), optionally configure CRC (`CMD 0x07`).
   - Issue soft reset (`CMD 0x0F`, `0x08`) so each SM loads `pc = jmp_base`.
   - Push TX bytes (`CMD 0x05`), enable SMs (`CMD 0x0F`, `0x01`/`0x02`/`0x03`), and pull RX bytes (`CMD 0x06`).
4. Run the full automated verification suite locally:
   - `python3 -m unittest tests_py/test_asm_iss.py -v` (26 assembler + golden ISS tests)
   - `cd test && make` (10 full-chip `cocotb` tests: Host SPI/CRC, UART TX/RX, SPI Mode 0 w/ 10 ns pad delay, open-drain I2C w/ clock stretch, concurrent dual-SM, single-step debug, WS2812B, **Low-Speed USB 1.5 Mbps**, and **10BASE-T Ethernet 10 Mbps**)
   - Formal proofs via `sby -f formal/stuffer_roundtrip.sby`, `sby -f formal/fifo.sby`, and `sby -f formal/crc.sby`.

See `docs/architecture.md` and `docs/verification.md` for full ISA, CSR, and verification details.

## External hardware

The chip exposes 24 digital pins only (1.2 V core / 3.3 V I/O on the Tiny Tapeout demo board). Depending on the emulated protocol:
- **I2C / CAN / 1-Wire (open-drain):** external pull-up resistors (e.g. 2.2 kΩ–4.7 kΩ to 3.3 V) on `uio` pins used for open-drain lines.
- **Low-Speed USB (1.5 Mbps):** 1.5 kΩ pull-up on D− plus series damping resistors (22 Ω–33 Ω) on a Pmod.
- **10BASE-T Ethernet (10 Mbps):** Ethernet magnetics/line driver Pmod; for strict ±100 ppm IEEE 802.3 clock tolerance, drive `clk` from a dedicated crystal oscillator rather than the RP2350 board clock.
- **Host programming:** RP2350 microcontroller on the Tiny Tapeout demo board (confirmed 60 MHz clock).
