# ChronoWire — Programmable Protocol Emulator ASIC

![](../../workflows/gds/badge.svg) ![](../../workflows/docs/badge.svg) ![](../../workflows/test/badge.svg) ![](../../workflows/fpga/badge.svg)

Submission for the **[Jane Street Protocol Emulator ASIC Challenge](https://blog.janestreet.com/protocol-emulator-asic-competition/)** targeting **Tiny Tapeout IHP 130 nm CMOS5L (`ttihp27a`, 8×4 tiles, 60 MHz)**.

Instead of hardcoding fixed protocol peripherals or building a bare PIO clone, **ChronoWire** composes **two compact 16-bit PIO+ sequencer cores** with a **generic mathematical front-end** — programmable line coding (`RAW` / `NRZI` / `MANCHESTER`), bit-stuffing (`N=0..7`), micro-DPLL clock recovery, and a shared 1–32 bit GF(2) CRC/LFSR/PRBS engine with fault injection.

- **Architecture & Frozen v1.0 ISA/CSR Spec:** [docs/architecture.md](docs/architecture.md)
- **Tiny Tapeout Datasheet:** [docs/info.md](docs/info.md)
- **Verification Strategy, Formal Proofs & AI Disclosure:** [docs/verification.md](docs/verification.md)

## Verified Protocols & Capabilities
| Protocol / Test | Rate / Config | How ChronoWire Implements It | Status |
|---|---|---|---|
| **Host SPI Loader & CRC** | Mode 0, zero-CDC | Oversampled in 60 MHz `clk`; IMEM/CSR/CRC readback, single-step debug | `PASS` (`cocotb`) |
| **UART TX & RX** | 8N1 (tested 500 kbps) | Pure SM firmware (`uart_tx.asm`, `uart_rx.asm`), 8× oversample | `PASS` (`cocotb` + ISS) |
| **SPI Controller** | Modes 0–1 (10 ns pad delay) | `OUT`/`IN` + `side-set` SCK/CS_n, full-duplex | `PASS` (`cocotb` + ISS) |
| **I2C Controller** | Open-drain, ACK/NACK | `od_en=1`, `WAIT 1 GPIO SCL` clock stretching, 0 OD violations | `PASS` (`cocotb` + ISS) |
| **WS2812B (NeoPixel)** | 800 kHz (1.25 µs/bit) | Exact 60 MHz asymmetric pulse timing (`25/50` clk cycles) | `PASS` (`cocotb` + ISS) |
| **Concurrent Dual-SM** | SM0 UART + SM1 SPI | Independent `jmp_base` boot offsets, zero cross-talk | `PASS` (`cocotb`) |
| **Low-Speed USB** | 1.5 Mbps (40 cyc/bit) | `NRZI` + `N=6` stuffer + diff D+/D− + SE0 EOP + DPLL + CRC-5/16 | `PASS` (`cocotb` + ISS) |
| **10BASE-T Ethernet** | 10 Mbps (6 cyc/bit, 3/half) | IEEE 802.3 Manchester + diff TD+/TD− + DPLL + CRC-32 | `PASS` (`cocotb` + ISS) |

## Repository Layout
```text
src/         Synthesizable SystemVerilog (cw_pkg, cw_imem, cw_fifo, cw_host_spi,
             cw_front_end, cw_crc_lfsr, cw_sm_core, tt_um_wayne_protocol_emulator)
tools/       2-pass Python assembler & disassembler (tools/asm.py)
sim/         Cycle-accurate golden Python ISS (sim/iss.py)
firmware/    Example protocol programs (.asm)
test/        Full-chip cocotb 2.x suite + reusable BFMs (test/bfms/)
tests_py/    Assembler, ISS, codec, stuffer, and CRC unit tests (26/26 pass)
formal/      SymbiYosys formal specs & proofs (stuffer k-induction, FIFO BMC, CRC)
docs/        Architecture spec, datasheet, verification write-up
```

## Quick Start
```bash
# Assembler & golden ISS unit tests (Python stdlib only)
python3 -m unittest tests_py/test_asm_iss.py -v

# Assemble firmware
python3 tools/asm.py firmware/uart_tx.asm --format hex

# Full-chip cocotb RTL simulation (requires iverilog + cocotb, e.g. OSS CAD Suite)
source ~/oss-cad-suite/environment
cd test && make

# Formal proofs (SymbiYosys + bitwuzla/z3)
sby -f formal/stuffer_roundtrip.sby
sby -f formal/fifo.sby
```

## Design Highlights & Upgrade Seams
- **SRAM-ready IMEM wrapper (`cw_imem`):** starts with a 128×16-bit flip-flop array for fast iteration, cleanly isolated for drop-in IHP CMOS5L SRAM macro replacement.
- **Barrel-threaded slot wheel seam (`cw_sm_core`):** separates runtime context (`sm_ctx_t`) from the combinational step engine, allowing future swapping to a programmable TDM slot wheel.
- **CI/PDK compatibility:** uses explicit `cw_pkg::` qualifiers verified clean on both **`yowasp-yosys 0.55`** (Tiny Tapeout CI) and **Yosys 0.72**, plus **Verilator 5.055 `--lint-only -Wall`** (0 warnings, 0 latches, 0 combinational loops).
