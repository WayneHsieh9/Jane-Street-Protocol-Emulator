# ChronoWire — Programmable Protocol Emulator ASIC

![](../../workflows/gds/badge.svg) ![](../../workflows/docs/badge.svg) ![](../../workflows/test/badge.svg) ![](../../workflows/fpga/badge.svg)

Submission for the **[Jane Street Protocol Emulator ASIC Challenge](https://blog.janestreet.com/protocol-emulator-asic-competition/)** targeting **Tiny Tapeout IHP 130 nm CMOS5L (`ttihp27a`, 8×4 tiles)**. Baseline `main` (`64c047e`) signs off at **40 MHz** slow-corner (`44.35 / 70.22 / 106.73 MHz`, **0 DRC / 0 LVS / 0 hold / clean precheck / 10/10 GLS**) and operates at **60 MHz** on typical silicon (RP2350 demo board).

Instead of hardcoding fixed protocol peripherals or building a bare PIO clone, **ChronoWire** composes **two compact 16-bit PIO+ sequencer contexts** (barrel-threaded via `CSR 0x09` `GLB_SLOT_WHEEL`) with a **generic mathematical front-end** — programmable line coding (`RAW` / `NRZI` / `MANCHESTER`), bit-stuffing (`N=0..7`), micro-DPLL clock recovery, and a shared 1–32 bit GF(2) CRC/LFSR/PRBS engine with fault injection.

- **Architecture & Frozen v1.0 ISA/CSR Spec:** [docs/architecture.md](docs/architecture.md)
- **Tiny Tapeout Datasheet:** [docs/info.md](docs/info.md)
- **Verification Strategy, Formal Proofs, Timing Budget & AI Disclosure:** [docs/verification.md](docs/verification.md)
- **RP2350 Demo Board Guide & Pmod Wiring:** [docs/demo_board.md](docs/demo_board.md)
- **IHP CMOS5L 256×16 SRAM Macro Roadmap:** [docs/sram_upgrade.md](docs/sram_upgrade.md)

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
             cw_front_end, cw_crc_lfsr, cw_sm_exec, cw_sm_barrel, cw_sm_core,
             tt_um_wayne_protocol_emulator) + opt-in SRAM scaffold (cw_imem_sram, sram_bb)
tools/       2-pass Python assembler, disassembler & static checker (tools/asm.py)
             + RP2350 MicroPython host loader (tools/rp2350_loader.py)
sim/         Cycle-accurate golden Python ISS (sim/iss.py)
firmware/    Example protocol programs (.asm; all 8 fit active 64x16 IMEM: 6..40 words)
test/        Full-chip cocotb 2.x suite + reusable BFMs (test/bfms/) + RTL-vs-ISS fuzzer (test/fuzz/)
tests_py/    Assembler, ISS, codec, stuffer, CRC, RP2350 loader & static checker unit tests
formal/      SymbiYosys formal specs (9 .sby specs, 18/18 verified tasks)
sram/        Draft LibreLane 3.1.x configs for optional 256x16 IHP CMOS5L SRAM macro
docs/        Architecture spec, datasheet, demo-board guide, SRAM upgrade guide, verification write-up
```

## Quick Start
```bash
# Assembler, golden ISS, RP2350 loader & static IMEM/cycle checker tests (Python stdlib only)
python3 -m unittest tests_py/test_asm_iss.py tests_py/test_rp2350_loader.py tests_py/test_asm_checker.py -v

# Assemble & statically check all 8 firmware programs against active 64x16 IMEM
python3 tools/asm.py --check firmware/*.asm
python3 tools/asm.py firmware/uart_tx.asm --format hex

# Full-chip cocotb RTL simulation (requires iverilog + cocotb, e.g. OSS CAD Suite)
source ~/oss-cad-suite/environment
cd test && make

# RTL-vs-ISS differential fuzzer (20,000 checks, 0 mismatches)
cd test/fuzz && make

# Formal proofs (SymbiYosys + bitwuzla/z3 — see formal/README.md for all 9 specs)
sby -f formal/stuffer_roundtrip.sby
sby -f formal/fifo.sby bmc
sby -f formal/crc_induct.sby
```

## Design Highlights & Upgrade Seams
- **IMEM sizing & SRAM roadmap (`cw_imem` → `cw_imem_sram`):** Active silicon (`main` `64c047e`) instantiates **`64×16` flip-flops** (`RESET_MEM=0`) to relieve routing congestion while fitting all 8 firmware programs (`6..40` words). `cw_pkg::IMEM_DEPTH` keeps the **`128×16`** 7-bit ISA/CSR seam, and `src/cw_imem_sram.sv` / `sram/` / [docs/sram_upgrade.md](docs/sram_upgrade.md) scaffold an opt-in **`256×16`** IHP CMOS5L SRAM macro (`RM_IHPSG13_1P_256x16_c2_bm_bist`) upgrade path.
- **Barrel-threaded 4-slot TDM wheel (`cw_sm_barrel` + `cw_sm_exec`, active on `main`):** Shares one execute engine and single IMEM fetch port across both SM contexts (`CSR 0x09` `GLB_SLOT_WHEEL`, default `0x8A` = 50/50, `0x88` = 75/25 for 10BASE-T), cutting flattened generic cells from `32,184 → 25,281` (`-21.4%`, `-36.6%` vs initial `39,897`).
- **CI/PDK compatibility:** uses explicit `cw_pkg::` qualifiers verified clean on both **`yowasp-yosys 0.55`** (Tiny Tapeout CI) and **Yosys 0.72**, plus **Verilator 5.055 `--lint-only -Wall`** (0 warnings, 0 latches, 0 combinational loops).
