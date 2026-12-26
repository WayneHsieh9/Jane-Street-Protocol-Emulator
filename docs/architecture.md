# Architecture & ISA Specification (v1.0 — Frozen M1 Contract)

**Target:** Tiny Tapeout IHP 130 nm CMOS5L (`ttihp27a`), **8×4 tiles** (`1724.16 × 710.64 µm`), **40 MHz** slow-corner sign-off (`44.35 / 70.22 / 106.73 MHz`), **60 MHz** typical silicon (RP2350 demo board)  
**Design Name:** **ChronoWire** — Composable Programmable Protocol Fabric  
**Top Module:** `tt_um_wayne_protocol_emulator`  
**Shared RTL Contract:** [cw_pkg.sv](file:///Users/waynehsieh/jane_street/Jane-Street-Protocol-Emulator/src/cw_pkg.sv)

---

## 1. Design Philosophy & Novelty

Rather than implementing hardcoded UART/SPI/I2C blocks or a bare RP2040 PIO clone, ChronoWire splits protocol emulation into **two orthogonal layers**:

1. **Programmable Cycle-Accurate Sequencer Core(s) (Back-End)**  
   Compact **16-bit** PIO-style instructions with inline cycle-delay/side-set, deterministic timing, `PUSH`/`PULL` FIFOs, inter-SM cross-triggers, and single-step debug support.
2. **Composable Bit-Conditioning & Math Fabric (Front-End)**  
   Zero hardcoded protocols — every wire-level protocol emerges from configuring generic mathematical primitives:
   - **Line Codec:** `RAW`, `NRZI`, `MANCHESTER`, plus `DIFF_PAIR` (D+/D−) and `OPEN_DRAIN` (`uio_oe`) output modes and polarity inversion.
   - **Programmable Bit-Stuffer / Destuffer:** `"after N consecutive match bits, insert/expect stuff bit"` (`N = 0..7`). One 4-bit counter covers **USB (`N=6`)**, **CAN (`N=5`)**, and **HDLC (`N=5`)**.
   - **Micro-DPLL / Edge-Resync Clock Recovery:** fractional phase accumulator (`Q8.4` nominal bit period) + edge phase-nudge gain. Supports **UART oversampling**, **low-speed USB (40 cyc/bit @ 60 MHz)**, and **10BASE-T Manchester (6 cyc/bit, 3 cyc/half-bit @ 60 MHz)**.
   - **Unified GF(2) CRC / LFSR / PRBS Engine:** configurable width (`1..32`), polynomial, init value, bit reflection, XOR-out, and fault-injection XOR mask. Covers **parity**, **USB CRC5/CRC16**, **CAN CRC15**, **Ethernet CRC32**, whitening, and **hardware fuzzing**.

Additional low-cost differentiators:
- **Internal Loopback & Cross-Trigger Matrix:** run Controller ↔ Target on-chip with zero jumper wires, bridge two protocols (e.g., UART ↔ I2C), or trigger one SM from another.
- **Timestamped Edge-Capture Mode (RX):** delta-cycle counter on edge waits/captures lets an SM double as a **protocol sniffer / reverse-engineering probe**.
- **Single-Step & Full Readback:** host can halt, single-step SMs, and read back IMEM, CSRs, PCs, FIFOs, and CRC state — built for real-silicon bring-up.

---

## 2. Top-Level Block Diagram & Upgrade Seams

```mermaid
flowchart LR
    HOST["Host SPI Slave\n(clk-oversampled, zero CDC)"] -->|"cmd/addr/data"| CSR["CSR & Control\n(+ Cross-Trigger / Loopback)"]
    HOST -->|"wr/rd"| IMEM["IMEM Wrapper\n(64×16 FF → 128 seam → 256 SRAM)"]
    IMEM --> WHEEL["Barrel-Threaded TDM Wheel\n(cw_sm_barrel + cw_sm_exec)"]
    WHEEL <--> CTX0["SM0 Context"]
    WHEEL <--> CTX1["SM1 Context"]
    CSR --> WHEEL
    CTX0 <--> FIFO0["TX/RX FIFOs\n(4×8b)"]
    CTX1 <--> FIFO1["TX/RX FIFOs\n(4×8b)"]
    WHEEL <--> CRC["Shared GF(2) Engine\n(1–32b CRC/LFSR/PRBS)"]
    CTX0 <--> FE0["Front-End Slice 0\n(Codec + Stuffer + DPLL)"]
    CTX1 <--> FE1["Front-End Slice 1\n(Codec + Stuffer + DPLL)"]
    FE0 <--> MUX["Programmable Pin & Loopback Matrix"]
    FE1 <--> MUX
    MUX <--> PINS["uo_out[7:0], uio[7:0], ui_in[7:5]"]
```

### IMEM Sizing Reconciliation & Upgrade Seams
1. **IMEM Wrapper (`cw_imem` → `cw_imem_sram`):**
   - **Active silicon (`main` `64c047e`):** `tt_um_wayne_protocol_emulator.sv` instantiates **`64 × 16-bit`** flip-flops (`DEPTH=64`, `ADDR_W=6`, `RESET_MEM=0`) to relieve routing congestion while fitting all 8 firmware programs (`6..40` words each; `tools/asm.py --check` and `tools/rp2350_loader.py` default to `imem_depth=64`).
   - **ISA / CSR seam:** `cw_pkg::IMEM_DEPTH = 128` (`IMEM_ADDR_W = 7`), so `cw_host_spi`, `cw_sm_barrel`, and the CSR registers (`EXEC_WRAP`, `EXEC_WRAP2`, `JMP_BASE`, `SM0_PC`, `SM1_PC`) carry 7-bit address fields (bit `[6]` unused on the 64-word FF build).
   - **SRAM macro roadmap:** An **opt-in** `256 × 16-bit` IHP CMOS5L SRAM scaffold (`RM_IHPSG13_1P_256x16_c2_bm_bist`) lives in `src/sram_bb.v`, `src/cw_imem_sram.sv`, `sram/`, and [docs/sram_upgrade.md](sram_upgrade.md). Reaching all 256 words widens `IMEM_ADDR_W` to 8 (reusing currently unused bit `[7]` of the wrap/base CSRs) and adds a 2-stage Fetch/Execute pipeline for the 1-cycle synchronous `1P` macro.
2. **Barrel-Threaded 4-Slot TDM Wheel (`cw_sm_barrel` + `cw_sm_exec`, active on `main`):** `cw_sm_barrel` time-multiplexes both SM contexts (`sm_ctx_t`) over a single shared combinational execute engine (`cw_sm_exec`) and a **single IMEM fetch port**, cutting flattened generic cell count from `32,184 → 25,281` (`-21.4%`, `-36.6%` vs initial `39,897`) and adding 1-cycle FE RX pulse hold latches so neither SM misses a `rx_byte_valid`/`rx_bit_valid` pulse across TDM slots. Configured via **`CSR 0x09` (`GLB_SLOT_WHEEL`)** (default `0x8A`: `auto_skip=1`, 50/50 `[SM0, SM1, SM0, SM1]`; `0x88` selects 75/25 `[SM0, SM0, SM0, SM1]` for 10BASE-T). `cw_sm_core.sv` is retained as a standalone single-SM reference/seam.

---

## 3. Pin Allocation & Output Bus Indexing

| External Pins | Signal | Dir | Purpose |
|---|---|---|---|
| `ui_in[0]` | `host_mosi` | In | Host SPI data in (2-FF synced) |
| `ui_in[1]` | `host_sck` | In | Host SPI clock (oversampled in 60 MHz `clk` — zero CDC) |
| `ui_in[2]` | `host_cs_n` | In | Host SPI active-low chip select |
| `ui_in[3]` | `host_mode` | In | Reserved (`0` = normal SPI frame) |
| `ui_in[4]` | `emul_en` | In | Global hardware enable/gate for SM execution |
| `ui_in[7:5]` | `proto_in[2:0]` | In | 3 extra dedicated inputs |
| `uo_out[0]` | `host_miso` | Out | Host SPI readback when `host_cs_n == 0`; else programmable output (`out_bus[8]`) |
| `uo_out[7:1]` | `proto_out[6:0]` | Out | 7 programmable outputs (`out_bus[15:9]`) |
| `uio[7:0]` | `pio[7:0]` | Bidir | 8 true bidirectional pins (`out_bus[7:0]`, `in_bus[7:0]`) |

- **Unified `in_bus[15:0]`:** `{4'b0, loopback_bit, ui_in[7:5], uio_in[7:0]}` (power-of-2 index wrap via `& 4'hF`).
- **Unified `out_bus[15:0]`:** `out_bus[7:0]` maps to `uio[7:0]` (with per-pin `uio_oe`); `out_bus[15:8]` maps to `uo_out[7:0]` (`uo_out[0]` overridden by `host_miso` whenever `host_cs_n == 0`).
- **Reset (`rst_n`):** Active-low reset clears all FFs, FIFOs, CSRs, and forces `uio_oe = 8'h00` and `uo_out = 8'h00`.

### Open-Drain & Differential Driver Semantics
- **Normal (`od_en == 0, diff_en == 0`):** pin `out = val`, `oe = pindir`.
- **Open-drain (`od_en == 1`):** for pins driven by the SM (`OUT PINS`, `SET PINS`, `SIDE-SET`, or FE TX): `out = 1'b0`, `oe = ~val` (`val=0` pulls line LOW; `val=1` releases to Hi-Z pull-up). **`WAIT` and `IN PINS` always sample physical `uio_in`**, enabling clock stretching and arbitration detection.
- **Differential (`diff_en == 1`):** drives pin pair `(fe_out_pin, fe_out_pin + 1)` with `{D+, D-} = {tx_bit, ~tx_bit}` (inverted if `inv_tx=1`). `FE_EOP` forces `{D+, D-} = 2'b00` (SE0). Receiver reads `D+ = in_bus[fe_in_pin]`, `D- = in_bus[fe_in_pin + 1]`, asserts `se0_det = (~D+ & ~D-)`.

---

## 4. Host SPI Protocol (Mode 0, MSB-First, Zero-CDC)

Framed by `host_cs_n == 0`:

| Opcode | Name | Payload | Description |
|---|---|---|---|
| `0x01` | `WRITE_IMEM` | `addr[7:0]`, `(hi, lo)...` | Auto-increment write of 16-bit instructions |
| `0x02` | `READ_IMEM` | `addr[7:0]`, dummy bytes | Auto-increment readback of 16-bit instructions |
| `0x03` | `WRITE_CSR` | `csr_addr[7:0]`, `val[7:0]` | Write global or per-SM CSR |
| `0x04` | `READ_CSR` | `csr_addr[7:0]`, dummy | Read CSR / status / PC / FIFO levels |
| `0x05` | `PUSH_TX` | `sm[7:0]`, `data[7:0]...` | Stream bytes into SM TX FIFO (`sm[0]`) |
| `0x06` | `PULL_RX` | `sm[7:0]`, dummy bytes | Stream bytes out of SM RX FIFO (`sm[0]`) |
| `0x07` | `CRC_WRITE` | `reg[7:0]`, `b3, b2, b1, b0` | Write 32-bit CRC/LFSR register (`DATA_IN` takes byte(s)) |
| `0x08` | `CRC_READ` | `reg[7:0]`, 4 dummy bytes | Read 32-bit CRC/LFSR result (MSB-first) |
| `0x0F` | `CTRL` | `flags[7:0]` | `[1:0]` run mask, `[2]` single-step pulse, `[3]` soft reset, `[4]` clear sticky IRQs |

*Max host SCK:* `<= clk / 5` cleanly oversampled via 2-FF synchronizers (≤ 8 MHz at 40 MHz slow-corner sign-off, ≤ 12 MHz at 60 MHz typical silicon).

---

## 5. Frozen 16-Bit ISA (v1.0)

```text
[15:13] opcode (3b)   [12:8] sideset / delay (5b)   [7:0] operands (8b)
```

- When `sideset_cnt = S` (`0..3`), bits `[12 : 13-S]` are side-set pins (applied immediately on execution, including during `WAIT` stalls!), and bits `[12-S : 8]` are inline post-instruction stall cycles `0 .. 2^(5-S)-1`.

| Op | Mnemonic | `[7:0]` Layout | Semantics |
|---|---|---|---|
| `000` | `JMP` | `cond[7:5]`, `target[4:0]` | `next_pc = jmp_base + target` if `cond`: `0=ALWAYS`, `1=!X`, `2=X--` (branch if `X!=0`, always decrement), `3=!Y`, `4=Y--`, `5=X!=Y`, `6=PIN` (`in_bus[jmp_pin]`), `7=!OSRE` (`osr_cnt != 0`) |
| `001` | `WAIT` | `pol[7]`, `src[6:5]`, `idx[4:0]` | Stall until `src[idx] == pol` (`src`: `0=GPIO`, `1=PIN` @ `(in_base+idx[3:0])&15`, `2=IRQ` (`idx[4]`=auto-clear), `3=FE_EVENT`: `0=rx_bit_valid, 1=rx_byte_valid, 2=se0_det, 3=edge_det, 4=stuff_err, 5=dpll_lock, 6=tx_ready, 7=rx_eop`) |
| `010` | `IN` | `src[7:5]`, `cnt[4:0]` (`0`=16) | Shift `cnt` bits into `ISR` (`src`: `0=PINS`, `1=X`, `2=Y`, `3=NULL`, `4=STATUS`, `5=FE_RX`, `6=TIMESTAMP`, `7=CRC_LO`). Autopush if enabled & `isr_cnt >= push_thresh`. |
| `011` | `OUT` | `dst[7:5]`, `cnt[4:0]` (`0`=16) | Shift `cnt` bits out of `OSR` (`dst`: `0=PINS`, `1=X`, `2=Y`, `3=NULL`, `4=PINDIRS`, `5=PC` (`jmp_base+val[4:0]`), `6=FE_TX` (stalls if `!tx_ready`), `7=CRC`). Autopull if enabled & `osr_cnt == 0`. |
| `100` | `PUSH`/`PULL` | `dir[7]`, `iff[6]`, `blk[5]`, `sub[4:0]` | `dir=0`: `PUSH` `ISR[7:0]`→RX FIFO, clear `ISR`. `dir=1`: `PULL` TX FIFO→`OSR[7:0]`, `osr_cnt=8` (if empty & `!blk`, loads `X[7:0]`). |
| `101` | `MOV` | `dst[7:5]`, `op[4:3]`, `src[2:0]` | `op`: `0=NONE`, `1=INV`, `2=BITREV`. `dst/src`: `0=PINS`, `1=X`, `2=Y`, `3=ISR`, `4=OSR`, `5=STATUS`, `6=CRC_LO`, `7=TS_LO`. |
| `110` | `IRQ`/`CTRL` | `is_ctrl[7]`, payload `[6:0]` | `is_ctrl=0`: `clr[6]`, `wait[5]`, `idx[2:0]` (set/clear/wait global IRQ flag). `is_ctrl=1`: `cmd[4:0]` (`0=FE_FLUSH`, `1=FE_EOP`, `2=CRC_RST`, `3=TS_RST`, `4=TS_SNAP`, `5=CLR_ERR`). |
| `111` | `SET` | `dst[7:5]`, `imm[4:0]` | `dst`: `0=PINS`, `1=X`, `2=Y`, `3=PINDIRS`, `4=JMP_BASE_LO`, `5=FE_TX_BIT` (`imm[0]`), `6=RESERVED`, `7=RESERVED`. |

---

## 6. Frozen CSR Address Map

### Global (`0x00..0x0F`)
| Addr | Name | Access | Bits |
|---|---|---|---|
| `0x00` | `GLB_CTRL` | RW | `[1:0]` SM en, `[2]` step pulse, `[3]` soft reset, `[4]` loop SM0→SM1, `[5]` loop SM1→SM0, `[6]` `uo0_as_proto` |
| `0x01` | `GLB_STATUS` | RO | `[1:0]` SM run, `[3:2]` TX full, `[5:4]` TX empty, `[7:6]` RX empty |
| `0x02` | `GLB_STATUS2` | RO | `[1:0]` RX full, `[3:2]` FE stuff_err, `[5:4]` FE se0_det, `[7:6]` FE rx_byte_valid |
| `0x03` | `GLB_IRQ` | RW1C | `[7:0]` inter-SM IRQ flags |
| `0x04` | `GLB_LOOP_MAP` | RW | `[3:0]` SM0 loopback pin, `[7:4]` SM1 loopback pin |
| `0x05` | `SM0_PC` | RO | `[6:0]` current PC |
| `0x06` | `SM1_PC` | RO | `[6:0]` current PC |
| `0x07` | `FIFO_LVL_0` | RO | `{rx_cnt[3:0], tx_cnt[3:0]}` |
| `0x08` | `FIFO_LVL_1` | RO | `{rx_cnt[3:0], tx_cnt[3:0]}` |
| `0x09` | `GLB_SLOT_WHEEL` | RW | `[3:0]` 4-slot TDM `wheel_cfg` (slot `k` runs SM `wheel_cfg[k]`), `[6:4]` reserved, `[7]` `auto_skip`. Reset `0x8A` (`auto_skip=1`, 50/50 `[SM0, SM1, SM0, SM1]`); `0x88` = 75/25 `[SM0, SM0, SM0, SM1]` |

### Per-SM (`SM0 = 0x20 + off`, `SM1 = 0x40 + off`)
| Off | Name | Bits |
|---|---|---|
| `0x00` | `CLKDIV_LO` | `div[7:0]` (step every `div+1` clk cycles; `0`=60 MHz) |
| `0x01` | `CLKDIV_HI` | `div[15:8]` |
| `0x02` | `PIN_BASE` | `[3:0]` `in_base`, `[7:4]` `out_base` |
| `0x03` | `PIN_BASE2` | `[3:0]` `set_base`, `[7:4]` `sideset_base` |
| `0x04` | `PIN_CNT` | `[2:0]` `out_cnt-1`, `[5:3]` `set_cnt-1`, `[7:6]` `sideset_cnt` (`0..3`) |
| `0x05` | `PIN_JMP` | `[3:0]` `jmp_pin`, `[4]` `od_en`, `[5]` reserved |
| `0x06` | `EXEC_WRAP` | `[6:0]` `wrap_top` |
| `0x07` | `EXEC_WRAP2` | `[6:0]` `wrap_bot` |
| `0x08` | `JMP_BASE` | `[6:0]` `jmp_base` |
| `0x09` | `SHIFT_CTRL` | `[0]` `in_right`, `[1]` `out_right`, `[2]` `autopush`, `[3]` `autopull`, `[7:4]` `push_thresh` (`0`=16) |
| `0x0A` | `FE_CFG0` | `[1:0]` `codec_mode` (`0=RAW,1=NRZI,2=MANCH`), `[2]` `diff_en`, `[3]` `inv_tx`, `[4]` `inv_rx`, `[5]` `fe_tx_en`, `[6]` `fe_rx_en`, `[7]` `dpll_en` |
| `0x0B` | `FE_CFG1` | `[2:0]` `stuff_n` (`0`=off), `[3]` `stuff_pol`, `[6:4]` `dpll_gain` (`0..7`), `[7]` reserved |
| `0x0C` | `FE_PERIOD_LO` | `Q8.4` bit period `[7:0]` (e.g., `640`=`0x0280` for USB LS, `96`=`0x0060` for 10BASE-T) |
| `0x0D` | `FE_PERIOD_HI` | `Q8.4` bit period `[15:8]` |
| `0x0E` | `FE_PIN` | `[3:0]` `fe_out_pin` (`0..15`), `[7:4]` `fe_in_pin` (`0..11`) |
| `0x0F` | `STATUS_CFG` | `[3:0]` `status_sel` (`0=tx_empty,1=rx_full,2=fe_rx_valid,3=fe_tx_ready,4=se0_det,5=stuff_err,6=dpll_lock`) |

### Shared CRC/LFSR Registers (`CRC_WRITE` / `CRC_READ` reg index)
| Reg | Name | Width | Notes |
|---|---|---|---|
| `0x00` | `POLY` | 32b | Generator polynomial (MSB-aligned to `width`) |
| `0x01` | `INIT` | 32b | Initial seed |
| `0x02` | `XOROUT` | 32b | Final output XOR mask |
| `0x03` | `CFG` | 32b | `[5:0]` `width` (`1..32`), `[6]` `ref_in`, `[7]` `ref_out`, `[8]` `lfsr_mode` |
| `0x04` | `DATA_IN` | 8b/1b | Feeds LSB byte `[7:0]` into engine |
| `0x05` | `FAULT_MASK` | 32b | XOR mask for fault injection / fuzzing |
| `0x06` | `RESULT` | 32b RO | Finalized CRC (`(ref ? bitrev(state) : state) ^ xorout ^ fault_mask`) |
| `0x07` | `RAW_STATE` | 32b RO | Current internal shift register |
