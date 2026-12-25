# Tiny Tapeout RP2350 Demo Board Guide & Pmod Wiring

This guide covers bringing up **ChronoWire** (`tt_um_wayne_protocol_emulator`) on the **Tiny Tapeout RP2350 demo board**, wiring external Pmods for each protocol class, and running MicroPython bring-up scripts via [tools/rp2350_loader.py](../tools/rp2350_loader.py).

> **Important Note on Silicon Timing & Clock Targets**
> - Baseline `main` signs off in [src/config.json](../src/config.json) at **40 MHz** (`CLOCK_PERIOD = 25.0 ns`) for clean slow-corner STA closure:
>   - **Worst-case slow corner:** `44.35 MHz`
>   - **Typical corner:** `70.22 MHz`
>   - **Fast corner:** `106.73 MHz`
> - The Tiny Tapeout RP2350 demo board runs at **60 MHz**, which works with comfortable margin on typical silicon (`~70.22 MHz`). On an unusually slow die, lower the board clock to **40 MHz** and scale `clkdiv` / `fe_period_q8_4` proportionally.
> - **Host SPI SCK ceiling:** ChronoWire oversamples `ui_in[2:0]` through 2-FF synchronizers (zero CDC), so keep host SPI `baudrate <= clk / 5`:
>   - **≤ 12 MHz** at `clk = 60 MHz` (default `6 MHz` in `rp2350_loader.py`)
>   - **≤ 8 MHz** at `clk = 40 MHz`

---

## 1. Clocking & 10BASE-T Frequency Tolerance Note

| Clock Source | Frequency | Accuracy / Spec | Suitable Protocols |
|---|---|---|---|
| RP2350 demo board clock | **60 MHz** (typ. silicon) | **+92 ppm measured** | Host SPI, UART, SPI, I2C, WS2812B, Low-Speed USB (1.5 Mbps, ±1.5% / ±15,000 ppm), lab 10BASE-T loopback |
| External crystal oscillator | **60 MHz** (or **40 MHz** slow-corner fallback) | **±25–50 ppm** (exceeds IEEE 802.3 **±100 ppm**) | Standards-compliant **10BASE-T Ethernet** interoperable with commercial switches/NICs |

> [!WARNING]
> **+92 ppm vs ±100 ppm (10BASE-T):** The measured RP2350 demo board clock accuracy (**+92 ppm**) sits inside IEEE 802.3's **±100 ppm** tolerance with only **~8 ppm** of margin. Temperature drift or board-to-board crystal variance can push it out of spec against strict Ethernet PHYs. For compliant external 10BASE-T links, feed `clk` from a dedicated **±25–50 ppm external oscillator** rather than the RP2350 clock generator.

---

## 2. Exact Chip Pinout

All chip I/Os operate at **3.3 V** on the Tiny Tapeout carrier (1.2 V core on IHP 130 nm CMOS5L). On reset (`rst_n = 0`), `uio_oe` resets to `8'h00` (safe Hi-Z) and `uo_out` resets to `8'h00`.

| TT Pin | Signal | Dir | Bus Index | Notes |
|---|---|---|---|---|
| `ui_in[0]` | `host_mosi` | In | — | Host SPI Mode 0 MOSI (2-FF synced) |
| `ui_in[1]` | `host_sck` | In | — | Host SPI Mode 0 SCK (≤ `clk/5`, 2-FF synced) |
| `ui_in[2]` | `host_cs_n` | In | — | Host SPI active-low chip select (idle HIGH) |
| `ui_in[3]` | `host_mode` | In | — | Reserved — tie/drive **`0`** |
| `ui_in[4]` | `emul_en` | In | — | Global SM execution gate (2-FF synced; hold **`1`** to run) |
| `ui_in[5]` | `proto_in[0]` | In | `in_bus[8]` | Extra dedicated digital input |
| `ui_in[6]` | `proto_in[1]` | In | `in_bus[9]` | Extra dedicated digital input |
| `ui_in[7]` | `proto_in[2]` | In | `in_bus[10]` | Extra dedicated digital input |
| `uo_out[0]` | `host_miso` | Out | `out_bus[8]` | Host SPI MISO when `host_cs_n=0`; else `out_bus[8]` if `GLB_CTRL[6]=1`, else `0` |
| `uo_out[1]` | `proto_out[0]` | Out | `out_bus[9]` | Default UART TX / WS2812B DIN in smoke demos |
| `uo_out[2]` | `proto_out[1]` | Out | `out_bus[10]` | Programmable fast output |
| `uo_out[3]` | `proto_out[2]` | Out | `out_bus[11]` | Programmable fast output |
| `uo_out[4]` | `proto_out[3]` | Out | `out_bus[12]` | Programmable fast output |
| `uo_out[5]` | `proto_out[4]` | Out | `out_bus[13]` | Programmable fast output |
| `uo_out[6]` | `proto_out[5]` | Out | `out_bus[14]` | Programmable fast output |
| `uo_out[7]` | `proto_out[6]` | Out | `out_bus[15]` | Programmable fast output |
| `uio[0]` | `pio[0]` | Bidir | `in_bus[0]` / `out_bus[0]` | SPI MOSI / I2C SCL / USB LS `D+` |
| `uio[1]` | `pio[1]` | Bidir | `in_bus[1]` / `out_bus[1]` | SPI SCK / I2C SDA / USB LS `D-` |
| `uio[2]` | `pio[2]` | Bidir | `in_bus[2]` / `out_bus[2]` | SPI `CS_n` / 10BASE-T `TD+` |
| `uio[3]` | `pio[3]` | Bidir | `in_bus[3]` / `out_bus[3]` | SPI MISO / 10BASE-T `TD-` |
| `uio[4]` | `pio[4]` | Bidir | `in_bus[4]` / `out_bus[4]` | Bidirectional programmable IO |
| `uio[5]` | `pio[5]` | Bidir | `in_bus[5]` / `out_bus[5]` | Bidirectional programmable IO |
| `uio[6]` | `pio[6]` | Bidir | `in_bus[6]` / `out_bus[6]` | Bidirectional programmable IO |
| `uio[7]` | `pio[7]` | Bidir | `in_bus[7]` / `out_bus[7]` | Bidirectional programmable IO |

### Host SPI Frame & Active Hardware Limits
- **SPI Mode:** Mode 0 (`CPOL=0`, `CPHA=0`), MSB-first, framed by `host_cs_n == 0`.
- **Opcodes:** `0x01 WRITE_IMEM`, `0x02 READ_IMEM`, `0x03 WRITE_CSR`, `0x04 READ_CSR`, `0x05 PUSH_TX`, `0x06 PULL_RX`, `0x07 CRC_WRITE`, `0x08 CRC_READ`, `0x0F CTRL`.
- **Active IMEM depth:** The current FF-array instance in `tt_um_wayne_protocol_emulator.sv` implements **64 × 16-bit instructions** (addresses `0..63`, while `cw_pkg::IMEM_DEPTH` defines the 7-bit protocol range `0..127`). `from_rp2350()` defaults `imem_depth=64` to catch out-of-range loads early.
- **Barrel TDM slot wheel (`CSR 0x09`, `GLB_SLOT_WHEEL`):**
  - Reset default: `0x8A` (`auto_skip=1`, `wheel_cfg=4'b1010` → `[SM0, SM1, SM0, SM1]`, 50/50 share).
  - Recommended for **10BASE-T TX+RX loopback**: `0x88` (`auto_skip=1`, `wheel_cfg=4'b1000` → `[SM0, SM0, SM0, SM1]`, 75/25 share so TX byte-boundary overhead fits inside 6 clk/bit).

---

## 3. Pmod Wiring Notes by Protocol

### A. UART TX / WS2812B / SPI Mode 0 (3.3 V Direct Digital)
- **UART TX (`demo_uart_tx`):** `uo_out[1]` (`out_bus[9]`) → USB-UART RX (3.3 V TTL only) + shared `GND`.
- **WS2812B (`demo_ws2812b`):** `uo_out[1]` → 220–330 Ω series resistor → strip `DIN` + shared `GND` (note: many 5 V WS2812B strips accept 3.3 V logic reliably at ≤ 3.3 V–4.5 V supply, or use a 74AHCT125 level shifter for 5 V strips).
- **SPI Mode 0 (`demo_spi_mode0`):** `uio[0]=MOSI`, `uio[1]=SCK`, `uio[2]=CS_n`, `uio[3]=MISO` + shared `GND`. For quick loopback without a peripheral, jumper `uio[0]` → `uio[3]`.

### B. I2C Controller (Open-Drain + External Pull-Ups)
ChronoWire sets `od_en=1` so pins drive `out=0, oe=~val` (pulling LOW for `0` and releasing to Hi-Z for `1`) while `WAIT 1 GPIO SCL` and `IN PINS` always sample physical `uio_in`.

```text
3.3 V ──┬────[ 2.2 kΩ – 4.7 kΩ ]────┬── uio[0] (SCL) ──> Target SCL
        │                           │
        └────[ 2.2 kΩ – 4.7 kΩ ]────┴── uio[1] (SDA) <─> Target SDA
                                         GND         ──  Target GND
```

- **Required:** external pull-up resistors (`2.2 kΩ` for 400 kHz fast-mode, `4.7 kΩ` for 100 kHz standard-mode) to **3.3 V** on both `uio[0]` (`SCL`) and `uio[1]` (`SDA`). Do **not** rely on weak internal RP2350 pulls if the carrier disconnects them during emulation.
- For 5 V I2C targets, insert a bidirectional MOSFET level shifter (e.g., BSS138 Pmod).

### C. Low-Speed USB (1.5 Mbps, Differential `D+`/`D-`)
ChronoWire drives differential NRZI with `N=6` bit-stuffing and `SE0` (`D+=0, D-=0`) EOP on `uio[0]` (`D+`) and `uio[1]` (`D-`) at `fe_period_q8_4 = 0x0280` (40.0 clk/bit @ 60 MHz).

```text
uio[0] (D+) ──[ 22 Ω – 33 Ω ]──┬── USB D+
                               │
uio[1] (D-) ──[ 22 Ω – 33 Ω ]──┼── USB D-
                               │
3.3 V ───────[ 1.5 kΩ ]────────┘   (LS device pull-up on D- only; omit for loopback)
GND ────────────────────────────── USB GND
```

- **Series resistors:** `22 Ω–33 Ω` close to the Pmod header for edge-rate control / impedance matching (`90 Ω` diff pair) and fault protection against accidental bus contention.
- **Pull-up resistor:** `1.5 kΩ` from `D-` (`uio[1]`) to **3.3 V** identifies a **Low-Speed** USB device to a host port. Omit or jumper-disable during internal/wire loopback tests.
- **Level shifting & transceiver note:** Tiny Tapeout I/O is 3.3 V LVCMOS (matches USB 3.0–3.6 V logic levels for prototyping, though not 5 V tolerant on `VBUS`). **Never connect USB `VBUS` (+5 V) directly to any TT pin.** For production/long cables or ESD safety, place a 3.3 V USB differential transceiver (e.g., FS/LS PHY) or TVS ESD array + level-limiting clamp between the Pmod and the USB connector.
- **Loopback test (`demo_usb_ls_loopback`):** no pull-up required; simply let `uio[0]`/`uio[1]` drive cleanly (or add a jumper between TX and RX nodes if routing externally).

### D. 10BASE-T Ethernet (10 Mbps, IEEE 802.3 Manchester)
ChronoWire drives differential IEEE 802.3 Manchester on `uio[2]` (`TD+`) and `uio[3]` (`TD-`) at `fe_period_q8_4 = 0x0060` (6.0 clk/bit = 3 clk/half-bit @ 60 MHz), with `GLB_SLOT_WHEEL = 0x88` (75% SM0 / 25% SM1).

```text
External ±25–50 ppm 60 MHz Osc ──> TT clk (recommended for IEEE 802.3 ±100 ppm compliance)

uio[2] (TD+) ──> Differential Line Driver / Pmod ──> 1:1 Pulse Transformer ──> RJ45 Pin 1 (TX+)
uio[3] (TD-) ──> (AC-coupled, ±2.5 V peak swing)     (1500 Vrms isolation) ──> RJ45 Pin 2 (TX-)
```

- **Magnetics & line driver (mandatory for real Ethernet):** Do **not** wire TT CMOS pins directly to an RJ45 cable. Use a **10BASE-T Ethernet magnetics / line-driver Pmod** (1:1 pulse transformer + differential driver/pre-emphasis to produce the IEEE 802.3 ±2.5 V differential swing with galvanic isolation).
- **Receiver front-end (for RX from a real link):** Real 10BASE-T inputs swing differentially and require a differential comparator/line receiver converting `RD+`/`RD-` back to 3.3 V LVCMOS levels before `uio[2:3]` (or a separate RX pin pair).
- **Clocking:** Use a **dedicated external ±25–50 ppm oscillator** for `clk` when connecting to commercial Ethernet equipment (RP2350 demo board measured **+92 ppm** vs **±100 ppm** spec).
- **Quick bench loopback (`demo_eth_10baset_loopback`):** For pure digital self-test on the demo board, leave RJ45 disconnected and read back `uio[3:2]` directly via SM1.

---

## 4. End-to-End MicroPython Quickstart

### Step 1: Assemble firmware on your workstation (optional)
The built-in smoke demos are pre-assembled inside `tools/rp2350_loader.py`. For custom `.asm` files:

```bash
python3 tools/asm.py firmware/uart_tx.asm --format json -o uart_tx.json
# Alternatives: --format hex (line-separated 16-bit hex) or raw BE .bin
```

### Step 2: Copy files to the RP2350 MicroPython filesystem
Copy `tools/rp2350_loader.py` (and any custom `uart_tx.json`) onto the RP2350 using `mpremote` or Thonny:

```bash
mpremote cp tools/rp2350_loader.py :rp2350_loader.py
mpremote cp uart_tx.json :uart_tx.json   # optional custom firmware
```

### Step 3: Bring up ChronoWire & run smoke demos (RP2350 REPL)
Substitute your Tiny Tapeout carrier's exact RP2350 GPIO numbers for `ui_in[0:2]`, `uo_out[0]`, `rst_n`, and `ui_in[4]` (`emul_en`):

```python
import rp2350_loader as cw

# Replace with the RP2350 GPIO numbers wired to your TT demo board header
loader = cw.ChronoWireLoader.from_rp2350(
    spi_id=0,
    mosi_pin=MOSI_GPIO,     # -> ui_in[0] (host_mosi)
    sck_pin=SCK_GPIO,       # -> ui_in[1] (host_sck)
    cs_pin=CS_GPIO,         # -> ui_in[2] (host_cs_n)
    miso_pin=MISO_GPIO,     # <- uo_out[0] (host_miso)
    rst_n_pin=RST_N_GPIO,   # -> rst_n (optional)
    emul_en_pin=EN_GPIO,    # -> ui_in[4] (emul_en, optional; else tie HIGH)
    baudrate=6_000_000,     # <= 12 MHz @ 60 MHz clk (<= 8 MHz @ 40 MHz)
)

# 1. Reset chip & verify Host SPI + GF(2) CRC-32/IEEE engine
loader.reset_chip()
crc = loader.run_crc_selftest()
print("CRC-32/IEEE OK:", hex(crc))  # 0xcbf43926

# 2. Quick built-in smoke demos
cw.demo_uart_tx(loader, b"ChronoWire!\r\n", baud=115200)
cw.demo_ws2812b(loader, (0x20, 0x00, 0x10))          # dim purple GRB @ 800 kHz
print("SPI RX:", cw.demo_spi_mode0(loader, b"\xA5\x3C"))
print("I2C ACKs:", cw.demo_i2c_write(loader, (0xA6,)))  # 0=ACK, 1=NACK

# 3. Full-chip front-end loopbacks (1.5 Mbps USB LS & 10 Mbps 10BASE-T)
print("USB LS RX:", [hex(x) for x in cw.demo_usb_ls_loopback(loader)])
print("10BASE-T RX:", [hex(x) for x in cw.demo_eth_10baset_loopback(loader)])

# 4. Load custom assembled firmware (.json / .hex / .bin)
meta = loader.load_firmware_file("uart_tx.json", verify=True)
print("Loaded", len(meta["words"]), "words at", meta["load_addr"])
```

### Step 4: Manual single-step debug over Host SPI
```python
loader.ctrl(0x00)                  # halt both SMs
print("SM0 PC:", loader.read_sm_pc(0))
loader.ctrl(cw.CTRL_STEP)          # advance halted SM(s) by 1 instruction (bypasses clkdiv)
print("SM0 PC after step:", loader.read_sm_pc(0))
```
