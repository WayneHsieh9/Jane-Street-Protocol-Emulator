; ChronoWire Second-Use Demo: Hardware Protocol Fuzzer + Timestamped Edge Sniffer
; ---------------------------------------------------------------------------
; Zero hardcoded fuzzing or logic-analyzer silicon! Combines TWO built-in
; ChronoWire primitives across SM0 -> SM1 INTERNAL LOOPBACK (zero jumper wires!):
;   1. cw_crc_lfsr `fault_mask` (REG 0x05): XOR-injects deterministic bit-flips
;      into the finalized CRC trailer transmitted on the wire by SM0.
;   2. SM1 timestamp counter (CTRL TS_RST / CTRL TS_SNAP / IN TS, 8): measures
;      real clk-cycle delta between every rising and falling edge seen on the
;      internal loopback wire (GLB_CTRL[4]=1, GLB_LOOP_MAP=0x00 -> GPIO 11).
;
; Fits BOTH state machines together inside the active 64x16 IMEM:
;   - SM0 @ IMEM[0..21]:  Protocol Fuzzer TX (sync + 8b payload + 8b fuzzed CRC)
;   - SM1 @ IMEM[32..44]: Timestamped Edge-Interval Sniffer RX (H/L deltas)
;
; Timing:
;   SM0: clkdiv = 3 -> 4 clk cycles per tick; 1 bit = 4 ticks = 16 real clk cycles!
;     At 60 MHz: 3.75 Mbps wire bit rate (16 clk/bit, fits cleanly in 8-bit delta!)
;     At 40 MHz: 2.50 Mbps wire bit rate (16 clk/bit)
;   SM1: clkdiv = 0 -> runs at full slot rate, capturing exact clk-cycle deltas!
;
; CSR setup (internal loopback SM0 uio[0] -> SM1 in_bus[11]):
;   GLB_CTRL     = 0x10 (loop SM0->SM1; then | 0x03 to run both)
;   GLB_LOOP_MAP = 0x00 (monitor SM0 out_bus_q[0])
;   SM0: out_base=0, out_cnt=1, set_base=0, set_cnt=1, out_right=0 (MSB-first),
;        in_right=0, clkdiv=3, wrap_bot=2, wrap_top=21, jmp_base=0
;   SM1: in_right=0, clkdiv=0, wrap_bot=35, wrap_top=44, jmp_base=32
;   CRC engine: CRC-8/SMBUS (WIDTH=8, POLY=0x07, INIT=0x00, XOROUT=0x00)
;               Set REG_FAULT_MASK=0x00 for clean frame; non-zero to inject faults!
;
; Wire frame emitted by SM0 (starts/ends LOW, MSB-first):
;   1. Sync marker: 1 bit HIGH (16 clk) + 1 bit LOW (16 clk)
;   2. 8-bit payload byte (MSB-first, 16 clk/bit)
;   3. 8-bit CRC-8 ^ fault_mask trailer (MSB-first, 16 clk/bit)
;   4. Trailing LOW idle (returns line to 0 for next frame)
; ---------------------------------------------------------------------------
.program fault_fuzz_ts
.sideset 0

; ===================== SM0: Protocol Fuzzer TX (@ IMEM[0]) =====================
.org 0
.jmp_base 0
    SET PINDIRS, 1              ; uio[0] = output
    SET PINS, 0                 ; idle LOW
.wrap_target
    PULL BLOCK                  ; fetch payload byte (keeps last CRC readable while idle!)
    CTRL CRC_RST                ; seed CRC engine (CRC-8 = 0x00)
    MOV Y, OSR                  ; save payload byte in Y
    ; --- Feed all 8 payload bits MSB-first into cw_crc_lfsr ---
    SET X, 7
crc_feed:
    OUT CRC, 1                  ; 1 bit/step into shared CRC-8 engine
    JMP X-- crc_feed
    ; --- Emit sync marker: 1 bit HIGH, 1 bit LOW (4 ticks each = 16 clk) ---
    MOV OSR, Y                  ; restore payload byte (osr_cnt = 16)
    OUT NULL, 8                 ; align osr_cnt = 8 (MSB-first in [7:0])
    SET PINS, 1 [3]             ; sync HIGH (16 clk)
    SET PINS, 0 [3]             ; sync LOW  (16 clk)
    ; --- Emit 8 payload bits MSB-first ---
    SET X, 7
pay_tx:
    OUT PINS, 1 [2]             ; drive bit (3 ticks)
    JMP X-- pay_tx              ; hold 4th tick (16 clk/bit total)
    ; --- Latch finalized CRC ^ fault_mask and emit 8 trailer bits ---
    IN CRC_LO, 8                ; ISR[7:0] = crc_result[7:0] (includes fault_mask!)
    MOV OSR, ISR                ; OSR[7:0] = fuzzed CRC (osr_cnt = 16)
    OUT NULL, 8                 ; align osr_cnt = 8 (MSB-first in [7:0])
    SET X, 7
crc_tx:
    OUT PINS, 1 [2]             ; drive fuzzed CRC bit (3 ticks)
    JMP X-- crc_tx              ; hold 4th tick
    SET PINS, 0 [3]             ; return idle LOW (16 clk)
.wrap

; ============ SM1: Timestamped Edge-Interval Sniffer (@ IMEM[32]) ============
; NOTE: uses .wrap_bot=35, .wrap_top=44 (no JMP needed, so file-wide jmp_base=0
; stays intact for SM0!).
.org 32
    WAIT 0 GPIO 11              ; [32] sync to idle LOW on internal loopback
    WAIT 1 GPIO 11              ; [33] catch rising edge of SM0 sync marker
    CTRL TS_RST                 ; [34] zero 16-bit real-clk timestamp counter
sniffer_loop:                   ; [35] <- SM1 wrap_bot
    WAIT 0 GPIO 11              ; [35] wait falling edge (end of HIGH run)
    CTRL TS_SNAP                ; [36] latch exact HIGH-pulse cycle count
    IN TS, 8                    ; [37] load ts_latch[7:0] into ISR[7:0]
    PUSH BLOCK                  ; [38] push HIGH-pulse delta to SM1 RX FIFO
    CTRL TS_RST                 ; [39] reset counter for next LOW run
    WAIT 1 GPIO 11              ; [40] wait rising edge (end of LOW run)
    CTRL TS_SNAP                ; [41] latch exact LOW-pulse cycle count
    IN TS, 8                    ; [42]
    PUSH BLOCK                  ; [43] push LOW-pulse delta to SM1 RX FIFO
    CTRL TS_RST                 ; [44] <- SM1 wrap_top (wraps to 35!)
