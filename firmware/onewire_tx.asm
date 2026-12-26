; ChronoWire Firmware: Dallas/Maxim 1-Wire Reset + Presence + Byte Write (Open-Drain)
; ---------------------------------------------------------------------------
; Protocol: single-wire open-drain bidirectional bus (external pull-up resistor).
;   1. Reset pulse: pull LOW for 480 us (48 ticks), release Hi-Z.
;   2. Presence detect: sample physical DQ line at +70 us (7 ticks) -> RX FIFO
;      (bit 0 = 0 means slave pulled presence LOW; bit 0 = 1 means no slave).
;   3. Recovery: wait 410 us (41 ticks) before bit slots.
;   4. Write byte (LSB-first, 8 slots x 70 us = 7 ticks/slot):
;      - '0' slot: 60 us LOW (6 ticks) + 10 us release (1 tick)
;      - '1' slot: 10 us LOW (1 tick)  + 60 us release (6 ticks)
;
; Exact timing (1 tick = 10.0 us -> 100 kHz SM tick):
;   At 60 MHz: clkdiv = 599  -> 60,000,000 / (599 + 1) = 100,000 Hz (10.00 us/tick)
;   At 40 MHz: clkdiv = 399  -> 40,000,000 / (399 + 1) = 100,000 Hz (10.00 us/tick)
;   General:   clkdiv = (f_clk_hz / 100_000) - 1
;   For fast RTL sim: clkdiv = 0 or 1 (same exact tick counts: 48/7/41, 1+6 vs 6+1).
;
; CSR config:
;   od_en = 1 (SET PINS, 0 pulls DQ LOW; SET PINS, 1 releases Hi-Z)
;   in_base = dq_pin, set_base = dq_pin, set_cnt = 1, sideset_cnt = 0
;   out_right = 1 (LSB-first), in_right = 0, autopush = 0, autopull = 0
;   TX FIFO: 1 byte per transaction (reset + presence + 8 write bits)
;   RX FIFO: 1 byte (bit 0 = sampled presence pulse: 0 = present, 1 = absent)
; ---------------------------------------------------------------------------
.program onewire_tx
.sideset 0

.wrap_target
    SET PINS, 1                 ; release DQ idle HIGH (Hi-Z in open-drain mode)
    PULL BLOCK                  ; wait for byte to write (triggers reset + write)
    ; --- Reset pulse: 48 ticks LOW (480 us @ 10 us/tick) ---
    SET X, 15                   ; 16 iterations x 3 ticks = 48 ticks LOW
    SET PINS, 0                 ; pull DQ LOW (counts with loop below? 1 + 48 = 49)
rst_low:
    JMP X-- rst_low [2]         ; 3 ticks/iter -> 48 ticks (spec: 480-960 us)
    ; --- Release and sample presence at +7 ticks (+70 us) ---
    SET PINS, 1 [6]             ; release DQ Hi-Z, wait 7 ticks (70 us)
    IN PINS, 1                  ; sample physical DQ (0 = presence detected)
    PUSH BLOCK                  ; report presence bit in RX FIFO[0]
    ; --- Recovery: 41 ticks HIGH (410 us) ---
    SET X, 19                   ; 20 iterations x 2 ticks = 40 ticks + 1 = 41 ticks
rst_rec:
    JMP X-- rst_rec [1]
    ; --- Write 8 data bits LSB-first (branch before pulling LOW for exact 1T/6T!) ---
    SET X, 7                    ; 8 bit slots
bit_loop:
    OUT Y, 1                    ; pop next LSB into Y (bus idle HIGH)
    JMP !Y wr_zero              ; decide slot shape while bus is still HIGH
    ; '1' slot: 1 tick LOW (10 us, spec 1-15 us) + 6 ticks HIGH (60 us)
    SET PINS, 0                 ; 1 tick LOW (10 us)
    SET PINS, 1 [3]             ; 4 ticks HIGH
    JMP X-- bit_loop [1]        ; + 2 ticks HIGH = 60 us HIGH (70 us slot)
    JMP slot_done
wr_zero:
    ; '0' slot: 6 ticks LOW (60 us, spec 60-120 us) + 1 tick HIGH (10 us)
    SET PINS, 0 [5]             ; 6 ticks LOW (60 us)
    SET PINS, 1                 ; 1 tick HIGH (10 us recovery)
    JMP X-- bit_loop
slot_done:
    SET PINS, 1                 ; leave bus released HIGH (idle)
.wrap
