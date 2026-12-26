; ChronoWire Firmware: PS/2 Keyboard/Mouse Frame RX (Start + 8b + Parity + Stop)
; ---------------------------------------------------------------------------
; Protocol: device-driven synchronous serial (10 - 16.7 kHz PS/2 CLK, idle HIGH).
;   11-bit frame, sampled on FALLING edge of PS2_CLK:
;     bit 0:    START (always 0)
;     bits 1-8: DATA[7:0] (LSB-first)
;     bit 9:    ODD PARITY
;     bit 10:   STOP (always 1)
;
; Pin mapping (consecutive 2-pin input group):
;   in_base = ps2_data_pin  (PIN 0 = PS2_DATA)
;   in_base + 1             (PIN 1 = PS2_CLK)
;
; Timing (device-clocked; SM only needs >= 20x oversampling of PS2_CLK):
;   At 60 MHz: clkdiv = 149 -> 400 kHz tick (24x oversample @ 16.7 kHz PS2_CLK)
;   At 40 MHz: clkdiv = 99  -> 400 kHz tick (24x oversample @ 16.7 kHz PS2_CLK)
;   For fast RTL sim: clkdiv = 0 or 1.
;   General: clkdiv <= (f_clk_hz / (20 * f_ps2_clk_max)) - 1
;
; CSR config:
;   in_right = 1 (LSB-first), autopush = 0, sideset_cnt = 0
;   RX FIFO output per frame (2 bytes):
;     byte 0: received data byte (LSB-first)
;     byte 1: {6'b0, stop_bit, odd_parity_bit} (right-shifted into [15:14],
;             then shifted down by 14 via IN NULL, 14 -> bits [1:0])
; ---------------------------------------------------------------------------
.program ps2_rx
.sideset 0

.wrap_target
    ; --- Wait for START bit (falling edge of PS2_CLK while DATA == 0) ---
    WAIT 0 PIN 1                ; falling edge of PS2_CLK
    WAIT 1 PIN 1                ; wait rising edge (skip start bit)
    ; --- Sample 8 data bits (LSB-first on falling edge of PS2_CLK) ---
    SET X, 7                    ; 8 data bits
data_loop:
    WAIT 0 PIN 1                ; falling edge of PS2_CLK
    IN PINS, 1                  ; shift PS2_DATA into ISR (MSB->LSB via in_right=1)
    WAIT 1 PIN 1                ; wait rising edge before next falling edge
    JMP X-- data_loop
    IN NULL, 8                  ; move byte from ISR[15:8] down to ISR[7:0]
    PUSH BLOCK                  ; push data byte to RX FIFO
    ; --- Sample odd parity bit and stop bit ---
    WAIT 0 PIN 1                ; falling edge for parity bit
    IN PINS, 1                  ; shift parity into ISR[15]
    WAIT 1 PIN 1
    WAIT 0 PIN 1                ; falling edge for stop bit
    IN PINS, 1                  ; shift stop into ISR[15], parity -> ISR[14]
    WAIT 1 PIN 1
    IN NULL, 14                 ; align {stop, parity} into ISR[1:0]
    PUSH BLOCK                  ; push status byte {6'b0, stop, parity}
.wrap
