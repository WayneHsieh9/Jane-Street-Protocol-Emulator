; ChronoWire Firmware: WS2812B (NeoPixel) Single-Wire PWM TX (Novel Protocol)
; ---------------------------------------------------------------------------
; Demonstrates arbitrary asymmetric pulse-width protocols with zero hardcoded
; hardware — pure cycle-accurate sequencer + side-set + inline delay.
;
; Exact timing at 60 MHz with clkdiv = 4 (12 MHz SM tick = 83.33 ns/tick):
;   Bit period = 15 ticks = 1.25 us (800 kHz)
;   '0' bit: HIGH 5 ticks (417 ns, spec 400 ns +/-150 ns), LOW 10 ticks (833 ns)
;   '1' bit: HIGH 10 ticks (833 ns, spec 800 ns +/-150 ns), LOW 5 ticks (417 ns)
;
; Pin mapping:
;   sideset_base = DIN, sideset_cnt = 1 (host sets DIN pindir=1)
; CSR config:
;   out_right = 0 (MSB-first), autopull = 0, sideset_cnt = 1
; ---------------------------------------------------------------------------
.program ws2812b_tx
.sideset 1

.wrap_target
    PULL BLOCK          side 0      ; wait for next GRB byte (line stays LOW)
    OUT NULL, 8         side 0      ; align OSR[7:0] -> OSR[15:8] (MSB-first)
    SET X, 7            side 0      ; 8 bits per byte
bitloop:
    OUT Y, 1            side 0 [3]  ; 4 ticks LOW (tail of previous bit)
    JMP !Y do_zero      side 1 [4]  ; 5 ticks HIGH (start pulse for both 0 and 1)
    JMP bit_cont        side 1 [4]  ; '1': +5 ticks HIGH = 10 ticks HIGH total
do_zero:
    JMP bit_cont        side 0 [4]  ; '0': +5 ticks LOW (5 ticks HIGH total)
bit_cont:
    JMP X-- bitloop     side 0      ; 1 tick LOW (total LOW: 10 for '0', 5 for '1')
.wrap
