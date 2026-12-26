; ChronoWire Firmware: NEC IR Pulse-Distance Baseband Envelope TX
; ---------------------------------------------------------------------------
; Emits the standard NEC consumer IR baseband envelope (active-HIGH mark) with
; ZERO timing error on every symbol AND across byte boundaries!
; (1 SM tick = 0.25 T = 140.625 us; 4 ticks = 1 T = 562.5 us):
;   - Leader mark:   16 T = 64 ticks = 9.000 ms HIGH
;   - Leader space:   8 T = 32 ticks = 4.500 ms LOW
;   - Data bit '0':   1 T mark (4 ticks H) + 1 T space (4 ticks L)  = 1.125 ms
;   - Data bit '1':   1 T mark (4 ticks H) + 3 T space (12 ticks L) = 2.250 ms
;   - Trailing stop:  1 T mark (4 ticks H) = 562.5 us HIGH
; Frame payload: 4 bytes LSB-first (addr, ~addr, cmd, ~cmd) -> fits 4x8b TX FIFO!
;
; Exact timing (1 tick = 140.625 us -> 7111.111 Hz SM tick):
;   At 60 MHz: clkdiv = 8437 -> 60,000,000 / 8438 = 7110.69 Hz (-0.006% err)
;   At 40 MHz: clkdiv = 5624 -> 40,000,000 / 5625 = 7111.11 Hz (0.000% err)
;   General:   clkdiv = round(f_clk_hz * 140.625e-6) - 1
;   Note: Output is the baseband envelope; gate with a 38 kHz carrier (external
;         AND gate or SM1 running a 38 kHz square wave) to drive an IR LED.
;   For fast RTL sim: clkdiv = 0 (exact ticks: 64H/32L, 4H+4L / 4H+12L, 4H).
;
; CSR config:
;   set_base = ir_pin, set_cnt = 1, sideset_base = ir_pin, sideset_cnt = 1
;   out_right = 1 (LSB-first), autopull = 0, od_en = 0
; ---------------------------------------------------------------------------
.program nec_ir_tx
.sideset 1

    SET PINDIRS, 1          side 0      ; configure IR envelope pin as output

.wrap_target
    PULL BLOCK              side 0      ; fetch byte 0 (addr) — idles LOW
    ; --- Leader mark: 64 ticks HIGH (16 T = 9.000 ms) ---
    SET X, 3                side 1      ; 1 tick HIGH
ldr_hi:
    JMP X-- ldr_hi          side 1 [14] ; 4 x 15 = 60 ticks HIGH
    SET PINS, 1             side 1 [2]  ; +3 ticks HIGH = 64 ticks total!
    ; --- Leader space: 32 ticks LOW (8 T = 4.500 ms) ---
    SET Y, 3                side 0 [15] ; 16 ticks LOW
    JMP have_byte           side 0 [13] ; 14 ticks LOW (+2 at have_byte = 32 ticks!)
have_byte:
    JMP bit_start           side 0 [1]  ; 2 ticks LOW (completes 4T/12T on bits 0..6!)
next_byte:
    PULL BLOCK              side 0      ; 1 tick LOW (completes 4T/12T on bit 7!)
bit_start:
    OUT X, 1                side 1 [3]  ; 4 ticks HIGH (1 T mark)
    JMP !X space_zero       side 0      ; 1 tick LOW
    SET PINS, 0             side 0 [7]  ; '1': +8 ticks LOW (total +1+2 = 12 = 3 T!)
space_zero:
    JMP !OSRE have_byte     side 0      ; 1 tick LOW (non-last -> have_byte[1] = +2)
    JMP Y-- next_byte       side 0      ; 1 tick LOW (last byte 0..2 -> PULL = +1)
    ; --- Trailing stop burst: 4 ticks HIGH (1 T = 562.5 us) ---
    SET PINS, 0             side 0      ; 1 tick LOW (completes 4T/12T on bit 31!)
    SET PINS, 1             side 1 [3]  ; 4 ticks HIGH
    SET PINS, 0             side 0      ; return LOW (idle)
.wrap
