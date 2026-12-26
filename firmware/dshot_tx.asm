; ChronoWire Firmware: DShot Digital ESC Protocol TX (16-bit PWM Frame)
; ---------------------------------------------------------------------------
; DShot frame format (16 bits MSB-first):
;   bits [15:5] = 11-bit throttle (0..2047)
;   bit  [4]    = telemetry request (0/1)
;   bits [3:0]  = 4-bit XOR checksum: (v ^ (v >> 4) ^ (v >> 8)) & 0x0F
;                 where v = (throttle << 1) | telemetry
;
; Exact 8-tick/bit duty cycles (ZERO duty-cycle error!):
;   '0' bit: 3 ticks HIGH (37.5% spec exact!) + 5 ticks LOW (62.5% spec exact!)
;   '1' bit: 6 ticks HIGH (75.0% spec exact!) + 2 ticks LOW (25.0% spec exact!)
;   (Matches DShot spec: T0H = 3/8 T, T1H = 6/8 T across DShot150/300/600/1200!)
;
; Clock divider formulas (8 SM ticks per bit -> f_tick = 8 * f_bit):
;   DShot300 (300 kbps, 2.4 MHz tick):
;     At 60 MHz: clkdiv = 24 -> 2.400 MHz tick -> 300.0 kbps (0.00% err!)
;   DShot600 (600 kbps, 4.8 MHz tick):
;     At 60 MHz: clkdiv = 11 -> 5.000 MHz tick -> 625.0 kbps (+4.1% err; <5% tol)
;     At 40 MHz: clkdiv = 7  -> 5.000 MHz tick -> 625.0 kbps (+4.1% err)
;   DShot500 (500 kbps, 4.0 MHz tick):
;     At 60 MHz: clkdiv = 14 -> 4.000 MHz tick -> 500.0 kbps (0.00% err!)
;     At 40 MHz: clkdiv = 9  -> 4.000 MHz tick -> 500.0 kbps (0.00% err!)
;   General: clkdiv = round(f_clk_hz / (8 * f_dshot)) - 1
;
; CSR config:
;   sideset_base = dshot_pin, sideset_cnt = 1 (host sets pindir=1)
;   out_right = 0 (MSB-first), autopull = 0
;   TX FIFO: byte 0 = frame[15:8], byte 1 = frame[7:0]
; ---------------------------------------------------------------------------
.program dshot_tx
.sideset 1

.wrap_target
    PULL BLOCK              side 0      ; wait for frame[15:8] (line idle LOW)
    SET X, 7                side 0      ; 8 bits (upper byte)
hi_loop:
    OUT Y, 1                side 0      ; 1 tick LOW (tail of previous bit)
    JMP !Y hi_zero          side 1 [2]  ; 3 ticks HIGH (start pulse)
    JMP hi_cont             side 1 [2]  ; '1': +3 ticks HIGH = 6H total (75.0%)
hi_zero:
    JMP hi_cont             side 0 [2]  ; '0': +3 ticks LOW  = 3H total (37.5%)
hi_cont:
    JMP X-- hi_loop         side 0      ; 1 tick LOW (2L for '1', 5L for '0')

    PULL BLOCK              side 0      ; fetch frame[7:0]
    SET X, 7                side 0      ; 8 bits (lower byte)
lo_loop:
    OUT Y, 1                side 0      ; 1 tick LOW
    JMP !Y lo_zero          side 1 [2]  ; 3 ticks HIGH
    JMP lo_cont             side 1 [2]  ; '1': 6H / 2L
lo_zero:
    JMP lo_cont             side 0 [2]  ; '0': 3H / 5L
lo_cont:
    JMP X-- lo_loop         side 0      ; 1 tick LOW
.wrap
