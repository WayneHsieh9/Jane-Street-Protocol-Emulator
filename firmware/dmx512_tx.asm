; ChronoWire Firmware: DMX512-A Lighting Frame TX (Break + MAB + 8N2 @ 250 kbaud)
; ---------------------------------------------------------------------------
; ANSI E1.11 (DMX512-A) frame timing at 250,000 bps (4.0 us/bit):
;   1. Break: 23 bit times LOW  = 92 us  (spec >= 88 us)
;   2. MAB:    3 bit times HIGH = 12 us  (spec >=  8 us)
;   3. Slots (N bytes, starting with start code 0x00 + dimmer channels):
;      1 START (0, 4 us) + 8 DATA LSB-first (32 us) + 2 STOP (1, 8 us) = 44 us/slot
;
; Exact timing (4 SM ticks per bit = 1.00 us/tick -> 1.000 MHz SM tick):
;   At 60 MHz: clkdiv = 59 -> 60,000,000 / 60 = 1,000,000 Hz -> 250,000 bps (0.00% err)
;   At 40 MHz: clkdiv = 39 -> 40,000,000 / 40 = 1,000,000 Hz -> 250,000 bps (0.00% err)
;   General:   clkdiv = (f_clk_hz / (4 * 250_000)) - 1
;   For fast RTL sim: clkdiv = 1 (same exact tick ratios).
;
; CSR config:
;   out_base = tx_pin, out_cnt = 1, set_base = tx_pin, set_cnt = 1, sideset_cnt = 0
;   out_right = 1 (LSB-first), autopull = 0, od_en = 0
;   TX FIFO: byte 0 = slot count N (1..255), bytes 1..N = start code + slot data
; ---------------------------------------------------------------------------
.program dmx512_tx
.sideset 0

    SET PINDIRS, 1              ; configure TX pin as output
    SET PINS, 1                 ; idle line HIGH (mark)

.wrap_target
    PULL BLOCK                  ; fetch slot count N
    OUT Y, 8                    ; Y = N slots to send
    ; --- BREAK: 92 ticks LOW (23 bit times @ 4 ticks/bit = 92 us) ---
    SET X, 17                   ; 18 x 5 ticks = 90 ticks LOW
    SET PINS, 0 [1]             ; +2 ticks = 92 ticks LOW
brk_loop:
    JMP X-- brk_loop [4]        ; 5 ticks/iter LOW
    ; --- MAB (Mark After Break): 12 ticks HIGH (10 + JMP + PULL = 12 us) ---
    SET PINS, 1 [9]             ; 10 ticks HIGH (+1 JMP +1 PULL = 12 ticks!)
    ; --- Transmit Y slots in 8N2 format (LSB-first, 4 ticks/bit) ---
slot_loop:
    JMP !Y frame_done           ; exit when all N slots sent
    PULL BLOCK                  ; fetch next slot byte (1 tick)
    SET PINS, 0 [2]             ; START bit LOW: 3 ticks
    SET X, 7                    ;                + 1 tick = 4 ticks LOW
bit_loop:
    OUT PINS, 1 [2]             ; DATA bit: 3 ticks
    JMP X-- bit_loop            ;           + 1 tick = 4 ticks/bit
    SET PINS, 1 [7]             ; 2 STOP bits HIGH: 8 ticks (2 x 4 ticks)
    JMP Y-- slot_loop           ; loop for remaining slots
frame_done:
    SET PINS, 1                 ; idle HIGH
.wrap
