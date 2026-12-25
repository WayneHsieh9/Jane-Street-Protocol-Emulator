; ChronoWire Firmware: 8N1 UART TX (LSB-first)
; ---------------------------------------------------------------------------
; Timing: 8 SM ticks per bit.
;   At 60 MHz: clkdiv = 64 -> SM tick = 923.08 kHz -> 115,385 baud (+0.16% err)
; CSR config:
;   out_base = tx_pin, out_cnt = 1 (out_cnt_m1 = 0)
;   set_base = tx_pin, set_cnt = 1 (set_cnt_m1 = 0)
;   out_right = 1 (LSB-first), autopull = 0, sideset_cnt = 0
;   od_en = 0
; ---------------------------------------------------------------------------
.program uart_tx
.sideset 0

    SET PINDIRS, 1          ; configure TX pin as output
    SET PINS, 1             ; idle line HIGH

.wrap_target
    PULL BLOCK              ; wait for byte from TX FIFO (TX stays HIGH while idle)
    SET PINS, 0 [6]         ; START bit LOW (7 ticks)
    SET X, 7                ; load bit counter (8th tick of START bit)
bitloop:
    OUT PINS, 1 [6]         ; drive data bit LSB-first (7 ticks)
    JMP X-- bitloop         ; hold data bit (8th tick) and loop 8 times
    SET PINS, 1 [7]         ; STOP bit HIGH (8 ticks)
.wrap
