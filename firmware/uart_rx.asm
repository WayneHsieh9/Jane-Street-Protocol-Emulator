; ChronoWire Firmware: 8N1 UART RX (LSB-first)
; ---------------------------------------------------------------------------
; Timing: 8 SM ticks per bit (oversampling 8x).
;   At 60 MHz: clkdiv = 64 -> SM tick = 923.08 kHz -> 115,385 baud
; CSR config:
;   in_base = rx_pin
;   in_right = 1 (LSB-first shift right from ISR bit 15)
;   autopush = 0 (spec PUSH pushes ISR[7:0], so we shift right 8 via IN NULL, 8)
;   sideset_cnt = 0
; ---------------------------------------------------------------------------
.program uart_rx
.sideset 0

.wrap_target
    WAIT 0 PIN 0            ; wait for START bit falling edge
    SET X, 7 [10]           ; 1.5 bit delay -> center of bit D0 (12 ticks after edge)
bitloop:
    IN PINS, 1              ; sample data bit at bit center (1 tick)
    JMP X-- bitloop [6]     ; 7 ticks -> 8 ticks per bit total
    IN NULL, 8              ; align received byte from ISR[15:8] down to ISR[7:0]
    WAIT 1 PIN 0            ; wait for STOP bit HIGH
    PUSH BLOCK              ; push ISR[7:0] to RX FIFO and clear ISR
.wrap
