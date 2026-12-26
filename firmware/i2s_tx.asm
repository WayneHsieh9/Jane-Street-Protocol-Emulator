; ChronoWire Firmware: Philips I2S Stereo Audio TX (BCLK + LRCLK + SDATA)
; ---------------------------------------------------------------------------
; Classic Philips I2S stereo frame (MSB-first, 1-BCLK delayed after LRCLK edge):
;   LRCLK = 0: Left channel  (8 bits from TX FIFO byte 0)
;   LRCLK = 1: Right channel (8 bits from TX FIFO byte 1)
;   SDATA changes on BCLK FALLING edge, receiver samples on BCLK RISING edge.
;   To scale from 8-bit/channel to 16-bit/channel, change `SET X, 7` to `15`
;   and pull 2 bytes per channel.
;
; Pin mapping:
;   out_base = sdata_pin (out_cnt = 1)
;   sideset_base = bclk_pin (sideset_cnt = 2: bit 0 = BCLK, bit 1 = LRCLK)
;   (Host enables uio_oe for BCLK/LRCLK/SDATA before starting.)
;
; Timing: 4 SM ticks per BCLK (2 ticks LOW + 2 ticks HIGH).
;   For 8b/ch stereo (16 BCLKs/frame = 64 ticks/frame):
;     At 60 MHz, 48 kHz Fs: clkdiv = 19 -> 60M/(20*64) = 46,875 Hz (-2.3% err)
;                           clkdiv = 18 -> 60M/(19*64) = 49,342 Hz (+2.8% err)
;     At 40 MHz, 48 kHz Fs: clkdiv = 12 -> 40M/(13*64) = 48,077 Hz (+0.16% err)
;     At 40 MHz, 44.1 kHz:  clkdiv = 13 -> 40M/(14*64) = 44,643 Hz (+1.2% err)
;   For 16b/ch stereo (32 BCLKs/frame = 128 ticks/frame):
;     clkdiv = round(f_clk_hz / (128 * f_s)) - 1
;   Note: side bits are {LRCLK, BCLK}:
;     side 0 = LRCLK=0, BCLK=0   side 1 = LRCLK=0, BCLK=1
;     side 2 = LRCLK=1, BCLK=0   side 3 = LRCLK=1, BCLK=1
;
; CSR config:
;   out_right = 0 (MSB-first), autopull = 0, sideset_cnt = 2
; ---------------------------------------------------------------------------
.program i2s_tx
.sideset 2

.wrap_target
    ; --- Left channel (LRCLK = 0) ---
    PULL BLOCK              side 0      ; fetch Left sample byte (LRCLK=0, BCLK=0)
    SET X, 7                side 1 [1]  ; 1st BCLK rising edge (I2S 1-bit delay)
left_loop:
    OUT PINS, 1             side 0 [1]  ; drive SDATA MSB-first while BCLK=0
    JMP X-- left_loop       side 1 [1]  ; rising edge BCLK=1: receiver samples
    ; --- Right channel (LRCLK = 1) ---
    PULL BLOCK              side 2      ; switch LRCLK=1, fetch Right sample byte
    SET X, 7                side 3 [1]  ; 1st BCLK rising edge (I2S 1-bit delay)
right_loop:
    OUT PINS, 1             side 2 [1]  ; drive SDATA MSB-first while BCLK=0
    JMP X-- right_loop      side 3 [1]  ; rising edge BCLK=1: receiver samples
.wrap
