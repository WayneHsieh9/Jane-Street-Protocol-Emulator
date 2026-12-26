; ChronoWire Firmware: ARM SWD Write Header + Turnaround + 3-bit ACK RX
; ---------------------------------------------------------------------------
; Implements the ARM Serial Wire Debug (SWD) request/turnaround/ACK phase:
;   1. Drive SWDIO as output; shift 8-bit request header LSB-first on SWCLK.
;      (Host drives SWDIO before rising edge; target samples on rising edge.)
;   2. Turnaround (TRN): release SWDIO to Hi-Z input for 1 SWCLK period.
;   3. Sample 3-bit ACK from target (LSB-first: OK=001, WAIT=010, FAULT=100)
;      and push to RX FIFO.
;   4. Turnaround (TRN): reclaim SWDIO as output for 1 SWCLK period (ready
;      for subsequent 32-bit WDATA + parity phase).
;
; Pin mapping:
;   out_base = swdio_pin (out_cnt = 1), set_base = swdio_pin (set_cnt = 1)
;   in_base  = swdio_pin (same physical bidir uio pin!)
;   sideset_base = swclk_pin (sideset_cnt = 1)
;   (Host sets SWCLK uio_oe = 1 via initial SET or pin config; od_en = 0)
;
; Timing: 4 SM ticks per SWCLK (2 ticks LOW + 2 ticks HIGH) during TX/RX.
;   At 60 MHz: clkdiv = 2 -> 20 MHz tick -> 5.0 MHz SWCLK (clkdiv=0 -> 15 MHz)
;   At 40 MHz: clkdiv = 1 -> 20 MHz tick -> 5.0 MHz SWCLK (clkdiv=0 -> 10 MHz)
;   General:   clkdiv = (f_clk_hz / (4 * f_swclk)) - 1
;
; CSR config:
;   out_right = 1 (LSB-first), in_right = 1 (LSB-first), autopush = 0
;   RX FIFO byte: bits [2:0] = {ACK[2], ACK[1], ACK[0]} (OK=0x01, WAIT=0x02, FAULT=0x04)
; ---------------------------------------------------------------------------
.program swd_write
.sideset 1

.wrap_target
    SET PINDIRS, 1          side 0      ; SWDIO = output, SWCLK = 0
    PULL BLOCK              side 0      ; fetch 8-bit SWD request header
    SET X, 7                side 0      ; 8 request bits (start..park)
tx_loop:
    OUT PINS, 1             side 0 [1]  ; drive SWDIO while SWCLK=0 (2 ticks)
    JMP X-- tx_loop         side 1 [1]  ; rising edge SWCLK=1 (2 ticks)
    ; --- TRN1: release SWDIO to input for 1 SWCLK ---
    SET PINDIRS, 0          side 0 [1]  ; Hi-Z turnaround while SWCLK=0
    SET X, 2                side 1 [1]  ; clock TRN1 + load 3-bit ACK count
    ; --- Sample 3-bit ACK (LSB-first: OK=001, WAIT=010, FAULT=100) ---
ack_loop:
    IN PINS, 1              side 0 [1]  ; sample target ACK bit on falling/LOW
    JMP X-- ack_loop        side 1 [1]  ; rising edge advances target shift reg
    IN NULL, 13             side 0      ; shift ISR[15:13] -> ISR[2:0]
    PUSH BLOCK              side 0      ; push ACK byte (0x01=OK, 0x02=WAIT, 0x04=FAULT)
    ; --- TRN2: reclaim SWDIO as output for 1 SWCLK ---
    SET PINDIRS, 1          side 0 [1]  ; output enable again
    SET PINS, 0             side 1 [1]  ; clock TRN2
.wrap
