; ChronoWire Firmware: JTAG TAP Shift Engine (TCK / TMS / TDI / TDO)
; ---------------------------------------------------------------------------
; Shifts 4 {TMS, TDI} pairs per TX FIFO byte (LSB-first) and captures 4 TDO
; bits into the RX FIFO. Because TMS is updated alongside TDI on every TCK,
; this single 7-word program handles TAP reset (5x TMS=1), Idle, Shift-IR,
; Shift-DR, Exit1-DR, and Update-DR transitions with zero firmware changes.
;
; TX FIFO byte packing (LSB-first, out_right = 1):
;   bits [1:0] = {TMS_0, TDI_0}, [3:2] = {TMS_1, TDI_1},
;   bits [5:4] = {TMS_2, TDI_2}, [7:6] = {TMS_3, TDI_3}
; RX FIFO byte packing (MSB-first, in_right = 0):
;   bits [3:0] = {TDO_0, TDO_1, TDO_2, TDO_3} (first shifted bit at bit 3)
;
; Pin mapping:
;   out_base = tdi_pin (out_cnt = 2: bit 0 = TDI, bit 1 = TMS)
;   in_base  = tdo_pin (TDO input)
;   sideset_base = tck_pin (sideset_cnt = 1: TCK)
;   set_base = tdi_pin (set_cnt = 2, or host sets dir for TCK separately)
;
; Timing: 5 SM ticks per TCK (2 ticks LOW + 2 ticks HIGH + 1 tick LOW JMP).
;   At 60 MHz: clkdiv = 0  -> 12.0 MHz TCK (or clkdiv = 1 -> 6.0 MHz TCK)
;   At 40 MHz: clkdiv = 0  ->  8.0 MHz TCK (or clkdiv = 1 -> 4.0 MHz TCK)
;   General:   f_tck = f_clk_hz / ((clkdiv + 1) * 5)
;              clkdiv = (f_clk_hz / (5 * f_tck)) - 1
; ---------------------------------------------------------------------------
.program jtag_shift
.sideset 1

.wrap_target
    PULL BLOCK              side 0      ; wait for byte (4 {TMS, TDI} pairs)
    SET X, 3                side 0      ; 4 TCK cycles per byte
bit_loop:
    OUT PINS, 2             side 0 [1]  ; drive {TMS, TDI} while TCK=0 (2 ticks)
    IN PINS, 1              side 1 [1]  ; rising edge TCK=1: sample TDO (2 ticks)
    JMP X-- bit_loop        side 0      ; falling edge TCK=0 (1 tick)
    PUSH BLOCK              side 0      ; push 4-bit TDO capture in bits [3:0]
.wrap
