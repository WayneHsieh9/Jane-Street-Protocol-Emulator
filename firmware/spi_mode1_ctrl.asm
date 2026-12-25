; ChronoWire Firmware: SPI Mode 1 Controller (CPOL=0, CPHA=1, Full-Duplex)
; ---------------------------------------------------------------------------
; Pin mapping:
;   sideset[0] = SCK  (idle 0)
;   sideset[1] = CS_n (idle 1)
;   out_base   = MOSI (out_cnt = 1)
;   in_base    = MISO
; CSR config:
;   sideset_cnt = 2, out_right = 0 (MSB-first), in_right = 0 (MSB-first)
;   autopull = 0, autopush = 0
; Mode 1: MOSI driven on rising SCK edge; MISO sampled on falling SCK edge.
; ---------------------------------------------------------------------------
.program spi_mode1_ctrl
.sideset 2

.wrap_target
    PULL BLOCK      side 2      ; CS_n=1, SCK=0 (idle)
    OUT NULL, 8     side 2      ; align OSR[7:0] -> OSR[15:8] for MSB-first shift
    SET X, 7        side 0      ; assert CS_n=0, SCK=0; 8 bits
bitloop:
    OUT PINS, 1     side 1 [1]  ; rising edge SCK=1: drive MOSI
    IN PINS, 1      side 0 [1]  ; falling edge SCK=0: sample MISO
    JMP X-- bitloop side 0      ; loop for 8 bits
    PUSH BLOCK      side 2      ; deassert CS_n=1, push RX byte
.wrap
