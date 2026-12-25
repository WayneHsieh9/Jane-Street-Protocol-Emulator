; ChronoWire Firmware: SPI Mode 0 Controller (CPOL=0, CPHA=0, Full-Duplex)
; ---------------------------------------------------------------------------
; Pin mapping:
;   sideset[0] = SCK  (idle 0)
;   sideset[1] = CS_n (idle 1)
;   out_base   = MOSI (out_cnt = 1)
;   in_base    = MISO
; CSR config:
;   sideset_cnt = 2, out_right = 0 (MSB-first), in_right = 0 (MSB-first)
;   autopull = 0, autopush = 0
; Note: per v1.0 spec, PULL loads TX byte into OSR[7:0], so OUT NULL, 8
;   shifts the byte into OSR[15:8] before MSB-first OUT PINS, 1.
; ---------------------------------------------------------------------------
.program spi_mode0_ctrl
.sideset 2

.wrap_target
    PULL BLOCK      side 2      ; CS_n=1, SCK=0 (idle)
    OUT NULL, 8     side 2      ; align OSR[7:0] -> OSR[15:8] for MSB-first shift
    SET X, 7        side 0      ; assert CS_n=0, SCK=0; 8 bits
bitloop:
    OUT PINS, 1     side 0 [1]  ; setup MOSI while SCK=0
    IN PINS, 1      side 1 [1]  ; rising edge SCK=1: sample MISO
    JMP X-- bitloop side 0      ; falling edge SCK=0; repeat
    PUSH BLOCK      side 2      ; deassert CS_n=1, push RX byte
.wrap
