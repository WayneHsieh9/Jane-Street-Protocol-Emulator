; ChronoWire Firmware: I2C Open-Drain Byte Write
; ---------------------------------------------------------------------------
; Performs: START + 8 bits (MSB-first) + ACK/NACK check + clock stretching + STOP
; Pin mapping (od_en = 1, external pull-ups on SCL & SDA):
;   uio[0] = SCL (sideset_base = 0, sideset_cnt = 1)
;   uio[1] = SDA (out_base = 1, out_cnt = 1, set_base = 1, set_cnt = 1, in_base = 1)
; CSR config:
;   od_en = 1, sideset_cnt = 1
;   out_right = 0 (MSB-first), in_right = 0 (MSB-first)
;   autopull = 0, autopush = 0
;   Host sets initial PINDIRS=1 on SCL & SDA (or relies on od_en driving oe=~val)
; Result pushed to RX FIFO: 0x00 = ACK, 0x01 = NACK
; ---------------------------------------------------------------------------
.program i2c_write_byte
.sideset 1
.define SCL_PIN 0

.wrap_target
    PULL BLOCK              side 1      ; bus idle: SCL released HIGH, wait for byte
    OUT NULL, 8             side 1      ; align OSR[7:0] -> OSR[15:8] (MSB-first)
    SET PINS, 1             side 1 [3]  ; ensure SDA released HIGH while SCL HIGH
    SET PINS, 0             side 1 [3]  ; START: pull SDA LOW while SCL HIGH
    SET X, 7                side 0 [3]  ; pull SCL LOW; prepare 8 data bits
bitloop:
    OUT PINS, 1             side 0 [3]  ; drive SDA while SCL LOW
    WAIT 1 GPIO SCL_PIN     side 1 [3]  ; release SCL HIGH; clock-stretch until HIGH
    JMP X-- bitloop         side 0 [3]  ; pull SCL LOW for next bit
    ; --- 9th clock: ACK / NACK ---
    SET PINS, 1             side 0 [3]  ; release SDA (Hi-Z) for target ACK
    WAIT 1 GPIO SCL_PIN     side 1 [3]  ; release SCL HIGH; allow target clock stretch
    IN PINS, 1              side 1 [1]  ; sample ACK(0)/NACK(1) from physical SDA
    PUSH BLOCK              side 0 [3]  ; pull SCL LOW, push ACK/NACK byte to RX FIFO
    ; --- STOP condition ---
    SET PINS, 0             side 0 [3]  ; pull SDA LOW while SCL LOW
    WAIT 1 GPIO SCL_PIN     side 1 [3]  ; release SCL HIGH; allow clock stretch
    SET PINS, 1             side 1 [3]  ; STOP: release SDA HIGH while SCL HIGH
.wrap
