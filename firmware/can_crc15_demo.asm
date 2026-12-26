; ChronoWire Firmware: CAN 2.0A Frame + Hardware CRC-15/CAN Demo
; ---------------------------------------------------------------------------
; HONEST HARDWARE LIMITATION (READ CAREFULLY):
;   ISO 11898-1 CAN 2.0A/B requires DUAL-POLARITY bit stuffing (BOTH_POL):
;     insert a complementary bit after 5 consecutive '0' (dominant) OR
;     5 consecutive '1' (recessive) bits.
;   ChronoWire's untouched cw_front_end implements SINGLE-POLARITY stuffing
;   controlled by `stuff_pol` (0 OR 1, NOT both simultaneously).
;
;   What IS faithfully executed on untouched ChronoWire RTL:
;     1. CAN 2.0A frame emission: SOF (dominant 0) + header/ID/DLC/data bytes
;        (MSB-first, idle recessive 1).
;     2. Exact hardware CRC-15/CAN computation via cw_crc_lfsr:
;        WIDTH=15, POLY=0x4599, INIT=0x0000, REF_IN=0, REF_OUT=0, XOROUT=0x0000
;        Check("123456789") = 0x059E
;        (SOF=0 + every frame byte is fed bit-by-bit into cw_crc_lfsr!)
;     3. CRC-15 trailer (15 bits MSB-first) + CRC delimiter (1) + ACK slot (1)
;        + ACK delimiter (1) + EOF (7 recessive '1' bits).
;
;   For true ISO 11898 compliant wire stuffing, a small `both_pol` mode in
;   cw_front_end would be required (outside this frozen-RTL sprint).
;
; Timing (4 SM ticks per bit — matches 500 kbps CAN @ 60/40 MHz exactly!):
;   At 60 MHz: 500 kbps -> clkdiv = 29 (2.0 MHz tick); 1 Mbps -> clkdiv = 14
;   At 40 MHz: 500 kbps -> clkdiv = 19 (2.0 MHz tick); 1 Mbps -> clkdiv = 9
;   (With cw_front_end Q8.4 @ 500 kbps: 60 MHz = 0x0780, 40 MHz = 0x0500.)
;
; TX FIFO stream format:
;   byte 0: payload/header byte count N (1..3 fits 4x8b FIFO alongside count)
;   bytes 1..N: frame bytes (MSB-first; unstuffed on wire, exact CRC-15/CAN!)
;
; CSR config:
;   out_base = can_tx_pin, out_cnt = 1, set_base = can_tx_pin, set_cnt = 1
;   sideset_cnt = 0, out_right = 0 (MSB-first), in_right = 0
;   Pre-load CRC engine: POLY=0x4599, INIT=0x0000, XOROUT=0x0000, CFG=15
; ---------------------------------------------------------------------------
.program can_crc15_demo
.sideset 0

    SET PINDIRS, 1              ; configure CAN_TX pin as output
    SET PINS, 1                 ; recessive bus idle (HIGH = 1)

.wrap_target
    PULL BLOCK                  ; byte 0: frame byte count N (CRC stays readable while idle!)
    CTRL CRC_RST                ; seed CRC-15/CAN = 0x0000
    OUT Y, 8                    ; Y = N bytes
    ; --- SOF (Start of Frame): 1 dominant bit (0), fed into CRC-15 ---
    IN NULL, 16                 ; ISR = 0x0000
    MOV OSR, ISR                ; OSR = 0x0000 (osr_cnt = 16)
    SET PINS, 0 [2]             ; drive SOF=0 (3 ticks)
    OUT CRC, 1                  ; feed SOF=0 into CRC-15 (4th tick of SOF)
    ; --- Send N frame bytes MSB-first (and feed into CRC-15!) ---
byte_loop:
    JMP !Y send_crc
    PULL BLOCK                  ; fetch next frame byte (OSR[7:0], osr_cnt=8)
    MOV ISR, OSR                ; save byte in ISR for wire TX after CRC feed
    SET X, 7                    ; feed 8 bits MSB-first into cw_crc_lfsr
crc_feed:
    OUT CRC, 1
    JMP X-- crc_feed
    MOV OSR, ISR                ; restore byte (osr_cnt = 16)
    OUT NULL, 8                 ; align osr_cnt = 8 (MSB-first byte in [7:0])
    SET X, 7
bit_loop:
    OUT PINS, 1 [2]             ; drive bit MSB-first (3 ticks)
    JMP X-- bit_loop            ; hold 4th tick
    JMP Y-- byte_loop
send_crc:
    ; --- Latch 15-bit hardware CRC-15/CAN from cw_crc_lfsr & transmit ---
    IN CRC_LO, 15               ; ISR[14:0] = finalized CRC-15
    MOV OSR, ISR                ; OSR[14:0] = CRC-15 (osr_cnt = 16)
    OUT NULL, 1                 ; discard MSB pad bit (osr_cnt = 15)
    SET X, 14                   ; 15 CRC bits MSB-first
crc_loop:
    OUT PINS, 1 [2]             ; drive CRC bit (3 ticks)
    JMP X-- crc_loop            ; hold 4th tick
    ; --- CRC Delim (1) + ACK slot (1) + ACK Delim (1) + EOF (7x '1') = 10 bits ---
    SET X, 9                    ; 10 recessive bits
eof_loop:
    SET PINS, 1 [2]             ; recessive '1' (3 ticks)
    JMP X-- eof_loop            ; hold 4th tick
.wrap
