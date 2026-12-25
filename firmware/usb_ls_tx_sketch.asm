; ChronoWire Firmware Sketch: USB Low-Speed Packet TX (1.5 Mbps @ 60 MHz)
; ---------------------------------------------------------------------------
; Uses Front-End Slice: NRZI + Bit-Stuffer (N=6, pol=1) + Differential Pair + SE0 EOP
;
; Per-SM CSR config:
;   CLKDIV       = 0      (60 MHz SM tick)
;   FE_CFG0      = 0x25   (codec=NRZI(1), diff_en=1, fe_tx_en=1, dpll_en=0)
;   FE_CFG1      = 0x0E   (stuff_n=6, stuff_pol=1, dpll_gain=0)
;   FE_PERIOD    = 0x0280 (640 in Q8.4 = 40.0 clk cycles/bit = 1.5 Mbps @ 60 MHz)
;   FE_PIN       = (in_dp << 4) | out_dp   ; D+=out_dp, D-=out_dp+1
;   SHIFT_CTRL   = 0x82   (in_right=0, out_right=1 LSB-first, push_thresh=8)
;
; Shared CRC/LFSR Engine config (choose per packet type):
;   CRC-5/USB (Token packets, 11-bit addr+endp):
;     WIDTH=5, POLY=0x05, INIT=0x1F, REF_IN=1, REF_OUT=1, XOROUT=0x1F
;     Check("123456789") = 0x19
;   CRC-16/USB (Data packets, N payload bytes):
;     WIDTH=16, POLY=0x8005, INIT=0xFFFF, REF_IN=1, REF_OUT=1, XOROUT=0xFFFF
;     Check("123456789") = 0xB4C8
;
; TX FIFO stream format expected by this sketch:
;   byte 0: payload byte count N (0..255)
;   byte 1: PID byte (e.g., DATA0 = 0xC3, ACK = 0xD2)
;   bytes 2..N+1: payload bytes (CRC-16 computed on the fly)
; ---------------------------------------------------------------------------
.program usb_ls_tx_sketch
.sideset 0

.wrap_target
    CTRL FE_FLUSH               ; reset NRZI state (J) and bit-stuffer (N=6)
    CTRL CRC_RST                ; seed CRC-16/USB (0xFFFF)
    PULL BLOCK                  ; fetch payload length N
    OUT X, 8                    ; X = N (payload bytes)
    ; --- SYNC byte (0x80 LSB-first -> 00000001 -> KJKJKJKK) ---
    SET FE_TX_BIT, 0
    SET FE_TX_BIT, 0
    SET FE_TX_BIT, 0
    SET FE_TX_BIT, 0
    SET FE_TX_BIT, 0
    SET FE_TX_BIT, 0
    SET FE_TX_BIT, 0
    SET FE_TX_BIT, 1
    ; --- PID byte (not included in CRC) ---
    PULL BLOCK
    OUT FE_TX, 8                ; stalls automatically until fe.tx_ready
    ; --- Payload bytes (streamed to both FE_TX and CRC engine) ---
payload_loop:
    JMP !X send_crc             ; exit when remaining payload count == 0
    PULL BLOCK                  ; OSR[7:0] = payload byte
    MOV Y, OSR                  ; save byte in Y
    OUT CRC, 8                  ; feed byte into CRC-16/USB engine
    MOV OSR, Y                  ; restore byte into OSR (LSB-first)
    OUT FE_TX, 8                ; transmit byte via NRZI + stuffer N=6
    JMP X-- payload_loop
send_crc:
    ; --- Append CRC-16/USB (2 bytes, LSB-first) ---
    IN CRC_LO, 16               ; latch 16-bit finalized CRC into ISR
    MOV OSR, ISR                ; move to OSR for shifting
    OUT FE_TX, 8                ; CRC byte 0 (LSB)
    OUT FE_TX, 8                ; CRC byte 1 (MSB)
    ; --- End-of-Packet: wait for shifter drain, then SE0 (2 bit times) ---
    WAIT 1 FE TX_RDY
    CTRL FE_EOP                 ; forces {D+, D-} = 2'b00 (SE0)
    WAIT 1 FE TX_RDY            ; hold until EOP/SE0 completes before wrapping to FE_FLUSH
.wrap
