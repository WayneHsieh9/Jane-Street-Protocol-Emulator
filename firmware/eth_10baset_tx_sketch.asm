; ChronoWire Firmware Sketch: 10BASE-T Ethernet Frame TX (10 Mbps @ 60 MHz)
; ---------------------------------------------------------------------------
; Uses Front-End Slice: IEEE 802.3 Manchester + Differential Pair
;
; Per-SM CSR config:
;   CLKDIV       = 0      (60 MHz SM tick)
;   FE_CFG0      = 0xE6   (codec=MANCH(2), diff_en=1, fe_tx_en=1, fe_rx_en=1, dpll_en=1)
;   FE_CFG1      = 0x30   (stuff_n=0 off, stuff_pol=0, dpll_gain=3)
;   FE_PERIOD    = 0x0060 (96 in Q8.4 = 6.0 clk cycles/bit, 3.0 cycles/half-bit @ 60 MHz)
;   FE_PIN       = (in_dp << 4) | out_dp   ; TD+=out_dp, TD-=out_dp+1
;   SHIFT_CTRL   = 0x82   (in_right=0, out_right=1 LSB-first, push_thresh=8)
;
; Shared CRC/LFSR Engine config (CRC-32/IEEE 802.3):
;   WIDTH=32, POLY=0x04C11DB7, INIT=0xFFFFFFFF
;   REF_IN=1, REF_OUT=1, XOROUT=0xFFFFFFFF
;   Check("123456789") = 0xCBF43926
;
; ISA note: SM reads CRC_LO (bits [15:0]) via IN/MOV; upper 16 bits of CRC-32
;   are read by the host via SPI CRC_READ (0x08). In this sketch the host
;   appends the 4-byte FCS after reading CRC_READ, or streams FCS bytes via
;   TX FIFO. (Candidate future ISA enhancement: add CRC_HI source!)
;
; TX FIFO stream: [len_bytes, payload_0, ..., payload_{N-1}, fcs0..fcs3]
; ---------------------------------------------------------------------------
.program eth_10baset_tx_sketch
.sideset 0

.wrap_target
    CTRL FE_FLUSH               ; reset Manchester codec
    CTRL CRC_RST                ; seed CRC-32/IEEE (0xFFFFFFFF)
    PULL BLOCK                  ; fetch total payload length N
    OUT Y, 8                    ; Y = N bytes (payload only)
    ; --- 7-byte Preamble (0x55) + 1-byte SFD (0xD5) ---
    SET X, 6
preamble_loop:
    SET FE_TX_BIT, 1
    SET FE_TX_BIT, 0
    SET FE_TX_BIT, 1
    SET FE_TX_BIT, 0
    SET FE_TX_BIT, 1
    SET FE_TX_BIT, 0
    SET FE_TX_BIT, 1
    SET FE_TX_BIT, 0
    JMP X-- preamble_loop
    ; --- SFD = 0xD5 (LSB-first: 1,0,1,0,1,0,1,1) ---
    SET FE_TX_BIT, 1
    SET FE_TX_BIT, 0
    SET FE_TX_BIT, 1
    SET FE_TX_BIT, 0
    SET FE_TX_BIT, 1
    SET FE_TX_BIT, 0
    SET FE_TX_BIT, 1
    SET FE_TX_BIT, 1
    ; --- Payload bytes (streamed to CRC-32 and FE_TX) ---
payload_loop:
    JMP !Y emit_fcs
    PULL BLOCK
    MOV X, OSR                  ; save byte
    OUT CRC, 8                  ; update CRC-32/IEEE
    MOV OSR, X
    OUT FE_TX, 8                ; Manchester transmit (LSB-first)
    JMP Y-- payload_loop
emit_fcs:
    ; --- Emit lower 16 bits of CRC-32 from CRC_LO ---
    IN CRC_LO, 16
    MOV OSR, ISR
    OUT FE_TX, 8                ; FCS byte 0
    OUT FE_TX, 8                ; FCS byte 1
    ; --- Wait for host/FIFO-supplied FCS bytes 2..3 (upper 16 bits) ---
    PULL BLOCK
    OUT FE_TX, 8                ; FCS byte 2
    PULL BLOCK
    OUT FE_TX, 8                ; FCS byte 3
    ; --- Drain shifter and return line to idle ---
    WAIT 1 FE TX_RDY
    CTRL FE_EOP
    WAIT 1 FE TX_RDY            ; wait for EOP interval before wrapping to FE_FLUSH
.wrap
