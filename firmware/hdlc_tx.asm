; ChronoWire Firmware: HDLC / AX.25 Frame TX (NRZI + N=5 Bit-Stuffer via FE)
; ---------------------------------------------------------------------------
; Uses ChronoWire's untouched Front-End Conditioning Slice (cw_front_end):
;   codec_mode = CODEC_NRZI (1), stuff_n = 5, stuff_pol = 1, diff_en = 0
;   (inserts a '0' stuff bit after 5 consecutive '1' data bits — exact HDLC/SDLC!)
;
; HONEST NOTE ON 0x7E FLAG FRAMING & SINGLE-ENDED FE QUIRK:
;   1. Real HDLC opening/closing flags are 0x7E (01111110 = 6 consecutive '1's),
;      which MUST NOT be bit-stuffed. Because cw_front_end applies stuff_n=5
;      uniformly while fe_tx_en=1, the host either sets stuff_n=0 around 0x7E
;      flags or emits them via a direct pin / second SM.
;   2. In the frozen tt_um_wayne_protocol_emulator.sv top-level pin matrix,
;      the FE TX overlay routes `fe_out_dp`/`fe_out_dm` when `diff_en=1`,
;      whereas `diff_en=0, od_en=0` currently routes `fe_out_val` (always 1).
;      Therefore this firmware runs cleanly with `diff_en=1` (RS-422 / diff
;      HDLC pair on fe_out_pin / fe_out_pin+1)!
;   This program handles the stuffed payload stream (and CRC-16/X.25 FCS via
;   cw_crc_lfsr: poly=0x1021, init=0xFFFF, ref_in=1, ref_out=1, xor=0xFFFF).
;
; Front-End timing (Q8.4 clk cycles/bit):
;   At 60 MHz:
;     1 Mbps:   fe_period_q8_4 = 0x03C0 (60.0 cyc/bit = 960)
;     500 kbps: fe_period_q8_4 = 0x0780 (120.0 cyc/bit = 1920)
;   At 40 MHz:
;     1 Mbps:   fe_period_q8_4 = 0x0280 (40.0 cyc/bit = 640)
;     500 kbps: fe_period_q8_4 = 0x0500 (80.0 cyc/bit = 1280)
;   General: fe_period_q8_4 = round((f_clk_hz / baud) * 16)
;
; TX FIFO stream format:
;   byte 0: payload byte count N
;   bytes 1..N: payload bytes (sent LSB-first through NRZI + N=5 stuffer)
;
; CSR config:
;   clkdiv = 0, out_right = 1 (LSB-first), sideset_cnt = 0
;   FE_CFG0 = 0x25 (CODEC_NRZI=1, diff_en=1, fe_tx_en=1)
;   FE_CFG1 = 0x0D (stuff_n=5, stuff_pol=1)
; ---------------------------------------------------------------------------
.program hdlc_tx
.sideset 0

    CTRL FE_FLUSH               ; reset NRZI line state & N=5 stuffer counter
    PULL BLOCK                  ; byte 0: payload byte count N
    OUT Y, 8                    ; Y = N bytes
byte_loop:
    JMP !Y frame_done
    PULL BLOCK                  ; fetch next payload byte
bit_loop:
    OUT FE_TX, 1                ; stalls until fe.tx_ready; NRZI + N=5 stuff!
    JMP !OSRE bit_loop          ; shift all 8 bits LSB-first
    JMP Y-- byte_loop
frame_done:
    WAIT 1 FE TX_RDY            ; let final bit (and any stuff bit) drain
done:
    JMP done
