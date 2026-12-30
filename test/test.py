# SPDX-FileCopyrightText: © 2026 Wayne Hsieh
# SPDX-License-Identifier: Apache-2.0
"""End-to-end cocotb verification suite for ChronoWire (tt_um_wayne_protocol_emulator)."""

import sys
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles

TEST_DIR = Path(__file__).resolve().parent
REPO_DIR = TEST_DIR.parent
for p in (str(REPO_DIR), str(TEST_DIR)):
    if p not in sys.path:
        sys.path.insert(0, p)

from tools.asm import assemble
from bfms.host_spi_bfm import (
    HostSpiBFM,
    CRC_REG_POLY,
    CRC_REG_INIT,
    CRC_REG_XOROUT,
    CRC_REG_CFG,
    CRC_REG_DATA_IN,
    CRC_REG_FAULT_MASK,
    CRC_REG_RESULT,
    CSR_SM0_BASE,
    CSR_SM1_BASE,
)
from bfms.uart_bfm import UartBFM
from bfms.spi_bfm import SpiTargetBFM
from bfms.i2c_bfm import I2cTargetBFM

CLK_HZ = 60_000_000
CLK_PERIOD_PS = 16666  # ~60.002 MHz (exact on 1ps timescale)


def sm_csr(sm: int, off: int) -> int:
    return (CSR_SM0_BASE if sm == 0 else CSR_SM1_BASE) + off


async def reset_and_init(dut) -> HostSpiBFM:
    """Start 60 MHz clock, assert active-low reset, and return HostSpiBFM."""
    clock = Clock(dut.clk, CLK_PERIOD_PS, unit="ps")
    cocotb.start_soon(clock.start())

    dut.ena.value = 1
    dut.ui_in.value = 0x04  # host_cs_n=1, emul_en=0
    dut.uio_in.value = 0x00
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)

    assert int(dut.uio_oe.value) == 0, f"uio_oe not 0 during reset: {dut.uio_oe.value}"
    assert int(dut.uo_out.value) == 0, f"uo_out not 0 during reset: {dut.uo_out.value}"

    dut.rst_n.value = 1
    dut.ui_in.value = 0x14  # emul_en=1, host_cs_n=1
    await ClockCycles(dut.clk, 4)  # ensure ui_in[4]=1 settles before HostSpiBFM RMW

    return HostSpiBFM(dut, sck_half_cycles=3)


async def wait_rx_bytes(host: HostSpiBFM, sm: int, expected_count: int, timeout_cycles: int = 80000):
    got = []
    waited = 0
    while len(got) < expected_count and waited < timeout_cycles:
        rx_lvl, _tx_lvl = await host.read_fifo_levels(sm)
        if rx_lvl > 0:
            chunk = await host.pull_rx(sm, rx_lvl)
            got.extend(chunk)
        else:
            await ClockCycles(host.dut.clk, 25)
            waited += 25
    assert len(got) >= expected_count, (
        f"Timeout waiting for {expected_count} RX bytes from SM{sm}; got {got}"
    )
    return got[:expected_count]


def make_spi_m0_asm(org: int = 0) -> str:
    return f"""
    .program spi_m0_rtl
    .sideset 2
    .org {org}
    .jmp_base {org}
        SET PINDIRS, 7      side 2      ; uio[2:0] = outputs (CS_n=1, SCK=0)
    .wrap_target
        PULL BLOCK          side 2      ; wait for TX byte
        SET X, 7            side 0      ; CS_n=0, SCK=0; 8 bits
    bitloop:
        OUT PINS, 1         side 0 [1]  ; drive MOSI while SCK=0
        IN PINS, 1          side 1 [1]  ; rising edge SCK=1: sample MISO
        JMP X-- bitloop     side 0      ; falling edge SCK=0
        PUSH BLOCK          side 2      ; CS_n=1, push RX byte
    .wrap
    """


@cocotb.test()
async def test_reset_and_host_spi(dut):
    """Verify reset state, IMEM burst R/W, CSR R/W, and shared CRC-32/CRC-5 over host SPI."""
    host = await reset_and_init(dut)

    pattern = [0x8020, 0xE001, 0x1234, 0xBEEF, 0x0000, 0xFFFF, 0xA55A, 0x5AA5]
    await host.write_imem(0, pattern)
    readback = await host.read_imem(0, len(pattern))
    assert readback == pattern, f"IMEM mismatch: got {readback} != {pattern}"

    await host.write_csr(sm_csr(0, 0x00), 0x3F)
    await host.write_csr(sm_csr(0, 0x01), 0x01)
    assert await host.read_csr(sm_csr(0, 0x00)) == 0x3F
    assert await host.read_csr(sm_csr(0, 0x01)) == 0x01

    # CRC-32/IEEE on "123456789" -> 0xCBF43926
    await host.crc_write(CRC_REG_POLY, 0x04C11DB7)
    await host.crc_write(CRC_REG_INIT, 0xFFFFFFFF)
    await host.crc_write(CRC_REG_XOROUT, 0xFFFFFFFF)
    await host.crc_write(CRC_REG_FAULT_MASK, 0x00000000)
    await host.crc_write(CRC_REG_CFG, 32 | (1 << 6) | (1 << 7))
    for b in b"123456789":
        await host.crc_write(CRC_REG_DATA_IN, b)
    crc32 = await host.crc_read(CRC_REG_RESULT)
    assert crc32 == 0xCBF43926, f"CRC-32/IEEE mismatch: 0x{crc32:08X}"

    await host.crc_write(CRC_REG_FAULT_MASK, 0x000000FF)
    crc32_fault = await host.crc_read(CRC_REG_RESULT)
    assert crc32_fault == (0xCBF43926 ^ 0xFF), f"Fault mask mismatch: 0x{crc32_fault:08X}"

    # CRC-5/USB on "123456789" -> 0x19
    await host.crc_write(CRC_REG_FAULT_MASK, 0)
    await host.crc_write(CRC_REG_POLY, 0x05)
    await host.crc_write(CRC_REG_INIT, 0x1F)
    await host.crc_write(CRC_REG_XOROUT, 0x1F)
    await host.crc_write(CRC_REG_CFG, 5 | (1 << 6) | (1 << 7))
    for b in b"123456789":
        await host.crc_write(CRC_REG_DATA_IN, b)
    crc5 = await host.crc_read(CRC_REG_RESULT)
    assert crc5 == 0x19, f"CRC-5/USB mismatch: 0x{crc5:02X}"

    dut._log.info("PASS: Reset, Host SPI IMEM/CSR, CRC-32/IEEE, fault_mask, and CRC-5/USB!")


@cocotb.test()
async def test_uart_tx(dut):
    """Assemble firmware/uart_tx.asm, load over Host SPI, capture 8N1 frames via UartBFM."""
    host = await reset_and_init(dut)

    prog = assemble((REPO_DIR / "firmware" / "uart_tx.asm").read_text())
    await host.write_imem(0, prog.words)

    clkdiv = 14
    baud = CLK_HZ / ((clkdiv + 1) * 8)  # 500,000 baud for fast sim

    await host.load_sm_config(0, {
        "clkdiv": clkdiv,
        "out_base": 9,   # uo_out[1]
        "set_base": 9,
        "out_cnt": 1,
        "set_cnt": 1,
        "sideset_cnt": 0,
        "in_right": 0,
        "out_right": 1,  # LSB-first
        "wrap_bot": prog.wrap_bot,
        "wrap_top": prog.wrap_top,
        "jmp_base": 0,
    })

    uart = UartBFM(rx_pin=(dut.uo_out, 1), baud=baud, clk_hz=CLK_HZ)
    tx_bytes = [0x55, 0xA3, 0x42]

    # Start SM0 first with empty FIFO so it idles HIGH cleanly (SET PINS, 1 -> PULL BLOCK)
    await host.ctrl(0x01)
    for _ in range(100):
        if (int(dut.uo_out.value) >> 1) & 1:
            break
        await ClockCycles(dut.clk, 2)
    assert ((int(dut.uo_out.value) >> 1) & 1) == 1, "UART TX line did not idle HIGH"

    rx_task = cocotb.start_soon(uart.recv_bytes(len(tx_bytes), timeout_ns=200_000))
    await host.push_tx(0, tx_bytes)
    rx = await rx_task

    assert rx == tx_bytes, f"UART TX mismatch: got {[hex(x) for x in rx]} != {[hex(x) for x in tx_bytes]}"
    dut._log.info(f"PASS: UART TX @ {baud:.0f} baud transmitted {[hex(x) for x in rx]}!")


@cocotb.test()
async def test_spi_mode0_ctrl(dut):
    """Run SPI Mode 0 full-duplex controller on SM0 against SpiTargetBFM (10ns pad delay)."""
    host = await reset_and_init(dut)

    prog = assemble(make_spi_m0_asm(org=0))
    await host.write_imem(0, prog.words)

    await host.load_sm_config(0, {
        "clkdiv": 5,
        "in_base": 3,       # uio[3] MISO
        "out_base": 0,      # uio[0] MOSI
        "set_base": 0,      # uio[2:0] dirs
        "sideset_base": 1,  # uio[2:1] = {CS_n, SCK}
        "out_cnt": 1,
        "set_cnt": 3,
        "sideset_cnt": 2,
        "out_right": 0,
        "in_right": 0,
        "wrap_bot": prog.wrap_bot,
        "wrap_top": prog.wrap_top,
        "jmp_base": 0,
    })

    tx_data = [0xA5, 0x3C, 0x91]
    target_reply = [0x5A, 0xC3, 0x7E]

    await host.push_tx(0, tx_data)
    await host.ctrl(0x01)

    target = SpiTargetBFM(
        sck_pin=(dut.uio_out, 1),
        mosi_pin=(dut.uio_out, 0),
        miso_pin=(dut.uio_in, 3),
        cs_pin=(dut.uio_out, 2),
        mode=0,
        pad_delay_ns=10.0,
    )
    # Wait for SM0 to initialize CS_n=1 before starting target server (avoids reset glitch)
    for _ in range(50):
        if (int(dut.uio_oe.value) & 0x04) and ((int(dut.uio_out.value) >> 2) & 1):
            break
        await ClockCycles(dut.clk, 1)
    target.start_server(lambda idx: [target_reply[idx % len(target_reply)]])

    rx_data = await wait_rx_bytes(host, 0, len(tx_data))
    await ClockCycles(dut.clk, 100)
    target.stop()

    got_mosi = [txn[0] for txn in target.rx_transactions if txn][:len(tx_data)]
    assert got_mosi == tx_data, f"SPI MOSI mismatch: {[hex(x) for x in got_mosi]} != {[hex(x) for x in tx_data]}"
    assert rx_data == target_reply, f"SPI MISO mismatch: {[hex(x) for x in rx_data]} != {[hex(x) for x in target_reply]}"
    dut._log.info(
        f"PASS: SPI Mode 0 (10ns pad delay) TX={[hex(x) for x in got_mosi]} RX={[hex(x) for x in rx_data]}!"
    )


@cocotb.test()
async def test_i2c_write_with_clock_stretch(dut):
    """Verify I2C open-drain START + 8b + ACK/NACK + clock stretching + STOP."""
    host = await reset_and_init(dut)

    i2c_asm = """
    .program i2c_wr_rtl
    .sideset 1
    .define SCL_PIN 0
    .wrap_target
        PULL BLOCK              side 1      ; bus idle HIGH, wait for byte
        SET PINS, 1             side 1 [3]  ; ensure SDA released HIGH
        SET PINS, 0             side 1 [3]  ; START: pull SDA LOW while SCL HIGH
        SET X, 7                side 0 [3]  ; pull SCL LOW; 8 data bits
    bitloop:
        OUT PINS, 1             side 0 [3]  ; drive SDA while SCL LOW
        WAIT 1 GPIO SCL_PIN     side 1 [3]  ; release SCL; stall on clock stretch!
        JMP X-- bitloop         side 0 [3]  ; pull SCL LOW
        SET PINS, 1             side 0 [3]  ; release SDA for target ACK/NACK
        WAIT 1 GPIO SCL_PIN     side 1 [3]  ; release SCL; allow stretch on ACK bit
        IN PINS, 1              side 1 [1]  ; sample physical SDA
        PUSH BLOCK              side 0 [3]  ; push 0x00=ACK / 0x01=NACK
        SET PINS, 0             side 0 [3]  ; SDA LOW while SCL LOW
        WAIT 1 GPIO SCL_PIN     side 1 [3]  ; release SCL HIGH
        SET PINS, 1             side 1 [3]  ; STOP: release SDA HIGH
    .wrap
    """
    prog = assemble(i2c_asm)
    await host.write_imem(0, prog.words)

    await host.load_sm_config(0, {
        "clkdiv": 9,
        "in_base": 1,
        "out_base": 1,
        "set_base": 1,
        "sideset_base": 0,
        "out_cnt": 1,
        "set_cnt": 1,
        "sideset_cnt": 1,
        "od_en": 1,
        "out_right": 0,
        "in_right": 0,
        "wrap_bot": prog.wrap_bot,
        "wrap_top": prog.wrap_top,
        "jmp_base": 0,
    })

    dut.uio_in.value = 0x03  # pull-ups idle HIGH on SCL/SDA

    # Target address 0x53 (write byte = 0xA6 -> ACK), second byte 0x52 (0x29<<1 -> NACK)
    target = I2cTargetBFM(
        dut,
        addr=0x53,
        scl_bit=0,
        sda_bit=1,
        stretch_ns=400.0,
        stretch_on_addr=True,
        check_open_drain=True,
    )
    target.start()

    await host.push_tx(0, [0xA6, 0x52])
    await host.ctrl(0x01)

    acks = await wait_rx_bytes(host, 0, 2, timeout_cycles=100000)
    await ClockCycles(dut.clk, 200)
    target.stop()

    assert acks == [0x00, 0x01], f"I2C ACK/NACK mismatch: {acks} (expected [0, 1])"
    assert target.stretch_events >= 1, f"Expected clock stretch event, got {target.stretch_events}"
    assert target.od_violations == 0, f"Open-drain push-pull violations: {target.od_violations}"
    dut._log.info(
        f"PASS: I2C open-drain + clock stretch: acks={acks}, stretches={target.stretch_events}, od_violations=0!"
    )


@cocotb.test()
async def test_concurrent_dual_sm(dut):
    """Run UART TX on SM0 (IMEM[0..]) and SPI Mode 0 on SM1 (IMEM[32..]) simultaneously!"""
    host = await reset_and_init(dut)

    # SM0: UART TX on uo_out[1] (out_bus[9]) at IMEM[0]
    uart_prog = assemble((REPO_DIR / "firmware" / "uart_tx.asm").read_text())
    await host.write_imem(0, uart_prog.words)
    clkdiv_u = 14
    baud = CLK_HZ / ((clkdiv_u + 1) * 8)

    await host.load_sm_config(0, {
        "clkdiv": clkdiv_u,
        "out_base": 9,
        "set_base": 9,
        "out_cnt": 1,
        "set_cnt": 1,
        "sideset_cnt": 0,
        "out_right": 1,
        "wrap_bot": uart_prog.wrap_bot,
        "wrap_top": uart_prog.wrap_top,
        "jmp_base": 0,
    })

    # SM1: SPI Mode 0 on uio[3:0] at IMEM[32] (boots directly via soft_rst -> jmp_base!)
    spi_prog = assemble(make_spi_m0_asm(org=32))
    await host.write_imem(32, spi_prog.words)

    await host.load_sm_config(1, {
        "clkdiv": 5,
        "in_base": 3,
        "out_base": 0,
        "set_base": 0,
        "sideset_base": 1,
        "out_cnt": 1,
        "set_cnt": 3,
        "sideset_cnt": 2,
        "out_right": 0,
        "in_right": 0,
        "wrap_bot": spi_prog.wrap_bot,
        "wrap_top": spi_prog.wrap_top,
        "jmp_base": 32,
    })

    # Soft reset initializes SM0 PC=0, SM1 PC=32!
    await host.ctrl(0x08)
    assert await host.read_sm_pc(0) == 0
    assert await host.read_sm_pc(1) == 32

    uart_tx_data = [0x41, 0x5A]
    spi_tx_data = [0xDE, 0xAD]
    spi_reply = [0xBE, 0xEF]

    uart = UartBFM(rx_pin=(dut.uo_out, 1), baud=baud, clk_hz=CLK_HZ)
    target = SpiTargetBFM(
        sck_pin=(dut.uio_out, 1),
        mosi_pin=(dut.uio_out, 0),
        miso_pin=(dut.uio_in, 3),
        cs_pin=(dut.uio_out, 2),
        mode=0,
        pad_delay_ns=10.0,
    )

    # Enable both SMs with empty TX FIFOs so UART TX idles HIGH and SPI CS_n idles HIGH
    await host.ctrl(0x03)
    # Wait for SM0 (UART TX=1) and SM1 (SPI CS_n=1) to settle into idle state
    for _ in range(100):
        uo1 = (int(dut.uo_out.value) >> 1) & 1
        cs1 = ((int(dut.uio_oe.value) & 0x04) != 0) and (((int(dut.uio_out.value) >> 2) & 1) == 1)
        if uo1 and cs1:
            break
        await ClockCycles(dut.clk, 2)
    await ClockCycles(dut.clk, 4)

    target.start_server(lambda idx: [spi_reply[idx % len(spi_reply)]])
    uart_rx_task = cocotb.start_soon(uart.recv_bytes(len(uart_tx_data), timeout_ns=200_000))

    # Push both TX FIFOs sequentially over the shared host SPI bus
    await host.push_tx(0, uart_tx_data)
    await host.push_tx(1, spi_tx_data)

    # Wait for concurrent UART TX to complete before polling host SPI for SPI RX
    uart_rx = await uart_rx_task
    spi_rx = await wait_rx_bytes(host, 1, len(spi_tx_data))
    await ClockCycles(dut.clk, 100)
    target.stop()

    got_mosi = [txn[0] for txn in target.rx_transactions if txn][:len(spi_tx_data)]
    assert uart_rx == uart_tx_data, f"Concurrent UART mismatch: {uart_rx} != {uart_tx_data}"
    assert got_mosi == spi_tx_data, f"Concurrent SPI MOSI mismatch: {got_mosi} != {spi_tx_data}"
    assert spi_rx == spi_reply, f"Concurrent SPI MISO mismatch: {spi_rx} != {spi_reply}"
    dut._log.info("PASS: Concurrent SM0 UART TX + SM1 SPI Mode 0 with zero interference!")


@cocotb.test()
async def test_single_step_debug(dut):
    """Verify CTRL[2] single-step advances SM0 PC deterministically while halted."""
    host = await reset_and_init(dut)

    prog = assemble("""
        SET X, 5
        SET Y, 3
        SET X, 2
        SET Y, 1
    """)
    await host.write_imem(0, prog.words)
    await host.load_sm_config(0, {
        "clkdiv": 100,
        "wrap_bot": 0,
        "wrap_top": 3,
        "jmp_base": 0,
    })

    await host.ctrl(0x00)
    assert await host.read_sm_pc(0) == 0

    for expected_pc in (1, 2, 3, 0):
        await host.ctrl(0x04)
        pc = await host.read_sm_pc(0)
        assert pc == expected_pc, f"Single-step expected PC={expected_pc}, got {pc}"

    dut._log.info("PASS: Single-step debug bypassed clkdiv and stepped PC 0->1->2->3->0!")


@cocotb.test()
async def test_uart_rx(dut):
    """Assemble firmware/uart_rx.asm, drive 8N1 bytes via UartBFM into uio_in[0], read RX FIFO."""
    host = await reset_and_init(dut)

    prog = assemble((REPO_DIR / "firmware" / "uart_rx.asm").read_text())
    await host.write_imem(0, prog.words)

    clkdiv = 14
    baud = CLK_HZ / ((clkdiv + 1) * 8)  # 500,000 baud

    await host.load_sm_config(0, {
        "clkdiv": clkdiv,
        "in_base": 0,    # uio_in[0]
        "in_right": 1,   # LSB-first
        "out_right": 1,
        "sideset_cnt": 0,
        "wrap_bot": prog.wrap_bot,
        "wrap_top": prog.wrap_top,
        "jmp_base": 0,
    })

    dut.uio_in.value = 0x01  # UART idle HIGH
    await ClockCycles(dut.clk, 4)

    uart = UartBFM(tx_pin=(dut.uio_in, 0), baud=baud, clk_hz=CLK_HZ)
    await host.ctrl(0x01)
    await ClockCycles(dut.clk, 30)

    expected = [0x55, 0xA3, 0x00, 0xFF]
    await uart.send_bytes(expected)

    got = await wait_rx_bytes(host, 0, len(expected), timeout_cycles=100000)
    assert got == expected, f"UART RX mismatch: {[hex(x) for x in got]} != {[hex(x) for x in expected]}"
    dut._log.info(f"PASS: UART RX @ {baud:.0f} baud received {[hex(x) for x in got]}!")


@cocotb.test()
async def test_ws2812b_tx(dut):
    """Run firmware/ws2812b_tx.asm (1.25 us/bit @ 60 MHz) and verify exact HIGH/LOW pulse widths."""
    host = await reset_and_init(dut)

    prog = assemble((REPO_DIR / "firmware" / "ws2812b_tx.asm").read_text())
    await host.write_imem(0, prog.words)

    # clkdiv = 4 -> 12 MHz SM tick (5 clk cycles/tick)
    # '0': 5 ticks H (25 clk), 10 ticks L (50 clk)
    # '1': 10 ticks H (50 clk), 5 ticks L (25 clk)
    await host.load_sm_config(0, {
        "clkdiv": 4,
        "set_base": 9,      # uo_out[1]
        "sideset_base": 9,  # uo_out[1]
        "set_cnt": 1,
        "sideset_cnt": 1,
        "out_right": 0,     # MSB-first (no OUT NULL,8 needed!)
        "wrap_bot": prog.wrap_bot,
        "wrap_top": prog.wrap_top,
        "jmp_base": 0,
    })

    await host.ctrl(0x01)
    await ClockCycles(dut.clk, 20)

    test_byte = 0xA5  # 1010_0101 MSB-first
    pulses_h = []
    pulses_l = []

    async def capture_pulses(max_cycles: int = 5000):
        waited = 0
        # Wait for first rising edge
        while ((int(dut.uo_out.value) >> 1) & 1) == 0:
            await ClockCycles(dut.clk, 1)
            waited += 1
            assert waited < max_cycles, "Timeout waiting for WS2812B first rising edge"
        for bit_idx in range(8):
            h = 0
            while ((int(dut.uo_out.value) >> 1) & 1) == 1:
                h += 1
                await ClockCycles(dut.clk, 1)
                assert h < max_cycles, f"Timeout waiting for WS2812B falling edge on bit {bit_idx}"
            pulses_h.append(h)
            if bit_idx < 7:
                l = 0
                while ((int(dut.uo_out.value) >> 1) & 1) == 0:
                    l += 1
                    await ClockCycles(dut.clk, 1)
                    assert l < max_cycles, f"Timeout waiting for WS2812B rising edge on bit {bit_idx}"
                pulses_l.append(l)

    cap_task = cocotb.start_soon(capture_pulses())
    await host.push_tx(0, [test_byte])
    await cap_task

    exp_h = [50 if ((test_byte >> (7 - i)) & 1) else 25 for i in range(8)]
    exp_l = [25 if ((test_byte >> (7 - i)) & 1) else 50 for i in range(7)]
    assert pulses_h == exp_h, f"WS2812B HIGH widths mismatch: {pulses_h} != {exp_h}"
    assert pulses_l == exp_l, f"WS2812B LOW widths mismatch: {pulses_l} != {exp_l}"
    dut._log.info(f"PASS: WS2812B exact 60 MHz pulse widths for 0x{test_byte:02X}: H={pulses_h} L={pulses_l}!")


@cocotb.test()
async def test_usb_ls_fe_loopback(dut):
    """Full-chip Low-Speed USB (1.5 Mbps, 40 cyc/bit): SM0 TX (NRZI+N=6 stuff+diff+SE0) -> SM1 RX (DPLL+destuff)."""
    host = await reset_and_init(dut)

    # SM0 TX: stream bytes LSB-first into Front-End (NRZI, N=6 stuff, diff D+/D- on uio[1:0])
    # After final byte drains, emit SE0 EOP and halt cleanly in wait loop.
    usb_tx_asm = """
    .program usb_tx_loop
    .sideset 0
        CTRL FE_FLUSH
        PULL BLOCK              ; byte 0: payload count N
        OUT Y, 8
    byte_loop:
        JMP !Y do_eop
        PULL BLOCK
    bit_loop:
        OUT FE_TX, 1
        JMP !OSRE bit_loop
        JMP Y-- byte_loop
    do_eop:
        WAIT 1 FE TX_RDY
        CTRL FE_EOP
        WAIT 1 FE TX_RDY
    done:
        JMP done
    """
    tx_prog = assemble(usb_tx_asm)
    await host.write_imem(0, tx_prog.words)

    # SM1 RX: receive 8-bit decoded/destuffed bytes from Front-End DPLL -> RX FIFO
    usb_rx_asm = """
    .program usb_rx_loop
    .sideset 0
    .org 32
    .jmp_base 32
    .wrap_target
        WAIT 1 FE RX_BYTE
        IN FE_RX, 8
        PUSH BLOCK
    .wrap
    """
    rx_prog = assemble(usb_rx_asm)
    await host.write_imem(32, rx_prog.words)

    # SM0: FE TX enabled, NRZI(1), diff_en=1, stuff_n=6, stuff_pol=1, period=0x0280 (40.0 cyc/bit)
    await host.load_sm_config(0, {
        "clkdiv": 0,
        "out_right": 1,         # LSB-first (USB order)
        "wrap_bot": tx_prog.wrap_bot,
        "wrap_top": tx_prog.wrap_top,
        "jmp_base": 0,
        "codec_mode": 1,        # NRZI
        "diff_en": 1,
        "fe_tx_en": 1,
        "fe_rx_en": 0,
        "dpll_en": 0,
        "stuff_n": 6,
        "stuff_pol": 1,
        "fe_period_q8_4": 0x0280,
        "fe_out_pin": 0,        # D+=uio[0], D-=uio[1]
        "fe_in_pin": 0,
    })

    # SM1: FE RX enabled, NRZI(1), diff_en=1, stuff_n=6, stuff_pol=1, DPLL enabled
    await host.load_sm_config(1, {
        "clkdiv": 0,
        "in_right": 0,          # FE rx_byte is already assembled LSB-first in [7:0]!
        "wrap_bot": rx_prog.wrap_bot,
        "wrap_top": rx_prog.wrap_top,
        "jmp_base": 32,
        "codec_mode": 1,        # NRZI
        "diff_en": 1,
        "fe_tx_en": 0,
        "fe_rx_en": 1,
        "dpll_en": 1,
        "stuff_n": 6,
        "stuff_pol": 1,
        "dpll_gain": 2,
        "fe_period_q8_4": 0x0280,
        "fe_out_pin": 2,        # unused
        "fe_in_pin": 0,         # D+=uio[0], D-=uio[1]
    })

    # Shared CRC-16/USB check ("123456789" -> 0xB4C8)
    await host.crc_write(CRC_REG_POLY, 0x8005)
    await host.crc_write(CRC_REG_INIT, 0xFFFF)
    await host.crc_write(CRC_REG_XOROUT, 0xFFFF)
    await host.crc_write(CRC_REG_FAULT_MASK, 0)
    await host.crc_write(CRC_REG_CFG, 16 | (1 << 6) | (1 << 7))
    for b in b"123456789":
        await host.crc_write(CRC_REG_DATA_IN, b)
    crc16 = await host.crc_read(CRC_REG_RESULT)
    assert crc16 == 0xB4C8, f"CRC-16/USB mismatch: 0x{crc16:04X}"

    # External wire loopback task: mirror uio_out[1:0] -> uio_in[1:0], record SE0 & max run inside packet!
    stop_wire = False
    se0_cycles = 0
    max_same_run = 0
    cur_run = 0
    prev_dp = 1
    in_packet = False
    seen_se0 = False
    non_diff_err = 0

    async def wire_loop():
        nonlocal se0_cycles, max_same_run, cur_run, prev_dp, in_packet, seen_se0, non_diff_err
        while not stop_wire:
            out_v = int(dut.uio_out.value) & 0x03
            dut.uio_in.value = out_v
            dp = out_v & 1
            dm = (out_v >> 1) & 1
            if dp == 0 and dm == 0:
                if in_packet:
                    seen_se0 = True
                se0_cycles += 1
            else:
                if dp == dm:
                    non_diff_err += 1
                if not in_packet and dp == 0:
                    in_packet = True
                    prev_dp = dp
                    cur_run = 1
                elif in_packet and not seen_se0:
                    if dp == prev_dp:
                        cur_run += 1
                        if cur_run > max_same_run:
                            max_same_run = cur_run
                    else:
                        cur_run = 1
                        prev_dp = dp
            await ClockCycles(dut.clk, 1)

    # Initialize USB differential bus idle (D+=1, D-=0 on uio[1:0]) before enabling RX
    dut.uio_in.value = 0x01
    # USB LS runs comfortably on the default 50/50 wheel (0x8A = [SM0, SM1, SM0, SM1])
    await host.ctrl(0x08)  # soft_rst -> SM0 PC=0, SM1 PC=32
    wire_task = cocotb.start_soon(wire_loop())

    # SYNC=0x80, DATA0 PID=0xC3, 0xFF (forces bit-stuffing after 6 ones!)
    payload = [0x80, 0xC3, 0xFF]
    await host.push_tx(0, [len(payload)] + payload)
    await host.ctrl(0x03)  # run SM0 + SM1

    got = await wait_rx_bytes(host, 1, len(payload), timeout_cycles=10000)
    await ClockCycles(dut.clk, 400)  # let SE0 EOP complete
    stop_wire = True
    await wire_task

    assert got == payload, f"USB LS loopback mismatch: {[hex(x) for x in got]} != {[hex(x) for x in payload]}"
    assert non_diff_err == 0, f"USB differential violation: dp==dm==1 for {non_diff_err} cycles"
    assert se0_cycles >= 60, f"Expected USB SE0 EOP (~80 cycles), saw {se0_cycles}"
    assert max_same_run <= 300, f"Bit stuffing failed: max run {max_same_run} cycles"
    dut._log.info(
        f"PASS: USB LS (1.5 Mbps, NRZI+N=6 stuff+DPLL+CRC16) rx={[hex(x) for x in got]}, "
        f"se0={se0_cycles} cyc, max_run={max_same_run} cyc!"
    )


@cocotb.test()
async def test_eth_10baset_fe_loopback(dut):
    """Full-chip 10BASE-T (10 Mbps, 6 cyc/bit = 3 cyc/half-bit): SM0 Manchester TX -> SM1 DPLL RX."""
    host = await reset_and_init(dut)

    eth_tx_asm = """
    .program eth_tx_loop
    .sideset 0
        CTRL FE_FLUSH
        PULL BLOCK              ; wait for first frame byte
    bit_loop:
        OUT FE_TX, 1            ; autopull=1 reloads next byte seamlessly on bit 8!
        JMP !OSRE bit_loop
    done:
        JMP done
    """
    tx_prog = assemble(eth_tx_asm)
    await host.write_imem(0, tx_prog.words)

    eth_rx_asm = """
    .program eth_rx_loop
    .sideset 0
    .org 32
    .jmp_base 32
    .wrap_target
        WAIT 1 FE RX_BYTE
        IN FE_RX, 8
        PUSH BLOCK
    .wrap
    """
    rx_prog = assemble(eth_rx_asm)
    await host.write_imem(32, rx_prog.words)

    # SM0 TX: Manchester(2), diff_en=1, autopull=1, period=0x0060 (6.0 cyc/bit, 3 cyc/half-bit)
    await host.load_sm_config(0, {
        "clkdiv": 0,
        "out_right": 1,
        "autopull": 1,
        "wrap_bot": tx_prog.wrap_bot,
        "wrap_top": tx_prog.wrap_top,
        "jmp_base": 0,
        "codec_mode": 2,        # MANCHESTER
        "diff_en": 1,
        "fe_tx_en": 1,
        "fe_rx_en": 0,
        "dpll_en": 0,
        "stuff_n": 0,
        "fe_period_q8_4": 0x0060,
        "fe_out_pin": 2,        # TD+=uio[2], TD-=uio[3]
        "fe_in_pin": 2,
    })

    # Set differential bus idle (TD+=1, TD-=0 on uio[3:2]) BEFORE enabling SM1 RX!
    dut.uio_in.value = 0x04
    await ClockCycles(dut.clk, 4)

    # SM1 RX: Manchester(2), diff_en=1, DPLL enabled
    await host.load_sm_config(1, {
        "clkdiv": 0,
        "in_right": 0,
        "wrap_bot": rx_prog.wrap_bot,
        "wrap_top": rx_prog.wrap_top,
        "jmp_base": 32,
        "codec_mode": 2,        # MANCHESTER
        "diff_en": 1,
        "fe_tx_en": 0,
        "fe_rx_en": 1,
        "dpll_en": 1,
        "stuff_n": 0,
        "dpll_gain": 2,
        "fe_period_q8_4": 0x0060,
        "fe_out_pin": 4,        # unused
        "fe_in_pin": 2,         # TD+=uio[2], TD-=uio[3]
    })

    stop_wire = False
    halfbit_runs = []
    cur_run = 0
    prev_td = -1

    async def wire_loop():
        nonlocal cur_run, prev_td
        while not stop_wire:
            out_v = int(dut.uio_out.value) & 0x0C
            dut.uio_in.value = out_v
            td_p = (out_v >> 2) & 1
            if prev_td == -1:
                prev_td = td_p
                cur_run = 1
            elif td_p == prev_td:
                cur_run += 1
            else:
                if 1 <= cur_run <= 12:
                    halfbit_runs.append(cur_run)
                prev_td = td_p
                cur_run = 1
            await ClockCycles(dut.clk, 1)

    # Initialize differential bus idle (TD+=1, TD-=0 on uio[3:2]) before enabling RX
    dut.uio_in.value = 0x04
    # Use programmable 4-slot barrel wheel [SM0, SM0, SM0, SM1] (75% TX / 25% RX)
    # so 10BASE-T TX byte-boundary overhead (4 insts) stays under 6 clk/bit!
    await host.write_csr(0x09, 0x88)  # auto_skip=1, wheel_cfg=4'b1000
    await host.ctrl(0x08)  # soft_rst -> SM0 PC=0, SM1 PC=32
    wire_task = cocotb.start_soon(wire_loop())

    # Ethernet Preamble (0x55) + SFD (0xD5) + 1 data byte (0xA3)
    # With autopull=1, no length byte is needed — all 3 bytes stream seamlessly!
    frame = [0x55, 0xD5, 0xA3]
    await host.push_tx(0, frame)
    await host.ctrl(0x03)

    got = await wait_rx_bytes(host, 1, len(frame), timeout_cycles=5000)
    await ClockCycles(dut.clk, 60)
    stop_wire = True
    await wire_task

    assert got == frame, f"10BASE-T loopback mismatch: {[hex(x) for x in got]} != {[hex(x) for x in frame]}"
    # All steady-state Manchester half-bit runs are exact 3/6 clk cycles; allow at most
    # one 1-cycle (7-clk) slip on the very first bit when SM1's slot preempts bit 1 load.
    assert all(r in (3, 6) for r in halfbit_runs[2:]) and halfbit_runs[1] in (6, 7), (
        f"Unexpected Manchester run lengths: {halfbit_runs}"
    )
    dut._log.info(
        f"PASS: 10BASE-T (10 Mbps, Manchester 3/6 cyc edges + DPLL) rx={[hex(x) for x in got]}, "
        f"runs={set(halfbit_runs)}!"
    )


@cocotb.test()
async def test_fe_single_ended_tx(dut):
    """Regression test: single-ended FE TX (diff_en=0, od_en=0) must drive fe_out_dp, not fe_out_val."""
    host = await reset_and_init(dut)

    fe_se_asm = """
    .program fe_se_tx
    .sideset 0
        CTRL FE_FLUSH
        PULL BLOCK
    bit_loop:
        OUT FE_TX, 1
        JMP !OSRE bit_loop
    done:
        JMP done
    """
    prog = assemble(fe_se_asm)
    await host.write_imem(0, prog.words)

    await host.load_sm_config(0, {
        "clkdiv": 0,
        "out_right": 1,
        "wrap_bot": prog.wrap_bot,
        "wrap_top": prog.wrap_top,
        "jmp_base": 0,
        "codec_mode": 0,        # RAW
        "diff_en": 0,           # single-ended!
        "od_en": 0,
        "fe_tx_en": 1,
        "fe_rx_en": 0,
        "dpll_en": 0,
        "stuff_n": 0,
        "fe_period_q8_4": 0x00A0,  # 10.0 cyc/bit
        "fe_out_pin": 9,        # uo_out[1]
    })

    # Verify TX byte 0x55 toggles uo_out[1] both LOW and HIGH (old bug stuck HIGH at fe_out_val=1)
    seen_low = 0
    seen_high = 0
    transitions = 0
    stop_mon = False

    async def monitor_pin():
        nonlocal seen_low, seen_high, transitions
        prev = (int(dut.uo_out.value) >> 1) & 1
        while not stop_mon:
            cur = (int(dut.uo_out.value) >> 1) & 1
            if cur == 0:
                seen_low += 1
            else:
                seen_high += 1
            if cur != prev:
                transitions += 1
                prev = cur
            await ClockCycles(dut.clk, 1)

    await host.push_tx(0, [0x55])  # LSB-first: 1,0,1,0,1,0,1,0
    mon_task = cocotb.start_soon(monitor_pin())
    await host.ctrl(0x01)
    await ClockCycles(dut.clk, 200)
    stop_mon = True
    await mon_task

    assert seen_low >= 30, f"Single-ended FE TX never drove LOW (seen_low={seen_low}, seen_high={seen_high})"
    assert seen_high >= 30, f"Single-ended FE TX never drove HIGH (seen_low={seen_low}, seen_high={seen_high})"
    assert transitions >= 6, f"Single-ended FE TX expected >=6 transitions for 0x55, got {transitions}"
    dut._log.info(
        f"PASS: Single-ended FE TX drove uo_out[1] cleanly (low={seen_low}, high={seen_high}, edges={transitions})!"
    )


@cocotb.test()
async def test_audit_fe_event_latch_and_rx_hold(dut):
    """Regression (C1, H2, H5): FE RX byte/EOP pulses stay latched across delays & rx_byte holds."""
    host = await reset_and_init(dut)

    # SM0: burn ~42 real cycles (21 slots x 2 TDM) in non-WAIT delay so byte 0
    # finishes (~34 cyc) AND 2 bits of byte 1 (1s) shift in before WAIT/IN FE_RX.
    sm0_asm = """
    .program fe_latch_rx
    .sideset 0
        SET X, 0 [20]
        WAIT 1 FE RX_BYTE
        IN FE_RX, 8
        PUSH BLOCK
    done:
        JMP done
    """
    p0 = assemble(sm0_asm)
    await host.write_imem(0, p0.words)

    # SM1: burn cycles while SE0+J occurs, then WAIT 1 FE EOP and push marker 0x01
    sm1_asm = """
    .program fe_eop_latch
    .sideset 0
    .org 32
    .jmp_base 32
        SET X, 0 [20]
        WAIT 1 FE RX_EOP
        SET X, 1
        IN X, 8
        PUSH BLOCK
    done:
        JMP done
    """
    p1 = assemble(sm1_asm)
    await host.write_imem(32, p1.words)

    await host.load_sm_config(0, {
        "clkdiv": 0,
        "in_right": 0,
        "wrap_bot": p0.wrap_bot,
        "wrap_top": p0.wrap_top,
        "jmp_base": 0,
        "codec_mode": 0,        # RAW
        "diff_en": 0,
        "fe_tx_en": 0,
        "fe_rx_en": 1,
        "dpll_en": 0,
        "stuff_n": 0,
        "fe_period_q8_4": 0x0040,  # 4 cyc/bit
        "fe_in_pin": 2,            # uio_in[2]
    })
    await host.load_sm_config(1, {
        "clkdiv": 0,
        "in_right": 0,
        "wrap_bot": p1.wrap_bot,
        "wrap_top": p1.wrap_top,
        "jmp_base": 32,
        "codec_mode": 0,        # RAW
        "diff_en": 1,
        "fe_tx_en": 0,
        "fe_rx_en": 1,
        "dpll_en": 0,
        "stuff_n": 0,
        "fe_period_q8_4": 0x0040,
        "fe_in_pin": 4,         # D+=uio[4], D-=uio[5]
    })

    # Idle: uio[2]=1, uio[5:4]=01 (J)
    dut.uio_in.value = 0x14
    await ClockCycles(dut.clk, 4)
    await host.ctrl(0x08)  # soft_rst
    await host.ctrl(0x03)  # enable SM0 + SM1

    # Shift 0xA5 LSB-first (1,0,1,0,0,1,0,1) on uio[2] — Wait: RAW RX starts on edge
    # so start with 0xA4 (LSB=0) -> edge triggers rx_active cleanly!
    # Also send 4-cycle SE0 on uio[5:4] right away while SM1 is busy in SET delay.
    # First 4 cycles: drive bit 0 (=0) on uio[2] AND SE0 (0,0) on uio[5:4].
    target = 0xA4
    for i in range(8):
        b = (target >> i) & 1
        se0_pair = 0x00 if i == 0 else 0x10  # 4-cyc SE0 then back to J
        dut.uio_in.value = (b << 2) | se0_pair
        await ClockCycles(dut.clk, 4)

    # Immediately drive 3 opposite-ish bits (all 1s) before SM0 finishes delay (tests H2!)
    for _ in range(3):
        dut.uio_in.value = (1 << 2) | 0x10
        await ClockCycles(dut.clk, 4)

    got0 = await wait_rx_bytes(host, 0, 1, timeout_cycles=400)
    got1 = await wait_rx_bytes(host, 1, 1, timeout_cycles=400)
    assert got0 == [target], f"C1/H2 FAIL: got {[hex(x) for x in got0]}, expected {[hex(target)]}"
    assert got1 == [0x01], f"H5 FAIL: EOP pulse lost, got {got1}"
    dut._log.info(f"PASS: C1/H2/H5 latch & hold (rx={hex(got0[0])}, eop={got1[0]})!")


@cocotb.test()
async def test_audit_internal_loopback_fe_od_diff(dut):
    """Regression (C2, H9): internal loopback sees OD release & FE diff; pin 15 doesn't wrap."""
    host = await reset_and_init(dut)

    # Part A: Open-drain loopback SM0 -> SM1 on pin 0
    od_tx_asm = """
    .program od_tx
    .sideset 0
        SET PINDIRS, 0
        SET PINS, 1 [15]
        IRQ SET 0
        WAIT 0 IRQ 0
        SET PINS, 0 [15]
        IRQ SET 1
    done:
        JMP done
    """
    od_rx_asm = """
    .program od_rx
    .sideset 0
    .org 32
    .jmp_base 32
        WAIT 1 IRQ 0
        IN PINS, 1
        PUSH BLOCK
        IRQ CLR 0
        WAIT 1 IRQ 1
        IN PINS, 1
        PUSH BLOCK
    done:
        JMP done
    """
    p_tx = assemble(od_tx_asm)
    p_rx = assemble(od_rx_asm)
    await host.write_imem(0, p_tx.words)
    await host.write_imem(32, p_rx.words)
    await host.load_sm_config(0, {
        "clkdiv": 0, "set_base": 0, "set_cnt": 1, "od_en": 1,
        "wrap_bot": p_tx.wrap_bot, "wrap_top": p_tx.wrap_top, "jmp_base": 0,
    })
    await host.load_sm_config(1, {
        "clkdiv": 0, "in_base": 0, "in_right": 0,
        "wrap_bot": p_rx.wrap_bot, "wrap_top": p_rx.wrap_top, "jmp_base": 32,
    })
    await host.write_csr(0x04, 0x00)  # loop_map SM0 pin 0
    await host.write_csr(0x00, 0x10)  # GLB_CTRL[4]=1 (loop SM0 -> SM1)
    dut.uio_in.value = 0x00           # external pin held low so only internal OD loopback yields 1!
    await host.ctrl(0x08)
    await host.ctrl(0x03)
    got_od = await wait_rx_bytes(host, 1, 2, timeout_cycles=500)
    assert got_od == [1, 0], f"C2 OD loopback FAIL: got {got_od}, expected [1, 0]"

    # Part B: Differential FE TX -> RX pure internal loopback (no external wire loop)
    fe_tx_asm = """
    .program fe_diff_tx
    .sideset 0
        CTRL FE_FLUSH
        PULL BLOCK
    bl:
        OUT FE_TX, 1
        JMP !OSRE bl
    done:
        JMP done
    """
    fe_rx_asm = """
    .program fe_diff_rx
    .sideset 0
    .org 32
    .jmp_base 32
        WAIT 1 FE RX_BYTE
        IN FE_RX, 8
        PUSH BLOCK
    done:
        JMP done
    """
    pf_tx = assemble(fe_tx_asm)
    pf_rx = assemble(fe_rx_asm)
    await host.write_imem(0, pf_tx.words)
    await host.write_imem(32, pf_rx.words)
    await host.load_sm_config(0, {
        "clkdiv": 0, "out_right": 1,
        "wrap_bot": pf_tx.wrap_bot, "wrap_top": pf_tx.wrap_top, "jmp_base": 0,
        "codec_mode": 0, "diff_en": 1, "fe_tx_en": 1, "fe_rx_en": 0,
        "fe_period_q8_4": 0x00A0, "fe_out_pin": 2, "fe_in_pin": 2,
    })
    await host.load_sm_config(1, {
        "clkdiv": 0, "in_right": 0,
        "wrap_bot": pf_rx.wrap_bot, "wrap_top": pf_rx.wrap_top, "jmp_base": 32,
        "codec_mode": 0, "diff_en": 1, "fe_tx_en": 0, "fe_rx_en": 1,
        "fe_period_q8_4": 0x00A0, "fe_out_pin": 4, "fe_in_pin": 2,
    })
    await host.write_csr(0x04, 0x02)  # loop_map SM0 pin 2 (D+=2, D-=3)
    await host.write_csr(0x00, 0x10)  # loop SM0 -> SM1
    dut.uio_in.value = 0x00           # external pins stuck at 0; must NOT trigger SE0 or corrupt!
    await host.ctrl(0x08)
    await host.push_tx(0, [0x96])     # LSB=0 triggers clean start edge
    await host.ctrl(0x03)
    got_fe = await wait_rx_bytes(host, 1, 1, timeout_cycles=1000)
    assert got_fe == [0x96], f"C2 diff FE loopback FAIL: got {[hex(x) for x in got_fe]}, expected [0x96]"

    # Part C: H9 fe_out_pin=15, diff_en=1 must NOT wrap D- onto uio[0]
    await host.ctrl(0x00)
    await host.load_sm_config(0, {
        "clkdiv": 0, "out_right": 1,
        "wrap_bot": pf_tx.wrap_bot, "wrap_top": pf_tx.wrap_top, "jmp_base": 0,
        "codec_mode": 0, "diff_en": 1, "fe_tx_en": 1, "fe_rx_en": 0,
        "fe_period_q8_4": 0x00A0, "fe_out_pin": 15, "fe_in_pin": 2,
    })
    await host.ctrl(0x08)
    await host.push_tx(0, [0x00])  # D+=0, D- would be 1 if wrapped onto uio[0]
    await host.ctrl(0x01)
    await ClockCycles(dut.clk, 60)
    assert (int(dut.uio_oe.value) & 0x01) == 0, (
        f"H9 FAIL: fe_out_pin=15 diff_en=1 drove uio_oe[0] high ({hex(int(dut.uio_oe.value))})!"
    )
    assert (int(dut.uio_out.value) & 0x01) == 0, (
        f"H9 FAIL: fe_out_pin=15 diff_en=1 wrapped D- onto uio_out[0] ({hex(int(dut.uio_out.value))})!"
    )
    dut._log.info("PASS: C2 (OD + diff FE internal loopback) & H9 (pin-15 no-wrap)!")


@cocotb.test()
async def test_audit_se0_skew_reject(dut):
    """Regression (C3): 1-cycle D+/D- transition skew must not trigger SE0 abort or fake EOP."""
    host = await reset_and_init(dut)

    rx_asm = """
    .program se0_skew_rx
    .sideset 0
        WAIT 1 FE RX_BYTE
        IN FE_RX, 8
        PUSH BLOCK
    done:
        JMP done
    """
    prx = assemble(rx_asm)
    await host.write_imem(0, prx.words)
    await host.load_sm_config(0, {
        "clkdiv": 0, "in_right": 0,
        "wrap_bot": prx.wrap_bot, "wrap_top": prx.wrap_top, "jmp_base": 0,
        "codec_mode": 0, "diff_en": 1, "fe_tx_en": 0, "fe_rx_en": 1,
        "dpll_en": 0, "stuff_n": 0,
        "fe_period_q8_4": 0x00A0,  # 10 cyc/bit
        "fe_in_pin": 2,            # D+=uio[2], D-=uio[3]
    })

    # Idle J: D+=1, D-=0
    dut.uio_in.value = 0x04
    await ClockCycles(dut.clk, 4)
    await host.ctrl(0x08)
    await host.ctrl(0x01)

    target = 0xA4  # LSB-first: 0,0,1,0,0,1,0,1
    for i in range(8):
        b = (target >> i) & 1
        if i == 3:
            # Inject 1-cycle {D+, D-} = {0, 0} skew glitch at transition edge!
            dut.uio_in.value = 0x00
            await ClockCycles(dut.clk, 1)
            dut.uio_in.value = 0x04 if b else 0x08
            await ClockCycles(dut.clk, 9)
        else:
            dut.uio_in.value = 0x04 if b else 0x08
            await ClockCycles(dut.clk, 10)

    got = await wait_rx_bytes(host, 0, 1, timeout_cycles=400)
    assert got == [target], f"C3 FAIL: 1-cycle SE0 skew aborted packet, got {[hex(x) for x in got]}"
    dut._log.info(f"PASS: C3 1-cycle D+/D- skew glitch rejected, rx={[hex(x) for x in got]}!")


@cocotb.test()
async def test_audit_manch_false_start_and_stuff(dut):
    """Regression (C4): Manchester '1' start emits zero phantom '0' (no stuffer corruption)."""
    host = await reset_and_init(dut)

    rx_asm = """
    .program manch_fs_rx
    .sideset 0
        WAIT 1 FE RX_BYTE
        IN FE_RX, 8
        PUSH BLOCK
    done:
        JMP done
    """
    prx = assemble(rx_asm)
    await host.write_imem(0, prx.words)
    await host.load_sm_config(0, {
        "clkdiv": 0, "in_right": 0,
        "wrap_bot": prx.wrap_bot, "wrap_top": prx.wrap_top, "jmp_base": 0,
        "codec_mode": 2, "diff_en": 1, "fe_tx_en": 0, "fe_rx_en": 1,
        "dpll_en": 1, "dpll_gain": 2,
        "stuff_n": 2, "stuff_pol": 0,   # would trigger stuff_err if phantom '0' emitted!
        "fe_period_q8_4": 0x0080,      # 8 cyc/bit = 4 cyc/half-bit
        "fe_in_pin": 2,
    })

    # Idle J: D+=1, D-=0
    dut.uio_in.value = 0x04
    await ClockCycles(dut.clk, 4)
    await host.ctrl(0x08)
    await host.ctrl(0x01)

    # LSB-first data = [1, 0, 0, 1, 0, 1, 0, 1] -> 0xA9
    # With stuff_n=2, stuff_pol=0, a stuffed '1' follows the two '0's.
    wire_bits = [1, 0, 0, 1, 1, 0, 1, 0, 1]
    for b in wire_bits:
        # IEEE 802.3 Manchester: 0 = H->L, 1 = L->H
        h0, h1 = (0, 1) if b else (1, 0)
        dut.uio_in.value = 0x04 if h0 else 0x08
        await ClockCycles(dut.clk, 4)
        dut.uio_in.value = 0x04 if h1 else 0x08
        await ClockCycles(dut.clk, 4)
    # Hold idle
    dut.uio_in.value = 0x04
    got = await wait_rx_bytes(host, 0, 1, timeout_cycles=400)
    csr02 = await host.read_csr(0x02)
    stuff_err0 = (csr02 >> 2) & 1
    assert got == [0xA9], f"C4 FAIL: got {[hex(x) for x in got]}, expected [0xa9]"
    assert stuff_err0 == 0, f"C4 FAIL: spurious stuff_err (CSR 0x02={hex(csr02)})"
    dut._log.info("PASS: C4 Manchester '1' false-start emitted zero phantom bits (rx=0xa9, stuff_err=0)!")


@cocotb.test()
async def test_audit_pull_rx_empty_race_and_irq_rw1c(dut):
    """Regression (H6, M1): empty PULL_RX never discards concurrent push; IRQ RW1C preserves SM clr."""
    host = await reset_and_init(dut)

    # M1: SM0 sets IRQ 0 & 1, waits a moment, then clears IRQ 1 while host RW1Cs IRQ 0
    m1_asm = """
    .program irq_race
    .sideset 0
        IRQ SET 0
        IRQ SET 1
        IRQ CLR 1
    done:
        JMP done
    """
    pm1 = assemble(m1_asm)
    await host.write_imem(0, pm1.words)
    await host.load_sm_config(0, {
        "clkdiv": 2, "wrap_bot": pm1.wrap_bot, "wrap_top": pm1.wrap_top, "jmp_base": 0,
    })
    await host.ctrl(0x08)
    await host.ctrl(0x01)
    await ClockCycles(dut.clk, 8)
    # Even across repeated RW1C writes while SM0 runs, verify IRQ bits never stay stuck
    await host.write_csr(0x03, 0x01)
    await ClockCycles(dut.clk, 12)
    irq_after = await host.read_csr(0x03)
    assert irq_after == 0x00, f"M1 FAIL: glb_irq_q={hex(irq_after)}, expected 0x00"

    # H6: Pre-started SM0 with delay so push fires mid-PULL_RX frame while FIFO was empty at arg end
    h6_delay_asm = """
    .program h6_delay
    .sideset 0
        PULL BLOCK
        MOV ISR, OSR
        SET X, 15
    dly:
        JMP X-- dly [15]
        PUSH BLOCK
    done:
        JMP done
    """
    pd = assemble(h6_delay_asm)
    await host.write_imem(0, pd.words)
    await host.load_sm_config(0, {
        "clkdiv": 0, "out_right": 1, "in_right": 0,
        "wrap_bot": pd.wrap_bot, "wrap_top": pd.wrap_top, "jmp_base": 0,
    })
    await host.ctrl(0x08)
    await host.push_tx(0, [0x7E])
    await host.ctrl(0x01)
    # Immediately issue PULL_RX while SM0 is counting down its delay (FIFO empty at arg end,
    # then 0x7E arrives during the dummy byte window).
    rx_first = await host.pull_rx(0, 1)
    await ClockCycles(dut.clk, 400)
    rx_second = await host.pull_rx(0, 1)
    got_all = [x for x in (rx_first + rx_second) if x != 0]
    assert got_all == [0x7E], f"H6 FAIL: pushed byte lost or duplicated! first={rx_first}, second={rx_second}"
    dut._log.info(f"PASS: H6/M1 (PULL_RX empty race safe={got_all}, irq_rw1c={hex(irq_after)})!")


@cocotb.test()
async def test_audit_ts_cnt_tdm_wait(dut):
    """Regression (M3): ts_cnt increments during TDM arbitration wait cycles."""
    host = await reset_and_init(dut)

    # SM0: reset ts, snap t0, execute 8 NOP-like loop iters, snap t1, push (t1)
    # Push low byte of t1 after running with SM1 busy in parallel (2:1 TDM wheel).
    sm0_asm = """
    .program ts_tdm
    .sideset 0
        CTRL TS_RST
        SET X, 15
    lp:
        JMP X-- lp
        CTRL TS_SNAP
        IN TS, 8
        PUSH BLOCK
    done:
        JMP done
    """
    sm1_asm = """
    .program busy_peer
    .sideset 0
    .org 32
    .jmp_base 32
    spin:
        JMP spin
    """
    p0 = assemble(sm0_asm)
    p1 = assemble(sm1_asm)
    await host.write_imem(0, p0.words)
    await host.write_imem(32, p1.words)

    await host.load_sm_config(0, {
        "clkdiv": 0, "in_right": 0,
        "wrap_bot": p0.wrap_bot, "wrap_top": p0.wrap_top, "jmp_base": 0,
    })
    await host.load_sm_config(1, {
        "clkdiv": 0,
        "wrap_bot": p1.wrap_bot, "wrap_top": p1.wrap_top, "jmp_base": 32,
    })
    await host.write_csr(0x09, 0x8A)  # alternating SM0/SM1
    await host.ctrl(0x08)
    await host.ctrl(0x03)

    # Instructions from CTRL TS_RST (pc=0) to CTRL TS_SNAP (pc=3):
    #   pc=0: CTRL TS_RST (clears ts_cnt=0)
    #   pc=1: SET X, 15 (1 instr)
    #   pc=2: JMP X-- lp (16 instrs: X=15..0)
    #   pc=3: CTRL TS_SNAP (reads ts_cnt before increment!)
    # Total SM0 instructions = 17; with 50/50 TDM share -> ~34 real clk cycles (old bug: ~17!).
    got = await wait_rx_bytes(host, 0, 1, timeout_cycles=400)
    assert got[0] >= 30, f"M3 FAIL: ts_cnt stalled during TDM wait! got={got[0]} (expected ~34)"
    dut._log.info(f"PASS: M3 ts_cnt ticked during TDM wait (delta={got[0]} real cycles for 17 SM0 instrs)!")


@cocotb.test()
async def test_sram_256x16_upper_bank(dut):
    """Verify full 256x16 IHP SRAM IMEM: burst R/W and SM execution from addresses >= 192 (no aliasing)."""
    host = await reset_and_init(dut)

    # Distinct sentinel words at 0x00 and 0xC0 (192) to prove no 64/128-word aliasing
    await host.write_imem(0x00, [0xBEEF, 0xCAFE])
    upper_asm = """
    .program upper_sram_exec
    .sideset 0
    .org 192
    .jmp_base 192
        SET X, 21
        IN X, 8
        PUSH BLOCK
    done:
        JMP done
    """
    prog = assemble(upper_asm)
    await host.write_imem(192, prog.words)

    rb_lo = await host.read_imem(0x00, 2)
    rb_hi = await host.read_imem(192, len(prog.words))
    assert rb_lo == [0xBEEF, 0xCAFE], f"SRAM lower bank corrupted: {[hex(x) for x in rb_lo]}"
    assert rb_hi == prog.words, f"SRAM upper bank mismatch: {[hex(x) for x in rb_hi]} != {[hex(x) for x in prog.words]}"

    await host.load_sm_config(0, {
        "clkdiv": 0, "in_right": 0,
        "wrap_bot": 192, "wrap_top": 192 + len(prog.words) - 1,
        "jmp_base": 192,
    })
    assert await host.read_csr(sm_csr(0, 0x08)) == 192, "CSR JMP_BASE did not preserve 8-bit address 192!"
    await host.ctrl(0x08)
    assert await host.read_csr(0x05) == 192, "SM0 PC readback did not preserve 8-bit address 192!"
    await host.ctrl(0x01)

    got = await wait_rx_bytes(host, 0, 1, timeout_cycles=400)
    assert got == [21], f"SRAM upper bank execution failed: got {got}, expected [21]"
    dut._log.info("PASS: 256x16 IHP SRAM upper bank R/W & SM execution @ 0xC0 (no aliasing)!")


@cocotb.test()
async def test_audit_manch_skew_reject(dut):
    """Regression (post-merge): 1-cycle D+/D- skew on Manchester start edge emits no phantom bit."""
    host = await reset_and_init(dut)

    rx_asm = """
    .program manch_skew_rx
    .sideset 0
        WAIT 1 FE RX_BYTE
        IN FE_RX, 8
        PUSH BLOCK
    done:
        JMP done
    """
    prx = assemble(rx_asm)
    await host.write_imem(0, prx.words)
    await host.load_sm_config(0, {
        "clkdiv": 0, "in_right": 0,
        "wrap_bot": prx.wrap_bot, "wrap_top": prx.wrap_top, "jmp_base": 0,
        "codec_mode": 2, "diff_en": 1, "fe_tx_en": 0, "fe_rx_en": 1,
        "dpll_en": 1, "dpll_gain": 2,
        "stuff_n": 2, "stuff_pol": 0,
        "fe_period_q8_4": 0x0080,  # 8 cyc/bit = 4 cyc/half-bit
        "fe_in_pin": 2,            # D+=uio[2], D-=uio[3]
    })

    # Idle J: D+=1, D-=0
    dut.uio_in.value = 0x04
    await ClockCycles(dut.clk, 4)
    await host.ctrl(0x08)
    await host.ctrl(0x01)

    # LSB-first data = [1, 0, 0, 1, 0, 1, 0, 1] -> 0xA9 (with stuff '1' after '0','0').
    # Inject a 1-cycle {D+, D-} = {0, 0} skew on the very first transition (leading edge of '1').
    wire_bits = [1, 0, 0, 1, 1, 0, 1, 0, 1]
    for idx, b in enumerate(wire_bits):
        h0, h1 = (0, 1) if b else (1, 0)
        if idx == 0:
            dut.uio_in.value = 0x00  # 1-cycle D+/D- skew bounce
            await ClockCycles(dut.clk, 1)
            dut.uio_in.value = 0x04 if h0 else 0x08
            await ClockCycles(dut.clk, 3)
        else:
            dut.uio_in.value = 0x04 if h0 else 0x08
            await ClockCycles(dut.clk, 4)
        dut.uio_in.value = 0x04 if h1 else 0x08
        await ClockCycles(dut.clk, 4)
    dut.uio_in.value = 0x04

    got = await wait_rx_bytes(host, 0, 1, timeout_cycles=400)
    csr02 = await host.read_csr(0x02)
    stuff_err0 = (csr02 >> 2) & 1
    assert got == [0xA9], f"Manchester skew FAIL: got {[hex(x) for x in got]}, expected [0xa9]"
    assert stuff_err0 == 0, f"Manchester skew FAIL: spurious stuff_err (CSR 0x02={hex(csr02)})"
    dut._log.info("PASS: Manchester 1-cycle D+/D- start skew rejected (rx=0xa9, stuff_err=0)!")


@cocotb.test()
async def test_audit_clr_err_clears_fe_pend(dut):
    """Regression (post-merge): CTRL CLR_ERR clears stale latched FE event pulses."""
    host = await reset_and_init(dut)

    # SM0: burn delay while byte 0 (0x54) finishes and latches fe_rx_byte_pend_q,
    # then issue CTRL CLR_ERR, then WAIT 1 FE RX_BYTE and push it.
    # Because CLR_ERR discarded the stale latch, SM0 must capture byte 1 (0xC2), not 0x54!
    sm0_asm = """
    .program clr_err_pend
    .sideset 0
        SET X, 0 [20]
        CTRL CLR_ERR
        WAIT 1 FE RX_BYTE
        IN FE_RX, 8
        PUSH BLOCK
    done:
        JMP done
    """
    p0 = assemble(sm0_asm)
    await host.write_imem(0, p0.words)
    await host.load_sm_config(0, {
        "clkdiv": 0, "in_right": 0,
        "wrap_bot": p0.wrap_bot, "wrap_top": p0.wrap_top, "jmp_base": 0,
        "codec_mode": 0, "diff_en": 0, "fe_tx_en": 0, "fe_rx_en": 1,
        "dpll_en": 0, "stuff_n": 0,
        "fe_period_q8_4": 0x0040,  # 4 cyc/bit (byte = 32 cyc)
        "fe_in_pin": 2,
    })

    dut.uio_in.value = 0x04  # idle high on uio[2]
    await ClockCycles(dut.clk, 4)
    await host.ctrl(0x08)
    await host.ctrl(0x01)

    # Byte 0 (0x54, LSB=0): completes while SM0 is in SET delay (~32 cyc < ~42 cyc).
    for i in range(8):
        dut.uio_in.value = (((0x54 >> i) & 1) << 2)
        await ClockCycles(dut.clk, 4)
    # Wait past CTRL CLR_ERR execution with line idle high
    dut.uio_in.value = 0x04
    await ClockCycles(dut.clk, 40)

    # Byte 1 (0xC2, LSB=0): sent after CTRL CLR_ERR; must be the byte captured!
    for i in range(8):
        dut.uio_in.value = (((0xC2 >> i) & 1) << 2)
        await ClockCycles(dut.clk, 4)
    dut.uio_in.value = 0x04

    got = await wait_rx_bytes(host, 0, 1, timeout_cycles=400)
    assert got == [0xC2], f"CLR_ERR pend clear FAIL: got {[hex(x) for x in got]}, expected [0xc2] (stale 0x54 leaked!)"
    dut._log.info("PASS: CTRL CLR_ERR cleared stale fe_rx_byte_pend_q (captured new byte 0xc2)!")


@cocotb.test()
async def test_v2_can_dual_polarity_stuffing(dut):
    """v2 (P1): ISO 11898 CAN dual-polarity bit stuffing (FE_CFG1[7]=1, N=5) TX -> RX loopback."""
    host = await reset_and_init(dut)

    tx_asm = """
    .program can_stuff_tx
    .sideset 0
        CTRL FE_FLUSH
        PULL BLOCK
        OUT Y, 8
    bloop:
        JMP !Y done
        PULL BLOCK
    bitl:
        OUT FE_TX, 1
        JMP !OSRE bitl
        JMP Y-- bloop
    done:
        JMP done
    """
    rx_asm = """
    .program can_stuff_rx
    .sideset 0
    .org 32
    .jmp_base 32
    .wrap_target
        WAIT 1 FE RX_BYTE
        IN FE_RX, 8
        PUSH BLOCK
    .wrap
    """
    ptx = assemble(tx_asm)
    prx = assemble(rx_asm)
    await host.write_imem(0, ptx.words)
    await host.write_imem(32, prx.words)

    # Frame triggers BOTH polarities AND stuff-bit-counts-as-run-bit-1:
    # 0x00 (8 zeros) -> 0,0,0,0,0,<1>,0,0,0 -> 0xFF (8 ones) -> ...<0>...
    frame = [0x00, 0xFF]
    await host.load_sm_config(0, {
        "clkdiv": 0, "out_right": 1,
        "wrap_bot": ptx.wrap_bot, "wrap_top": ptx.wrap_top, "jmp_base": 0,
        "codec_mode": 0, "diff_en": 0, "fe_tx_en": 1, "fe_rx_en": 0,
        "stuff_n": 5, "stuff_pol": 0, "stuff_both_pol": 1,
        "fe_period_q8_4": 0x00A0, "fe_out_pin": 9,  # uo_out[1]
    })
    await host.load_sm_config(1, {
        "clkdiv": 0, "in_right": 0,
        "wrap_bot": prx.wrap_bot, "wrap_top": prx.wrap_top, "jmp_base": 32,
        "codec_mode": 0, "diff_en": 0, "fe_tx_en": 0, "fe_rx_en": 1,
        "stuff_n": 5, "stuff_pol": 0, "stuff_both_pol": 1,
        "fe_period_q8_4": 0x00A0, "fe_in_pin": 2,   # uio_in[2]
    })
    # Verify FE_CFG1[7] reads back cleanly
    assert (await host.read_csr(sm_csr(0, 0x0B)) >> 7) == 1, "FE_CFG1[7] stuff_both_pol readback failed!"

    # Idle high (recessive) on uio_in[2]
    dut.uio_in.value = 0x04
    await ClockCycles(dut.clk, 4)
    await host.ctrl(0x08)

    stop_wire = False
    max_run = 0
    cur_run = 0
    prev_bit = 1
    saw_low = False
    idle_after_low = 0

    async def wire_loop():
        nonlocal max_run, cur_run, prev_bit, saw_low, idle_after_low
        tog = 0
        cyc_after_start = 0
        while not stop_wire:
            if saw_low and cyc_after_start >= 185:
                # After all 18 stuffed wire bits ([0x00, 0xFF] = 9+9 bits = 180 cyc),
                # inject alternating keepalive bits so RX doesn't flag a fake 6-bit
                # CAN EOF stuff error while Host SPI polls RX FIFO & CSR 0x02.
                if ((cyc_after_start - 185) % 10) == 0:
                    tog ^= 1
                dut.uio_in.value = tog << 2
                cyc_after_start += 1
            else:
                b = (int(dut.uo_out.value) >> 1) & 1
                dut.uio_in.value = b << 2
                if b == 0:
                    saw_low = True
                if saw_low:
                    cyc_after_start += 1
                if b == prev_bit:
                    cur_run += 1
                    if saw_low and cur_run > max_run:
                        max_run = cur_run
                else:
                    prev_bit = b
                    cur_run = 1
            await ClockCycles(dut.clk, 1)

    await host.push_tx(0, [len(frame)] + frame)
    await host.ctrl(0x03)
    wtask = cocotb.start_soon(wire_loop())
    got = await wait_rx_bytes(host, 1, len(frame), timeout_cycles=1200)
    csr02 = await host.read_csr(0x02)
    stop_wire = True
    await wtask

    stuff_err1 = (csr02 >> 3) & 1
    assert got == frame, f"P1 CAN dual-pol loopback FAIL: {[hex(x) for x in got]} != {[hex(x) for x in frame]}"
    assert stuff_err1 == 0, f"P1 CAN dual-pol stuff_err=1 (CSR 0x02={hex(csr02)})"
    assert max_run <= 55, f"P1 CAN dual-pol max run exceeded 5.5 bit times: {max_run} cyc (no stuffing!)"
    dut._log.info(
        f"PASS: P1 ISO 11898 CAN dual-polarity stuffing (N=5) rx={[hex(x) for x in got]}, "
        f"max_run={max_run} cyc (<=55), stuff_err=0!"
    )


@cocotb.test()
async def test_v2_crc_hi_sel_and_status_sel(dut):
    """v2 (P2): CTRL CRC_SEL_HI/LO reads full 32-bit CRC-32; STATUS_SEL=7/8/9 are readable."""
    import zlib
    host = await reset_and_init(dut)

    exp_crc = zlib.crc32(b"123456789") & 0xFFFFFFFF  # 0xCBF43926
    await host.crc_write(0x00, 0x04C11DB7)           # poly
    await host.crc_write(0x01, 0xFFFFFFFF)           # init
    await host.crc_write(0x02, 0xFFFFFFFF)           # xor_out
    await host.crc_write(0x03, (32 << 0) | (1 << 6) | (1 << 7))  # width=32, refin=1, refout=1
    await host.crc_write(0x05, 0x00000000)           # fault_mask=0
    for b in b"123456789":
        await host.crc_write(0x04, b)

    # SM0 reads low 16 bits, switches to HI, reads high 16 bits, pushes all 4 bytes
    sm0_asm = """
    .program crc_hi_read
    .sideset 0
        CTRL CRC_SEL_LO
        MOV X, CRC_LO
        MOV OSR, X
        OUT Y, 8
        IN Y, 8
        PUSH BLOCK
        OUT Y, 8
        IN Y, 8
        PUSH BLOCK
        CTRL CRC_SEL_HI
        MOV X, CRC_LO
        MOV OSR, X
        OUT Y, 8
        IN Y, 8
        PUSH BLOCK
        OUT Y, 8
        IN Y, 8
        PUSH BLOCK
    done:
        JMP done
    """
    p0 = assemble(sm0_asm)
    await host.write_imem(0, p0.words)
    await host.load_sm_config(0, {
        "clkdiv": 0, "in_right": 0, "out_right": 1,
        "wrap_bot": p0.wrap_bot, "wrap_top": p0.wrap_top, "jmp_base": 0,
        "status_sel": 8,  # fe_dpll_unlock (verify CSR accepts 4-bit sel=8)
    })
    assert (await host.read_csr(sm_csr(0, 0x0F))) == 8, "STATUS_SEL=8 readback failed!"
    await host.ctrl(0x08)
    await host.ctrl(0x01)

    got = await wait_rx_bytes(host, 0, 4, timeout_cycles=400)
    got_crc = got[0] | (got[1] << 8) | (got[2] << 16) | (got[3] << 24)
    assert got_crc == exp_crc, f"P2 CRC_SEL_HI/LO FAIL: got {hex(got_crc)}, expected {hex(exp_crc)}"
    dut._log.info(f"PASS: P2 full 32-bit CRC-32/IEEE read by SM via CRC_SEL_LO/HI = {hex(got_crc)}!")


@cocotb.test()
async def test_v2_fractional_clkdiv(dut):
    """v2 (P6): Q16.8 fractional clkdiv (CSR 0x30/0x50) hits exact 6.25 and 19.53125 clk/tick."""
    host = await reset_and_init(dut)

    # Toggle uo_out[1] (pin 9) every single instruction (no extra delay)
    tog_asm = """
    .program frac_toggle
    .sideset 0
    .wrap_target
        SET PINS, 1
        SET PINS, 0
    .wrap
    """
    prog = assemble(tog_asm)
    await host.write_imem(0, prog.words)

    async def measure_run_lengths(n_edges: int):
        runs = []
        prev = (int(dut.uo_out.value) >> 1) & 1
        cur = 0
        started = False
        for _ in range(2000):
            v = (int(dut.uo_out.value) >> 1) & 1
            if v == prev:
                cur += 1
            else:
                if started:
                    runs.append(cur)
                    if len(runs) >= n_edges:
                        return runs
                started = True
                prev = v
                cur = 1
            await ClockCycles(dut.clk, 1)
        raise AssertionError(f"Timed out capturing {n_edges} edges (got {runs})")

    # Case 1: DShot1200 tick rate @ 60 MHz -> clkdiv=5, frac=64/256 (0.25) = EXACT 6.25 clk/tick!
    await host.load_sm_config(0, {
        "clkdiv": 5, "clkdiv_frac": 64,
        "set_base": 9, "set_cnt": 1,
        "wrap_bot": prog.wrap_bot, "wrap_top": prog.wrap_top, "jmp_base": 0,
    })
    assert await host.read_csr(0x30) == 64, "CSR 0x30 (SM0 clkdiv_frac) readback failed!"
    await host.ctrl(0x08)
    await host.ctrl(0x01)
    runs_dshot = await measure_run_lengths(16)
    await host.ctrl(0x00)
    assert set(runs_dshot) <= {6, 7}, f"P6 DShot1200 unexpected run lengths: {runs_dshot}"
    assert sum(runs_dshot) == 100, f"P6 DShot1200 16 ticks must take EXACTLY 100 cyc (6.25 avg), got {sum(runs_dshot)} ({runs_dshot})"

    # Case 2: I2S 48.000 kHz stereo BCLK-half @ 60 MHz -> clkdiv=18, frac=136/256 (0.53125) = EXACT 19.53125 clk/tick!
    await host.load_sm_config(0, {
        "clkdiv": 18, "clkdiv_frac": 136,
        "set_base": 9, "set_cnt": 1,
        "wrap_bot": prog.wrap_bot, "wrap_top": prog.wrap_top, "jmp_base": 0,
    })
    assert await host.read_csr(0x30) == 136, "CSR 0x30 readback failed for I2S!"
    await host.ctrl(0x08)
    await host.ctrl(0x01)
    runs_i2s = await measure_run_lengths(32)
    await host.ctrl(0x00)
    assert set(runs_i2s) <= {19, 20}, f"P6 I2S48k unexpected run lengths: {runs_i2s}"
    assert sum(runs_i2s) == 625, f"P6 I2S48k 32 ticks must take EXACTLY 625 cyc (19.53125 avg), got {sum(runs_i2s)} ({runs_i2s})"

    # Case 3: SM1 CSR 0x50 readback sanity
    await host.write_csr(0x50, 0xA5)
    assert await host.read_csr(0x50) == 0xA5, "CSR 0x50 (SM1 clkdiv_frac) readback failed!"

    dut._log.info(
        f"PASS: P6 Q16.8 fractional clkdiv — DShot1200: {sum(runs_dshot)}/16 = 6.2500 clk/tick (0 ppm), "
        f"I2S48k: {sum(runs_i2s)}/32 = 19.53125 clk/tick (0 ppm)!"
    )


@cocotb.test()
async def test_v2_fe_tx_byte_nrzi_stuff_eop(dut):
    """v2 (P5): Byte-wide OUT FE_TX, 8 with NRZI, bit-stuffing (0xFF), and queued CTRL FE_EOP."""
    host = await reset_and_init(dut)

    payload = [0xA4, 0xFF, 0x3F]  # bit0=0 starts NRZI edge; 0xFF forces mid-byte stuff; 0x3F triggers trailing stuff before EOP

    # SM0: stream 3 bytes via ONE OUT FE_TX, 8 per byte, then queue CTRL FE_EOP immediately!
    sm0_asm = """
    .program fe_tx_byte
    .sideset 0
        SET X, 2
    loop:
        PULL BLOCK
        OUT FE_TX, 8
        JMP X-- loop
        CTRL FE_EOP
    done:
        JMP done
    """
    # SM1: receive 3 bytes via FE RX, then wait for RX_EOP and assert IRQ 2
    sm1_asm = """
    .program fe_rx_byte
    .sideset 0
        SET X, 2
    rx_loop:
        WAIT 1 FE RX_BYTE
        IN FE_RX, 8
        PUSH BLOCK
        JMP X-- rx_loop
        WAIT 1 FE RX_EOP
        IRQ 2
    done:
        JMP done
    """
    p0 = assemble(sm0_asm)
    p1 = assemble(sm1_asm)
    await host.write_imem(0, p0.words)
    await host.write_imem(32, p1.words)

    # diff_en=1, codec=NRZI(1), fe_tx_en=1, stuff_n=5, stuff_pol=1, period=10 clk/bit (0x00A0)
    await host.load_sm_config(0, {
        "clkdiv": 0, "out_right": 1, "autopull": 0,
        "wrap_bot": p0.wrap_bot, "wrap_top": p0.wrap_top, "jmp_base": 0,
        "codec_mode": 1, "diff_en": 1, "fe_tx_en": 1,
        "stuff_n": 5, "stuff_pol": 1, "fe_period_q8_4": 0x00A0, "fe_out_pin": 0,
    })
    # SM1: diff_en=1, codec=NRZI(1), fe_rx_en=1, dpll_en=1, stuff_n=5, stuff_pol=1, fe_in_pin=2
    await host.load_sm_config(1, {
        "clkdiv": 0, "in_right": 0,
        "wrap_bot": 32 + p1.wrap_bot, "wrap_top": 32 + p1.wrap_top, "jmp_base": 32,
        "codec_mode": 1, "diff_en": 1, "fe_rx_en": 1, "dpll_en": 1,
        "stuff_n": 5, "stuff_pol": 1, "dpll_gain": 3, "fe_period_q8_4": 0x00A0, "fe_in_pin": 2,
    })

    # Idle J on differential RX input (uio[2]=D+=1, uio[3]=D-=0)
    dut.uio_in.value = 0x04
    await ClockCycles(dut.clk, 4)
    await host.ctrl(0x18)  # soft_rst + clear IRQs

    stop_wire = False

    async def diff_wire_loop():
        while not stop_wire:
            dp = (int(dut.uio_out.value) >> 0) & 1
            dm = (int(dut.uio_out.value) >> 1) & 1
            dut.uio_in.value = (dp << 2) | (dm << 3)
            await ClockCycles(dut.clk, 1)

    await host.push_tx(0, payload)
    wtask = cocotb.start_soon(diff_wire_loop())
    await host.ctrl(0x03)  # enable SM0 + SM1
    got = await wait_rx_bytes(host, 1, len(payload), timeout_cycles=1200)

    # Wait for RX_EOP -> IRQ 2 (proves EOP waited until all 8 bits + trailing stuff bit drained!)
    irq_seen = False
    for _ in range(40):
        irq = await host.read_csr(0x03)
        if irq & (1 << 2):
            irq_seen = True
            break
        await ClockCycles(dut.clk, 10)

    csr02 = await host.read_csr(0x02)
    stop_wire = True
    await wtask

    stuff_err1 = (csr02 >> 3) & 1
    assert got == payload, f"P5 OUT FE_TX,8 loopback FAIL: {[hex(x) for x in got]} != {[hex(x) for x in payload]}"
    assert stuff_err1 == 0, f"P5 OUT FE_TX,8 stuff_err=1 (CSR 0x02={hex(csr02)})"
    assert irq_seen, "P5 OUT FE_TX,8 + CTRL FE_EOP did not deliver RX_EOP (IRQ 2)!"
    dut._log.info(
        f"PASS: P5 OUT FE_TX,8 NRZI+stuff+EOP loopback rx={[hex(x) for x in got]}, "
        f"stuff_err=0, rx_eop IRQ2=1!"
    )


@cocotb.test()
async def test_v2_crc_byte_lsb_msb_and_subbyte(dut):
    """v2 (P5): Byte-wide OUT CRC, 8 (LSB & MSB-first) and sub-byte OUT CRC, 3 match golden CRCs."""
    import zlib
    host = await reset_and_init(dut)

    msg = list(b"123456789")

    # Helper to stream msg via OUT CRC, 8 (LSB or MSB-first) and push 4 CRC bytes
    async def run_crc_byte(width, poly, init, xorout, ref_in, ref_out, out_right, data, tail_bits=None):
        await host.crc_write(0x00, poly)
        await host.crc_write(0x01, init)
        await host.crc_write(0x02, xorout)
        await host.crc_write(0x03, (width << 0) | (ref_in << 6) | (ref_out << 7))
        await host.crc_write(0x05, 0)
        n_full = len(data) - 1 if tail_bits else len(data)
        tail_asm = f"PULL BLOCK\n            OUT CRC, {tail_bits}" if tail_bits else ""
        sm0_asm = f"""
        .program crc_byte_sm
        .sideset 0
            CTRL CRC_RST
            SET X, {n_full - 1}
        loop:
            PULL BLOCK
            OUT CRC, 8
            JMP X-- loop
            {tail_asm}
            CTRL CRC_SEL_LO
            MOV X, CRC_LO
            MOV OSR, X
            OUT Y, 8
            IN Y, 8
            PUSH BLOCK
            OUT Y, 8
            IN Y, 8
            PUSH BLOCK
            CTRL CRC_SEL_HI
            MOV X, CRC_LO
            MOV OSR, X
            OUT Y, 8
            IN Y, 8
            PUSH BLOCK
            OUT Y, 8
            IN Y, 8
            PUSH BLOCK
        done:
            JMP done
        """
        # Note: result readout below uses out_right=1 via MOV OSR, X; for MSB-first
        # CRC feeding, read CRC via host REG_RESULT (after IRQ 0) to keep readout clean.
        if not out_right:
            sm0_asm = f"""
            .program crc_byte_sm_msb
            .sideset 0
                CTRL CRC_RST
                SET X, {len(data) - 1}
            loop:
                PULL BLOCK
                OUT CRC, 8
                JMP X-- loop
                IRQ 0
            done:
                JMP done
            """
        p0 = assemble(sm0_asm)
        await host.write_imem(0, p0.words)
        await host.load_sm_config(0, {
            "clkdiv": 0, "in_right": 0, "out_right": out_right,
            "wrap_bot": p0.wrap_bot, "wrap_top": p0.wrap_top, "jmp_base": 0,
        })
        await host.ctrl(0x18)
        # Push first 4 bytes before start, rest during run
        await host.push_tx(0, data[:4])
        await host.ctrl(0x01)
        if len(data) > 4:
            for b in data[4:]:
                while (await host.read_csr(0x01)) & 0x04:  # tx_full[0]
                    await ClockCycles(dut.clk, 2)
                await host.push_tx(0, [b])
        if out_right:
            got = await wait_rx_bytes(host, 0, 4, timeout_cycles=800)
            await host.ctrl(0x00)
            return got[0] | (got[1] << 8) | (got[2] << 16) | (got[3] << 24)
        else:
            for _ in range(100):
                if (await host.read_csr(0x03)) & 1:
                    break
                await ClockCycles(dut.clk, 10)
            else:
                raise AssertionError("Timed out waiting for IRQ 0 in MSB-first CRC test")
            res = await host.crc_read(0x06)
            await host.ctrl(0x00)
            return res

    # Case 1: IEEE CRC-32 (LSB-first, out_right=1, ref_in=1, ref_out=1) via OUT CRC, 8
    exp_crc32 = zlib.crc32(bytes(msg)) & 0xFFFFFFFF  # 0xCBF43926
    got_crc32 = await run_crc_byte(32, 0x04C11DB7, 0xFFFFFFFF, 0xFFFFFFFF, 1, 1, 1, msg)
    assert got_crc32 == exp_crc32, f"P5 OUT CRC,8 LSB CRC-32 FAIL: {hex(got_crc32)} != {hex(exp_crc32)}"

    # Case 2: CRC-16/CCITT-FALSE (MSB-first, out_right=0, ref_in=0, ref_out=0) via OUT CRC, 8
    def crc16_ccitt_false(bs):
        c = 0xFFFF
        for b in bs:
            c ^= b << 8
            for _ in range(8):
                c = ((c << 1) ^ 0x1021) & 0xFFFF if (c & 0x8000) else (c << 1) & 0xFFFF
        return c

    exp_ccitt = crc16_ccitt_false(msg)  # 0x29B1
    got_ccitt = await run_crc_byte(16, 0x1021, 0xFFFF, 0x0000, 0, 0, 0, msg)
    assert got_ccitt == exp_ccitt, f"P5 OUT CRC,8 MSB CRC-16/CCITT FAIL: {hex(got_ccitt)} != {hex(exp_ccitt)}"

    # Case 3: Sub-byte mixed OUT CRC, 8 + OUT CRC, 3 (USB 2.0 CRC-5 token 11'h710)
    def usb_crc5(val, nbits=11):
        c = 0x1F
        for i in range(nbits):
            b = (val >> i) & 1
            fb = ((c >> 4) ^ b) & 1
            c = ((c << 1) ^ (0x05 if fb else 0)) & 0x1F
        # Reflect 5 bits and XOR 0x1F
        r = sum(((c >> i) & 1) << (4 - i) for i in range(5))
        return r ^ 0x1F

    tok = 0x710
    exp_crc5 = usb_crc5(tok, 11)
    got_crc5 = await run_crc_byte(5, 0x05, 0x1F, 0x1F, 1, 1, 1, [tok & 0xFF, (tok >> 8) & 0x07], tail_bits=3)
    assert got_crc5 == exp_crc5, f"P5 mixed OUT CRC,8+3 USB CRC-5 FAIL: {hex(got_crc5)} != {hex(exp_crc5)}"

    dut._log.info(
        f"PASS: P5 OUT CRC,8/3 — CRC-32={hex(got_crc32)}, CRC-16/CCITT={hex(got_ccitt)}, "
        f"USB CRC-5={hex(got_crc5)}!"
    )


@cocotb.test()
async def test_v2_edge_capture_fifo(dut):
    """v2 (P7): Hardware 32x8b edge-timestamp capture FIFO (CSRs 0x0A..0x0D)."""
    host = await reset_and_init(dut)

    CSR_EC_CTRL = 0x0A
    CSR_EC_PIN  = 0x0B
    CSR_EC_DATA = 0x0C
    CSR_EC_STAT = 0x0D

    def decode(entry: int) -> tuple[int, int]:
        return ((entry >> 7) & 1, entry & 0x7F)

    # ------------------------------------------------------------------
    # 1. Reset defaults & CSR readback (0x0A, 0x0B, 0x0C, 0x0D)
    # ------------------------------------------------------------------
    assert await host.read_csr(CSR_EC_CTRL) == 0x00, "EDGE_CAP_CTRL reset != 0"
    assert await host.read_csr(CSR_EC_PIN) == 0x00, "EDGE_CAP_PIN reset != 0"
    assert await host.read_csr(CSR_EC_STAT) == 0x80, "EDGE_CAP_STAT reset != empty(0x80)"
    assert await host.read_csr(CSR_EC_DATA) == 0x00, "EDGE_CAP_DATA empty read != 0x00"
    assert await host.read_csr(CSR_EC_STAT) == 0x80, "Empty read must not underflow"

    # Select raw pin 3 (uio_in[3])
    await host.write_csr(CSR_EC_PIN, 0x03)
    assert await host.read_csr(CSR_EC_PIN) == 0x03, "EDGE_CAP_PIN readback mismatch"
    await host.write_csr(CSR_EC_CTRL, 0x20)  # clear pulse, disabled
    assert await host.read_csr(CSR_EC_CTRL) == 0x00, "CTRL[5] clear must self-clear"
    assert await host.read_csr(CSR_EC_STAT) == 0x80

    # ------------------------------------------------------------------
    # 2. Pin-mode both-edge capture + >127-cycle rollover heartbeat
    # ------------------------------------------------------------------
    dut.uio_in.value = 0x00
    await ClockCycles(dut.clk, 2)
    await host.write_csr(CSR_EC_CTRL, 0x21)  # clr | en=1 | src=0 | mode=00 (both)
    # Pulse sequence on pin 3: rise -> 10 high -> fall -> 25 low -> rise -> 200 high -> fall
    dut.uio_in.value = 1 << 3
    await ClockCycles(dut.clk, 10)
    dut.uio_in.value = 0
    await ClockCycles(dut.clk, 25)
    dut.uio_in.value = 1 << 3
    await ClockCycles(dut.clk, 200)
    dut.uio_in.value = 0
    await ClockCycles(dut.clk, 10)
    await host.write_csr(CSR_EC_CTRL, 0x00)  # disable (preserves captured entries)

    stat_before = await host.read_csr(CSR_EC_STAT)
    cnt_before = stat_before & 0x3F
    assert (stat_before & 0x80) == 0, "Expected non-empty FIFO after pin pulses"
    assert (stat_before & 0x40) == 0, f"Unexpected overflow: stat={hex(stat_before)}"
    assert cnt_before >= 5, f"Expected >=5 entries (4 edges + 1 heartbeat), got {cnt_before}"

    # Verify disabling stops capturing (wait >127 cycles; count must stay identical)
    await ClockCycles(dut.clk, 150)
    assert (await host.read_csr(CSR_EC_STAT)) == stat_before, (
        "Disabled EDGE_CAP must stop capturing and preserve existing entries"
    )

    # Verify each read of CSR 0x0C pops EXACTLY 1 entry
    entries = []
    for i in range(cnt_before):
        val = await host.read_csr(CSR_EC_DATA)
        entries.append(decode(val))
        stat_after = await host.read_csr(CSR_EC_STAT)
        exp_cnt = cnt_before - (i + 1)
        assert (stat_after & 0x3F) == exp_cnt, (
            f"Single read of 0x0C must pop exactly 1 entry: i={i}, got count={stat_after & 0x3F}, exp={exp_cnt}"
        )
    assert (await host.read_csr(CSR_EC_STAT)) == 0x80, "FIFO should be empty after draining"

    assert entries[0][0] == 1, f"Entry 0 should be rising edge (lvl=1), got {entries}"
    assert entries[1] == (0, 10), f"Entry 1 expected (lvl=0, delta=10), got {entries}"
    assert entries[2] == (1, 25), f"Entry 2 expected (lvl=1, delta=25), got {entries}"
    assert entries[3] == (1, 0x7F), f"Entry 3 expected rollover heartbeat (1, 127), got {entries}"
    assert entries[4] == (0, 73), f"Entry 4 expected (lvl=0, delta=73; 127+73=200), got {entries}"

    # ------------------------------------------------------------------
    # 3. Rising-only (mode=01), falling-only (mode=10), disabled (mode=11)
    # ------------------------------------------------------------------
    # Rising-only: 3 pulses of (12 high, 20 low) -> 32-cycle rising-to-rising period
    dut.uio_in.value = 0x00
    await ClockCycles(dut.clk, 2)
    await host.write_csr(CSR_EC_CTRL, 0x29)  # clr | mode=01 (rise) | en=1
    for _ in range(3):
        dut.uio_in.value = 1 << 3
        await ClockCycles(dut.clk, 12)
        dut.uio_in.value = 0
        await ClockCycles(dut.clk, 20)
    await host.write_csr(CSR_EC_CTRL, 0x08)  # disable, keep mode=01
    cnt_r = (await host.read_csr(CSR_EC_STAT)) & 0x3F
    rise_entries = [decode(await host.read_csr(CSR_EC_DATA)) for _ in range(cnt_r)]
    rise_edges = [(lvl, d) for (lvl, d) in rise_entries if d != 0x7F]
    assert len(rise_edges) == 3, f"Rising-only expected 3 edges, got {rise_entries}"
    assert all(lvl == 1 for lvl, _ in rise_edges), f"Rising-only captured non-1 level: {rise_edges}"
    assert rise_edges[1][1] == 32 and rise_edges[2][1] == 32, (
        f"Rising-only expected 32-cyc periods, got {rise_edges}"
    )

    # Falling-only: 3 pulses of (12 high, 20 low) -> 32-cycle falling-to-falling period
    dut.uio_in.value = 0x00
    await ClockCycles(dut.clk, 2)
    await host.write_csr(CSR_EC_CTRL, 0x31)  # clr | mode=10 (fall) | en=1
    for _ in range(3):
        dut.uio_in.value = 1 << 3
        await ClockCycles(dut.clk, 12)
        dut.uio_in.value = 0
        await ClockCycles(dut.clk, 20)
    await host.write_csr(CSR_EC_CTRL, 0x10)  # disable, keep mode=10
    cnt_f = (await host.read_csr(CSR_EC_STAT)) & 0x3F
    fall_entries = [decode(await host.read_csr(CSR_EC_DATA)) for _ in range(cnt_f)]
    fall_edges = [(lvl, d) for (lvl, d) in fall_entries if d != 0x7F]
    assert len(fall_edges) == 3, f"Falling-only expected 3 edges, got {fall_entries}"
    assert all(lvl == 0 for lvl, _ in fall_edges), f"Falling-only captured non-0 level: {fall_edges}"
    assert fall_edges[1][1] == 32 and fall_edges[2][1] == 32, (
        f"Falling-only expected 32-cyc periods, got {fall_edges}"
    )

    # Mode=11 (disabled/reserved): must capture neither edges nor heartbeats
    await host.write_csr(CSR_EC_CTRL, 0x39)  # clr | mode=11 | en=1
    for _ in range(4):
        dut.uio_in.value = 1 << 3
        await ClockCycles(dut.clk, 5)
        dut.uio_in.value = 0
        await ClockCycles(dut.clk, 5)
    await ClockCycles(dut.clk, 140)
    assert await host.read_csr(CSR_EC_STAT) == 0x80, "mode=11 must not capture anything"

    # ------------------------------------------------------------------
    # 4. Overflow sticky flag (>32 entries), W1C clear via CTRL[6], and clear via CTRL[5]
    # ------------------------------------------------------------------
    dut.uio_in.value = 0x00
    await ClockCycles(dut.clk, 2)
    await host.write_csr(CSR_EC_CTRL, 0x21)  # clr | en=1 | mode=00
    for k in range(36):
        dut.uio_in.value = (1 << 3) if (k % 2 == 0) else 0
        await ClockCycles(dut.clk, 4)
    await host.write_csr(CSR_EC_CTRL, 0x00)  # disable

    stat_ovf = await host.read_csr(CSR_EC_STAT)
    assert stat_ovf == 0x60, f"Expected full(32)+ovf (0x60), got {hex(stat_ovf)}"
    assert (await host.read_csr(CSR_EC_CTRL)) & 0x40, "CTRL[6] must reflect sticky ovf"

    # W1C ovf via CTRL[6] without clearing FIFO contents
    await host.write_csr(CSR_EC_CTRL, 0x40)
    assert await host.read_csr(CSR_EC_STAT) == 0x20, "W1C must clear ovf while keeping 32 entries"
    assert ((await host.read_csr(CSR_EC_CTRL)) & 0x40) == 0, "CTRL[6] must read 0 after W1C"

    # Pop 1 entry, then verify CTRL[5] clears FIFO completely
    _ = await host.read_csr(CSR_EC_DATA)
    assert await host.read_csr(CSR_EC_STAT) == 0x1F
    await host.write_csr(CSR_EC_CTRL, 0x20)
    assert await host.read_csr(CSR_EC_STAT) == 0x80, "CTRL[5] must clear FIFO"

    # Trigger overflow again and verify CTRL[5] also clears ovf_q
    await host.write_csr(CSR_EC_CTRL, 0x21)
    for k in range(36):
        dut.uio_in.value = (1 << 3) if (k % 2 == 0) else 0
        await ClockCycles(dut.clk, 4)
    await host.write_csr(CSR_EC_CTRL, 0x00)
    assert (await host.read_csr(CSR_EC_STAT)) == 0x60
    await host.write_csr(CSR_EC_CTRL, 0x20)
    assert (await host.read_csr(CSR_EC_STAT)) == 0x80, "CTRL[5] must clear ovf_q too"

    # ------------------------------------------------------------------
    # 5. FE-mode (src=1, sm_sel=0): capture fe_edge_det[0] from SM0 FE0
    # ------------------------------------------------------------------
    await host.load_sm_config(0, {
        "clkdiv": 0, "codec_mode": 0, "diff_en": 0,
        "fe_tx_en": 0, "fe_rx_en": 1, "fe_in_pin": 2,  # uio_in[2]
        "fe_period_q8_4": 0x00A0,
    })
    dut.uio_in.value = 0x00
    await ClockCycles(dut.clk, 4)  # prime cw_front_end.rx_primed
    await host.write_csr(CSR_EC_CTRL, 0x23)  # clr | src=1 | sm=0 | mode=00 | en=1
    dut.uio_in.value = 1 << 2
    await ClockCycles(dut.clk, 15)
    dut.uio_in.value = 0x00
    await ClockCycles(dut.clk, 10)
    await host.write_csr(CSR_EC_CTRL, 0x02)  # disable, keep src=1
    assert await host.read_csr(CSR_EC_CTRL) == 0x02, "EDGE_CAP_CTRL src=1 readback mismatch"

    cnt_fe = (await host.read_csr(CSR_EC_STAT)) & 0x3F
    fe_entries = [decode(await host.read_csr(CSR_EC_DATA)) for _ in range(cnt_fe)]
    assert len(fe_entries) >= 2, f"FE-mode expected >=2 entries, got {fe_entries}"
    assert fe_entries[0][0] == 1, f"FE-mode entry 0 expected lvl=1, got {fe_entries}"
    assert fe_entries[1] == (0, 15), f"FE-mode entry 1 expected (lvl=0, delta=15), got {fe_entries}"

    dut._log.info(
        f"PASS: P7 edge-capture FIFO — both/heartbeat={entries[:5]}, "
        f"rise={rise_edges}, fall={fall_edges}, ovf/W1C/clr OK, FE0={fe_entries[:2]}!"
    )


@cocotb.test()
async def test_v3_deep_tx_rx_and_edge_fifos(dut):
    """v3: 16x8b TX/RX FIFOs with exact count CSRs 0x0E..0x11 and 32x8b edge-capture FIFO."""
    host = await reset_and_init(dut)

    CSR_TX0_CNT_EX = 0x0E
    CSR_RX0_CNT_EX = 0x0F
    CSR_TX1_CNT_EX = 0x10
    CSR_RX1_CNT_EX = 0x11
    CSR_EC_CTRL    = 0x0A
    CSR_EC_PIN     = 0x0B
    CSR_EC_DATA    = 0x0C
    CSR_EC_STAT    = 0x0D

    # Program SM0: copy TX0 -> RX0 byte-by-byte
    prog = assemble("""
    loop:
        PULL BLOCK
        MOV ISR, OSR
        PUSH BLOCK
        JMP loop
    """)
    await host.write_imem(0, prog.words)
    await host.load_sm_config(0, {
        "clkdiv": 0, "wrap_bot": 0, "wrap_top": len(prog.words) - 1, "jmp_base": 0,
    })
    await host.ctrl(0x08)

    # 1. Push 16 bytes into TX0 without stalling (SM0 halted)
    payload = [(0x10 + i * 0x09) & 0xFF for i in range(16)]
    await host.push_tx(0, payload)

    assert await host.read_csr(CSR_TX0_CNT_EX) == 16, "CSR 0x0E must report exact count 16"
    assert await host.read_csr(CSR_RX0_CNT_EX) == 0, "CSR 0x0F must report 0 before run"
    assert (await host.read_csr(0x01)) & 0x04, "tx_full[0] must assert at depth 16"
    assert (await host.read_csr(0x07)) == 0x0F, "Legacy CSR 0x07 must saturate TX0 count to 15"

    # Extra push while full must be dropped without corrupting count or order
    await host.push_tx(0, [0xEE])
    assert await host.read_csr(CSR_TX0_CNT_EX) == 16

    # 2. Verify TX1 exact count CSR 0x10 & legacy 0x08 saturation too
    await host.push_tx(1, [0xA0 + i for i in range(16)])
    assert await host.read_csr(CSR_TX1_CNT_EX) == 16, "CSR 0x10 must report exact count 16"
    assert await host.read_csr(CSR_RX1_CNT_EX) == 0
    assert (await host.read_csr(0x08)) == 0x0F, "Legacy CSR 0x08 must saturate TX1 count to 15"

    # 3. Run SM0 to drain all 16 bytes from TX0 -> RX0
    await host.ctrl(0x01)
    await ClockCycles(dut.clk, 160)
    await host.ctrl(0x00)

    assert await host.read_csr(CSR_TX0_CNT_EX) == 0, "TX0 should be empty after draining"
    assert await host.read_csr(CSR_RX0_CNT_EX) == 16, "RX0 should hold all 16 bytes"
    assert (await host.read_csr(0x02)) & 0x01, "rx_full[0] must assert at depth 16"
    assert (await host.read_csr(0x07)) == 0xF0, "Legacy CSR 0x07 must saturate RX0 count to 15"

    got = await host.pull_rx(0, 16)
    assert got == payload, f"16-byte TX0->SM0->RX0 mismatch: got={got}, exp={payload}"
    assert await host.read_csr(CSR_RX0_CNT_EX) == 0

    # 4. Capture 24 edges (>16) and then 30 edges (31-32 w/ heartbeat) into cw_edge_cap with zero overflow
    await host.write_csr(CSR_EC_PIN, 0x04)
    dut.uio_in.value = 0x00
    await ClockCycles(dut.clk, 2)
    await host.write_csr(CSR_EC_CTRL, 0x21)  # clr | en=1 | mode=00 (both)
    for k in range(24):
        dut.uio_in.value = (1 << 4) if (k % 2 == 0) else 0
        await ClockCycles(dut.clk, 5)
    await host.write_csr(CSR_EC_CTRL, 0x00)
    stat_24 = await host.read_csr(CSR_EC_STAT)
    cnt_24 = stat_24 & 0x3F
    assert (stat_24 & 0x80) == 0, "Edge-cap must be non-empty"
    assert (stat_24 & 0x40) == 0, f"Unexpected overflow at 24 edges: {hex(stat_24)}"
    assert cnt_24 >= 24, f"Expected >=24 entries (edges + SPI-window heartbeat), got {cnt_24}"
    entries_24 = [await host.read_csr(CSR_EC_DATA) for _ in range(cnt_24)]
    edges_24 = [e for e in entries_24 if (e & 0x7F) != 0x7F]
    assert len(edges_24) == 24, f"Expected 24 non-heartbeat edges, got {len(edges_24)}: {entries_24}"

    # Clear, capture 31 edges (+1 heartbeat during SPI disable = exact full 32, ovf=0)
    dut.uio_in.value = 0x00
    await ClockCycles(dut.clk, 2)
    await host.write_csr(CSR_EC_CTRL, 0x21)
    for k in range(31):
        dut.uio_in.value = (1 << 4) if (k % 2 == 0) else 0
        await ClockCycles(dut.clk, 5)
    await host.write_csr(CSR_EC_CTRL, 0x00)
    stat_32 = await host.read_csr(CSR_EC_STAT)
    cnt_32 = stat_32 & 0x3F
    assert (stat_32 & 0x40) == 0, f"Unexpected overflow at 31 edges + heartbeat: {hex(stat_32)}"
    assert cnt_32 >= 31, f"Expected 31..32 entries, got {cnt_32}"
    entries = [await host.read_csr(CSR_EC_DATA) for _ in range(cnt_32)]
    assert await host.read_csr(CSR_EC_STAT) == 0x80, f"Edge-cap must be empty after draining {cnt_32}"
    edges_32 = [e for e in entries if (e & 0x7F) != 0x7F]
    assert len(edges_32) == 31, f"Expected 31 non-heartbeat edges, got {len(edges_32)}"
    assert all((e >> 7) == (1 if i % 2 == 0 else 0) for i, e in enumerate(edges_32)), (
        f"Edge-cap level sequence mismatch: {edges_32[:8]}"
    )

    dut._log.info("PASS: v3 16x8b TX/RX FIFOs (0x0E..0x11) + 32x8b edge-capture FIFO verified!")


@cocotb.test()
async def test_v3_h3_auto_idle_and_arb_loss(dut):
    """v3: H3 single-ended RAW/NRZI RX auto-idle timeout + P11 CAN/I2C arb-loss detect."""
    host = await reset_and_init(dut)

    CSR_FE_ARB_LOST = 0x12
    BIT_CYC = 10  # 0x00A0 = 10.0 clk/bit

    def rmw_ui_bit(bit: int, val: int) -> None:
        cur = int(dut.ui_in.value) & 0xFF if dut.ui_in.value.is_resolvable else 0
        if val:
            dut.ui_in.value = cur | (1 << bit)
        else:
            dut.ui_in.value = cur & ~(1 << bit)

    # ------------------------------------------------------------------
    # 1. H3: RAW and NRZI auto-idle recovery after >11 bit times silence
    # ------------------------------------------------------------------
    rx_prog = assemble("""
    loop:
        WAIT 1 FE RX_BYTE
        IN FE_RX, 8
        PUSH BLOCK
        JMP loop
    """)
    target_byte = 0xA6  # LSB-first: 0,1,1,0,0,1,0,1 (leading 0 triggers edge)

    for codec_name, codec_mode in (("RAW", 0), ("NRZI", 1)):
        await host.ctrl(0x00)
        await host.write_imem(0, rx_prog.words)
        await host.load_sm_config(0, {
            "clkdiv": 0, "wrap_bot": 0, "wrap_top": len(rx_prog.words) - 1, "jmp_base": 0,
            "codec_mode": codec_mode, "diff_en": 0,
            "fe_tx_en": 0, "fe_rx_en": 1, "dpll_en": 0,
            "fe_in_pin": 2,  # uio_in[2]
            "fe_period_q8_4": BIT_CYC << 4,
        })
        dut.uio_in.value = 1 << 2  # idle high
        await host.ctrl(0x08)
        await ClockCycles(dut.clk, 6)
        await host.ctrl(0x01)

        if codec_mode == 0:
            # Glitch 1 bit low, then 14 idle high bits (>11 bit timeout without edge)
            dut.uio_in.value = 0x00
            await ClockCycles(dut.clk, BIT_CYC)
            dut.uio_in.value = 1 << 2
            await ClockCycles(dut.clk, 14 * BIT_CYC)
            # Drain any spurious byte emitted during the 14 idle bits before recovery
            await ClockCycles(dut.clk, 10)
            rx_lvl = await host.read_csr(0x0F)
            if rx_lvl > 0:
                await host.pull_rx(0, rx_lvl)
            # Now transmit clean 0xA6 LSB-first with NO fe_rx_en toggle or CLR_ERR
            for i in range(8):
                b = (target_byte >> i) & 1
                dut.uio_in.value = (1 << 2) if b else 0x00
                await ClockCycles(dut.clk, BIT_CYC)
            dut.uio_in.value = 1 << 2
        else:
            # NRZI: idle high, drop low for 14 bits (1 zero + 13 ones -> >11 bit timeout)
            dut.uio_in.value = 0x00
            await ClockCycles(dut.clk, 14 * BIT_CYC)
            await ClockCycles(dut.clk, 10)
            rx_lvl = await host.read_csr(0x0F)
            if rx_lvl > 0:
                await host.pull_rx(0, rx_lvl)
            # Send NRZI-encoded 0xA6 LSB-first starting from current level 0
            lvl = 0
            for i in range(8):
                b = (target_byte >> i) & 1
                if b == 0:
                    lvl ^= 1
                dut.uio_in.value = (1 << 2) if lvl else 0x00
                await ClockCycles(dut.clk, BIT_CYC)

        await ClockCycles(dut.clk, 20)
        rx_lvl = await host.read_csr(0x0F)
        assert rx_lvl >= 1, f"H3 ({codec_name}): expected recovered byte after silence, rx_lvl={rx_lvl}"
        all_rx = await host.pull_rx(0, rx_lvl)
        got = all_rx[0]
        assert got == target_byte, (
            f"H3 ({codec_name}): expected aligned {hex(target_byte)}, got all={[hex(x) for x in all_rx]}"
        )

    # ------------------------------------------------------------------
    # 2. P11: Arb-loss detect (CSR 0x12 & STATUS_SEL=10) + CLR_ERR clear
    # ------------------------------------------------------------------
    arb_prog = assemble("""
    loop:
        WAIT 1 GPIO 8
        IN STATUS, 8
        PUSH BLOCK
        CTRL CLR_ERR
        WAIT 0 GPIO 8
        JMP loop
    """)
    await host.ctrl(0x00)
    await host.write_imem(0, arb_prog.words)
    await host.load_sm_config(0, {
        "clkdiv": 0, "wrap_bot": 0, "wrap_top": len(arb_prog.words) - 1, "jmp_base": 0,
        "codec_mode": 0, "diff_en": 0, "od_en": 1,
        "fe_tx_en": 1, "fe_rx_en": 1, "dpll_en": 0,
        "fe_out_pin": 0, "fe_in_pin": 0,
        "fe_period_q8_4": BIT_CYC << 4,
        "status_sel": 10,  # fe_arb_lost
    })
    rmw_ui_bit(5, 0)
    dut.uio_in.value = 0x01  # idle recessive high
    await host.ctrl(0x08)
    await host.ctrl(0x01)
    await ClockCycles(dut.clk, 10)

    assert await host.read_csr(CSR_FE_ARB_LOST) == 0x00, "arb_lost must start cleared"

    # External dominant node pulls line low while SM0 TX drives recessive 1
    dut.uio_in.value = 0x00
    await ClockCycles(dut.clk, 2 * BIT_CYC)
    assert await host.read_csr(CSR_FE_ARB_LOST) == 0x01, "CSR 0x12[0] must latch arb_lost on tx=1, rx=0"

    # Release dominant wire, trigger SM0 to sample STATUS_SEL=10 and then CLR_ERR
    dut.uio_in.value = 0x01
    rmw_ui_bit(5, 1)
    await ClockCycles(dut.clk, 30)
    rmw_ui_bit(5, 0)
    await ClockCycles(dut.clk, 20)

    assert await host.read_csr(CSR_FE_ARB_LOST) == 0x00, "CTRL CLR_ERR must clear arb_lost"
    got_before_clr = (await host.pull_rx(0, 1))[0]
    assert got_before_clr == 0xFF, f"STATUS_SEL=10 before CLR_ERR expected 0xFF, got {hex(got_before_clr)}"

    # Trigger SM0 again to confirm STATUS_SEL=10 reads 0x00 after CLR_ERR
    rmw_ui_bit(5, 1)
    await ClockCycles(dut.clk, 30)
    rmw_ui_bit(5, 0)
    await ClockCycles(dut.clk, 20)
    got_after_clr = (await host.pull_rx(0, 1))[0]
    assert got_after_clr == 0x00, f"STATUS_SEL=10 after CLR_ERR expected 0x00, got {hex(got_after_clr)}"

    dut._log.info("PASS: v3 H3 auto-idle recovery (RAW/NRZI) + P11 arb-loss detect & CLR_ERR verified!")
