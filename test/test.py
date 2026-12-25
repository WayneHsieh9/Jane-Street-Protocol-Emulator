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
