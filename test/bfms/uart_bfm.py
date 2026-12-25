# SPDX-License-Identifier: Apache-2.0
"""Async cocotb 2.x UART TX/RX BFM for ChronoWire verification.

Supports:
- Configurable baud rate and clk_hz (or explicit bit_period_ns).
- Configurable data bits (default 8), parity (None/"even"/"odd"/"mark"/"space"),
  stop bits (1, 1.5, 2), and bit order (LSB-first default).
- Start-bit jitter injection (deterministic or random range).
- Parity & framing error injection (TX) and detection (RX).
- Safe pin binding for either standalone 1-bit handles or (bus_handle, bit_index) pairs.
"""

from __future__ import annotations

import random
from collections.abc import Sequence
from dataclasses import dataclass
from typing import Any

import cocotb
from cocotb.triggers import FallingEdge, SimTimeoutError, Timer, ValueChange, with_timeout


PinSpec = Any  # cocotb Handle or tuple[Handle, int]


class UartFrameError(AssertionError):
    """Raised when strict UART RX detects a parity or framing error."""


@dataclass(frozen=True)
class UartFrame:
    """Captured UART frame with error diagnostics."""

    data: int
    parity_rx: int | None
    parity_ok: bool
    stop_bits_rx: tuple[int, ...]
    framing_ok: bool
    start_time_ns: float

    @property
    def ok(self) -> bool:
        return self.parity_ok and self.framing_ok


def _safe_read_int(sig, default: int = 1) -> int:
    val = sig.value
    if val.is_resolvable:
        return val.to_unsigned()
    raw = str(val)
    out = 0
    for ch in raw:
        out = (out << 1) | (1 if ch == "1" else (default & 1))
    return out


def _read_pin(pin: PinSpec, default: int = 1) -> int:
    if isinstance(pin, tuple):
        sig, bit = pin
        return (_safe_read_int(sig, default=default) >> bit) & 1
    return _safe_read_int(pin, default=default) & 1


def _write_pin(pin: PinSpec, level: int) -> None:
    lvl = level & 1
    if isinstance(pin, tuple):
        sig, bit = pin
        cur = _safe_read_int(sig, default=0)
        if lvl:
            sig.value = cur | (1 << bit)
        else:
            sig.value = cur & ~(1 << bit)
    else:
        pin.value = lvl


def _compute_parity(data: int, data_bits: int, parity: str) -> int:
    ones = (data & ((1 << data_bits) - 1)).bit_count()
    if parity == "even":
        return ones & 1
    if parity == "odd":
        return (ones & 1) ^ 1
    if parity == "mark":
        return 1
    if parity == "space":
        return 0
    raise ValueError(f"Unsupported parity mode: {parity!r}")


class UartBFM:
    """Async UART TX/RX BFM supporting 8N1 plus parity, stop bits, and jitter."""

    def __init__(
        self,
        tx_pin: PinSpec | None = None,
        rx_pin: PinSpec | None = None,
        baud: float = 115_200,
        clk_hz: float = 60_000_000,
        bit_period_ns: float | None = None,
        data_bits: int = 8,
        parity: str | None = None,
        stop_bits: float = 1.0,
        msb_first: bool = False,
        idle_level: int = 1,
        start_jitter_ns: float = 0.0,
        jitter_range_ns: float = 0.0,
        rng_seed: int | None = None,
    ) -> None:
        if parity not in (None, "even", "odd", "mark", "space"):
            raise ValueError(f"Unsupported parity mode: {parity!r}")
        if stop_bits not in (1, 1.0, 1.5, 2, 2.0):
            raise ValueError(f"Unsupported stop_bits: {stop_bits!r}")
        if not (1 <= data_bits <= 16):
            raise ValueError(f"data_bits must be 1..16, got {data_bits}")

        self.tx_pin = tx_pin
        self.rx_pin = rx_pin
        self.baud = float(baud)
        self.clk_hz = float(clk_hz)
        self.bit_period_ns = (
            float(bit_period_ns) if bit_period_ns is not None else (1e9 / self.baud)
        )
        self.data_bits = data_bits
        self.parity = parity
        self.stop_bits = float(stop_bits)
        self.msb_first = msb_first
        self.idle_level = idle_level & 1
        self.start_jitter_ns = float(start_jitter_ns)
        self.jitter_range_ns = float(jitter_range_ns)
        self._rng = random.Random(rng_seed)
        self._rx_queue: list[UartFrame] = []
        self._monitor_task = None

    @property
    def clk_cycles_per_bit(self) -> float:
        """Nominal number of DUT clk cycles per UART bit."""
        return self.bit_period_ns * 1e-9 * self.clk_hz

    async def init(self) -> None:
        """Drive TX line to idle state."""
        if self.tx_pin is not None:
            _write_pin(self.tx_pin, self.idle_level)
        await Timer(self.bit_period_ns, unit="ns")

    async def _wait_for_start_edge(self) -> None:
        assert self.rx_pin is not None
        start_level = self.idle_level ^ 1
        if isinstance(self.rx_pin, tuple):
            sig, _bit = self.rx_pin
            prev = _read_pin(self.rx_pin, default=self.idle_level)
            while True:
                await ValueChange(sig)
                cur = _read_pin(self.rx_pin, default=self.idle_level)
                if prev == self.idle_level and cur == start_level:
                    return
                prev = cur
        else:
            if _read_pin(self.rx_pin, default=self.idle_level) == start_level:
                # Wait until line returns idle before hunting next start edge
                await ValueChange(self.rx_pin)
            if self.idle_level == 1:
                await FallingEdge(self.rx_pin)
            else:
                while _read_pin(self.rx_pin, default=self.idle_level) != start_level:
                    await ValueChange(self.rx_pin)

    # ------------------------------------------------------------------
    # TX path (BFM -> DUT)
    # ------------------------------------------------------------------

    async def send_byte(
        self,
        data: int,
        *,
        start_jitter_ns: float | None = None,
        inject_parity_error: bool = False,
        inject_framing_error: bool = False,
        stop_wait_bits: float | None = None,
    ) -> None:
        """Transmit one UART frame on ``tx_pin``."""
        if self.tx_pin is None:
            raise RuntimeError("tx_pin is not configured")

        start_level = self.idle_level ^ 1
        jitter = self.start_jitter_ns if start_jitter_ns is None else float(start_jitter_ns)
        if self.jitter_range_ns > 0.0 and start_jitter_ns is None:
            jitter += self._rng.uniform(-self.jitter_range_ns, self.jitter_range_ns)

        start_dur = self.bit_period_ns + jitter
        if start_dur <= 0.0:
            raise ValueError(f"Effective start bit duration must be > 0, got {start_dur} ns")

        # Start bit
        _write_pin(self.tx_pin, start_level)
        await Timer(start_dur, unit="ns")

        # Data bits
        mask = (1 << self.data_bits) - 1
        masked = data & mask
        bit_order = (
            range(self.data_bits - 1, -1, -1)
            if self.msb_first
            else range(self.data_bits)
        )
        for idx in bit_order:
            _write_pin(self.tx_pin, (masked >> idx) & 1)
            await Timer(self.bit_period_ns, unit="ns")

        # Optional parity bit
        if self.parity is not None:
            pbit = _compute_parity(masked, self.data_bits, self.parity)
            if inject_parity_error:
                pbit ^= 1
            _write_pin(self.tx_pin, pbit)
            await Timer(self.bit_period_ns, unit="ns")

        # Stop bit(s)
        stop_level = (self.idle_level ^ 1) if inject_framing_error else self.idle_level
        stop_dur = self.bit_period_ns * (
            self.stop_bits if stop_wait_bits is None else float(stop_wait_bits)
        )
        _write_pin(self.tx_pin, stop_level)
        await Timer(stop_dur, unit="ns")
        if inject_framing_error:
            _write_pin(self.tx_pin, self.idle_level)

    async def send_bytes(
        self,
        data: Sequence[int] | bytes,
        *,
        inter_frame_bits: float = 0.0,
    ) -> None:
        """Transmit a sequence of UART frames back-to-back."""
        for idx, byte in enumerate(data):
            await self.send_byte(int(byte))
            if inter_frame_bits > 0.0 and idx + 1 < len(data):
                await Timer(self.bit_period_ns * inter_frame_bits, unit="ns")

    # ------------------------------------------------------------------
    # RX path (DUT -> BFM)
    # ------------------------------------------------------------------

    async def _recv_one_no_timeout(self, strict: bool = True) -> UartFrame:
        start_level = self.idle_level ^ 1
        while True:
            await self._wait_for_start_edge()
            t_start = cocotb.utils.get_sim_time(unit="ns")
            # Sample mid-start-bit for glitch rejection
            await Timer(self.bit_period_ns * 0.5, unit="ns")
            if _read_pin(self.rx_pin, default=self.idle_level) == start_level:
                break

        # Sample data bits at bit centers
        data = 0
        bit_order = (
            range(self.data_bits - 1, -1, -1)
            if self.msb_first
            else range(self.data_bits)
        )
        for idx in bit_order:
            await Timer(self.bit_period_ns, unit="ns")
            bit = _read_pin(self.rx_pin, default=self.idle_level)
            data |= bit << idx

        # Optional parity bit
        parity_rx: int | None = None
        parity_ok = True
        if self.parity is not None:
            await Timer(self.bit_period_ns, unit="ns")
            parity_rx = _read_pin(self.rx_pin, default=self.idle_level)
            expected_p = _compute_parity(data, self.data_bits, self.parity)
            parity_ok = parity_rx == expected_p

        # Stop bit check(s)
        num_stop_checks = 2 if self.stop_bits >= 1.5 else 1
        stop_samples: list[int] = []
        for s_idx in range(num_stop_checks):
            wait_bits = 1.0 if s_idx == 0 else (0.5 if self.stop_bits == 1.5 else 1.0)
            await Timer(self.bit_period_ns * wait_bits, unit="ns")
            stop_samples.append(_read_pin(self.rx_pin, default=0))
        framing_ok = all(b == self.idle_level for b in stop_samples)

        frame = UartFrame(
            data=data,
            parity_rx=parity_rx,
            parity_ok=parity_ok,
            stop_bits_rx=tuple(stop_samples),
            framing_ok=framing_ok,
            start_time_ns=float(t_start),
        )
        if strict and not frame.ok:
            raise UartFrameError(
                f"UART frame error at {t_start} ns: data=0x{data:02X} "
                f"parity_ok={parity_ok} framing_ok={framing_ok} stop={stop_samples}"
            )
        return frame

    async def recv_frame(
        self,
        timeout_ns: float | None = None,
        strict: bool = True,
    ) -> UartFrame:
        """Receive one UART frame, returning a :class:`UartFrame`."""
        if self.rx_pin is None:
            raise RuntimeError("rx_pin is not configured")
        coro = self._recv_one_no_timeout(strict=strict)
        if timeout_ns is None:
            return await coro
        try:
            return await with_timeout(coro, timeout_ns, "ns")
        except SimTimeoutError as exc:
            raise TimeoutError(f"UART RX timed out after {timeout_ns} ns") from exc

    async def recv_byte(
        self,
        timeout_ns: float | None = None,
        strict: bool = True,
    ) -> int:
        """Receive one UART frame and return its integer payload."""
        frame = await self.recv_frame(timeout_ns=timeout_ns, strict=strict)
        return frame.data

    async def recv_bytes(
        self,
        count: int,
        timeout_ns: float | None = None,
        strict: bool = True,
    ) -> list[int]:
        """Receive ``count`` UART bytes."""
        out: list[int] = []
        for _ in range(count):
            out.append(await self.recv_byte(timeout_ns=timeout_ns, strict=strict))
        return out

    def start_monitor(self, strict: bool = False) -> None:
        """Start background RX capture into ``self.rx_queue``."""
        if self._monitor_task is not None:
            return

        async def _loop() -> None:
            while True:
                frame = await self.recv_frame(timeout_ns=None, strict=strict)
                self._rx_queue.append(frame)

        self._monitor_task = cocotb.start_soon(_loop())

    def stop_monitor(self) -> None:
        if self._monitor_task is not None:
            self._monitor_task.cancel()
            self._monitor_task = None

    @property
    def rx_queue(self) -> list[UartFrame]:
        return self._rx_queue
