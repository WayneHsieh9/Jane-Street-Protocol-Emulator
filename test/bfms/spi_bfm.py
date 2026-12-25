# SPDX-License-Identifier: Apache-2.0
"""Async cocotb 2.x SPI Controller & Target BFMs (Modes 0-3) with pad delay model.

Pin parameters accept either standalone 1-bit cocotb handles or ``(bus_handle, bit_index)``
tuples so multiple signals sharing ``ui_in`` / ``uio_in`` / ``uio_out`` are driven safely
via read-modify-write.
"""

from __future__ import annotations

from collections.abc import Callable, Sequence
from typing import Any

import cocotb
from cocotb.triggers import SimTimeoutError, Timer, ValueChange, with_timeout


PinSpec = Any  # cocotb Handle or tuple[Handle, int]


def _safe_read_int(sig, default: int = 0) -> int:
    val = sig.value
    if val.is_resolvable:
        return val.to_unsigned()
    raw = str(val)
    out = 0
    for ch in raw:
        out = (out << 1) | (1 if ch == "1" else (default & 1))
    return out


def _read_pin(pin: PinSpec, default: int = 0) -> int:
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


async def _wait_pin_level(pin: PinSpec, target_level: int) -> None:
    target = target_level & 1
    sig = pin[0] if isinstance(pin, tuple) else pin
    while _read_pin(pin, default=target ^ 1) != target:
        await ValueChange(sig)


async def _wait_pin_edge(pin: PinSpec, rising: bool) -> None:
    sig = pin[0] if isinstance(pin, tuple) else pin
    want_prev = 0 if rising else 1
    want_cur = 1 if rising else 0
    prev = _read_pin(pin, default=want_prev)
    while True:
        await ValueChange(sig)
        cur = _read_pin(pin, default=want_cur)
        if prev == want_prev and cur == want_cur:
            return
        prev = cur


def _mode_to_cpol_cpha(mode: int) -> tuple[int, int]:
    if mode not in (0, 1, 2, 3):
        raise ValueError(f"SPI mode must be 0..3, got {mode}")
    return ((mode >> 1) & 1, mode & 1)


class SpiControllerBFM:
    """Async SPI controller supporting modes 0-3 and optional pad round-trip delay."""

    def __init__(
        self,
        sck_pin: PinSpec,
        mosi_pin: PinSpec,
        miso_pin: PinSpec,
        cs_pin: PinSpec | None = None,
        *,
        mode: int = 0,
        sck_period_ns: float = 100.0,
        bits_per_word: int = 8,
        msb_first: bool = True,
        cs_active_low: bool = True,
        cs_setup_ns: float | None = None,
        cs_hold_ns: float | None = None,
        pad_delay_ns: float = 0.0,
    ) -> None:
        self.cpol, self.cpha = _mode_to_cpol_cpha(mode)
        self.mode = mode
        self.sck_pin = sck_pin
        self.mosi_pin = mosi_pin
        self.miso_pin = miso_pin
        self.cs_pin = cs_pin
        self.sck_period_ns = float(sck_period_ns)
        self.bits_per_word = bits_per_word
        self.msb_first = msb_first
        self.cs_active_low = cs_active_low
        self.cs_setup_ns = (self.sck_period_ns * 0.5) if cs_setup_ns is None else float(cs_setup_ns)
        self.cs_hold_ns = (self.sck_period_ns * 0.5) if cs_hold_ns is None else float(cs_hold_ns)
        self.pad_delay_ns = float(pad_delay_ns)

    @property
    def _cs_assert(self) -> int:
        return 0 if self.cs_active_low else 1

    @property
    def _cs_deassert(self) -> int:
        return 1 if self.cs_active_low else 0

    async def init(self) -> None:
        """Park SCK at CPOL, MOSI low, and CS deasserted."""
        _write_pin(self.sck_pin, self.cpol)
        _write_pin(self.mosi_pin, 0)
        if self.cs_pin is not None:
            _write_pin(self.cs_pin, self._cs_deassert)
        await Timer(self.sck_period_ns * 0.5, unit="ns")

    async def transfer(
        self,
        tx_words: Sequence[int],
        *,
        bits_per_word: int | None = None,
        hold_cs: bool = False,
        inter_word_ns: float = 0.0,
    ) -> list[int]:
        """Execute a full-duplex SPI transfer across all ``tx_words``.

        When ``pad_delay_ns > 0``, MISO sampling is scheduled ``pad_delay_ns`` after
        each SPI sample edge without distorting SCK timing. This faithfully models
        round-trip I/O pad and board trace delay.
        """
        width = self.bits_per_word if bits_per_word is None else bits_per_word
        half = self.sck_period_ns * 0.5
        bit_indices = range(width - 1, -1, -1) if self.msb_first else range(width)

        sampled_bits: list[list[int]] = [[0] * width for _ in tx_words]
        pending_tasks = []

        def schedule_sample(w_idx: int, pos: int) -> None:
            if self.pad_delay_ns <= 0.0:
                sampled_bits[w_idx][pos] = _read_pin(self.miso_pin, default=0)
            else:
                async def _delayed() -> None:
                    await Timer(self.pad_delay_ns, unit="ns")
                    sampled_bits[w_idx][pos] = _read_pin(self.miso_pin, default=0)

                pending_tasks.append(cocotb.start_soon(_delayed()))

        _write_pin(self.sck_pin, self.cpol)
        if self.cs_pin is not None:
            _write_pin(self.cs_pin, self._cs_assert)
            if self.cs_setup_ns > 0.0:
                await Timer(self.cs_setup_ns, unit="ns")

        for w_idx, word in enumerate(tx_words):
            w_mask = (1 << width) - 1
            w = int(word) & w_mask

            for pos, bit_idx in enumerate(bit_indices):
                tx_bit = (w >> bit_idx) & 1

                if self.cpha == 0:
                    # Setup MOSI before leading edge; sample MISO on leading edge.
                    _write_pin(self.mosi_pin, tx_bit)
                    await Timer(half, unit="ns")
                    _write_pin(self.sck_pin, self.cpol ^ 1)
                    schedule_sample(w_idx, pos)
                    await Timer(half, unit="ns")
                    _write_pin(self.sck_pin, self.cpol)
                else:
                    # CPHA=1: drive MOSI on leading edge; sample MISO on trailing edge.
                    _write_pin(self.sck_pin, self.cpol ^ 1)
                    _write_pin(self.mosi_pin, tx_bit)
                    await Timer(half, unit="ns")
                    _write_pin(self.sck_pin, self.cpol)
                    schedule_sample(w_idx, pos)
                    await Timer(half, unit="ns")

            if inter_word_ns > 0.0 and w_idx + 1 < len(tx_words):
                await Timer(inter_word_ns, unit="ns")

        # Wait for any in-flight pad-delayed MISO samples before deasserting CS
        for task in pending_tasks:
            await task

        if not hold_cs and self.cs_pin is not None:
            if self.cs_hold_ns > 0.0:
                await Timer(self.cs_hold_ns, unit="ns")
            _write_pin(self.cs_pin, self._cs_deassert)
            _write_pin(self.mosi_pin, 0)

        rx_words: list[int] = []
        for bits in sampled_bits:
            val = 0
            for pos, bit_idx in enumerate(bit_indices):
                val |= (bits[pos] & 1) << bit_idx
            rx_words.append(val)
        return rx_words


class SpiTargetBFM:
    """Async SPI target supporting modes 0-3 and optional MISO pad delay model."""

    def __init__(
        self,
        sck_pin: PinSpec,
        mosi_pin: PinSpec,
        miso_pin: PinSpec,
        cs_pin: PinSpec | None = None,
        *,
        mode: int = 0,
        bits_per_word: int = 8,
        msb_first: bool = True,
        cs_active_low: bool = True,
        pad_delay_ns: float = 0.0,
    ) -> None:
        self.cpol, self.cpha = _mode_to_cpol_cpha(mode)
        self.mode = mode
        self.sck_pin = sck_pin
        self.mosi_pin = mosi_pin
        self.miso_pin = miso_pin
        self.cs_pin = cs_pin
        self.bits_per_word = bits_per_word
        self.msb_first = msb_first
        self.cs_active_low = cs_active_low
        self.pad_delay_ns = float(pad_delay_ns)
        self._server_task = None
        self.rx_transactions: list[list[int]] = []

    @property
    def _cs_assert(self) -> int:
        return 0 if self.cs_active_low else 1

    def _drive_miso_delayed(self, bit: int) -> None:
        if self.pad_delay_ns <= 0.0:
            _write_pin(self.miso_pin, bit)
        else:
            async def _delayed() -> None:
                await Timer(self.pad_delay_ns, unit="ns")
                _write_pin(self.miso_pin, bit)

            cocotb.start_soon(_delayed())

    async def _serve_frame(self, tx_words: Sequence[int]) -> list[int]:
        width = self.bits_per_word
        bit_indices = list(range(width - 1, -1, -1) if self.msb_first else range(width))
        sample_rising = (self.cpol == self.cpha)
        shift_rising = not sample_rising

        if self.cs_pin is not None:
            await _wait_pin_level(self.cs_pin, self._cs_assert)

        rx_words: list[int] = []
        w_idx = 0

        def next_tx_word() -> int:
            if w_idx < len(tx_words):
                return int(tx_words[w_idx]) & ((1 << width) - 1)
            return 0

        tx_word = next_tx_word()

        # In CPHA=0, MSB/first bit must be present as soon as CS asserts.
        if self.cpha == 0:
            self._drive_miso_delayed((tx_word >> bit_indices[0]) & 1)

        sck_sig = self.sck_pin[0] if isinstance(self.sck_pin, tuple) else self.sck_pin
        cs_sig = (
            (self.cs_pin[0] if isinstance(self.cs_pin, tuple) else self.cs_pin)
            if self.cs_pin is not None
            else None
        )

        prev_sck = _read_pin(self.sck_pin, default=self.cpol)
        bit_pos = 0
        rx_word = 0
        have_bits = False

        while True:
            triggers = [ValueChange(sck_sig)]
            if cs_sig is not None:
                triggers.append(ValueChange(cs_sig))
            await cocotb.triggers.First(*triggers)

            if self.cs_pin is not None and _read_pin(self.cs_pin, default=self._cs_assert) != self._cs_assert:
                if have_bits and bit_pos == width:
                    rx_words.append(rx_word)
                break

            cur_sck = _read_pin(self.sck_pin, default=prev_sck)
            if cur_sck == prev_sck:
                continue
            is_rising = (prev_sck == 0 and cur_sck == 1)
            prev_sck = cur_sck

            if is_rising == shift_rising:
                if self.cpha == 1:
                    # CPHA=1 drives current bit on the leading (shift) edge.
                    self._drive_miso_delayed((tx_word >> bit_indices[bit_pos]) & 1)
                else:
                    # CPHA=0 advances to next bit on the trailing (shift) edge.
                    if bit_pos < width:
                        self._drive_miso_delayed((tx_word >> bit_indices[bit_pos]) & 1)
            elif is_rising == sample_rising:
                have_bits = True
                bit = _read_pin(self.mosi_pin, default=0)
                rx_word |= bit << bit_indices[bit_pos]
                bit_pos += 1
                if bit_pos == width:
                    rx_words.append(rx_word)
                    rx_word = 0
                    bit_pos = 0
                    w_idx += 1
                    tx_word = next_tx_word()

        self.rx_transactions.append(rx_words)
        return rx_words

    async def serve_once(
        self,
        tx_words: Sequence[int],
        *,
        timeout_ns: float | None = None,
    ) -> list[int]:
        """Serve one CS-framed SPI transaction and return received words."""
        coro = self._serve_frame(tx_words)
        if timeout_ns is None:
            return await coro
        try:
            return await with_timeout(coro, timeout_ns, "ns")
        except SimTimeoutError as exc:
            raise TimeoutError(f"SPI target timed out after {timeout_ns} ns") from exc

    def start_server(
        self,
        tx_provider: Sequence[int] | Callable[[int], Sequence[int]],
    ) -> None:
        """Continuously serve SPI transactions in the background."""
        if self._server_task is not None:
            return

        async def _loop() -> None:
            txn_idx = 0
            while True:
                words = tx_provider(txn_idx) if callable(tx_provider) else tx_provider
                await self._serve_frame(words)
                txn_idx += 1

        self._server_task = cocotb.start_soon(_loop())

    def stop(self) -> None:
        if self._server_task is not None:
            self._server_task.cancel()
            self._server_task = None
