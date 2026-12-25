# SPDX-License-Identifier: Apache-2.0
"""Async cocotb 2.x Open-Drain I2C Target BFM with Clock Stretching.

Connects directly to Tiny Tapeout open-drain bidirectional pads:
- Reads ``uio_out`` and ``uio_oe`` (active-high output enable).
- Drives ``uio_in`` via read-modify-write preserving all non-I2C bits.
- Models wired-AND pull-up bus semantics:
    line = 0 if (dut_oe == 1 and dut_out == 0) or (target_pull_low) else 1
- Detects START, repeated START (Sr), and STOP conditions.
- Supports configurable ACK/NACK injection, register memory auto-increment,
  and configurable SCL clock stretching.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass, field

import cocotb
from cocotb.triggers import First, Timer, ValueChange


def _safe_read_int(sig, default: int = 0) -> int:
    val = sig.value
    if val.is_resolvable:
        return val.to_unsigned()
    raw = str(val)
    out = 0
    for ch in raw:
        out = (out << 1) | (1 if ch == "1" else (default & 1))
    return out


@dataclass
class I2cSegment:
    """One START/Sr-delimited I2C address + data phase."""

    addr: int
    is_read: bool
    acked_addr: bool
    is_repeated_start: bool = False
    data: list[int] = field(default_factory=list)
    acks: list[bool] = field(default_factory=list)


@dataclass
class I2cTransaction:
    """Complete I2C transaction from START to STOP (may hold multiple Sr segments)."""

    segments: list[I2cSegment] = field(default_factory=list)


class I2cTargetBFM:
    """Open-drain I2C target model with repeated START and clock stretching."""

    def __init__(
        self,
        dut,
        *,
        addr: int = 0x50,
        scl_bit: int = 0,
        sda_bit: int = 1,
        accept_all_addrs: bool = False,
        mem: dict[int, int] | None = None,
        nack_addr: bool = False,
        nack_byte_indices: set[int] | None = None,
        stretch_ns: float = 0.0,
        stretch_on_addr: bool = False,
        stretch_on_write: bool = False,
        stretch_on_read: bool = False,
        stretch_fn: Callable[[str, int, int], float] | None = None,
        on_write_byte: Callable[[int, int, int], bool] | None = None,
        on_read_byte: Callable[[int, int], int] | None = None,
        check_open_drain: bool = True,
    ) -> None:
        self.dut = dut
        self.addr = addr & 0x7F
        self.scl_bit = scl_bit
        self.sda_bit = sda_bit
        self.accept_all_addrs = accept_all_addrs
        self.mem: dict[int, int] = dict(mem) if mem is not None else {}
        self.reg_ptr: int = 0

        self.nack_addr = nack_addr
        self.nack_byte_indices: set[int] = set(nack_byte_indices) if nack_byte_indices else set()

        self.stretch_ns = float(stretch_ns)
        self.stretch_on_addr = stretch_on_addr
        self.stretch_on_write = stretch_on_write
        self.stretch_on_read = stretch_on_read
        self.stretch_fn = stretch_fn

        self.on_write_byte = on_write_byte
        self.on_read_byte = on_read_byte
        self.check_open_drain = check_open_drain

        # Target open-drain pull-down drivers (True pulls line LOW; False releases Hi-Z)
        self._tgt_scl_low = False
        self._tgt_sda_low = False

        # Observability counters and history
        self.transactions: list[I2cTransaction] = []
        self.stretch_events: int = 0
        self.repeated_starts: int = 0
        self.od_violations: int = 0

        self._mirror_task = None
        self._proto_task = None

    # ------------------------------------------------------------------
    # Open-drain physical bus model (wired-AND with pull-ups)
    # ------------------------------------------------------------------

    def _dut_pulls_low(self, bit: int) -> bool:
        oe = (_safe_read_int(self.dut.uio_oe, default=0) >> bit) & 1
        out = (_safe_read_int(self.dut.uio_out, default=0) >> bit) & 1
        if self.check_open_drain and oe == 1 and out == 1:
            self.od_violations += 1
        return oe == 1 and out == 0

    def _bus_level(self, bit: int, tgt_low: bool) -> int:
        return 0 if (tgt_low or self._dut_pulls_low(bit)) else 1

    def _sync_bus_to_uio_in(self) -> tuple[int, int]:
        scl = self._bus_level(self.scl_bit, self._tgt_scl_low)
        sda = self._bus_level(self.sda_bit, self._tgt_sda_low)
        cur = _safe_read_int(self.dut.uio_in, default=0)
        mask = (1 << self.scl_bit) | (1 << self.sda_bit)
        nxt = (cur & ~mask) | (scl << self.scl_bit) | (sda << self.sda_bit)
        if nxt != cur:
            self.dut.uio_in.value = nxt
        return (scl, sda)

    def _set_target_drive(self, *, scl_low: bool | None = None, sda_low: bool | None = None) -> None:
        if scl_low is not None:
            self._tgt_scl_low = bool(scl_low)
        if sda_low is not None:
            self._tgt_sda_low = bool(sda_low)
        self._sync_bus_to_uio_in()

    async def _bus_mirror_loop(self) -> None:
        """Continuously mirror wired-AND bus levels into ``dut.uio_in``."""
        self._sync_bus_to_uio_in()
        while True:
            await First(ValueChange(self.dut.uio_out), ValueChange(self.dut.uio_oe))
            self._sync_bus_to_uio_in()

    # ------------------------------------------------------------------
    # Start / Stop control
    # ------------------------------------------------------------------

    def start(self) -> None:
        """Start the open-drain bus mirror and I2C protocol target tasks."""
        if self._mirror_task is None:
            self._mirror_task = cocotb.start_soon(self._bus_mirror_loop())
        if self._proto_task is None:
            self._proto_task = cocotb.start_soon(self._protocol_loop())

    def stop(self) -> None:
        """Stop target tasks and release SCL/SDA open-drain drivers."""
        if self._proto_task is not None:
            self._proto_task.cancel()
            self._proto_task = None
        if self._mirror_task is not None:
            self._mirror_task.cancel()
            self._mirror_task = None
        self._set_target_drive(scl_low=False, sda_low=False)

    # ------------------------------------------------------------------
    # Low-level bus event helpers
    # ------------------------------------------------------------------

    async def _wait_bus_change(self) -> tuple[int, int]:
        await First(ValueChange(self.dut.uio_out), ValueChange(self.dut.uio_oe))
        return self._sync_bus_to_uio_in()

    def _get_stretch_time(self, event: str, addr: int, byte_idx: int) -> float:
        if self.stretch_fn is not None:
            return float(self.stretch_fn(event, addr, byte_idx))
        if self.stretch_ns <= 0.0:
            return 0.0
        if event == "addr" and self.stretch_on_addr:
            return self.stretch_ns
        if event == "write" and self.stretch_on_write:
            return self.stretch_ns
        if event == "read" and self.stretch_on_read:
            return self.stretch_ns
        return 0.0

    async def _maybe_stretch(self, event: str, addr: int, byte_idx: int) -> None:
        dur = self._get_stretch_time(event, addr, byte_idx)
        if dur <= 0.0:
            return
        self.stretch_events += 1
        self._set_target_drive(scl_low=True)
        await Timer(dur, unit="ns")
        self._set_target_drive(scl_low=False)

    async def _wait_start(self) -> None:
        """Wait for START condition: SDA falling while SCL is high."""
        prev_scl, prev_sda = self._sync_bus_to_uio_in()
        while True:
            scl, sda = await self._wait_bus_change()
            if prev_scl == 1 and scl == 1 and prev_sda == 1 and sda == 0:
                return
            prev_scl, prev_sda = scl, sda

    async def _wait_scl_fall(self) -> str:
        """Wait for SCL falling edge (returns ``'fall'`` or ``'stop'``/``'sr'``)."""
        prev_scl, prev_sda = self._sync_bus_to_uio_in()
        while True:
            scl, sda = await self._wait_bus_change()
            if prev_scl == 1 and scl == 1 and prev_sda == 1 and sda == 0:
                return "sr"
            if prev_scl == 1 and scl == 1 and prev_sda == 0 and sda == 1:
                return "stop"
            if prev_scl == 1 and scl == 0:
                return "fall"
            prev_scl, prev_sda = scl, sda

    async def _recv_byte(self) -> tuple[str, int]:
        """Receive 8 bits MSB-first on SCL rising edges; detect Sr / STOP."""
        prev_scl, prev_sda = self._sync_bus_to_uio_in()
        data = 0
        bits = 0
        while bits < 8:
            scl, sda = await self._wait_bus_change()
            if prev_scl == 1 and scl == 1 and prev_sda == 1 and sda == 0:
                return ("sr", 0)
            if prev_scl == 1 and scl == 1 and prev_sda == 0 and sda == 1:
                return ("stop", 0)
            if prev_scl == 0 and scl == 1:
                data = (data << 1) | sda
                bits += 1
            prev_scl, prev_sda = scl, sda
        return ("byte", data)

    async def _send_ack_bit(self, ack: bool, event: str, addr: int, byte_idx: int) -> str:
        """Wait for SCL low, optionally stretch, drive ACK(0)/NACK(1), hold through SCL pulse."""
        ev = await self._wait_scl_fall()
        if ev != "fall":
            return ev
        # Drive ACK/NACK immediately while SCL is low; optionally hold SCL low (stretch)
        self._set_target_drive(sda_low=ack)
        await self._maybe_stretch(event, addr, byte_idx)

        # Wait for controller to sample ACK on SCL rise, then finish clock pulse on SCL fall.
        # If controller already released SCL during our stretch, SCL is already high here.
        prev_scl, prev_sda = self._sync_bus_to_uio_in()
        saw_rise = prev_scl == 1
        while True:
            scl, sda = await self._wait_bus_change()
            if not saw_rise and prev_scl == 0 and scl == 1:
                saw_rise = True
            elif saw_rise and prev_scl == 1 and scl == 0:
                self._set_target_drive(sda_low=False)
                return "ok"
            prev_scl, prev_sda = scl, sda

    async def _send_read_byte(self, byte_val: int, addr: int, byte_idx: int) -> str:
        """Shift 8 bits MSB-first onto SDA while SCL is low; release on 9th clock for ACK/NACK."""
        val = byte_val & 0xFF
        for bit_idx in range(7, -1, -1):
            bit = (val >> bit_idx) & 1
            self._set_target_drive(sda_low=(bit == 0))
            if bit_idx == 7:
                await self._maybe_stretch("read", addr, byte_idx)

            # Wait for SCL rise then SCL fall (if controller already released SCL during
            # stretch, SCL may already be high when we begin polling).
            prev_scl, _prev_sda = self._sync_bus_to_uio_in()
            saw_rise = prev_scl == 1
            while True:
                scl, _sda = await self._wait_bus_change()
                if not saw_rise and prev_scl == 0 and scl == 1:
                    saw_rise = True
                elif saw_rise and prev_scl == 1 and scl == 0:
                    break
                prev_scl = scl

        # Release SDA so controller can send ACK(0) or NACK(1)
        self._set_target_drive(sda_low=False)
        prev_scl, prev_sda = self._sync_bus_to_uio_in()
        while True:
            scl, sda = await self._wait_bus_change()
            if prev_scl == 0 and scl == 1:
                return "ack" if sda == 0 else "nack"
            prev_scl, prev_sda = scl, sda

    async def _wait_stop_or_sr(self) -> str:
        prev_scl, prev_sda = self._sync_bus_to_uio_in()
        while True:
            scl, sda = await self._wait_bus_change()
            if prev_scl == 1 and scl == 1 and prev_sda == 1 and sda == 0:
                return "sr"
            if prev_scl == 1 and scl == 1 and prev_sda == 0 and sda == 1:
                return "stop"
            prev_scl, prev_sda = scl, sda

    # ------------------------------------------------------------------
    # Main I2C target state machine
    # ------------------------------------------------------------------

    async def _protocol_loop(self) -> None:
        while True:
            await self._wait_start()
            txn = I2cTransaction()
            is_sr = False

            while True:
                ev, addr_byte = await self._recv_byte()
                if ev == "stop":
                    break
                if ev == "sr":
                    self.repeated_starts += 1
                    is_sr = True
                    continue

                addr7 = (addr_byte >> 1) & 0x7F
                is_read = bool(addr_byte & 1)
                addr_match = self.accept_all_addrs or (addr7 == self.addr)
                ack_addr = addr_match and not self.nack_addr

                seg = I2cSegment(
                    addr=addr7,
                    is_read=is_read,
                    acked_addr=ack_addr,
                    is_repeated_start=is_sr,
                )
                txn.segments.append(seg)

                res = await self._send_ack_bit(ack_addr, "addr", addr7, 0)
                if res == "stop":
                    break
                if res == "sr":
                    self.repeated_starts += 1
                    is_sr = True
                    continue

                if not ack_addr:
                    end_ev = await self._wait_stop_or_sr()
                    if end_ev == "sr":
                        self.repeated_starts += 1
                        is_sr = True
                        continue
                    break

                if not is_read:
                    # Write phase: controller -> target
                    byte_idx = 0
                    while True:
                        ev, b = await self._recv_byte()
                        if ev == "stop":
                            next_ev = "stop"
                            break
                        if ev == "sr":
                            next_ev = "sr"
                            break

                        if self.on_write_byte is not None:
                            ack_data = bool(self.on_write_byte(addr7, byte_idx, b))
                        else:
                            ack_data = byte_idx not in self.nack_byte_indices
                            if ack_data:
                                if byte_idx == 0:
                                    self.reg_ptr = b & 0xFF
                                else:
                                    self.mem[self.reg_ptr] = b & 0xFF
                                    self.reg_ptr = (self.reg_ptr + 1) & 0xFF

                        seg.data.append(b)
                        seg.acks.append(ack_data)
                        byte_idx += 1

                        res = await self._send_ack_bit(ack_data, "write", addr7, byte_idx - 1)
                        if res in ("stop", "sr"):
                            next_ev = res
                            break

                    if next_ev == "sr":
                        self.repeated_starts += 1
                        is_sr = True
                        continue
                    break
                else:
                    # Read phase: target -> controller
                    byte_idx = 0
                    while True:
                        if self.on_read_byte is not None:
                            tx_b = int(self.on_read_byte(addr7, byte_idx)) & 0xFF
                        else:
                            tx_b = self.mem.get(self.reg_ptr, 0xFF) & 0xFF
                            self.reg_ptr = (self.reg_ptr + 1) & 0xFF

                        seg.data.append(tx_b)
                        ack_str = await self._send_read_byte(tx_b, addr7, byte_idx)
                        got_ack = ack_str == "ack"
                        seg.acks.append(got_ack)
                        byte_idx += 1

                        if not got_ack:
                            break
                        # Wait for SCL falling edge to begin shifting next byte
                        fall_ev = await self._wait_scl_fall()
                        if fall_ev != "fall":
                            next_ev = fall_ev
                            break
                    else:
                        next_ev = "stop"

                    if not seg.acks[-1]:
                        next_ev = await self._wait_stop_or_sr()

                    if next_ev == "sr":
                        self.repeated_starts += 1
                        is_sr = True
                        continue
                    break

            self._set_target_drive(scl_low=False, sda_low=False)
            self.transactions.append(txn)
