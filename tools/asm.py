#!/usr/bin/env python3
"""ChronoWire 16-bit ISA two-pass assembler and disassembler.

Strictly matches docs/architecture.md (v1.0 frozen contract) and src/cw_pkg.sv.
Dependency-free Python 3 (stdlib only).
"""

from __future__ import annotations

import argparse
import json
import re
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

# ---------------------------------------------------------------------------
# Frozen ISA constants (mirror src/cw_pkg.sv)
# ---------------------------------------------------------------------------

# IMEM sizing:
#   - ACTIVE_IMEM_DEPTH = 64  : active FF instance in tt_um_wayne_protocol_emulator.sv
#   - IMEM_DEPTH        = 128 : cw_pkg::IMEM_DEPTH (7-bit ISA/CSR seam)
#   - IHP SRAM roadmap  = 256 : opt-in RM_IHPSG13_1P_256x16_c2_bm_bist scaffold
ACTIVE_IMEM_DEPTH = 64
IMEM_DEPTH = 128
IMEM_ADDR_W = 7
INSTR_W = 16

# Opcodes [15:13]
OP_JMP = 0b000
OP_WAIT = 0b001
OP_IN = 0b010
OP_OUT = 0b011
OP_PUSH_PULL = 0b100
OP_MOV = 0b101
OP_IRQ_CTRL = 0b110
OP_SET = 0b111

# JMP conditions [7:5]
JMP_CONDS: Dict[str, int] = {
    "ALWAYS": 0,
    "!X": 1,
    "NOT_X": 1,
    "X--": 2,
    "X_DEC": 2,
    "!Y": 3,
    "NOT_Y": 3,
    "Y--": 4,
    "Y_DEC": 4,
    "X!=Y": 5,
    "X_NE_Y": 5,
    "PIN": 6,
    "!OSRE": 7,
    "NOT_OSRE": 7,
}
JMP_COND_NAMES = {
    0: "",
    1: "!X",
    2: "X--",
    3: "!Y",
    4: "Y--",
    5: "X!=Y",
    6: "PIN",
    7: "!OSRE",
}

# WAIT sources [6:5]
WAIT_SRCS: Dict[str, int] = {
    "GPIO": 0,
    "PIN": 1,
    "IRQ": 2,
    "FE": 3,
    "FE_EVENT": 3,
}
WAIT_SRC_NAMES = {
    0: "GPIO",
    1: "PIN",
    2: "IRQ",
    3: "FE",
}

# FE_EVENT indices [2:0]
FE_EVENTS: Dict[str, int] = {
    "RX_BIT": 0,
    "RX_BIT_VALID": 0,
    "RX_BYTE": 1,
    "RX_BYTE_VALID": 1,
    "SE0": 2,
    "SE0_DET": 2,
    "EDGE": 3,
    "EDGE_DET": 3,
    "STUFFERR": 4,
    "STUFF_ERR": 4,
    "LOCK": 5,
    "DPLL_LOCK": 5,
    "TX_RDY": 6,
    "TX_READY": 6,
    "RX_EOP": 7,
}
FE_EVENT_NAMES = {
    0: "RX_BIT",
    1: "RX_BYTE",
    2: "SE0",
    3: "EDGE",
    4: "STUFFERR",
    5: "LOCK",
    6: "TX_RDY",
    7: "RX_EOP",
}

# IN sources [7:5]
IN_SRCS: Dict[str, int] = {
    "PINS": 0,
    "X": 1,
    "Y": 2,
    "NULL": 3,
    "STATUS": 4,
    "FE_RX": 5,
    "TIMESTAMP": 6,
    "TS": 6,
    "CRC_LO": 7,
}
IN_SRC_NAMES = {
    0: "PINS",
    1: "X",
    2: "Y",
    3: "NULL",
    4: "STATUS",
    5: "FE_RX",
    6: "TS",
    7: "CRC_LO",
}

# OUT destinations [7:5]
OUT_DSTS: Dict[str, int] = {
    "PINS": 0,
    "X": 1,
    "Y": 2,
    "NULL": 3,
    "PINDIRS": 4,
    "PC": 5,
    "FE_TX": 6,
    "CRC": 7,
}
OUT_DST_NAMES = {
    0: "PINS",
    1: "X",
    2: "Y",
    3: "NULL",
    4: "PINDIRS",
    5: "PC",
    6: "FE_TX",
    7: "CRC",
}

# MOV ops [4:3]
MOV_OPS: Dict[str, int] = {
    "NONE": 0,
    "INV": 1,
    "BITREV": 2,
}
MOV_OP_PREFIX = {
    0: "",
    1: "~",
    2: "::",
}

# MOV dst/src [7:5] / [2:0]
MOV_REGS: Dict[str, int] = {
    "PINS": 0,
    "X": 1,
    "Y": 2,
    "ISR": 3,
    "OSR": 4,
    "STATUS": 5,
    "CRC_LO": 6,
    "TS_LO": 7,
    "TS": 7,
}
MOV_REG_NAMES = {
    0: "PINS",
    1: "X",
    2: "Y",
    3: "ISR",
    4: "OSR",
    5: "STATUS",
    6: "CRC_LO",
    7: "TS_LO",
}

# CTRL sub-commands (OP_IRQ_CTRL with instr[7]==1), [4:0]
CTRL_CMDS: Dict[str, int] = {
    "FE_FLUSH": 0,
    "FE_EOP": 1,
    "CRC_RST": 2,
    "TS_RST": 3,
    "TS_SNAP": 4,
    "CLR_ERR": 5,
}
CTRL_CMD_NAMES = {v: k for k, v in CTRL_CMDS.items()}

# SET destinations [7:5]
SET_DSTS: Dict[str, int] = {
    "PINS": 0,
    "X": 1,
    "Y": 2,
    "PINDIRS": 3,
    "JMP_BASE_LO": 4,
    "JMP_BASE": 4,
    "FE_TX_BIT": 5,
    "RSVD6": 6,
    "RSVD7": 7,
}
SET_DST_NAMES = {
    0: "PINS",
    1: "X",
    2: "Y",
    3: "PINDIRS",
    4: "JMP_BASE_LO",
    5: "FE_TX_BIT",
    6: "RSVD6",
    7: "RSVD7",
}


class AsmError(Exception):
    """Raised on assembly syntax or encoding errors."""

    def __init__(self, msg: str, line_no: Optional[int] = None, line_text: str = "") -> None:
        self.line_no = line_no
        self.line_text = line_text
        prefix = f"Line {line_no}: " if line_no is not None else ""
        suffix = f" | {line_text}" if line_text else ""
        super().__init__(f"{prefix}{msg}{suffix}")


@dataclass
class AsmProgram:
    """Assembled ChronoWire program with metadata."""

    words: List[int]
    wrap_bot: int = 0
    wrap_top: int = 0
    sideset_cnt: int = 0
    jmp_base: int = 0
    labels: Dict[str, int] = field(default_factory=dict)
    defines: Dict[str, int] = field(default_factory=dict)
    origin: int = 0
    line_map: Dict[int, str] = field(default_factory=dict)

    def to_hex_list(self) -> List[str]:
        return [f"{w:04x}" for w in self.words]

    def to_hex_text(self) -> str:
        return "\n".join(self.to_hex_list()) + ("\n" if self.words else "")

    def to_dict(self) -> dict:
        return {
            "words": list(self.words),
            "hex": self.to_hex_list(),
            "wrap_bot": self.wrap_bot,
            "wrap_top": self.wrap_top,
            "sideset_cnt": self.sideset_cnt,
            "jmp_base": self.jmp_base,
            "origin": self.origin,
            "labels": dict(self.labels),
            "defines": dict(self.defines),
        }

    def to_json(self, indent: int = 2) -> str:
        return json.dumps(self.to_dict(), indent=indent) + "\n"

    def write_hex(self, path: str | Path) -> None:
        Path(path).write_text(self.to_hex_text(), encoding="utf-8")

    def write_json(self, path: str | Path) -> None:
        Path(path).write_text(self.to_json(), encoding="utf-8")


# ---------------------------------------------------------------------------
# Encoding helpers
# ---------------------------------------------------------------------------

def _encode_ss_delay(side: Optional[int], delay: int, sideset_cnt: int) -> int:
    if not (0 <= sideset_cnt <= 3):
        raise AsmError(f"sideset_cnt must be 0..3, got {sideset_cnt}")
    delay_bits = 5 - sideset_cnt
    max_delay = (1 << delay_bits) - 1
    if not (0 <= delay <= max_delay):
        raise AsmError(
            f"delay [{delay}] exceeds max {max_delay} for sideset_cnt={sideset_cnt}"
        )
    if sideset_cnt == 0:
        if side is not None:
            raise AsmError("side-set specified but .sideset is 0")
        side_val = 0
    else:
        side_val = 0 if side is None else side
        max_side = (1 << sideset_cnt) - 1
        if not (0 <= side_val <= max_side):
            raise AsmError(
                f"side {side_val} exceeds max {max_side} for sideset_cnt={sideset_cnt}"
            )
    return (side_val << delay_bits) | delay


def _pack(opcode: int, ss_delay: int, payload: int) -> int:
    return ((opcode & 0x7) << 13) | ((ss_delay & 0x1F) << 8) | (payload & 0xFF)


def encode_jmp(cond: int, target: int, side: Optional[int] = None, delay: int = 0, sideset_cnt: int = 0) -> int:
    if not (0 <= cond <= 7):
        raise AsmError(f"JMP cond must be 0..7, got {cond}")
    if not (0 <= target <= 31):
        raise AsmError(f"JMP target offset must be 0..31, got {target}")
    return _pack(OP_JMP, _encode_ss_delay(side, delay, sideset_cnt), (cond << 5) | target)


def encode_wait(pol: int, src: int, idx: int, autoclear: bool = False,
                side: Optional[int] = None, delay: int = 0, sideset_cnt: int = 0) -> int:
    if pol not in (0, 1):
        raise AsmError(f"WAIT polarity must be 0 or 1, got {pol}")
    if not (0 <= src <= 3):
        raise AsmError(f"WAIT src must be 0..3, got {src}")
    if autoclear:
        if src != 2:
            raise AsmError("WAIT autoclear is only valid for IRQ source")
        if not (0 <= idx <= 7):
            raise AsmError(f"WAIT IRQ index must be 0..7, got {idx}")
        idx = idx | 0x10
    elif src == 0 or src == 1:
        if not (0 <= idx <= 15):
            raise AsmError(f"WAIT GPIO/PIN index must be 0..15, got {idx}")
    elif src == 2:
        if not (0 <= idx <= 31):
            raise AsmError(f"WAIT IRQ idx field must be 0..31, got {idx}")
    elif src == 3:
        if not (0 <= idx <= 7):
            raise AsmError(f"WAIT FE_EVENT index must be 0..7, got {idx}")
    return _pack(OP_WAIT, _encode_ss_delay(side, delay, sideset_cnt), (pol << 7) | (src << 5) | (idx & 0x1F))


def encode_in(src: int, count: int, side: Optional[int] = None, delay: int = 0, sideset_cnt: int = 0) -> int:
    if not (0 <= src <= 7):
        raise AsmError(f"IN src must be 0..7, got {src}")
    if not (1 <= count <= 16):
        raise AsmError(f"IN bit count must be 1..16, got {count}")
    enc_cnt = 0 if count == 16 else count
    return _pack(OP_IN, _encode_ss_delay(side, delay, sideset_cnt), (src << 5) | enc_cnt)


def encode_out(dst: int, count: int, side: Optional[int] = None, delay: int = 0, sideset_cnt: int = 0) -> int:
    if not (0 <= dst <= 7):
        raise AsmError(f"OUT dst must be 0..7, got {dst}")
    if not (1 <= count <= 16):
        raise AsmError(f"OUT bit count must be 1..16, got {count}")
    enc_cnt = 0 if count == 16 else count
    return _pack(OP_OUT, _encode_ss_delay(side, delay, sideset_cnt), (dst << 5) | enc_cnt)


def encode_push_pull(is_pull: bool, iff: bool = False, block: bool = True, sub: int = 0,
                     side: Optional[int] = None, delay: int = 0, sideset_cnt: int = 0) -> int:
    if not (0 <= sub <= 31):
        raise AsmError(f"PUSH/PULL sub field must be 0..31, got {sub}")
    payload = ((1 if is_pull else 0) << 7) | ((1 if iff else 0) << 6) | ((1 if block else 0) << 5) | sub
    return _pack(OP_PUSH_PULL, _encode_ss_delay(side, delay, sideset_cnt), payload)


def encode_mov(dst: int, op: int, src: int,
               side: Optional[int] = None, delay: int = 0, sideset_cnt: int = 0) -> int:
    if not (0 <= dst <= 7) or not (0 <= src <= 7):
        raise AsmError(f"MOV dst/src must be 0..7, got dst={dst}, src={src}")
    if not (0 <= op <= 3):
        raise AsmError(f"MOV op must be 0..3, got {op}")
    return _pack(OP_MOV, _encode_ss_delay(side, delay, sideset_cnt), (dst << 5) | (op << 3) | src)


def encode_irq(idx: int, clr: bool = False, wait: bool = False,
               side: Optional[int] = None, delay: int = 0, sideset_cnt: int = 0) -> int:
    if not (0 <= idx <= 7):
        raise AsmError(f"IRQ index must be 0..7, got {idx}")
    payload = ((1 if clr else 0) << 6) | ((1 if wait else 0) << 5) | idx
    return _pack(OP_IRQ_CTRL, _encode_ss_delay(side, delay, sideset_cnt), payload)


def encode_ctrl(cmd: int, side: Optional[int] = None, delay: int = 0, sideset_cnt: int = 0) -> int:
    if not (0 <= cmd <= 31):
        raise AsmError(f"CTRL cmd must be 0..31, got {cmd}")
    payload = 0x80 | cmd
    return _pack(OP_IRQ_CTRL, _encode_ss_delay(side, delay, sideset_cnt), payload)


def encode_set(dst: int, imm: int, side: Optional[int] = None, delay: int = 0, sideset_cnt: int = 0) -> int:
    if not (0 <= dst <= 7):
        raise AsmError(f"SET dst must be 0..7, got {dst}")
    if not (0 <= imm <= 31):
        raise AsmError(f"SET imm must be 0..31, got {imm}")
    return _pack(OP_SET, _encode_ss_delay(side, delay, sideset_cnt), (dst << 5) | imm)


# ---------------------------------------------------------------------------
# Disassembler
# ---------------------------------------------------------------------------

def disasm(word: int, sideset_cnt: int = 0) -> str:
    """Disassemble a single 16-bit ChronoWire instruction word."""
    if not (0 <= sideset_cnt <= 3):
        raise ValueError(f"sideset_cnt must be 0..3, got {sideset_cnt}")
    word &= 0xFFFF
    op = (word >> 13) & 0x7
    ss_del = (word >> 8) & 0x1F
    payload = word & 0xFF

    delay_bits = 5 - sideset_cnt
    delay = ss_del & ((1 << delay_bits) - 1)
    side = (ss_del >> delay_bits) if sideset_cnt > 0 else 0

    if op == OP_JMP:
        cond = (payload >> 5) & 0x7
        target = payload & 0x1F
        cname = JMP_COND_NAMES[cond]
        text = f"JMP {cname} {target}" if cname else f"JMP {target}"

    elif op == OP_WAIT:
        pol = (payload >> 7) & 1
        src = (payload >> 5) & 0x3
        idx = payload & 0x1F
        sname = WAIT_SRC_NAMES[src]
        if src == 2:
            clr = bool(idx & 0x10)
            irq_i = idx & 0x7
            text = f"WAIT {pol} {sname} {irq_i}" + (" CLR" if clr else "")
        elif src == 3:
            ev = FE_EVENT_NAMES.get(idx & 0x7, str(idx))
            text = f"WAIT {pol} {sname} {ev}"
        else:
            text = f"WAIT {pol} {sname} {idx}"

    elif op == OP_IN:
        src = (payload >> 5) & 0x7
        cnt = payload & 0x1F
        cnt = 16 if cnt == 0 else cnt
        text = f"IN {IN_SRC_NAMES[src]}, {cnt}"

    elif op == OP_OUT:
        dst = (payload >> 5) & 0x7
        cnt = payload & 0x1F
        cnt = 16 if cnt == 0 else cnt
        text = f"OUT {OUT_DST_NAMES[dst]}, {cnt}"

    elif op == OP_PUSH_PULL:
        is_pull = bool((payload >> 7) & 1)
        iff = bool((payload >> 6) & 1)
        blk = bool((payload >> 5) & 1)
        if is_pull:
            parts = ["PULL"]
            if iff:
                parts.append("IFEMPTY")
            parts.append("BLOCK" if blk else "NOBLOCK")
        else:
            parts = ["PUSH"]
            if iff:
                parts.append("IFFULL")
            parts.append("BLOCK" if blk else "NOBLOCK")
        text = " ".join(parts)

    elif op == OP_MOV:
        dst = (payload >> 5) & 0x7
        mop = (payload >> 3) & 0x3
        src = payload & 0x7
        dname = MOV_REG_NAMES[dst]
        sname = MOV_REG_NAMES[src]
        if mop in MOV_OP_PREFIX:
            text = f"MOV {dname}, {MOV_OP_PREFIX[mop]}{sname}"
        else:
            text = f"MOV {dname}, OP{mop} {sname}"

    elif op == OP_IRQ_CTRL:
        is_ctrl = bool((payload >> 7) & 1)
        if is_ctrl:
            cmd = payload & 0x1F
            cname = CTRL_CMD_NAMES.get(cmd, str(cmd))
            text = f"CTRL {cname}"
        else:
            clr = bool((payload >> 6) & 1)
            wait = bool((payload >> 5) & 1)
            idx = payload & 0x7
            if clr:
                text = f"IRQ CLR {idx}"
            elif wait:
                text = f"IRQ WAIT {idx}"
            else:
                text = f"IRQ SET {idx}"

    elif op == OP_SET:
        dst = (payload >> 5) & 0x7
        imm = payload & 0x1F
        text = f"SET {SET_DST_NAMES[dst]}, {imm}"

    else:
        raise AssertionError(f"Unreachable opcode {op}")

    mods: List[str] = []
    if sideset_cnt > 0:
        mods.append(f"side {side}")
    if delay > 0:
        mods.append(f"[{delay}]")
    if mods:
        text = f"{text} {' '.join(mods)}"
    return text


# ---------------------------------------------------------------------------
# Parsing & 2-pass Assembler
# ---------------------------------------------------------------------------

_DELAY_RE = re.compile(r"\[([^\]]+)\]\s*$")
_SIDE_RE = re.compile(r"\bside\s+([^\s,\[]+)\s*$", re.IGNORECASE)
_LABEL_DEF_RE = re.compile(r"^([A-Za-z_][A-Za-z0-9_]*)\s*:\s*(.*)$")


def _strip_comment(line: str) -> str:
    return line.split(";", 1)[0].strip()


def _eval_int(token: str, symbols: Dict[str, int], line_no: int, line_text: str) -> int:
    t = token.strip()
    if t in symbols:
        return symbols[t]
    if t.upper() in symbols:
        return symbols[t.upper()]
    # Allow simple int literals: 0x.., 0b.., 0o.., decimal, unary +/-
    try:
        return int(t, 0)
    except ValueError:
        pass
    # Allow simple arithmetic with + - | & << >> * (safe eval over integer AST)
    if re.fullmatch(r"[A-Za-z0-9_+\-*/|&()<>^~\s]+", t):
        import ast

        def _eval_node(node: ast.AST) -> int:
            if isinstance(node, ast.Expression):
                return _eval_node(node.body)
            if isinstance(node, ast.Constant) and isinstance(node.value, int) and not isinstance(node.value, bool):
                return node.value
            if isinstance(node, ast.Name):
                if node.id in symbols:
                    return symbols[node.id]
                if node.id.upper() in symbols:
                    return symbols[node.id.upper()]
                raise AsmError(f"Unknown symbol '{node.id}'", line_no, line_text)
            if isinstance(node, ast.UnaryOp):
                v = _eval_node(node.operand)
                if isinstance(node.op, ast.USub):
                    return -v
                if isinstance(node.op, ast.UAdd):
                    return +v
                if isinstance(node.op, ast.Invert):
                    return ~v
            if isinstance(node, ast.BinOp):
                l = _eval_node(node.left)
                r = _eval_node(node.right)
                if isinstance(node.op, ast.Add):
                    return l + r
                if isinstance(node.op, ast.Sub):
                    return l - r
                if isinstance(node.op, ast.Mult):
                    return l * r
                if isinstance(node.op, ast.FloorDiv) or isinstance(node.op, ast.Div):
                    return l // r
                if isinstance(node.op, ast.BitOr):
                    return l | r
                if isinstance(node.op, ast.BitAnd):
                    return l & r
                if isinstance(node.op, ast.BitXor):
                    return l ^ r
                if isinstance(node.op, ast.LShift):
                    return l << r
                if isinstance(node.op, ast.RShift):
                    return l >> r
            raise AsmError(f"Unsupported expression '{t}'", line_no, line_text)

        try:
            tree = ast.parse(t, mode="eval")
            return _eval_node(tree)
        except SyntaxError:
            pass
    raise AsmError(f"Cannot parse integer/symbol '{token}'", line_no, line_text)


def _split_operands(text: str) -> List[str]:
    """Split instruction operands on commas and/or whitespace."""
    return [tok for tok in re.split(r"[\s,]+", text.strip()) if tok]


def _extract_modifiers(text: str, symbols: Dict[str, int], line_no: int, line_text: str) -> Tuple[str, Optional[int], int]:
    """Extract trailing `side <expr>` and `[<delay>]` modifiers in either order."""
    side_val: Optional[int] = None
    delay_val = 0
    cur = text.strip()
    while True:
        m_del = _DELAY_RE.search(cur)
        if m_del:
            if delay_val != 0:
                raise AsmError("Duplicate delay modifier", line_no, line_text)
            delay_val = _eval_int(m_del.group(1), symbols, line_no, line_text)
            cur = cur[: m_del.start()].strip()
            continue
        m_side = _SIDE_RE.search(cur)
        if m_side:
            if side_val is not None:
                raise AsmError("Duplicate side modifier", line_no, line_text)
            side_val = _eval_int(m_side.group(1), symbols, line_no, line_text)
            cur = cur[: m_side.start()].strip()
            continue
        break
    return cur, side_val, delay_val


def _assemble_insn(
    text: str,
    symbols: Dict[str, int],
    labels: Dict[str, int],
    sideset_cnt: int,
    jmp_base: int,
    line_no: int,
    line_text: str,
) -> int:
    core, side_val, delay_val = _extract_modifiers(text, symbols, line_no, line_text)
    parts = core.split(None, 1)
    if not parts:
        raise AsmError("Empty instruction", line_no, line_text)
    mnem = parts[0].upper()
    rest = parts[1].strip() if len(parts) > 1 else ""
    ops = _split_operands(rest)

    try:
        if mnem == "NOP":
            # Canonical alias for MOV Y, Y
            if ops:
                raise AsmError("NOP takes no operands", line_no, line_text)
            return encode_mov(MOV_REGS["Y"], 0, MOV_REGS["Y"], side_val, delay_val, sideset_cnt)

        if mnem == "JMP":
            if len(ops) == 1:
                cond_code = 0
                target_tok = ops[0]
            elif len(ops) == 2:
                cond_key = ops[0].upper()
                if cond_key not in JMP_CONDS:
                    raise AsmError(f"Unknown JMP condition '{ops[0]}'", line_no, line_text)
                cond_code = JMP_CONDS[cond_key]
                target_tok = ops[1]
            else:
                raise AsmError("JMP expects 1 or 2 operands", line_no, line_text)
            if target_tok in labels:
                offset = labels[target_tok] - jmp_base
            else:
                offset = _eval_int(target_tok, symbols, line_no, line_text)
                if offset >= jmp_base and target_tok in symbols and target_tok not in labels:
                    pass
            if not (0 <= offset <= 31):
                raise AsmError(
                    f"JMP target '{target_tok}' resolves to offset {offset} (jmp_base={jmp_base}); must be 0..31",
                    line_no,
                    line_text,
                )
            return encode_jmp(cond_code, offset, side_val, delay_val, sideset_cnt)

        if mnem == "WAIT":
            if len(ops) < 3 or len(ops) > 4:
                raise AsmError("WAIT expects: WAIT <pol> <src> <idx> [CLR]", line_no, line_text)
            pol = _eval_int(ops[0], symbols, line_no, line_text)
            src_key = ops[1].upper()
            if src_key not in WAIT_SRCS:
                raise AsmError(f"Unknown WAIT source '{ops[1]}'", line_no, line_text)
            src_code = WAIT_SRCS[src_key]
            idx_tok = ops[2]
            if src_code == 3 and idx_tok.upper() in FE_EVENTS:
                idx = FE_EVENTS[idx_tok.upper()]
            else:
                idx = _eval_int(idx_tok, symbols, line_no, line_text)
            autoclear = False
            if len(ops) == 4:
                if ops[3].upper() in ("CLR", "CLEAR", "AUTOCLEAR"):
                    autoclear = True
                else:
                    raise AsmError(f"Unknown WAIT modifier '{ops[3]}'", line_no, line_text)
            return encode_wait(pol, src_code, idx, autoclear, side_val, delay_val, sideset_cnt)

        if mnem == "IN":
            if len(ops) != 2:
                raise AsmError("IN expects: IN <src>, <count>", line_no, line_text)
            src_key = ops[0].upper()
            if src_key not in IN_SRCS:
                raise AsmError(f"Unknown IN source '{ops[0]}'", line_no, line_text)
            cnt = _eval_int(ops[1], symbols, line_no, line_text)
            return encode_in(IN_SRCS[src_key], cnt, side_val, delay_val, sideset_cnt)

        if mnem == "OUT":
            if len(ops) != 2:
                raise AsmError("OUT expects: OUT <dst>, <count>", line_no, line_text)
            dst_key = ops[0].upper()
            if dst_key not in OUT_DSTS:
                raise AsmError(f"Unknown OUT destination '{ops[0]}'", line_no, line_text)
            cnt = _eval_int(ops[1], symbols, line_no, line_text)
            return encode_out(OUT_DSTS[dst_key], cnt, side_val, delay_val, sideset_cnt)

        if mnem in ("PUSH", "PULL"):
            is_pull = mnem == "PULL"
            iff = False
            blk = True
            for tok in ops:
                u = tok.upper()
                if (not is_pull and u == "IFFULL") or (is_pull and u == "IFEMPTY"):
                    iff = True
                elif u == "BLOCK":
                    blk = True
                elif u == "NOBLOCK":
                    blk = False
                else:
                    raise AsmError(f"Unknown {mnem} modifier '{tok}'", line_no, line_text)
            return encode_push_pull(is_pull, iff, blk, 0, side_val, delay_val, sideset_cnt)

        if mnem == "MOV":
            # Forms:
            #   MOV dst, src
            #   MOV dst, ~src  / !src / ::src
            #   MOV dst, INV src / BITREV src / NONE src
            if len(ops) == 2:
                dst_tok, src_tok = ops[0], ops[1]
                mop = 0
                if src_tok.startswith("::"):
                    mop = 2
                    src_tok = src_tok[2:]
                elif src_tok.startswith("~") or src_tok.startswith("!"):
                    mop = 1
                    src_tok = src_tok[1:]
            elif len(ops) == 3:
                dst_tok, op_tok, src_tok = ops[0], ops[1].upper(), ops[2]
                if op_tok not in MOV_OPS:
                    raise AsmError(f"Unknown MOV op '{ops[1]}'", line_no, line_text)
                mop = MOV_OPS[op_tok]
            else:
                raise AsmError("MOV expects: MOV <dst>, [op] <src>", line_no, line_text)
            dst_key = dst_tok.upper()
            src_key = src_tok.upper()
            if dst_key not in MOV_REGS:
                raise AsmError(f"Unknown MOV dst '{dst_tok}'", line_no, line_text)
            if src_key not in MOV_REGS:
                raise AsmError(f"Unknown MOV src '{src_tok}'", line_no, line_text)
            return encode_mov(MOV_REGS[dst_key], mop, MOV_REGS[src_key], side_val, delay_val, sideset_cnt)

        if mnem == "IRQ":
            clr = False
            wait = False
            idx_tok: Optional[str] = None
            for tok in ops:
                u = tok.upper()
                if u in ("CLR", "CLEAR"):
                    clr = True
                elif u == "WAIT":
                    wait = True
                elif u in ("SET", "NOWAIT"):
                    pass
                else:
                    if idx_tok is not None:
                        raise AsmError(f"Unexpected IRQ operand '{tok}'", line_no, line_text)
                    idx_tok = tok
            if idx_tok is None:
                raise AsmError("IRQ expects an index 0..7", line_no, line_text)
            idx = _eval_int(idx_tok, symbols, line_no, line_text)
            return encode_irq(idx, clr=clr, wait=wait, side=side_val, delay=delay_val, sideset_cnt=sideset_cnt)

        if mnem == "CTRL":
            if len(ops) != 1:
                raise AsmError("CTRL expects: CTRL <cmd>", line_no, line_text)
            cmd_tok = ops[0].upper()
            if cmd_tok in CTRL_CMDS:
                cmd = CTRL_CMDS[cmd_tok]
            else:
                cmd = _eval_int(ops[0], symbols, line_no, line_text)
            return encode_ctrl(cmd, side_val, delay_val, sideset_cnt)

        if mnem == "SET":
            if len(ops) != 2:
                raise AsmError("SET expects: SET <dst>, <imm>", line_no, line_text)
            dst_key = ops[0].upper()
            if dst_key not in SET_DSTS:
                raise AsmError(f"Unknown SET destination '{ops[0]}'", line_no, line_text)
            imm = _eval_int(ops[1], symbols, line_no, line_text)
            return encode_set(SET_DSTS[dst_key], imm, side_val, delay_val, sideset_cnt)

        raise AsmError(f"Unknown mnemonic '{mnem}'", line_no, line_text)
    except AsmError as exc:
        if exc.line_no is None:
            raise AsmError(str(exc), line_no, line_text) from exc
        raise


def assemble(source: str, sideset_cnt: Optional[int] = None, jmp_base: int = 0) -> AsmProgram:
    """Assemble ChronoWire assembly source text into an AsmProgram."""
    defines: Dict[str, int] = {}
    labels: Dict[str, int] = {}
    pass1_items: List[Tuple[int, int, str, str]] = []  # (addr, line_no, text, raw_line)

    pc = 0
    origin = 0
    origin_set = False
    wrap_bot: Optional[int] = None
    wrap_top: Optional[int] = None
    eff_sideset = 0 if sideset_cnt is None else sideset_cnt
    sideset_directive_seen = sideset_cnt is not None
    eff_jmp_base = jmp_base

    # Pass 1: collect defines, directives, labels, instruction addresses
    for line_no, raw_line in enumerate(source.splitlines(), start=1):
        clean = _strip_comment(raw_line)
        if not clean:
            continue

        # Handle one or more leading labels on a line
        while True:
            m_lbl = _LABEL_DEF_RE.match(clean)
            if not m_lbl:
                break
            lbl = m_lbl.group(1)
            if lbl in labels:
                raise AsmError(f"Duplicate label '{lbl}'", line_no, raw_line)
            labels[lbl] = pc
            clean = m_lbl.group(2).strip()
            if not clean:
                break

        if not clean:
            continue

        if clean.startswith("."):
            parts = clean.split()
            directive = parts[0].lower()
            if directive == ".wrap_target":
                if len(parts) != 1:
                    raise AsmError(".wrap_target takes no arguments", line_no, raw_line)
                wrap_bot = pc
            elif directive == ".wrap":
                if len(parts) != 1:
                    raise AsmError(".wrap takes no arguments", line_no, raw_line)
                if pc == 0:
                    raise AsmError(".wrap must follow at least one instruction", line_no, raw_line)
                wrap_top = pc - 1
            elif directive == ".sideset":
                if len(parts) != 2:
                    raise AsmError(".sideset expects <0..3>", line_no, raw_line)
                val = _eval_int(parts[1], defines, line_no, raw_line)
                if not (0 <= val <= 3):
                    raise AsmError(f".sideset must be 0..3, got {val}", line_no, raw_line)
                eff_sideset = val
                sideset_directive_seen = True
            elif directive == ".org":
                if len(parts) != 2:
                    raise AsmError(".org expects <addr>", line_no, raw_line)
                addr = _eval_int(parts[1], defines, line_no, raw_line)
                if not (0 <= addr < IMEM_DEPTH):
                    raise AsmError(f".org address {addr} out of range 0..{IMEM_DEPTH - 1}", line_no, raw_line)
                pc = addr
                if not origin_set and not pass1_items:
                    origin = addr
                    origin_set = True
            elif directive == ".jmp_base":
                if len(parts) != 2:
                    raise AsmError(".jmp_base expects <addr>", line_no, raw_line)
                val = _eval_int(parts[1], defines, line_no, raw_line)
                if not (0 <= val < IMEM_DEPTH):
                    raise AsmError(f".jmp_base {val} out of range 0..{IMEM_DEPTH - 1}", line_no, raw_line)
                eff_jmp_base = val
            elif directive == ".define":
                if len(parts) < 3:
                    raise AsmError(".define expects: .define <NAME> <value>", line_no, raw_line)
                name = parts[1]
                expr = clean.split(None, 2)[2]
                val = _eval_int(expr, {**defines, **labels}, line_no, raw_line)
                defines[name] = val
            elif directive in (".program", ".word"):
                if directive == ".word":
                    if len(parts) != 2:
                        raise AsmError(".word expects <value>", line_no, raw_line)
                    pass1_items.append((pc, line_no, clean, raw_line))
                    pc += 1
                    if pc > IMEM_DEPTH:
                        raise AsmError(f"Program exceeds IMEM_DEPTH ({IMEM_DEPTH})", line_no, raw_line)
                # .program <name> is informational metadata
            else:
                raise AsmError(f"Unknown directive '{directive}'", line_no, raw_line)
            continue

        if pc >= IMEM_DEPTH:
            raise AsmError(f"Program exceeds IMEM_DEPTH ({IMEM_DEPTH})", line_no, raw_line)
        pass1_items.append((pc, line_no, clean, raw_line))
        pc += 1

    # Pass 2: encode all instructions
    symbols = {**defines, **labels}
    if not pass1_items:
        return AsmProgram(
            words=[],
            wrap_bot=origin if wrap_bot is None else wrap_bot,
            wrap_top=origin if wrap_top is None else wrap_top,
            sideset_cnt=eff_sideset,
            jmp_base=eff_jmp_base,
            labels=labels,
            defines=defines,
            origin=origin,
        )

    max_addr = max(addr for addr, _, _, _ in pass1_items)
    size = max_addr - origin + 1
    words = [0] * size
    line_map: Dict[int, str] = {}

    for addr, line_no, clean, raw_line in pass1_items:
        if clean.lower().startswith(".word"):
            expr = clean.split(None, 1)[1]
            word = _eval_int(expr, symbols, line_no, raw_line) & 0xFFFF
        else:
            word = _assemble_insn(
                clean,
                symbols=symbols,
                labels=labels,
                sideset_cnt=eff_sideset,
                jmp_base=eff_jmp_base,
                line_no=line_no,
                line_text=raw_line,
            )
        words[addr - origin] = word
        line_map[addr] = raw_line.strip()

    eff_wrap_bot = origin if wrap_bot is None else wrap_bot
    eff_wrap_top = max_addr if wrap_top is None else wrap_top

    return AsmProgram(
        words=words,
        wrap_bot=eff_wrap_bot,
        wrap_top=eff_wrap_top,
        sideset_cnt=eff_sideset,
        jmp_base=eff_jmp_base,
        labels=labels,
        defines=defines,
        origin=origin,
        line_map=line_map,
    )


def assemble_file(path: str | Path, sideset_cnt: Optional[int] = None, jmp_base: int = 0) -> AsmProgram:
    """Read and assemble a ChronoWire .asm file."""
    text = Path(path).read_text(encoding="utf-8")
    return assemble(text, sideset_cnt=sideset_cnt, jmp_base=jmp_base)


# ---------------------------------------------------------------------------
# Static IMEM & Basic-Block Cycle Checker
# ---------------------------------------------------------------------------

def _is_stalling_insn(word: int) -> bool:
    """Return True if the instruction can stall indefinitely at runtime."""
    op = (word >> 13) & 0x7
    payload = word & 0xFF
    if op == OP_WAIT:
        return True
    if op == OP_OUT:
        dst = (payload >> 5) & 0x7
        return dst == OUT_DSTS["FE_TX"]
    if op == OP_PUSH_PULL:
        blk = (payload >> 5) & 0x1
        return blk == 1
    if op == OP_IRQ_CTRL:
        is_ctrl = (payload >> 7) & 0x1
        clr = (payload >> 6) & 0x1
        wait = (payload >> 5) & 0x1
        return (is_ctrl == 0) and (clr == 0) and (wait == 1)
    return False


def _insn_delay(word: int, sideset_cnt: int) -> int:
    """Extract inline post-instruction delay cycles [0 .. 2^(5-S)-1]."""
    delay_bits = 5 - sideset_cnt
    return (word >> 8) & ((1 << delay_bits) - 1)


def check_program(
    prog: AsmProgram,
    imem_depth: int = ACTIVE_IMEM_DEPTH,
    max_block_cycles: Optional[int] = None,
) -> dict:
    """Run static IMEM, jump-bound, wrap-range, and basic-block cycle checks.

    Returns a structured dictionary with:
      - imem_used        : number of words in prog.words
      - imem_depth       : checked IMEM depth (default 64, active silicon FF array)
      - origin           : starting IMEM address
      - end_addr         : last occupied IMEM address (or origin when empty)
      - errors           : list of fatal validation error strings
      - warnings         : list of non-fatal warning strings
      - blocks           : list of basic-block dicts (start, end, label, insn_count,
                           min_cycles, max_cycles, has_stall, targets)
      - jmp_offset_ok    : True if jmp_base and all JMP targets fit in [0, imem_depth)
      - wrap_ok          : True if 0 <= wrap_bot <= wrap_top < imem_depth
    """
    errors: List[str] = []
    warnings: List[str] = []
    jmp_offset_ok = True
    wrap_ok = True

    if imem_depth <= 0:
        errors.append(f"imem_depth must be > 0, got {imem_depth}")
        return {
            "imem_used": len(prog.words),
            "imem_depth": imem_depth,
            "origin": prog.origin,
            "end_addr": prog.origin + len(prog.words) - 1 if prog.words else prog.origin,
            "errors": errors,
            "warnings": warnings,
            "blocks": [],
            "jmp_offset_ok": False,
            "wrap_ok": False,
        }

    imem_used = len(prog.words)
    end_addr = prog.origin + imem_used - 1 if imem_used > 0 else prog.origin

    if not (0 <= prog.sideset_cnt <= 3):
        errors.append(f"Invalid sideset_cnt={prog.sideset_cnt}; must be 0..3")
        eff_ss = max(0, min(3, prog.sideset_cnt))
    else:
        eff_ss = prog.sideset_cnt

    # IMEM capacity check
    if prog.origin < 0:
        errors.append(f"Invalid origin={prog.origin}; must be >= 0")
    if imem_used > 0 and (prog.origin + imem_used > imem_depth):
        errors.append(
            f"IMEM overflow: addresses {prog.origin}..{end_addr} ({imem_used} words) "
            f"exceed imem_depth={imem_depth}"
        )
    elif imem_used > imem_depth:
        errors.append(f"IMEM overflow: {imem_used} words exceed imem_depth={imem_depth}")

    # jmp_base check
    if not (0 <= prog.jmp_base < imem_depth):
        errors.append(f"jmp_base={prog.jmp_base} out of range 0..{imem_depth - 1}")
        jmp_offset_ok = False

    # Wrap range check
    if prog.wrap_top < prog.wrap_bot:
        errors.append(f"Invalid wrap range: wrap_top ({prog.wrap_top}) < wrap_bot ({prog.wrap_bot})")
        wrap_ok = False
    if not (0 <= prog.wrap_bot < imem_depth):
        errors.append(f"wrap_bot={prog.wrap_bot} out of range 0..{imem_depth - 1}")
        wrap_ok = False
    if not (0 <= prog.wrap_top < imem_depth):
        errors.append(f"wrap_top={prog.wrap_top} out of range 0..{imem_depth - 1}")
        wrap_ok = False

    if wrap_ok and imem_used > 0:
        if prog.wrap_bot < prog.origin or prog.wrap_top > end_addr:
            warnings.append(
                f"Wrap range [{prog.wrap_bot}..{prog.wrap_top}] extends outside "
                f"program addresses [{prog.origin}..{end_addr}]"
            )

    # Reverse label map (first label per address)
    addr_to_label: Dict[int, str] = {}
    for lbl, laddr in prog.labels.items():
        addr_to_label.setdefault(laddr, lbl)

    # Pass 1: validate JMP targets and collect basic-block leaders
    leaders: set[int] = set()
    if imem_used > 0:
        leaders.add(prog.origin)
        if prog.origin <= prog.wrap_bot <= end_addr:
            leaders.add(prog.wrap_bot)
        for laddr in prog.labels.values():
            if prog.origin <= laddr <= end_addr:
                leaders.add(laddr)
        if prog.origin <= prog.wrap_top < end_addr:
            leaders.add(prog.wrap_top + 1)

    jmp_info: Dict[int, Tuple[int, int]] = {}  # addr -> (cond, target_addr)
    for idx, word in enumerate(prog.words):
        addr = prog.origin + idx
        op = (word >> 13) & 0x7
        payload = word & 0xFF
        if op == OP_JMP:
            cond = (payload >> 5) & 0x7
            offset = payload & 0x1F
            target_addr = prog.jmp_base + offset
            jmp_info[addr] = (cond, target_addr)
            if not (0 <= target_addr < imem_depth):
                errors.append(
                    f"JMP at addr {addr} targets {target_addr} "
                    f"(jmp_base={prog.jmp_base} + offset={offset}), out of range 0..{imem_depth - 1}"
                )
                jmp_offset_ok = False
            elif imem_used > 0 and not (prog.origin <= target_addr <= end_addr):
                warnings.append(
                    f"JMP at addr {addr} targets {target_addr} outside program "
                    f"addresses [{prog.origin}..{end_addr}]"
                )
            if prog.origin <= target_addr <= end_addr:
                leaders.add(target_addr)
            if addr + 1 <= end_addr:
                leaders.add(addr + 1)
        elif op == OP_OUT and ((payload >> 5) & 0x7) == OUT_DSTS["PC"]:
            if addr + 1 <= end_addr:
                leaders.add(addr + 1)

    # Pass 2: build basic blocks and compute cycle counts
    blocks: List[dict] = []
    if imem_used > 0:
        sorted_leaders = sorted(leaders)
        for b_idx, b_start in enumerate(sorted_leaders):
            if b_idx + 1 < len(sorted_leaders):
                b_end = sorted_leaders[b_idx + 1] - 1
            else:
                b_end = end_addr

            min_cycles = 0
            has_stall = False
            stalls: List[int] = []
            for addr in range(b_start, b_end + 1):
                word = prog.words[addr - prog.origin]
                delay = _insn_delay(word, eff_ss)
                min_cycles += 1 + delay
                if _is_stalling_insn(word):
                    has_stall = True
                    stalls.append(addr)

            # Outgoing static successor addresses
            targets: List[int] = []
            last_word = prog.words[b_end - prog.origin]
            last_op = (last_word >> 13) & 0x7
            fallthrough = prog.wrap_bot if b_end == prog.wrap_top else (b_end + 1 if b_end < end_addr else None)
            if last_op == OP_JMP:
                cond, target_addr = jmp_info[b_end]
                targets.append(target_addr)
                if cond != 0 and fallthrough is not None and fallthrough not in targets:
                    targets.append(fallthrough)
            elif last_op == OP_OUT and ((last_word & 0xFF) >> 5) == OUT_DSTS["PC"]:
                pass  # dynamic computed target
            elif fallthrough is not None:
                targets.append(fallthrough)

            blk = {
                "start": b_start,
                "end": b_end,
                "label": addr_to_label.get(b_start),
                "insn_count": b_end - b_start + 1,
                "min_cycles": min_cycles,
                "max_cycles": None if has_stall else min_cycles,
                "has_stall": has_stall,
                "stalls": stalls,
                "targets": targets,
            }
            blocks.append(blk)

            if max_block_cycles is not None and min_cycles > max_block_cycles:
                lbl_note = f" ({blk['label']})" if blk["label"] else ""
                warnings.append(
                    f"Block {b_start}..{b_end}{lbl_note} min_cycles={min_cycles} "
                    f"exceeds max_block_cycles={max_block_cycles}"
                )

    return {
        "imem_used": imem_used,
        "imem_depth": imem_depth,
        "origin": prog.origin,
        "end_addr": end_addr,
        "errors": errors,
        "warnings": warnings,
        "blocks": blocks,
        "jmp_offset_ok": jmp_offset_ok,
        "wrap_ok": wrap_ok,
    }


def format_check_report(name: str, report: dict) -> str:
    """Format a check_program() report for human-readable CLI output."""
    status = "PASS" if not report["errors"] else "FAIL"
    lines = [
        f"[{status}] {name}: {report['imem_used']}/{report['imem_depth']} IMEM words "
        f"(addr {report['origin']}..{report['end_addr']}, "
        f"jmp_ok={report['jmp_offset_ok']}, wrap_ok={report['wrap_ok']}, "
        f"blocks={len(report['blocks'])})"
    ]
    for blk in report["blocks"]:
        lbl = f" {blk['label']}:" if blk["label"] else ""
        cyc_str = f"{blk['min_cycles']}+" if blk["has_stall"] else str(blk["max_cycles"])
        lines.append(
            f"  block [{blk['start']:2d}..{blk['end']:2d}]{lbl:<16s} "
            f"insns={blk['insn_count']:2d}  cycles={cyc_str:<5s}  targets={blk['targets']}"
        )
    for err in report["errors"]:
        lines.append(f"  ERROR: {err}")
    for warn in report["warnings"]:
        lines.append(f"  WARN:  {warn}")
    return "\n".join(lines) + "\n"


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------

def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="ChronoWire 16-bit ISA Assembler")
    parser.add_argument("input", nargs="+", help="Input .asm file (multiple allowed with --check)")
    parser.add_argument("-o", "--output", help="Output file (defaults to stdout)")
    parser.add_argument(
        "--format",
        choices=("hex", "json", "py"),
        default="hex",
        help="Output format (default: hex)",
    )
    parser.add_argument("--sideset", type=int, default=None, help="Override sideset_cnt (0..3)")
    parser.add_argument("--jmp-base", type=int, default=0, help="Default jmp_base offset")
    parser.add_argument(
        "--check",
        action="store_true",
        help="Run static IMEM, jump-bound, wrap-range, and basic-block cycle checks",
    )
    parser.add_argument(
        "--imem-depth",
        type=int,
        default=ACTIVE_IMEM_DEPTH,
        help=f"IMEM depth for --check (default: {ACTIVE_IMEM_DEPTH})",
    )
    parser.add_argument(
        "--max-block-cycles",
        type=int,
        default=None,
        help="Optional basic-block cycle budget warning threshold for --check",
    )
    args = parser.parse_args(argv)

    if args.check:
        if args.output and len(args.input) > 1:
            parser.error("-o/--output cannot be used with multiple input files")
        reports: List[Tuple[str, dict]] = []
        failed = False
        for inp in args.input:
            prog = assemble_file(inp, sideset_cnt=args.sideset, jmp_base=args.jmp_base)
            rep = check_program(
                prog,
                imem_depth=args.imem_depth,
                max_block_cycles=args.max_block_cycles,
            )
            reports.append((inp, rep))
            if rep["errors"]:
                failed = True
        if args.format == "json":
            payload = (
                reports[0][1]
                if len(reports) == 1
                else {name: rep for name, rep in reports}
            )
            out = json.dumps(payload, indent=2) + "\n"
        else:
            out = "".join(format_check_report(name, rep) for name, rep in reports)
        if args.output:
            Path(args.output).write_text(out, encoding="utf-8")
        else:
            print(out, end="")
        return 1 if failed else 0

    if len(args.input) != 1:
        parser.error("Multiple input files are only supported with --check")
    inp = args.input[0]
    prog = assemble_file(inp, sideset_cnt=args.sideset, jmp_base=args.jmp_base)

    if args.format == "hex":
        out = prog.to_hex_text()
    elif args.format == "json":
        out = prog.to_json()
    else:
        lines = [
            f"# Generated by tools/asm.py from {inp}",
            f"WORDS = {[f'0x{w:04X}' for w in prog.words]}".replace("'", ""),
            f"WRAP_BOT = {prog.wrap_bot}",
            f"WRAP_TOP = {prog.wrap_top}",
            f"SIDESET_CNT = {prog.sideset_cnt}",
            f"JMP_BASE = {prog.jmp_base}",
            f"LABELS = {prog.labels!r}",
        ]
        out = "\n".join(lines) + "\n"

    if args.output:
        Path(args.output).write_text(out, encoding="utf-8")
    else:
        print(out, end="")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
