# Copyright (C) 2026 JLS Machine LLC
# SPDX-License-Identifier: GPL-3.0-or-later
"""Cycle-accurate RP2350 PIO simulator & verification test for firmware/pico2/main.py."""

import ast
from collections import deque
from pathlib import Path
import sys

FIRMWARE_PATH = Path(__file__).parent / "main.py"
COUNT_BIAS = 0x20000000


def extract_pio_instructions(path: Path):
    source = path.read_text(encoding="utf-8")
    tree = ast.parse(source, filename=str(path))
    quad_fn = None
    for node in tree.body:
        if isinstance(node, ast.FunctionDef) and node.name == "quadrature_4x":
            quad_fn = node
            break
    assert quad_fn is not None, "quadrature_4x() not found in main.py"

    instrs = []
    labels = {}
    wrap_target_pc = 0
    wrap_pc = None

    for stmt in quad_fn.body:
        if not isinstance(stmt, ast.Expr) or not isinstance(stmt.value, ast.Call):
            continue
        call = stmt.value
        assert isinstance(call.func, ast.Name)
        op = call.func.id
        if op == "label":
            lbl = ast.literal_eval(call.args[0])
            labels[lbl] = len(instrs)
        elif op == "wrap_target":
            wrap_target_pc = len(instrs)
        elif op == "wrap":
            wrap_pc = len(instrs) - 1
        else:
            instrs.append((op, [ast.unparse(a) for a in call.args]))

    return instrs, labels, wrap_target_pc, wrap_pc


class PioQuadratureSim:
    """Minimal cycle-accurate RP2040/RP2350 PIO VM for quadrature_4x."""

    def __init__(self, instrs, labels, wrap_target_pc, wrap_pc, init_pins=0):
        self.instrs = instrs
        self.labels = labels
        self.wrap_target_pc = wrap_target_pc
        self.wrap_pc = wrap_pc
        self.y = COUNT_BIAS
        self.isr = 0
        self.osr = init_pins & 0b11
        self.pc = 0
        self.pins = init_pins & 0b11
        self.rx_fifo = deque(maxlen=None)

    def step(self):
        op, args = self.instrs[self.pc]
        next_pc = self.wrap_target_pc if self.pc == self.wrap_pc else (self.pc + 1) & 31

        if op == "nop":
            pass
        elif op == "jmp":
            if len(args) == 1:
                next_pc = self.labels[ast.literal_eval(args[0])]
            elif args[0] == "y_dec":
                old_y = self.y
                self.y = (self.y - 1) & 0xFFFFFFFF
                if old_y != 0:
                    next_pc = self.labels[ast.literal_eval(args[1])]
            else:
                raise AssertionError(f"Unsupported jmp condition: {args}")
        elif op == "mov":
            dest, src = args
            if src == "y":
                val = self.y
            elif src == "invert(y)":
                val = (~self.y) & 0xFFFFFFFF
            elif src == "null":
                val = 0
            elif src == "isr":
                val = self.isr
            else:
                raise AssertionError(f"Unsupported mov src: {src}")

            if dest == "y":
                self.y = val
            elif dest == "isr":
                self.isr = val
            elif dest == "osr":
                self.osr = val
            elif dest == "pc":
                next_pc = val & 31
            else:
                raise AssertionError(f"Unsupported mov dest: {dest}")
        elif op == "in_":
            src, count = args[0], int(args[1])
            mask = (1 << count) - 1
            if src == "osr":
                bits = self.osr & mask
            elif src == "pins":
                bits = self.pins & mask
            else:
                raise AssertionError(f"Unsupported in_ src: {src}")
            # SHIFT_LEFT
            self.isr = ((self.isr << count) | bits) & 0xFFFFFFFF
        elif op == "push":
            # push(noblock): drops new word if 4-word RX FIFO is full
            if len(self.rx_fifo) < 4:
                self.rx_fifo.append(self.isr)
            self.isr = 0
        else:
            raise AssertionError(f"Unsupported PIO op: {op}")

        self.pc = next_pc

    def run_cycles(self, n):
        for _ in range(n):
            self.step()

    def read_atomic_snapshot(self):
        # Exact 5-pop protocol from main.py read_raw_triple()
        for _ in range(4):
            while not self.rx_fifo:
                self.step()
            self.rx_fifo.popleft()
            self.run_cycles(12)  # PIO refills slot within ~10 cycles
        while not self.rx_fifo:
            self.step()
        return self.rx_fifo.popleft() - COUNT_BIAS


def main():
    instrs, labels, wt, wp = extract_pio_instructions(FIRMWARE_PATH)
    assert len(instrs) == 32, f"Expected exact 32 PIO instructions for origin=0, got {len(instrs)}"
    print(f"[PASS] quadrature_4x() has exact 32 instructions (origin=0 guaranteed)")

    sim = PioQuadratureSim(instrs, labels, wt, wp, init_pins=0b00)
    sim.run_cycles(60)
    assert sim.read_atomic_snapshot() == 0, "Initial stationary count must be 0"
    print("[PASS] Boot with stationary pins yields exact 0 count")

    # Forward 4x cycle: (B,A) = 00 -> 01 -> 11 -> 10 -> 00 (+4 counts per cycle)
    fwd_seq = [0b01, 0b11, 0b10, 0b00]
    for cycle in range(5):
        for p in fwd_seq:
            sim.pins = p
            sim.run_cycles(20)
            # Verify every word ever published to RX FIFO is clean (never ~Y)
            for w in sim.rx_fifo:
                assert 0 <= w < 0x3FFFFFFF, f"Corrupted RX FIFO word: 0x{w:08X}"
    assert sim.read_atomic_snapshot() == 20, f"Expected +20, got {sim.read_atomic_snapshot()}"
    print("[PASS] 5 forward 4x Gray cycles produce exact +20 counts")

    # Reverse 4x cycle: (B,A) = 00 -> 10 -> 11 -> 01 -> 00 (-4 counts per cycle)
    rev_seq = [0b10, 0b11, 0b01, 0b00]
    for cycle in range(8):
        for p in rev_seq:
            sim.pins = p
            sim.run_cycles(20)
    assert sim.read_atomic_snapshot() == -12, f"Expected -12, got {sim.read_atomic_snapshot()}"
    print("[PASS] 8 reverse 4x Gray cycles produce exact -12 counts (negative counts stay small-int)")

    # Chatter immunity test across ALL 4 single-pin vibration edges (100 cycles each!)
    chatter_cases = [
        ("A chatter with B=0", 0b00, 0b01),
        ("A chatter with B=1", 0b10, 0b11),
        ("B chatter with A=0", 0b00, 0b10),
        ("B chatter with A=1", 0b01, 0b11),
    ]
    for name, p0, p1 in chatter_cases:
        sim = PioQuadratureSim(instrs, labels, wt, wp, init_pins=p0)
        sim.run_cycles(40)
        for _ in range(100):
            sim.pins = p1
            sim.run_cycles(20)
            sim.pins = p0
            sim.run_cycles(20)
        cnt = sim.read_atomic_snapshot()
        assert cnt == 0, f"{name}: expected 0 drift, got {cnt}"
        print(f"[PASS] {name}: 100 oscillations produced 0 drift")

    # Invalid simultaneous 2-bit glitch transitions must not corrupt count
    sim = PioQuadratureSim(instrs, labels, wt, wp, init_pins=0b00)
    sim.run_cycles(40)
    for glitch in (0b11, 0b00, 0b11, 0b00):
        sim.pins = glitch
        sim.run_cycles(20)
    assert sim.read_atomic_snapshot() == 0, "2-bit glitch transition corrupted counter"
    print("[PASS] Invalid simultaneous 2-bit transitions cause 0 drift")

    print("All RP2350 PIO 4x quadrature simulator tests passed.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
