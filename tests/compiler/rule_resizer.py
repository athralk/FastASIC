#!/usr/bin/env python3
"""Verify the Lean-backed O(1) rule resizer (Rules L1-L8):
- Formal SAT equivalence preserved on acc16, uart_115200, tinygpu_decoder
- Slow-corner Fmax strictly improves on every design
- Zero max_slew / max_cap / max_fanout violations reported by lsta
- Repeatable MAC32 mapping with adjacent loads kept on the same buffer branch
"""
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
FA = os.path.abspath(sys.argv[1]) if len(sys.argv) > 1 else os.path.join(ROOT, "FastASIC")
LSTA = os.path.abspath(sys.argv[2]) if len(sys.argv) > 2 else os.path.join(os.path.dirname(FA), "lsta")


def run(cmd):
    r = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    if r.returncode != 0:
        raise RuntimeError(f"command failed ({r.returncode}): {' '.join(cmd)}\n{r.stdout}")
    return r.stdout


def parse_min_period(out):
    m = re.search(r"Minimum period\s+([0-9.]+)\s+ps", out)
    if not m:
        raise RuntimeError(f"could not parse Minimum period from lsta:\n{out}")
    return float(m.group(1))


def check_buffer_grouping(tmp):
    rtl = os.path.join(ROOT, "bench/sta/mac32.v")
    cells = Path(tmp) / "mac32.cells.v"
    cmd = [FA, "-q", "--map", "delay", "--equiv-method", "sim", "-o", str(cells), rtl]
    if "original vs cells: PASS" not in run(cmd):
        raise RuntimeError("mac32: cell simulation did not pass")
    netlist = cells.read_text()
    run(cmd)
    if cells.read_text() != netlist:
        raise RuntimeError("mac32: resizing produced different netlists on identical runs")

    # Inspect only original mapped gates, excluding later clones and the buffers
    # themselves. Each root's branches should stay in order across those gates.
    groups = {}
    for pins in re.findall(r"\b_m\d+_\s*\(([^;]+)\);", netlist):
        for root, branch in re.findall(r"\.\w+\(rd_buf_(\d+)_B(\d+)_n\)", pins):
            groups.setdefault(root, []).append(int(branch))
    if not any(len(set(ids)) > 1 for ids in groups.values()):
        raise RuntimeError("mac32: no multi-branch buffer trees exercised")
    for root, ids in groups.items():
        if ids != sorted(ids):
            raise RuntimeError(f"mac32: interleaved branches for rd_buf_{root}: {ids}")
    print("  mac32: repeatable netlist, grouped buffer loads, simulation PASS")


def main():
    cases = [
        ("acc16", os.path.join(ROOT, "bench/sta/acc16.v"), []),
        ("uart_115200", os.path.join(ROOT, "bench/flow/uart.v"), ["--top", "uart_115200"]),
        ("tinygpu_decoder", os.path.join(ROOT, "bench/flow/tinygpu_decoder.v"), []),
    ]
    with tempfile.TemporaryDirectory() as tmp:
        for name, rtl, extra in cases:
            before_v = os.path.join(tmp, f"{name}_before.v")
            after_v = os.path.join(tmp, f"{name}_after.v")
            run([FA, "-q", "--map", "delay", "--no-resize", "--equiv-method", "sat", *extra, "-o", before_v, rtl])
            out_after = run([FA, "-q", "--map", "delay", "--equiv-method", "sat", *extra, "-o", after_v, rtl])
            if "original vs cells: PASS" not in out_after:
                raise RuntimeError(f"{name}: SAT equivalence did not pass:\n{out_after}")
            if "Rule resizer" not in out_after:
                raise RuntimeError(f"{name}: Rule resizer did not run:\n{out_after}")
            sta_before = run([LSTA, "-q", "-corner", "slow", "-period", "10000", before_v])
            sta_after = run([LSTA, "-q", "-corner", "slow", "-period", "10000", after_v])
            p_before = parse_min_period(sta_before)
            p_after = parse_min_period(sta_after)
            if p_after >= p_before:
                raise RuntimeError(f"{name}: expected min_period to drop ({p_before:.2f} -> {p_after:.2f} ps)")
            if "Design rules:" in sta_after:
                raise RuntimeError(f"{name}: unexpected design-rule violation after resize:\n{sta_after}")
            gain = (p_before / p_after - 1.0) * 100.0
            print(f"  {name}: {p_before:.1f} -> {p_after:.1f} ps (+{gain:.1f}% Fmax), 0 violations, SAT PASS")
        check_buffer_grouping(tmp)
    print("rule resizer verified")


if __name__ == "__main__":
    main()
