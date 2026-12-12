"""Exercise Tiny Tapeout -tt-template mode with SRAM macros (auto-placed, -macro-place, -macro-file)."""
import json
from pathlib import Path
import re
import subprocess
import sys
from tempfile import TemporaryDirectory


pnr = Path(sys.argv[1]).resolve()
netlist = Path(__file__).resolve().parents[2] / "bench/sta/netlists/sram_buffer.v"

PORTS = [
    ("clk", "INPUT"),
    ("rst_n", "INPUT"),
    ("we", "INPUT"),
    ("re", "INPUT"),
] + [(f"addr[{i}]", "INPUT") for i in range(10)] \
  + [(f"wdata[{i}]", "INPUT") for i in range(8)] \
  + [(f"rdata[{i}]", "OUTPUT") for i in range(8)] \
  + [(f"checksum[{i}]", "OUTPUT") for i in range(8)]

DIE_W, DIE_H = 480000, 453600


def make_template(path: Path):
    lines = [
        "VERSION 5.8 ;",
        "UNITS DISTANCE MICRONS 1000 ;",
        f"DIEAREA ( 0 0 ) ( {DIE_W} {DIE_H} ) ;",
        f"PINS {len(PORTS)} ;",
    ]
    for idx, (name, direction) in enumerate(PORTS):
        x = 24000 + idx * 3840
        lines.append(f"- {name} + NET {name} + DIRECTION {direction} + USE SIGNAL + PORT")
        lines.append(f"  + LAYER Metal4 ( -150 -500 ) ( 150 500 ) + PLACED ( {x} {DIE_H - 500} ) N ;")
    lines += [
        "END PINS",
        "SPECIALNETS 2 ;",
        "- VGND + USE GROUND ;",
        "- VPWR + USE POWER ;",
        "END SPECIALNETS",
        "END DESIGN",
    ]
    path.write_text("\n".join(lines) + "\n")


def check_tt_sram_def(text: str, expect_macro=None):
    assert f"DIEAREA ( 0 0 ) ( {DIE_W} {DIE_H} )" in text
    special = text.partition("SPECIALNETS 2 ;")[2].partition("END SPECIALNETS")[0]
    pins = text.partition(f"\nPINS {len(PORTS) + 2} ;")[2].partition("END PINS")[0]
    assert "TopMetal" not in special and "TopVia" not in special
    assert "TopMetal" not in pins and "TopVia" not in pins
    # Every SRAM supply pin joins the tile supply nets
    for supply, expected_pins in (("VPWR", ("VDD", "VDD!", "VDDARRAY!")), ("VGND", ("VSS", "VSS!"))):
        net_sec = re.search(rf"- {supply} (.*?)\+ USE", special, re.S)[1]
        for pin in expected_pins:
            assert f"( * {pin} )" in net_sec, f"missing {pin} on {supply}"
    # Every exported VPWR/VGND port must satisfy TT pin_check rules (Metal4, width >= 2.2 um,
    # bottom <= 10 um, top within 10 um of die top)
    sig_boxes = []
    for name, _ in PORTS:
        m = re.search(
            rf"- {re.escape(name)} \+ NET {re.escape(name)} .*?"
            r"\+ LAYER (\S+) \( (-?\d+) (-?\d+) \) \( (-?\d+) (-?\d+) \)\s+"
            r"\+ FIXED \( (-?\d+) (-?\d+) \) N ;",
            pins,
            re.S,
        )
        assert m, f"missing signal pin {name}"
        layer, x0, y0, x1, y1, px, py = m.group(1), *map(int, m.groups()[1:])
        sig_boxes.append((layer, px + x0, py + y0, px + x1, py + y1))
    for supply in ("VPWR", "VGND"):
        pin_block = re.search(rf"- {supply} \+ NET {supply} .*?;", pins, re.S)[0]
        ports = re.findall(
            r"\+ PORT \+ LAYER (\S+) \( (-?\d+) (-?\d+) \) \( (-?\d+) (-?\d+) \) \+ FIXED \( (-?\d+) (-?\d+) \) N",
            pin_block,
        )
        assert ports, f"no exported ports for {supply}"
        for layer, x0, y0, x1, y1, px, py in ports:
            x0, y0, x1, y1, px, py = map(int, (x0, y0, x1, y1, px, py))
            lx, by, rx, ty = px + x0, py + y0, px + x1, py + y1
            assert layer == "Metal4", f"{supply} port on {layer}"
            assert rx - lx >= 2200, f"{supply} port too narrow: {rx - lx}"
            assert by <= 10000 and DIE_H - ty <= 10000, f"{supply} port not full-height: {by}..{ty}"
            for sl, sx0, sy0, sx1, sy1 in sig_boxes:
                if sl == layer:
                    assert rx < sx0 or sx1 < lx or ty < sy0 or sy1 < by, f"{supply} port overlaps signal pin"
    if expect_macro is not None:
        x_dbu, y_dbu, orient = expect_macro
        assert f"- u_mem RM_IHPSG13_1P_1024x8_c2_bm_bist + FIXED ( {x_dbu} {y_dbu} ) {orient} ;" in text


with TemporaryDirectory() as tmp:
    work = Path(tmp)
    template = work / "tile.def"
    make_template(template)

    # 1. Auto-placed SRAM in TT tile, full detailed routing
    auto_def = work / "auto.def"
    out = subprocess.run(
        [str(pnr), "-tt-template", str(template), "-droute", "-o", str(auto_def), str(netlist)],
        check=True, capture_output=True, text=True,
    )
    assert "0 conflicts, 0 unconnected nets, 0 pins without access" in out.stdout
    check_tt_sram_def(auto_def.read_text())

    # 2. Explicit -macro-place with FN orientation, full detailed routing
    fn_def = work / "placed_fn.def"
    out = subprocess.run(
        [str(pnr), "-tt-template", str(template), "-macro-place", "u_mem", "180", "75.6", "FN",
         "-droute", "-o", str(fn_def), str(netlist)],
        check=True, capture_output=True, text=True,
    )
    assert "0 conflicts, 0 unconnected nets, 0 pins without access" in out.stdout
    check_tt_sram_def(fn_def.read_text(), expect_macro=(180000, 75600, "FN"))

    # 3. -macro-file with LibreLane config.json format
    cfg = work / "config.json"
    cfg.write_text(json.dumps({
        "DESIGN_NAME": "sram_buffer",
        "MACROS": {
            "RM_IHPSG13_1P_1024x8_c2_bm_bist": {
                "instances": {"u_mem": {"location": [160.32, 75.6], "orientation": "N"}}
            }
        },
    }))
    cfg_def = work / "placed_cfg.def"
    subprocess.run(
        [str(pnr), "-tt-template", str(template), "-macro-file", str(cfg),
         "-no-place", "-o", str(cfg_def), str(netlist)],
        check=True, stdout=subprocess.DEVNULL,
    )
    check_tt_sram_def(cfg_def.read_text(), expect_macro=(160320, 75600, "N"))

    # 4. -macro-file with plain text format
    txt = work / "macros.txt"
    txt.write_text("# comment\nu_mem 160.32 75.6 N\n")
    txt_def = work / "placed_txt.def"
    subprocess.run(
        [str(pnr), "-tt-template", str(template), "-macro-file", str(txt),
         "-no-place", "-o", str(txt_def), str(netlist)],
        check=True, stdout=subprocess.DEVNULL,
    )
    check_tt_sram_def(txt_def.read_text(), expect_macro=(160320, 75600, "N"))

    # 5. Unknown macro instance must fail cleanly
    bad = subprocess.run(
        [str(pnr), "-tt-template", str(template), "-macro-place", "nope", "100", "100", "N",
         "-no-place", str(netlist)],
        capture_output=True, text=True,
    )
    assert bad.returncode != 0 and "unknown block instance" in bad.stderr

print("TT SRAM macro tile verified")
