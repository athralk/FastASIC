"""Export the routed DEF and optionally render full and close-up views for fastflow.sh."""

import re
import sys
from pathlib import Path

import klayout.db as db


def write_gds(pdk, stem):
    ref = pdk / "libs.ref"
    tech = pdk / "libs.tech/klayout/tech"
    routed = Path(stem + ".routed.def")
    srams = sorted(set(re.findall(r"RM_IHPSG13_[A-Za-z0-9_]+", routed.read_text())))
    opt = db.LoadLayoutOptions()
    cfg = opt.lefdef_config
    cfg.map_file = str(tech / "sg13cmos5l.map")
    cfg.lef_files = [
        str(ref / "sg13cmos5l_stdcell/lef/sg13cmos5l_tech.lef"),
        str(ref / "sg13cmos5l_stdcell/lef/sg13cmos5l_stdcell.lef"),
    ] + [str(ref / f"sg13cmos5l_sram/lef/{m}.lef") for m in srams]
    cfg.macro_layout_files = [
        str(ref / "sg13cmos5l_stdcell/gds/sg13cmos5l_stdcell.gds"),
    ] + [str(ref / f"sg13cmos5l_sram/gds/{m}.gds") for m in srams]
    cfg.macro_resolution_mode = 2
    cfg.read_lef_with_def = False
    layout = db.Layout()
    layout.read(str(routed), opt)
    layout.write(stem + ".gds")
    top = layout.top_cell()
    b = top.dbbox()
    print(f"GDS {top.name}: {b.width():.1f} x {b.height():.1f} um, "
          f"{sum(1 for _ in top.each_inst())} instances -> {stem}.gds")
    return layout


def render(pdk, stem, layout=None, *, full=False, zoom=False):
    import klayout.lay as lay

    view = lay.LayoutView()
    if layout is None:
        view.load_layout(stem + ".gds", True)
    else:
        # The view takes ownership of the layout. Use one view for both
        # images when rendering serially.
        view.show_layout(layout, True)
    view.load_layer_props(str(pdk / "libs.tech/klayout/tech/sg13cmos5l.lyp"))
    view.max_hier()
    view.set_config("background-color", "#0d1117")
    view.set_config("grid-visible", "false")
    view.set_config("text-visible", "false")
    view.zoom_fit()
    b = view.cellview(0).cell.dbbox()
    if full:
        height = max(1200, round(2600 * b.height() / max(b.width(), 1.0)))
        view.save_image_with_options(stem + ".png", 2600, height, 0, 2, 0, db.DBox(), False)
    if zoom:
        c = b.center()
        h = min(80.0, min(b.width(), b.height()) * 0.2)
        box = db.DBox(c.x - h, c.y - h * 0.75, c.x + h, c.y + h * 0.75)
        view.save_image_with_options(stem + ".zoom.png", 2400, 1800, 0, 2, 0, box, False)


def main():
    root, stem, previews, jobs = sys.argv[1:]
    pdk = Path(root) / "ihp-sg13cmos5l"
    layout = write_gds(pdk, stem)
    if int(previews) == 0:
        return
    if int(jobs) > 1:
        # Keep KLayout views in independent processes. Only the zoom worker
        # needs to load the written GDS, the full view can reuse the DEF layout.
        from concurrent.futures import ProcessPoolExecutor
        from multiprocessing import get_context

        with ProcessPoolExecutor(max_workers=1, mp_context=get_context("spawn")) as pool:
            zoom = pool.submit(render, pdk, stem, zoom=True)
            render(pdk, stem, layout, full=True)
            zoom.result()
    else:
        render(pdk, stem, layout, full=True, zoom=True)
    print(f"PNGs -> {stem}.png, {stem}.zoom.png")


if __name__ == "__main__":
    main()
