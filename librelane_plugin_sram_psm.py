"""
LibreLane plugin: the IHP SRAM macros' Metal4 as their GDS has it, for the power-grid analysis only.

Each IHP SRAM's LEF has a Metal4 obstruction across its power columns, between the VDD! and
VDDARRAY! bars (the band y 39.085..45.205 of RM_IHPSG13_1P_256x16_c2_bm_bist); the macro's GDS
has no Metal4 there. A VPWR stripe that powers both bars has to cross that band: Tiny Tapeout's
Project.ExtendPowerStripes puts it there, and the precheck wants every stripe to run the full
height of the tile. From OpenROAD 26.4 (LibreLane 3.1.0rc1, Tiny Tapeout's ttihp27a action since
2026-12-08) the power-grid analysis (PSM) reports each such crossing as a short with the macro
(PSM-0043) and then fails its connectivity check (PSM-0069), which stops OpenROAD.IRDropReport:
Tiny Tapeout's own ttihp-cmos5l-sram-example fails the same way on that release.

The macro views are not edited: routing, the streams, DRC and LVS all use the PDK's LEF and GDS.
These two steps bracket the flow's own OpenROAD.IRDropReport:

  Project.SramPsmView     (after OpenROAD.STAPostPNR) each SRAM instance gets a copy of its master
                          whose Metal4 obstruction is cut to the GDS's Metal4 (widened by the Metal4
                          spacing). The step fails if anything it removes lies on GDS metal.
  Project.SramPsmRestore  (after OpenROAD.IRDropReport) every instance goes back to its PDK master
                          and the copies are deleted.

Nothing between them reads the obstruction: IRDropReport is the only step in between.
"""
import json
import os
import re
from decimal import Decimal

from librelane.config import Variable
from librelane.logging import info
from librelane.steps import Step
from librelane.steps.odb import OdbpyStep

HERE = os.path.dirname(os.path.abspath(__file__))
SCRIPT = os.path.join(HERE, "odb_sram_psm.py")
DBU = 1000


def is_ihp_sram(name, macro):
    return name.startswith("RM_IHPSG13_") and any("sram" in str(f) for f in macro.lef)


def metal4_obs(lef_text, name):
    """The Metal4 RECTs of MACRO name's OBS, in um."""
    m = re.search(r"^MACRO\s+%s\b.*?^END\s+%s\b" % (re.escape(name), re.escape(name)), lef_text, re.S | re.M)
    if not m:
        raise ValueError("no MACRO %s" % name)
    o = re.search(r"^\s*OBS\b(.*?)^\s*END\s*$", m.group(0), re.S | re.M)
    rects, layer = [], None
    for ln in (o.group(1) if o else "").splitlines():
        w = ln.replace(";", " ").split()
        if w[:1] == ["LAYER"]:
            layer = w[1]
        elif w[:1] == ["RECT"] and layer == "Metal4":
            rects.append(tuple(float(v) for v in w[1:5]))
        elif w and layer == "Metal4" and w[0] != "RECT":
            raise ValueError("%s: Metal4 OBS has a %s statement; only RECT is handled" % (name, w[0]))
    return rects


def cut(name, lef, gds, layer, spacing):
    """The Metal4 OBS of name cut to its GDS Metal4 widened by spacing: (rects in DBU, figures)."""
    import klayout.db as kdb

    ly = kdb.Layout()
    ly.read(gds)
    cell = ly.cell(name) or ly.top_cell()
    metal = kdb.Region(cell.begin_shapes_rec(ly.layer(*layer))).merged()
    if abs(ly.dbu * DBU - 1) > 1e-9:
        metal = metal.transformed(kdb.ICplxTrans(ly.dbu * DBU))
    obs = kdb.Region()
    for x0, y0, x1, y1 in metal4_obs(open(lef).read(), name):
        obs.insert(kdb.Box(*(int(round(v * DBU)) for v in (x0, y0, x1, y1))))
    obs.merge()
    keep = (obs & metal.sized(int(round(spacing * DBU)))).merged()
    removed = obs - keep
    rects = []
    for poly in keep.each():
        for t in poly.decompose_trapezoids(kdb.Polygon.TD_htrapezoids):
            b = t.bbox()
            if kdb.Polygon(b).area() != t.area():
                raise ValueError("%s: a non-rectangular piece after the cut at %s" % (name, b))
            rects.append([b.left, b.bottom, b.right, b.top])
    um2 = lambda r: r.area() / DBU / DBU
    return rects, {"before_um2": round(um2(obs), 3), "after_um2": round(um2(keep), 3),
                   "removed_um2": round(um2(removed), 3),
                   "removed_on_metal_um2": round(um2(removed & metal), 6), "rects": len(rects)}


@Step.factory.register()
class SramPsmView(OdbpyStep):
    id = "Project.SramPsmView"
    name = "IHP SRAM Metal4 as in its GDS, for the power-grid analysis"

    config_vars = [
        Variable("SRAM_PSM_LAYER", str, "The layer whose obstruction is cut to the GDS.", default="Metal4"),
        Variable("SRAM_PSM_GDS_LAYER", str, "That layer's GDS layer/datatype.", default="50/0"),
        Variable("SRAM_PSM_SPACING", Decimal, "Kept around the GDS metal (the layer's minimum spacing).", units="µm", default=Decimal("0.21")),
    ]

    def get_script_path(self):
        return SCRIPT

    def get_command(self):
        return super().get_command() + ["--mode", "apply", "--layer", self.config["SRAM_PSM_LAYER"],
                                        "--cuts", os.path.join(self.step_dir, "sram_obs.json")]

    def run(self, state_in, **kwargs):
        layer = tuple(int(v) for v in self.config["SRAM_PSM_GDS_LAYER"].split("/"))
        cuts, figures = {}, {}
        for name, macro in (self.config["MACROS"] or {}).items():
            if not is_ihp_sram(name, macro):
                continue
            cuts[name], figures[name] = cut(name, str(macro.lef[0]), str(macro.gds[0]), layer, float(self.config["SRAM_PSM_SPACING"]))
            info("%s: %s obstruction %.1f -> %.1f um2 (%d rects), %.6f um2 of the removed part on GDS metal" % (
                name, self.config["SRAM_PSM_LAYER"], figures[name]["before_um2"], figures[name]["after_um2"],
                figures[name]["rects"], figures[name]["removed_on_metal_um2"]))
        json.dump(cuts, open(os.path.join(self.step_dir, "sram_obs.json"), "w"))
        json.dump(figures, open(os.path.join(self.step_dir, "sram_obs_figures.json"), "w"), indent=1)
        bad = [n for n, f in figures.items() if f["removed_on_metal_um2"] != 0]
        if bad:
            self.err("the cut would remove obstruction over GDS metal in %s" % ", ".join(bad))
            raise RuntimeError("Project.SramPsmView: obstruction over metal in %s" % ", ".join(bad))
        return super().run(state_in, **kwargs)


@Step.factory.register()
class SramPsmRestore(OdbpyStep):
    id = "Project.SramPsmRestore"
    name = "IHP SRAM instances back on their PDK masters"

    def get_script_path(self):
        return SCRIPT

    def get_command(self):
        return super().get_command() + ["--mode", "restore"]
