# The odb half of librelane_plugin_sram_psm.py (which says why).
#
#   --mode apply --cuts sram_obs.json   each instance of a master named in the file goes onto a copy
#                                       of that master (name + SUFFIX, in the library LIB) whose
#                                       --layer obstruction is the file's rectangles (DBU, master
#                                       coordinates); everything else is copied as it is
#   --mode restore                      every instance on a copy goes back to its PDK master; the
#                                       copies and their library are deleted
import json
import sys

import click
import odb
from reader import click_odb

SUFFIX = "__psm_view"
LIB = "sram_psm_view"


def copy_master(lib, master, layer, rects):
    new = odb.dbMaster_create(lib, master.getName() + SUFFIX)
    new.setType(master.getType())
    new.setWidth(master.getWidth())
    new.setHeight(master.getHeight())
    x, y = master.getOrigin()
    new.setOrigin(x, y)
    if master.getSite() is not None:
        new.setSite(master.getSite())
    if master.getSymmetryX():
        new.setSymmetryX()
    if master.getSymmetryY():
        new.setSymmetryY()
    if master.getSymmetryR90():
        new.setSymmetryR90()
    for mt in master.getMTerms():
        nt = odb.dbMTerm_create(new, mt.getName(), mt.getIoType(), mt.getSigType())
        for mp in mt.getMPins():
            np_ = odb.dbMPin_create(nt)
            for b in mp.getGeometry():
                if b.getTechLayer() is None:
                    sys.exit("odb_sram_psm: %s/%s has a via in its pin; not handled" % (master.getName(), mt.getName()))
                odb.dbBox_create(np_, b.getTechLayer(), b.xMin(), b.yMin(), b.xMax(), b.yMax())
    for b in master.getObstructions():
        lyr = b.getTechLayer()
        if lyr is None:
            sys.exit("odb_sram_psm: %s has a via in its OBS; not handled" % master.getName())
        if lyr.getName() == layer.getName():
            continue
        odb.dbBox_create(new, lyr, b.xMin(), b.yMin(), b.xMax(), b.yMax())
    for x0, y0, x1, y1 in rects:
        odb.dbBox_create(new, layer, x0, y0, x1, y1)
    if master.getPolygonObstructions():
        sys.exit("odb_sram_psm: %s has polygon obstructions; not handled" % master.getName())
    new.setFrozen()
    if master.staCell() is not None:      # swapMaster asks STA for the new master's cell
        new.staSetCell(master.staCell())
    return new


@click.command()
@click.option("--mode", type=click.Choice(["apply", "restore"]), required=True)
@click.option("--layer", default="Metal4")
@click.option("--cuts", default=None, help="sram_obs.json from Project.SramPsmView")
@click_odb
def main(reader, mode, layer, cuts):
    db, block = reader.db, reader.block
    if mode == "apply":
        rects = json.load(open(cuts))
        tech_layer = reader.tech.findLayer(layer)
        lib = odb.dbLib_create(db, LIB, reader.tech, "/")
        copies = {}
        for inst in block.getInsts():
            m = inst.getMaster()
            if m.getName() not in rects:
                continue
            if m.getName() not in copies:
                copies[m.getName()] = copy_master(lib, m, tech_layer, rects[m.getName()])
            if not inst.swapMaster(copies[m.getName()]):
                sys.exit("odb_sram_psm: swapMaster failed for %s" % inst.getName())
            print("[INFO] %s: %s -> %s (%d %s obstruction rects)" % (inst.getName(), m.getName(), copies[m.getName()].getName(), len(rects[m.getName()]), layer))
        missing = set(rects) - set(copies)
        if missing:
            print("[WARNING] no instance of %s" % ", ".join(sorted(missing)))
    else:
        lib = db.findLib(LIB)
        if lib is None:
            sys.exit("odb_sram_psm: no library %s: Project.SramPsmView did not run before this step" % LIB)
        for inst in block.getInsts():
            m = inst.getMaster()
            if m.getLib().getName() != LIB:
                continue
            orig = db.findMaster(m.getName()[: -len(SUFFIX)])
            if orig is None or orig.getLib().getName() == LIB or not inst.swapMaster(orig):
                sys.exit("odb_sram_psm: cannot put %s back on %s" % (inst.getName(), m.getName()[: -len(SUFFIX)]))
            print("[INFO] %s: back on %s" % (inst.getName(), orig.getName()))
        for m in list(lib.getMasters()):
            odb.dbMaster_destroy(m)
        odb.dbLib_destroy(lib)


if __name__ == "__main__":
    main()
