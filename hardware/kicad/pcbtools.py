"""Helpers run inside KiCad's Python (flatpak): read a KiCad XML netlist, load real footprints, assign nets."""
import os, re, xml.etree.ElementTree as ET
import pcbnew
FPDIR = os.environ["V2V_FPDIR"]; HERE = os.path.dirname(os.path.abspath(__file__))
def netlist(path):
    r = ET.parse(path).getroot()
    comps = {}
    for c in r.find("components"):
        comps[c.get("ref")] = dict(value=(c.findtext("value") or ""), fp=(c.findtext("footprint") or ""))
    nets = {}
    for n in r.find("nets"):
        nets[n.get("name")] = [(nd.get("ref"), nd.get("pin")) for nd in n.findall("node")]
    return comps, nets
_IO = pcbnew.PCB_IO_KICAD_SEXPR()
def load_fp(fpid):
    lib, name = fpid.split(":")
    d = os.path.join(HERE, lib + ".pretty") if lib == "V2V_Parts" else os.path.join(FPDIR, lib + ".pretty")
    fp = _IO.FootprintLoad(d, name)
    if fp is None: raise SystemExit("missing footprint " + fpid)
    return fp
def mm(v): return pcbnew.FromMM(v)
