"""Tiny schematic generator on top of kiutils (pip install kiutils; not in requirements.txt).

Parts are placed at fixed positions; every connection is made by a net label or power symbol sitting
exactly on a pin tip, so no wires are drawn. Symbols come from the KiCad standard libraries (path in
KICAD_SYMBOLS) or are built here for parts the libraries lack (clearly named BLOCK).
"""
import copy, os, uuid
from collections import defaultdict
from kiutils.schematic import Schematic
from kiutils.symbol import SymbolLib, Symbol, SymbolPin
from kiutils.items.common import Position, Property, Effects, Font, PageSettings, TitleBlock, Stroke, Justify
from kiutils.items.schitems import SchematicSymbol, LocalLabel, NoConnect, SymbolInstance, Text, Connection

KICAD_SYMBOLS = os.environ.get("KICAD_SYMBOLS", "")
_libcache = {}

def load_symbol(lib, name, libdir=None):
    libdir = libdir or KICAD_SYMBOLS
    path = f"{libdir}/{lib}.kicad_sym"
    if path not in _libcache:
        _libcache[path] = {s.entryName: s for s in SymbolLib.from_file(path).symbols}
    d = _libcache[path]
    s = copy.deepcopy(d[name])
    if s.extends:                       # flatten derived symbols (e.g. AMS1117-3.3 extends AP1117-15)
        base = copy.deepcopy(d[s.extends]); props = {p.key: p for p in s.properties}
        for p in base.properties:
            if p.key in props: p.value = props[p.key].value
        base.entryName = name; base.extends = None
        for u in base.units: u.entryName = name
        s = base
    s.libraryNickname = lib
    return s

def _eff(size=1.27, justify=None, hide=False):
    return Effects(font=Font(height=size, width=size), justify=justify or Justify(), hide=hide)

class Part:
    def __init__(self, sheet, sym, ref, x, y):
        self.sheet, self.sym, self.ref, self.x, self.y = sheet, sym, ref, x, y
        self.pins = {}
        for u in sym.units:
            for p in u.pins:
                self.pins.setdefault(p.name, []).append(p)
                self.pins[p.number] = [p]
    def tip(self, key, idx=0):
        p = self.pins[key][idx]
        return (round(self.x + p.position.X, 2), round(self.y - p.position.Y, 2), p.position.angle)

class Sheet:
    def __init__(self, title, comment=None, paper="A2"):
        self.sch = Schematic.create_new()
        self.sch.paper = PageSettings(paperSize=paper)
        self.sch.uuid = str(uuid.uuid4())
        self.sch.titleBlock = TitleBlock(title=title, date="2026-12-17", revision="draft",
                                         comments={1: comment or "Design-stage schematic. Not tested on hardware. Values marked TBD or [VERIFY] are placeholders."})
        self.counts = defaultdict(int); self.libs = {}; self.parts = []

    def add_lib(self, sym):
        lid = f"{sym.libraryNickname}:{sym.entryName}"
        if lid not in self.libs:
            for pr in sym.properties:
                if hasattr(pr, "showName"): pr.showName = False
            self.libs[lid] = sym; self.sch.libSymbols.append(sym)
        return lid

    def place(self, lib, name, prefix, value, x, y, footprint=None, sym=None, ref=None):
        sym = sym or load_symbol(lib, name)
        self.add_lib(sym)
        if ref is None:
            self.counts[prefix] += 1; ref = f"{prefix}{self.counts[prefix]}"
        s = SchematicSymbol(libraryNickname=sym.libraryNickname, entryName=sym.entryName,
                            position=Position(X=x, Y=y, angle=0), unit=1, inBom=True, onBoard=True, uuid=str(uuid.uuid4()))
        fp = footprint if footprint is not None else next((p.value for p in sym.properties if p.key == "Footprint"), "")
        ds = next((p.value for p in sym.properties if p.key == "Datasheet"), "")
        s.properties = [
            Property(key="Reference", value=ref, id=0, position=Position(X=x, Y=y - 2.54 * 0 - 0.0, angle=0), effects=_eff(hide=True)),
            Property(key="Value", value=value, id=1, position=Position(X=x, Y=y, angle=0), effects=_eff(hide=True)),
            Property(key="Footprint", value=fp or "", id=2, position=Position(X=x, Y=y, angle=0), effects=_eff(hide=True)),
            Property(key="Datasheet", value=ds or "", id=3, position=Position(X=x, Y=y, angle=0), effects=_eff(hide=True)),
        ]
        self.sch.schematicSymbols.append(s)
        self.sch.symbolInstances.append(SymbolInstance(path=f"/{s.uuid}", reference=ref, unit=1, value=value, footprint=fp or ""))
        part = Part(self, sym, ref, x, y); self.parts.append(part)
        # visible caption next to the symbol (reference + value) as plain text
        self.text(f"{ref}  {value}", x, y + self._body_half_height(sym) + 3.0, size=1.27)
        return part

    @staticmethod
    def _body_half_height(sym):
        ys = [abs(p.position.Y) for u in sym.units for p in u.pins] or [2.54]
        return max(ys) + 1.0

    def text(self, s, x, y, size=1.27):
        self.sch.texts.append(Text(text=s, position=Position(X=x, Y=y, angle=0), effects=_eff(size, Justify(horizontally="left")), uuid=str(uuid.uuid4())))

    def net(self, part, pin, name, idx=0):
        x, y, a = part.tip(pin, idx)
        if name in ("GND", "+5V", "+3V3", "+12V") or name.startswith("+"):
            self.power(name, x, y, a)
        else:
            lab_angle = (a + 180) % 360
            self.sch.labels.append(LocalLabel(text=name, position=Position(X=x, Y=y, angle=lab_angle), effects=_eff(), uuid=str(uuid.uuid4())))

    def power(self, name, x, y, a=None, flag=False):
        lib = "PWR_FLAG" if flag else name
        sym = load_symbol("power", lib, os.environ.get("KICAD_SYMBOLS"))
        if flag is False and name not in ("GND", "+5V", "+3V3", "+12V"):
            sym = copy.deepcopy(load_symbol("power", "+12V")); sym.entryName = name
            for p in sym.properties:
                if p.key == "Value": p.value = name
            for u in sym.units:
                pass
        self.add_lib(sym)
        self.counts["#PWR"] += 1; ref = f"#PWR0{self.counts['#PWR']:03d}"
        s = SchematicSymbol(libraryNickname=sym.libraryNickname, entryName=sym.entryName, position=Position(X=x, Y=y, angle=0),
                            unit=1, inBom=False, onBoard=False, uuid=str(uuid.uuid4()))
        s.properties = [Property(key="Reference", value=ref, id=0, position=Position(X=x, Y=y, angle=0), effects=_eff(hide=True)),
                        Property(key="Value", value=("PWR_FLAG" if flag else name), id=1, position=Position(X=x, Y=y - 2.0, angle=0), effects=_eff()),
                        Property(key="Footprint", value="", id=2, position=Position(X=x, Y=y, angle=0), effects=_eff(hide=True)),
                        Property(key="Datasheet", value="", id=3, position=Position(X=x, Y=y, angle=0), effects=_eff(hide=True))]
        self.sch.schematicSymbols.append(s)
        self.sch.symbolInstances.append(SymbolInstance(path=f"/{s.uuid}", reference=ref, unit=1, value=("PWR_FLAG" if flag else name), footprint=""))

    def flag(self, part, pin, idx=0):
        x, y, a = part.tip(pin, idx); self.power("PWR_FLAG", x, y, a, flag=True)

    def nc(self, part, pin, idx=0):
        x, y, a = part.tip(pin, idx)
        self.sch.noConnects.append(NoConnect(position=Position(X=x, Y=y), uuid=str(uuid.uuid4())))

    def save(self, path):
        self.sch.to_file(path)

def block_symbol(name, pins, w=30.48, ref_prefix="U", description=""):
    """Rectangular block symbol. pins: list of (number, name, side 'L'|'R', electrical type). Pitch 2.54 mm.
    Named BLOCK so nobody mistakes it for a pin-accurate part."""
    from kiutils.items.syitems import SyRect
    from kiutils.items.common import Fill as SyFill
    from kiutils.items.common import Position as P
    left = [p for p in pins if p[2] == "L"]; right = [p for p in pins if p[2] == "R"]
    n = max(len(left), len(right), 1); h = 2.54 * (n + 1)
    s = Symbol(entryName=name, libraryNickname="V2V_BLOCK", inBom=True, onBoard=True)
    s.properties = [Property(key="Reference", value=ref_prefix, id=0, position=P(X=0, Y=h / 2 + 1.27, angle=0), effects=_eff()),
                    Property(key="Value", value=name, id=1, position=P(X=0, Y=-h / 2 - 1.27, angle=0), effects=_eff()),
                    Property(key="Footprint", value="", id=2, position=P(X=0, Y=0, angle=0), effects=_eff(hide=True)),
                    Property(key="Datasheet", value="", id=3, position=P(X=0, Y=0, angle=0), effects=_eff(hide=True)),
                    Property(key="Description", value=description, id=4, position=P(X=0, Y=0, angle=0), effects=_eff(hide=True))]
    u0 = Symbol(entryName=name, unitId=0, styleId=1)
    u0.graphicItems = [SyRect(start=P(X=-w / 2, Y=h / 2), end=P(X=w / 2, Y=-h / 2), stroke=Stroke(width=0.254, type="default"), fill=SyFill(type="background"))]
    u1 = Symbol(entryName=name, unitId=1, styleId=1)
    for side, lst, xx, ang in (("L", left, -w / 2 - 5.08, 0), ("R", right, w / 2 + 5.08, 180)):
        for i, (num, pname, _, etype) in enumerate(lst):
            y = h / 2 - 2.54 * (i + 1)
            u1.pins.append(SymbolPin(electricalType=etype, graphicalStyle="line", position=P(X=xx, Y=y, angle=ang), length=5.08,
                                     name=pname, nameEffects=_eff(), number=str(num), numberEffects=_eff()))
    s.units = [u0, u1]
    return s
