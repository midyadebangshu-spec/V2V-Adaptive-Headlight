"""Write sym-lib-table, fp-lib-table and a project file next to the schematics, using KiCad's own library variables."""
import re, sys, os
d = os.path.dirname(os.path.abspath(__file__))
sym, fp = set(), set()
for f in sys.argv[1:]:
    t = open(os.path.join(d, f)).read()
    sym |= set(re.findall(r'\(lib_id "([^":]+):', t)); fp |= set(re.findall(r'\(property "Footprint" "([^":"]+):', t))
sym.discard("V2V_BLOCK"); fp.discard("V2V_Parts")
open(os.path.join(d, "sym-lib-table"), "w").write("(sym_lib_table\n  (version 7)\n" + "".join(
    f'  (lib (name "{n}")(type "KiCad")(uri "${{KICAD10_SYMBOL_DIR}}/{n}.kicad_sym")(options "")(descr ""))\n' for n in sorted(sym)) + ")\n")
open(os.path.join(d, "fp-lib-table"), "w").write("(fp_lib_table\n  (version 7)\n" + "".join(
    f'  (lib (name "{n}")(type "KiCad")(uri "${{KICAD10_FOOTPRINT_DIR}}/{n}.pretty")(options "")(descr ""))\n' for n in sorted(fp)) + '  (lib (name "V2V_Parts")(type "KiCad")(uri "${KIPRJMOD}/V2V_Parts.pretty")(options "")(descr "project placeholders"))\n' + ")\n")
print("symbol libs", len(sym), "footprint libs", len(fp))
