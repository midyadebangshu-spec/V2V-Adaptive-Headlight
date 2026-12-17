import FreeCAD, Part
s = Part.read("/home/deb/V2V Headlight Module/hardware/cad_sources/espressif_kicad_libs/ESP32-S3-WROOM-1.STEP")
b = s.BoundBox
print("BBOX x %.2f y %.2f z %.2f mm; valid=%s solids=%d" % (b.XLength, b.YLength, b.ZLength, s.isValid(), len(s.Solids)))
