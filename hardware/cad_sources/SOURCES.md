# Third-party CAD sources

Downloaded 16 Dec 2026 with the project owner's approval. Treat as untrusted input; use for dimensions only.

| File | Source | Size | Notes |
|---|---|---|---|
| `espressif_esp32s3_devkitc1/DXF_ESP32-S3-DevKitC-1_V1.1_20220429.dxf` | https://dl.espressif.com/dl/schematics/esp_idf/DXF_ESP32-S3-DevKitC-1_V1.1_20220429.dxf (linked from the v1.1 user guide) | 743,753 bytes | 2D board outline, AutoCAD DXF 2013 |
| `espressif_esp32s3_devkitc1/DXF_ESP32-S3-DevKitC-1_V1.1_20220429.pdf` | same folder on dl.espressif.com | 124,348 bytes | dimensioned drawing of the same board |

Dimensions read from the drawing: board 25.40 mm wide, 62.74 mm long, 2.54 mm header pitch, 1.27 mm antenna keep-out offsets, 8.00 mm for the USB end. The drawing gives no board thickness or component heights.

**Licence: [VERIFY].** The title block of the drawing says "Proprietary". Do not commit or redistribute these files in the public repository until the terms are checked; re-download from the source instead.

## Espressif KiCad libraries (downloaded 17 Dec 2026, approved by the project owner)

Source: https://github.com/espressif/kicad-libraries (branch `main`, raw files). Licence: CC-BY-SA 4.0, with Espressif's exception that designs using the libraries are not treated as adapted material (full text in `espressif_kicad_libs/LICENSE.md`). Attribution is required if the files are redistributed.

| File | Size | Notes |
|---|---|---|
| `espressif_kicad_libs/ESP32-S3-DevKitC.kicad_mod` | 16,642 bytes | footprint of the DevKitC board (no 3D model of the dev board exists in this repository) |
| `espressif_kicad_libs/Espressif.kicad_sym` | 959,325 bytes | symbol library, all Espressif parts |
| `espressif_kicad_libs/ESP32-S3-WROOM-1.STEP` | 6,225,940 bytes | 3D model of the bare ESP32-S3-WROOM-1 module (file header says ESP32-S3-WROOM-1_20211021.STEP) |
