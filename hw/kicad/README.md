# FC rev A KiCad project

`fc_rev_a/` is generated: **edit `gen/design.py` (parts, values, connections), then run**

```powershell
C:\Users\colum\miniforge3\envs\drone-fc\python.exe -I hw\kicad\gen\build.py
```

and check it (from `hw/kicad/fc_rev_a`):

```powershell
& "C:\Program Files\KiCad\10.0\bin\kicad-cli.exe" sch erc --format json -o ..\erc.json fc_rev_a.kicad_sch
& "C:\Program Files\KiCad\10.0\bin\kicad-cli.exe" sch export pdf -o ..\fc_rev_a_schematic.pdf fc_rev_a.kicad_sch
```

- Sources: `docs/FC_HARDWARE.md` (decisions) and `hw/pinmap.csv` (MCU pins, read directly).
- Pins are connected by net labels on each pin end (no wires), so the netlist is exactly `design.py`;
  placement is a row packing per sheet (MCU, Power, Sensors, Connectors).
- Project library `fc_rev_a`: BMP581 symbol (BST-BMP581-DS004-13 table 28), BMI088 with SDO1/SDO2
  tri-state (tied for 4-wire SPI), LM66100 with ST passive (tied to GND), footprints
  `Bosch_LGA-10_2x2mm_P0.5mm` (land pattern from the same datasheet, fig. 32),
  `microSD_HRO_TF-01A` (HRO drawing, LCSC C91145) and `MountingHole_4.0mm_Grommet`.
- Once layout starts in the PCB editor, the schematic stays generated; the board is updated from it
  with "Update PCB from Schematic".
