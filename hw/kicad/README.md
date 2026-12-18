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
  tri-state (tied for 4-wire SPI), TPS259472A and TPS2553DBV (pins from their datasheets), footprints
  `Bosch_LGA-10_2x2mm_P0.5mm` (land pattern from the same datasheet, fig. 32),
  `Texas_RPW0010A_VQFN-HR-10_2x2mm` (TI drawing 4225183), the USB-C receptacle with 1.4 mm front slots,
  `microSD_HRO_TF-01A` (HRO drawing, LCSC C91145) and `MountingHole_4.0mm_Grommet`.
- Once layout starts in the PCB editor, the schematic stays generated; the board is updated from it
  with "Update PCB from Schematic".
- **The routed board is the master; do not run `gen/pcb.py` on it.** After a part change: `build.py`, export the netlist
  (`kicad-cli sch export netlist -o hw/kicad/fc_rev_a.net ...`), then `gen/power.py` (written for the 2026-12-18 change: it brings
  footprints up to the netlist and lays the locked power copper), `gen/ripup.py`, `gen/fab.py`, and the three `gen/check_*.py`.
