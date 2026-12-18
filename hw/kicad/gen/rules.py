"""Design rules and net classes for JLCPCB 4-layer (JLC04161H-7628), written into fc_rev_a.kicad_pro.

Run after KiCad has created the full project file (any kicad-cli run does). Values are kept at or
above JLCPCB's standard 4-layer capability, not at its limits.
"""
import json
from pathlib import Path

PRO = Path(__file__).resolve().parents[1] / 'fc_rev_a' / 'fc_rev_a.kicad_pro'

RULES = dict(min_clearance=0.1, min_track_width=0.1, min_copper_edge_clearance=0.3,
             min_hole_clearance=0.25, min_hole_to_hole=0.25, min_through_hole_diameter=0.3,
             min_via_diameter=0.5, min_via_annular_width=0.1)

BASE = dict(bus_width=12, diff_pair_gap=0.2, diff_pair_via_gap=0.25, diff_pair_width=0.2, line_style=0,
            microvia_diameter=0.3, microvia_drill=0.1, pcb_color='rgba(0, 0, 0, 0.000)',
            schematic_color='rgba(0, 0, 0, 0.000)', tuning_profile='', via_diameter=0.6, via_drill=0.3,
            wire_width=6)
CLASSES = [
    dict(BASE, name='Default', clearance=0.15, track_width=0.15, priority=2147483647),
    # supply rails and their returns into pours; 0.5 mm carries ~1.5 A on 1 oz outer copper
    dict(BASE, name='Power', clearance=0.2, track_width=0.5, priority=0),
    # GND and 3V3 have planes (In1, In2): short 0.25 mm stubs from pads to vias, fine-pitch friendly
    dict(BASE, name='Plane', clearance=0.15, track_width=0.25, priority=3),
    # 6S battery sense: only J_ESC pin 2 to the 100k, extra clearance for 25 V
    dict(BASE, name='HV', clearance=0.3, track_width=0.25, priority=1),
    # USB 2.0 full speed (the H743's internal FS PHY, 12 Mbit/s): routed as a pair, impedance not critical
    dict(BASE, name='USB', clearance=0.15, track_width=0.2, diff_pair_width=0.2, diff_pair_gap=0.2, priority=2),
]
# patterns match the full net name, which carries the sheet path for sheet-local nets
PATTERNS = [('Power', p) for p in ('/Power/5V_IN', '5V_MAIN', '5V_EXT1', '5V_EXT2', '3V3_SYNC', '/Power/VBUS', '/Power/BUCK_SW',
                                   '/Connectors/VJET12')] + \
           [('Plane', 'GND'), ('Plane', '3V3')] + \
           [('HV', '/Connectors/VBAT_ESC'), ('USB', 'USB_D*')]


def main():
    d = json.loads(PRO.read_text(encoding='utf-8'))
    ds = d['board']['design_settings']
    ds['rules'].update(RULES)
    ds['track_widths'] = [0.0, 0.15, 0.2, 0.25, 0.4, 0.5, 0.8]
    ds['via_dimensions'] = [dict(diameter=0.0, drill=0.0), dict(diameter=0.6, drill=0.3), dict(diameter=0.8, drill=0.4)]
    ds['diff_pair_dimensions'] = [dict(gap=0.0, via_gap=0.0, width=0.0), dict(gap=0.2, via_gap=0.25, width=0.2)]
    ns = d['net_settings']
    ns['classes'] = CLASSES
    ns['netclass_patterns'] = [dict(netclass=c, pattern=p) for c, p in PATTERNS]
    PRO.write_text(json.dumps(d, indent=2) + '\n', encoding='utf-8')
    print('rules and net classes written to', PRO.name)


if __name__ == '__main__':
    main()
