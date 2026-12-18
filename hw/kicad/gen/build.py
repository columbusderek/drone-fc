"""Writes the FC rev A KiCad project (hw/kicad/fc_rev_a/) from design.py.

    python hw/kicad/gen/build.py

Connections are made with net labels on each pin end (no wires), so the netlist is exactly
design.py. Placement is a simple row packing per sheet: readable, not pretty. Re-running
regenerates the schematic files (uuids are derived from refs, so they stay stable).
"""
import hashlib
import re
import sys
import uuid
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
import design  # noqa: E402
from sexpr import Q, dump, find, first, parse, pins, symbol_def  # noqa: E402

OUT = Path(__file__).resolve().parents[1] / 'fc_rev_a'
PROJECT = 'fc_rev_a'
SHEET_FILES = {'MCU': 'mcu.kicad_sch', 'Power': 'power.kicad_sch', 'Sensors': 'sensors.kicad_sch',
               'Connectors': 'connectors.kicad_sch'}
ROTATE = {'Device:R', 'Device:C', 'Device:L', 'Device:FerriteBead_Small', 'Device:Polyfuse'}


def uid(*key):
    return Q(str(uuid.UUID(hashlib.md5('/'.join(map(str, key)).encode()).hexdigest())))


def font(justify=None, hide=False):
    e = ['effects', ['font', ['size', '1.27', '1.27']]]
    if justify:
        e.append(['justify'] + justify.split())
    if hide:
        e.append(['hide', 'yes'])
    return e


def f(v):
    s = f'{v:.4f}'.rstrip('0').rstrip('.')
    return '0' if s in ('-0', '') else s


# ------------------------------------------------------------------ project symbol library
BMP581_PINS = [  # number, name, type, side, slot
    ('10', 'VDD', 'power_in', 'L', 0), ('1', 'VDDIO', 'power_in', 'L', 1), ('6', 'CSB', 'input', 'L', 3),
    ('2', 'SCK', 'input', 'L', 4), ('4', 'SDI', 'bidirectional', 'L', 5), ('5', 'SDO', 'output', 'R', 4),
    ('7', 'INT', 'output', 'R', 5), ('3', 'VSS', 'power_in', 'B', -1), ('8', 'VSS', 'power_in', 'B', 0),
    ('9', 'VSS', 'power_in', 'B', 1)]


def project_library():
    body = ['symbol', Q('BMP581_0_1'),
            ['rectangle', ['start', '-7.62', '7.62'], ['end', '7.62', '-7.62'],
             ['stroke', ['width', '0.254'], ['type', 'default']], ['fill', ['type', 'background']]]]
    pl = ['symbol', Q('BMP581_1_1')]
    for num, name, typ, side, slot in BMP581_PINS:
        if side == 'L':
            at = ['at', '-10.16', f(5.08 - 2.54 * slot), '0']
        elif side == 'R':
            at = ['at', '10.16', f(5.08 - 2.54 * slot), '180']
        else:
            at = ['at', f(2.54 * slot), '-10.16', '90']
        pl.append(['pin', typ, 'line', at, ['length', '2.54'], ['name', Q(name), font()], ['number', Q(num), font()]])
    sym = ['symbol', Q('BMP581'), ['exclude_from_sim', 'no'], ['in_bom', 'yes'], ['on_board', 'yes'],
           ['property', Q('Reference'), Q('U'), ['at', '0', '8.89', '0'], font()],
           ['property', Q('Value'), Q('BMP581'), ['at', '0', '-12.7', '0'], font()],
           ['property', Q('Footprint'), Q('fc_rev_a:Bosch_LGA-10_2x2mm_P0.5mm'), ['at', '0', '0', '0'], font(hide=True)],
           ['property', Q('Datasheet'), Q('https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmp581-ds004.pdf'),
            ['at', '0', '0', '0'], font(hide=True)],
           ['property', Q('Description'), Q('Barometric pressure sensor, SPI/I2C/I3C, LGA-10 2x2 mm (pins: BST-BMP581-DS004-13 table 28)'),
            ['at', '0', '0', '0'], font(hide=True)],
           body, pl]
    # BMI088: KiCad's symbol with SDO1/SDO2 as tri-state (each is high-impedance while its CSB is
    # high, so tying them is Bosch's 4-wire SPI connection; ERC would flag two plain outputs).
    bmi = symbol_def('Sensor_Motion:BMI088')
    bmi[1] = Q('BMI088')
    for sub in find(bmi, 'symbol'):
        for p in find(sub, 'pin'):
            if str(first(p, 'number')[1]) in ('10', '15'):
                p[1] = 'tri_state'
    # LM66100: ST is open-drain and the datasheet ties it to GND when unused; passive here so ERC
    # does not call that a pin conflict with the GND power flag.
    lm = symbol_def('Power_Management:LM66100DCK')
    lm[1] = Q('LM66100DCK')
    for sub in find(lm, 'symbol'):
        for p in find(sub, 'pin'):
            if str(first(p, 'number')[1]) == '5':
                p[1] = 'passive'
    return ['kicad_symbol_lib', ['version', '20241209'], ['generator', Q('fc_gen')], sym, bmi, lm]


# ------------------------------------------------------------------ build
def main():
    OUT.mkdir(parents=True, exist_ok=True)
    lib = project_library()
    (OUT / f'{PROJECT}.kicad_sym').write_text(dump(lib) + '\n', encoding='utf-8')
    extra = {'fc_rev_a': lib}

    root_uuid = uid('root')
    sheet_uuid = {s: uid('sheet', s) for s in design.SHEETS}

    # References and per-part pin->net.
    counters, parts = {}, []
    for sname, plist in design.SHEETS.items():
        for p in plist:
            pre = p['prefix']
            counters[pre] = counters.get(pre, 0) + 1
            ref = f'{pre}{counters[pre]:02d}' if pre.startswith('#') else f'{pre}{counters[pre]}'
            sym = symbol_def(p['lib_id'], extra)
            ps = pins(sym)
            if '__by_name__' in p['pins']:
                nets = {}
                for num, name, *_ in ps:
                    n = (design.MCU_PINS['by_number'].get(num) or design.MCU_PINS['mcu'].get(name)
                         or design.MCU_PINS['power'].get(name))
                    if n:
                        nets[num] = n
            else:
                nets = dict(p['pins'])
                nums = {num for num, *_ in ps}
                bad = set(nets) - nums
                if bad:
                    raise SystemExit(f'{ref} {p["lib_id"]}: no pin(s) {sorted(bad)}')
            parts.append(dict(p, ref=ref, sheet=sname, sym=sym, pinlist=ps, nets=nets))

    net_sheets = {}
    for p in parts:
        for n in p['nets'].values():
            net_sheets.setdefault(n, set()).add(p['sheet'])

    for sname in design.SHEETS:
        write_sheet(sname, [p for p in parts if p['sheet'] == sname], net_sheets, root_uuid, sheet_uuid[sname])
    write_root(root_uuid, sheet_uuid)
    (OUT / 'sym-lib-table').write_text(
        '(sym_lib_table\n\t(version 7)\n\t(lib (name "fc_rev_a")(type "KiCad")(uri "${KIPRJMOD}/fc_rev_a.kicad_sym")(options "")(descr "FC rev A project symbols"))\n)\n',
        encoding='utf-8')
    pro = OUT / f'{PROJECT}.kicad_pro'
    if not pro.exists():
        pro.write_text('{\n  "meta": {\n    "filename": "fc_rev_a.kicad_pro",\n    "version": 3\n  }\n}\n', encoding='utf-8')
    print(f'{len(parts)} symbols on {len(design.SHEETS)} sheets -> {OUT}')


def place_pins(p, X, Y, rot):
    """Sheet coordinates of each pin end and the label direction."""
    out = []
    for num, name, x, y, a, typ, unit in p['pinlist']:
        if rot == 90:
            x, y, a = -y, x, (a + 90) % 360
        out.append((num, name, X + x, Y - y, a, typ))
    return out


def extents(p, rot, net_sheets):
    xs, ys = [0.0], [0.0]
    for sub in find(p['sym'], 'symbol'):
        for r in find(sub, 'rectangle'):
            for k in ('start', 'end'):
                pt = first(r, k)
                x, y = float(pt[1]), -float(pt[2])
                if rot == 90:
                    x, y = float(pt[2]), float(pt[1])
                xs.append(x)
                ys.append(y)
    for num, name, x, y, a, typ in place_pins(p, 0, 0, rot):
        net = p['nets'].get(num)
        L = 2.0 + (1.1 * len(net) + (4 if len(net_sheets.get(net, ())) > 1 else 1) if net else 0)
        dx, dy = {0: (-L, 0), 180: (L, 0), 90: (0, L), 270: (0, -L)}[int(a)]
        xs += [x, x + dx]
        ys += [y, y + dy]
    return min(xs), max(xs), min(ys), max(ys)


def snap(v, g=2.54):
    return round(v / g) * g


def write_sheet(sname, plist, net_sheets, root_uuid, s_uuid):
    items, used_libs = [], {}
    x0, y0, x, y, row_h, page_w = 25.4, 30.48, 25.4, 30.48, 0.0, 560.0
    for p in plist:
        rot = 90 if p['lib_id'] in ROTATE else 0
        x1, x2, y1, y2 = extents(p, rot, net_sheets)
        w, h = x2 - x1 + 7.62, y2 - y1 + 10.16
        if x + w > page_w and x > x0:
            x, y, row_h = x0, y + row_h, 0.0
        X, Y = snap(x - x1 + 2.54), snap(y - y1 + 5.08)
        x += w
        row_h = max(row_h, h)
        used_libs[p['lib_id']] = p['sym']
        is_flag = p['lib_id'].startswith('power:')
        dnp = 'yes' if p['fields'].get('DNP') else 'no'
        no_part = p['prefix'] in ('TP', 'H') or 'Tag-Connect' in p['footprint']      # pads or holes only
        sym = ['symbol', ['lib_id', Q(p['lib_id'])], ['at', f(X), f(Y), str(rot)], ['unit', '1'],
               ['exclude_from_sim', 'no'], ['in_bom', 'no' if is_flag or no_part else 'yes'], ['on_board', 'yes'],
               ['dnp', dnp], ['uuid', uid('sym', p['ref'])],
               ['property', Q('Reference'), Q(p['ref']), ['at', f(X), f(Y + y1 - 2.0), '0'], font(hide=is_flag)],
               ['property', Q('Value'), Q(p['value']), ['at', f(X), f(Y + y2 + 2.0), '0'], font()],
               ['property', Q('Footprint'), Q(p['footprint']), ['at', f(X), f(Y), '0'], font(hide=True)],
               ['property', Q('Datasheet'), Q(''), ['at', f(X), f(Y), '0'], font(hide=True)]]
        for k, v in p['fields'].items():
            if k != 'DNP':
                sym.append(['property', Q(k), Q(str(v)), ['at', f(X), f(Y), '0'], font(hide=True)])
        for num, *_ in p['pinlist']:
            sym.append(['pin', Q(num), ['uuid', uid('pin', p['ref'], num)]])
        sym.append(['instances', ['project', Q(PROJECT), ['path', Q(f'/{root_uuid}/{s_uuid}'),
                                                           ['reference', Q(p['ref'])], ['unit', '1']]]])
        items.append(sym)
        for num, name, px, py, a, typ in place_pins(p, X, Y, rot):
            net = p['nets'].get(num)
            key = (p['ref'], num)
            if not net:
                if not is_flag:
                    items.append(['no_connect', ['at', f(px), f(py)], ['uuid', uid('nc', *key)]])
                continue
            la = int((a + 180) % 360)
            just = {0: 'left', 180: 'right', 90: 'left', 270: 'right'}[la]
            if len(net_sheets[net]) > 1:
                items.append(['global_label', Q(net), ['shape', 'bidirectional'], ['at', f(px), f(py), str(la)],
                              ['fields_autoplaced', 'yes'], font(just), ['uuid', uid('gl', *key)],
                              ['property', Q('Intersheetrefs'), Q('${INTERSHEET_REFS}'), ['at', f(px), f(py), '0'],
                               font(just, hide=True)]])
            else:
                items.append(['label', Q(net), ['at', f(px), f(py), str(la)], font(just), ['uuid', uid('lb', *key)]])
    paper = 'A1' if y + row_h > 400 else 'A2'
    doc = ['kicad_sch', ['version', '20250114'], ['generator', Q('eeschema')], ['generator_version', Q('9.0')],
           ['uuid', s_uuid], ['paper', Q(paper)],
           ['title_block', ['title', Q(f'FC rev A: {sname}')], ['rev', Q('A')], ['company', Q('drone-fc')],
            ['comment', '1', Q('Generated by hw/kicad/gen/build.py from design.py; edit those, not this file')]],
           ['lib_symbols'] + list(used_libs.values())] + items + [['embedded_fonts', 'no']]
    (OUT / SHEET_FILES[sname]).write_text(dump(doc) + '\n', encoding='utf-8')


def write_root(root_uuid, sheet_uuid):
    items = []
    for i, (sname, fname) in enumerate(SHEET_FILES.items()):
        X, Y = 30.48 + i * 60.96, 50.8
        items.append(['sheet', ['at', f(X), f(Y)], ['size', '45.72', '25.4'], ['exclude_from_sim', 'no'],
                      ['in_bom', 'yes'], ['on_board', 'yes'], ['dnp', 'no'], ['fields_autoplaced', 'yes'],
                      ['stroke', ['width', '0.1524'], ['type', 'solid']], ['fill', ['color', '0', '0', '0', '0.0000']],
                      ['uuid', sheet_uuid[sname]],
                      ['property', Q('Sheetname'), Q(sname), ['at', f(X), f(Y - 0.7), '0'], font('left bottom')],
                      ['property', Q('Sheetfile'), Q(fname), ['at', f(X), f(Y + 26.0), '0'], font('left top', hide=True)],
                      ['instances', ['project', Q(PROJECT), ['path', Q(f'/{root_uuid}'), ['page', Q(str(i + 2))]]]]])
    doc = ['kicad_sch', ['version', '20250114'], ['generator', Q('eeschema')], ['generator_version', Q('9.0')],
           ['uuid', root_uuid], ['paper', Q('A4')],
           ['title_block', ['title', Q('FC rev A (drone-fc D5)')], ['rev', Q('A')], ['company', Q('drone-fc')],
            ['comment', '1', Q('STM32H743VGT6 flight controller, 36 x 36 mm, 30.5 mm M3 grommets')],
            ['comment', '2', Q('Design: docs/FC_HARDWARE.md; generated by hw/kicad/gen/build.py')]],
           ['lib_symbols']] + items + [['sheet_instances', ['path', Q('/'), ['page', Q('1')]]], ['embedded_fonts', 'no']]
    (OUT / f'{PROJECT}.kicad_sch').write_text(dump(doc) + '\n', encoding='utf-8')


if __name__ == '__main__':
    main()
