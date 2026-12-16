"""Minimal S-expression reader/writer for KiCad files, and symbol-library access.

Lists are Python lists; atoms are str; quoted strings keep their quotes stripped and are marked
by wrapping in Q (a str subclass) so they are written back quoted.
"""
import re
from pathlib import Path

KICAD = Path(r"C:\Program Files\KiCad\10.0\share\kicad")


class Q(str):
    """A quoted string atom."""


_tok = re.compile(r'\s*(?:(\()|(\))|"((?:[^"\\]|\\.)*)"|([^\s()"]+))')


def parse(text):
    stack, cur = [], []
    pos = 0
    n = len(text)
    while pos < n:
        m = _tok.match(text, pos)
        if not m:
            if text[pos:].strip() == '':
                break
            raise ValueError(f'bad token at {pos}: {text[pos:pos+40]!r}')
        pos = m.end()
        if m.group(1):
            stack.append(cur)
            cur = []
        elif m.group(2):
            done = cur
            cur = stack.pop()
            cur.append(done)
        elif m.group(3) is not None:
            cur.append(Q(m.group(3).replace('\\"', '"').replace('\\\\', '\\')))
        else:
            cur.append(m.group(4))
    return cur[0] if len(cur) == 1 else cur


def dump(x, indent=0):
    if isinstance(x, Q):
        return '"' + x.replace('\\', '\\\\').replace('"', '\\"') + '"'
    if isinstance(x, str):
        return x
    if isinstance(x, (int, float)):
        return fmt(x)
    simple = all(not isinstance(e, list) for e in x)
    if simple:
        return '(' + ' '.join(dump(e) for e in x) + ')'
    pad = '\t' * (indent + 1)
    parts = [dump(x[0])] if x else []
    out = '(' + ' '.join(dump(e) for e in x[:1])
    for e in x[1:]:
        if isinstance(e, list):
            out += '\n' + pad + dump(e, indent + 1)
        else:
            out += ' ' + dump(e)
    return out + '\n' + '\t' * indent + ')'


def fmt(v):
    s = f'{v:.4f}'.rstrip('0').rstrip('.')
    return '0' if s in ('-0', '') else s


def find(node, key):
    return [e for e in node if isinstance(e, list) and e and e[0] == key]


def first(node, key):
    r = find(node, key)
    return r[0] if r else None


_libcache = {}


def library(name):
    if name not in _libcache:
        p = KICAD / 'symbols' / f'{name}.kicad_sym'
        _libcache[name] = parse(p.read_text(encoding='utf-8'))
    return _libcache[name]


def symbol_def(lib_id, extra_libs=None):
    """Full symbol definition for 'Lib:Name', 'extends' resolved, renamed to the lib_id."""
    lib, name = lib_id.split(':', 1)
    root = extra_libs[lib] if extra_libs and lib in extra_libs else library(lib)
    syms = {s[1]: s for s in find(root, 'symbol')}
    s = syms[name]
    ext = first(s, 'extends')
    if ext:
        parent = [e for e in syms[ext[1]]]
        # Child properties override the parent's; parent's graphics/pins units are renamed.
        props = {p[1]: p for p in find(s, 'property')}
        merged = [parent[0], Q(name)]
        for e in parent[2:]:
            if isinstance(e, list) and e[0] == 'property' and e[1] in props:
                merged.append(props.pop(e[1]))
            elif isinstance(e, list) and e[0] == 'symbol':
                merged.append([e[0], Q(e[1].replace(ext[1], name, 1))] + e[2:])
            else:
                merged.append(e)
        merged.extend(props.values())
        s = merged
    out = [s[0], Q(lib_id)] + s[2:]
    return out


def pins(sym):
    """[(number, name, x, y, angle, etype, unit)] in symbol coordinates (y up)."""
    res = []
    for sub in find(sym, 'symbol'):
        m = re.search(r'_(\d+)_(\d+)$', sub[1])
        unit = int(m.group(1)) if m else 0
        for p in find(sub, 'pin'):
            at = first(p, 'at')
            name = first(p, 'name')[1]
            num = first(p, 'number')[1]
            res.append((str(num), str(name), float(at[1]), float(at[2]), float(at[3]) if len(at) > 3 else 0.0,
                        p[1], unit))
    return res
