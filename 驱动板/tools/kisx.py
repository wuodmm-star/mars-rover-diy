"""Minimal KiCad S-expression reader/writer + symbol library helpers."""
import re

KICAD = "F:/kicard/share/kicad"

_tok = re.compile(r'\s*(?:(\()|(\))|("(?:[^"\\]|\\.)*")|([^\s()"]+))')


class Sym(str):
    """Bare (unquoted) atom."""


def parse(text):
    stack, cur, pos = [], [], 0
    n = len(text)
    while pos < n:
        m = _tok.match(text, pos)
        if not m:
            if text[pos:].strip() == "":
                break
            raise ValueError(f"parse error at {pos}: {text[pos:pos+40]!r}")
        pos = m.end()
        if m.group(1):
            stack.append(cur); cur = []
        elif m.group(2):
            done = cur; cur = stack.pop(); cur.append(done)
        elif m.group(3) is not None:
            cur.append(bytes(m.group(3)[1:-1], "utf-8").decode("unicode_escape") if "\\" in m.group(3) else m.group(3)[1:-1])
        else:
            cur.append(Sym(m.group(4)))
    return cur[0] if len(cur) == 1 else cur


def q(s):
    return '"' + str(s).replace("\\", "\\\\").replace('"', '\\"') + '"'


def dump(x, ind=0):
    if isinstance(x, list):
        if not x:
            return "()"
        simple = all(not isinstance(e, list) for e in x)
        if simple:
            return "(" + " ".join(dump(e) for e in x) + ")"
        out = "(" + dump(x[0])
        for e in x[1:]:
            out += "\n" + "\t" * (ind + 1) + dump(e, ind + 1)
        return out + "\n" + "\t" * ind + ")"
    if isinstance(x, Sym):
        return str(x)
    if isinstance(x, bool):
        return "yes" if x else "no"
    if isinstance(x, (int, float)):
        return f"{x:.4f}".rstrip("0").rstrip(".") if isinstance(x, float) else str(x)
    return q(x)


def find(node, key):
    return [e for e in node if isinstance(e, list) and e and e[0] == key]


def find1(node, key):
    r = find(node, key)
    return r[0] if r else None


_libcache = {}


def lib(name):
    if name not in _libcache:
        _libcache[name] = parse(open(f"{KICAD}/symbols/{name}.kicad_sym", encoding="utf-8").read())
    return _libcache[name]


def symbol(libname, name):
    """Return a flattened (extends resolved) symbol definition named 'lib:name'."""
    L = lib(libname)
    syms = {s[1]: s for s in find(L, "symbol")}
    s = syms[name]
    ext = find1(s, "extends")
    if ext:
        base = symbol(libname, ext[1])
        props = {p[1]: p for p in find(s, "property")}
        out = [Sym("symbol"), name]
        for e in base[2:]:
            if isinstance(e, list) and e[0] == "property" and e[1] in props:
                out.append(props.pop(e[1]))
            elif isinstance(e, list) and e[0] == "symbol":
                sub = list(e); sub[1] = sub[1].replace(ext[1], name, 1); out.append(sub)
            else:
                out.append(e)
        out[2:2] = []
        for p in props.values():
            out.append(p)
        s = out
    s = [x for x in s if not (isinstance(x, list) and x and x[0] == "extends")]
    s = list(s); s[1] = f"{libname}:{name}"
    return s


def pins(symdef):
    """[(number, name, etype, x, y, rot, length, unit)] for a flattened symbol definition."""
    res = []
    for sub in find(symdef, "symbol"):
        m = re.search(r"_(\d+)_(\d+)$", sub[1])
        unit = int(m.group(1)) if m else 0
        for p in find(sub, "pin"):
            at = find1(p, "at"); ln = find1(p, "length")
            nm = find1(p, "name")[1]; num = find1(p, "number")[1]
            res.append((num, nm, str(p[1]), float(at[1]), float(at[2]), float(at[3]) if len(at) > 3 else 0.0, float(ln[1]), unit))
    return res


def prop(symdef, key):
    for p in find(symdef, "property"):
        if p[1] == key:
            return p[2]
    return None
