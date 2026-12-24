"""Autorouter step 2: grid router on F.Cu / In2.Cu / B.Cu (In1.Cu = solid GND plane).
Reads route/geom.json (ar_dump.py), writes route/result.json (tracks + vias) for ar_write.py.
Grid 0.05 mm; clearances from an exact distance transform; A* core in ar_core.dll.
  1. GND: every SMD ground pad gets a short stub + via to the inner GND plane (or joins a nearby GND via);
     these are fixed before the rest.
  2. negotiated routing (PathFinder): every iteration rips up and reroutes every net; pads, holes, edge
     and keep-out are hard; other nets' tracks are soft with a growing price, cells that stay contested
     get a growing history price, until no two nets come closer than their clearance.
  3. a connection that cannot exist at its class width (hard obstacles only) is routed narrower.
"""
import ctypes, json, os, sys, time
import numpy as np

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
G = json.load(open(f"{HERE}/route/geom.json"))
lib = ctypes.CDLL(os.path.join(os.path.dirname(os.path.abspath(__file__)), "ar_core.dll"))
P = ctypes.POINTER
U8, U16, I32 = ctypes.c_uint8, ctypes.c_uint16, ctypes.c_int
lib.edt.argtypes = [I32, I32, P(U8), P(ctypes.c_float)]
lib.astar.argtypes = [I32] * 3 + [P(U8)] * 2 + [P(U16)] * 2 + [P(U8)] * 2 + [I32, P(I32), P(I32)] + [I32] * 5 + \
    [P(I32), I32, P(I32)]
lib.astar.restype = I32

RES = 0.05
LAY = ["F", "In2", "B"]
NL = 3
MARGIN = 0.03                    # track margin against grid error
VMARGIN = 0.06                   # vias: an obstacle cell centre can sit 0.035 mm inside its edge, plus via raster
VIA_D, VIA_DR = 0.45, 0.2
HOLE2HOLE = 0.25
EDGE = G["edge_clr"]
GND = "/GND"
VIA_COST, B45, B90 = 60, 4, 12
ITER = int(sys.argv[1]) if len(sys.argv) > 1 else 40

xs = [p[0] for o in G["outline"] for p in o]
ys = [p[1] for o in G["outline"] for p in o]
X0, Y0 = min(xs) - 0.3, min(ys) - 0.3
NX, NY = int((max(xs) + 0.3 - X0) / RES) + 1, int((max(ys) + 0.3 - Y0) / RES) + 1
N = NX * NY
CX = X0 + (np.arange(NX) + 0.5) * RES
CY = Y0 + (np.arange(NY) + 0.5) * RES
print("grid", NX, NY, flush=True)


def ptr(a, t):
    return a.ctypes.data_as(P(t)) if a is not None else None


def edt(obst):
    o = np.ascontiguousarray(obst, dtype=np.uint8)
    out = np.empty((NY, NX), np.float32)
    lib.edt(NX, NY, ptr(o, U8), ptr(out, ctypes.c_float))
    return np.sqrt(out) * RES


def bbox(x0, y0, x1, y1):
    return (max(0, int((x0 - X0) / RES) - 1), min(NX, int((x1 - X0) / RES) + 2),
            max(0, int((y0 - Y0) / RES) - 1), min(NY, int((y1 - Y0) / RES) + 2))


def poly_mask(poly, m=None):
    m = np.zeros((NY, NX), bool) if m is None else m
    pts = np.array(poly)
    i0, i1, j0, j1 = bbox(pts[:, 0].min(), pts[:, 1].min(), pts[:, 0].max(), pts[:, 1].max())
    gx, gy = np.meshgrid(CX[i0:i1], CY[j0:j1])
    ins = np.zeros(gx.shape, bool)
    n = len(pts)
    for k in range(n):
        xa, ya = pts[k]; xb, yb = pts[(k + 1) % n]
        if ya != yb:
            ins ^= ((ya > gy) != (yb > gy)) & (gx < (xb - xa) * (gy - ya) / (yb - ya) + xa)
    m[j0:j1, i0:i1] |= ins
    return m


def disk_mask(x, y, r, m=None):
    m = np.zeros((NY, NX), bool) if m is None else m
    i0, i1, j0, j1 = bbox(x - r, y - r, x + r, y + r)
    gx, gy = np.meshgrid(CX[i0:i1], CY[j0:j1])
    m[j0:j1, i0:i1] |= (gx - x) ** 2 + (gy - y) ** 2 <= r * r
    return m


def seg_mask(x1, y1, x2, y2, r, m=None):
    m = np.zeros((NY, NX), bool) if m is None else m
    i0, i1, j0, j1 = bbox(min(x1, x2) - r, min(y1, y2) - r, max(x1, x2) + r, max(y1, y2) + r)
    gx, gy = np.meshgrid(CX[i0:i1], CY[j0:j1])
    dx, dy = x2 - x1, y2 - y1
    L2 = dx * dx + dy * dy
    t = np.clip(((gx - x1) * dx + (gy - y1) * dy) / L2, 0, 1) if L2 > 0 else 0
    m[j0:j1, i0:i1] |= (gx - x1 - t * dx) ** 2 + (gy - y1 - t * dy) ** 2 <= r * r
    return m


def cell_xy(i):
    return X0 + (i % NX + 0.5) * RES, Y0 + (i // NX + 0.5) * RES


# ---------------- static geometry ----------------
nets = sorted(G["nets"])
NID = {n: k for k, n in enumerate(nets)}
NONET = 9999
padown = np.full((NL, NY, NX), -1, np.int32)
padany = np.zeros((NY, NX), bool)
holes0 = np.zeros((NY, NX), bool)
pads = []
for p in G["pads"]:
    nid = NID.get(p["net"], NONET) if p["net"] else NONET
    cells = {}
    for ln, pl in p["layers"].items():
        if ln not in LAY:
            continue
        m = np.zeros((NY, NX), bool)
        for poly in pl:
            poly_mask(poly, m)
        li = LAY.index(ln)
        padown[li][m & (padown[li] == -1)] = nid
        padany |= m
        cells[li] = np.flatnonzero(m)
    if p["hole"]:
        hx, hy, dx, dy = p["hole"]
        disk_mask(hx, hy, max(dx, dy) / 2, holes0)
        if not p["layers"]:
            for li in range(NL):
                padown[li][disk_mask(hx, hy, max(dx, dy) / 2 + 0.05)] = NONET
    area = sum(len(c) for c in cells.values()) * RES * RES / max(1, len(cells))
    pads.append({"ref": p["ref"], "num": p["num"], "net": p["net"], "nid": nid, "x": p["x"], "y": p["y"],
                 "cells": cells, "area": area, "tht": bool(p["hole"]) and bool(p["layers"])})

inside = np.zeros((NY, NX), bool)
for o in G["outline"]:
    inside ^= poly_mask(o)
d_edge = edt(~inside)
keep = np.zeros((NY, NX), bool)
for k in G["keepout"]:
    for poly in k["poly"]:
        poly_mask(poly, keep)
d_keep = edt(keep)
print("static geometry done", len(pads), "pads", flush=True)

hard = padown.copy()                                # pads + fixed GND fan-out copper
holes = holes0.copy()
fixed_tracks, fixed_vias = [], []
log = []
_cache = {}


def hard_masks(nid, hw, clr, use_cache=True):
    key = (nid, round(hw, 3), round(clr, 3))
    if use_cache and key in _cache:
        return _cache[key]
    fr = np.zeros((NL, NY, NX), np.uint8)
    via = inside & (d_edge > VIA_D / 2 + EDGE + VMARGIN) & (d_keep > VIA_D / 2 + VMARGIN)
    for li in range(NL):
        d = edt((hard[li] != -1) & (hard[li] != nid))
        fr[li] = inside & (d > hw + clr + MARGIN) & (d_edge > hw + EDGE + MARGIN) & (d_keep > hw + MARGIN)
        via &= d > VIA_D / 2 + clr + VMARGIN
        own_pad = padown[li] == nid                  # a track end deep inside its own pad adds no new copper
        if own_pad.any():
            fr[li] |= own_pad & (edt(~own_pad) > hw + RES)
    via &= edt(holes) > VIA_DR / 2 + HOLE2HOLE + VMARGIN
    via &= ~padany
    if use_cache:
        _cache[key] = (fr, via)
    return fr, via


def run_astar(fr, via, src, dst, via_goal, targets, window, maxexp=4_000_000, cost=None, vcost=None):
    x0, y0, x1, y1 = window
    i0, i1 = max(0, int((x0 - X0) / RES)), min(NX, int((x1 - X0) / RES) + 1)
    j0, j1 = max(0, int((y0 - Y0) / RES)), min(NY, int((y1 - Y0) / RES) + 1)
    wx, wy = i1 - i0, j1 - j0
    c3 = lambda a: np.ascontiguousarray(a[:, j0:j1, i0:i1])
    f, s, d = c3(fr), c3(src), c3(dst)
    v = np.ascontiguousarray(via[j0:j1, i0:i1]).astype(np.uint8)
    c = c3(cost) if cost is not None else None
    vc = np.ascontiguousarray(vcost[j0:j1, i0:i1]) if vcost is not None else None
    if not s.any():
        return None, 0
    tx = np.array([int((x - X0) / RES) - i0 for x, y in targets] or [0], np.int32)
    ty = np.array([int((y - Y0) / RES) - j0 for x, y in targets] or [0], np.int32)
    out = np.zeros(400000, np.int32)
    ve = I32(0)
    n = lib.astar(wx, wy, NL, ptr(f, U8), ptr(v, U8), ptr(c, U16), ptr(vc, U16), ptr(s, U8), ptr(d, U8), via_goal,
                  ptr(tx, I32), ptr(ty, I32), len(targets), VIA_COST, B45, B90, maxexp, ptr(out, I32), len(out),
                  ctypes.byref(ve))
    if n <= 0:
        return None, 0
    res = []
    for q in out[:n]:
        l, r = divmod(int(q), wx * wy)
        yy, xx = divmod(r, wx)
        res.append(l * N + (yy + j0) * NX + (xx + i0))
    return res, ve.value


def path_items(path, w, via_end):
    pts = [(c // N, c % N) for c in path]
    items = []
    if via_end:
        items.append(("v",) + cell_xy(pts[0][1]))
    step = lambda a, b: (pts[b][1] % NX - pts[a][1] % NX, pts[b][1] // NX - pts[a][1] // NX)
    k = 0
    while k < len(pts) - 1:
        l0, c0 = pts[k]
        if pts[k + 1][0] != l0:
            items.append(("v",) + cell_xy(c0))
            k += 1
            continue
        d0 = step(k, k + 1)
        j = k + 1
        while j + 1 < len(pts) and pts[j + 1][0] == l0 and step(j, j + 1) == d0:
            j += 1
        items.append(("t", l0) + cell_xy(c0) + cell_xy(pts[j][1]) + (w,))
        k = j
    return items


def items_copper(items, rad=None):
    m = np.zeros((NL, NY, NX), bool)
    for it in items:
        if it[0] == "t":
            seg_mask(*it[2:6], rad if rad else it[6] / 2, m[it[1]])
        else:
            m |= disk_mask(it[1], it[2], rad if rad else VIA_D / 2)[None]
    return m


def window_of(pts, mg):
    return (min(p[0] for p in pts) - mg, min(p[1] for p in pts) - mg,
            max(p[0] for p in pts) + mg, max(p[1] for p in pts) + mg)


# ---------------- 1. GND fan-out (fixed) ----------------
t0 = time.time()
gid = NID[GND]
near_pad = np.zeros((NL, NY, NX), bool)
for li in range(NL):
    near_pad[li] = edt((padown[li] != -1) & (padown[li] != gid)) < 0.9
fan_cost = (near_pad * 40).astype(np.uint16)
fan_vcost = (near_pad.any(0) * 400).astype(np.uint16)
gpads = [p for p in pads if p["nid"] == gid and not p["tht"] and p["cells"] and not (p["ref"] in ("U1","U2") and p["num"]!="25")]
W_GND = 0.2


EARLY = set(filter(None, os.environ.get('EARLY', '').split(',')))      # 背后是功率管、后补没位置的，先引地线
is_early = lambda p: p['area'] >= 0.6 or p['ref'] + '-' + p['num'] in EARLY
small = [p for p in gpads if not is_early(p)]
gpads = [p for p in gpads if is_early(p)]      # 小焊盘的接地过孔放到最后


def fanout(protect, base=None):
    """stub + via for every SMD GND pad; nothing of it inside `protect` (escape room of boxed-in pads)."""
    global hard, holes, fixed_tracks, fixed_vias
    if base is None:
        hard = padown.copy(); holes = holes0.copy(); fixed_tracks, fixed_vias = [], []
    nfan, gfail = 0, []
    for pd in sorted(gpads, key=lambda p: -p["area"]):
        li = next(iter(pd["cells"]))
        cs = pd["cells"][li]
        fr, via = hard_masks(gid, W_GND / 2, 0.15, use_cache=False)
        via = via & ~protect
        fr = fr & ~protect[None]
        items = None
        if pd["area"] >= 0.6:                        # via in a pad only when the pad is wider than the via
            ok = inside & ~protect & (edt(holes) > VIA_DR / 2 + HOLE2HOLE + VMARGIN) & \
                (d_keep > VIA_D / 2 + VMARGIN) & (d_edge > VIA_D / 2 + EDGE + VMARGIN)
            for l2 in range(NL):
                ok &= edt((hard[l2] != -1) & (hard[l2] != gid)) > VIA_D / 2 + 0.15 + VMARGIN
            cand = [c for c in cs if ok.reshape(-1)[c]]
            if cand:
                pc = np.array([cell_xy(c) for c in cand]); ctr = pc.mean(0)
                x, y = pc[np.argmin(((pc - ctr) ** 2).sum(1))]
                items = [("v", float(x), float(y))]
        if items is None:
            src = np.zeros((NL, NY, NX), np.uint8)
            src[li].reshape(-1)[cs] = 1
            src &= fr
            dst = np.zeros((NL, NY, NX), np.uint8)
            for v in fixed_vias:
                if abs(v[0] - pd["x"]) < 2 and abs(v[1] - pd["y"]) < 2:
                    dst[li][disk_mask(v[0], v[1], 0.1) & fr[li].astype(bool)] = 1
            path, ve = run_astar(fr, via, src, dst, 1, [(pd["x"], pd["y"])], window_of([(pd["x"], pd["y"])], 2.5),
                                 300000, cost=fan_cost, vcost=fan_vcost)
            if path is None:
                gfail.append(f"{pd['ref']}-{pd['num']}")
                continue
            items = path_items(path, W_GND, ve)
        m = items_copper(items)
        for l2 in range(NL):
            hard[l2][m[l2] & (hard[l2] == -1)] = gid
        for it in items:
            if it[0] == "t":
                fixed_tracks.append((LAY[it[1]],) + tuple(it[2:]) + (GND,))
            else:
                fixed_vias.append((it[1], it[2], GND))
                disk_mask(it[1], it[2], VIA_DR / 2, holes)
        nfan += 1
    return nfan, gfail


def boxed_in():
    """signal pads that can no longer reach the other pads of their net (hard obstacles, 0.15 mm track)."""
    out = []
    for net in nets:
        if net == GND or net.startswith("unconnected"):
            continue
        nid = NID[net]
        ps = [p for p in pads if p["nid"] == nid and p["cells"]]
        if len(ps) < 2:
            continue
        _cache.pop((nid, 0.075, 0.15), None)
        fr, via = hard_masks(nid, 0.075, 0.15, use_cache=False)
        for q in ps[1:]:
            src = np.zeros((NL, N), np.uint8); dst = np.zeros((NL, N), np.uint8)
            for li, cs in ps[0]["cells"].items():
                src[li, cs] = 1
            for li, cs in q["cells"].items():
                dst[li, cs] = 1
            if (src.astype(bool) & dst.astype(bool)).any():
                continue
            src &= fr.reshape(NL, N); dst &= fr.reshape(NL, N)
            path, _ = run_astar(fr, via, src.reshape(NL, NY, NX), dst.reshape(NL, NY, NX), 0, [(q["x"], q["y"])],
                                window_of([(ps[0]["x"], ps[0]["y"]), (q["x"], q["y"])], 6.0))
            if not path:
                out.append((net, q if not src.any() or True else ps[0], ps[0]))
    return out


protect = np.zeros((NY, NX), bool)
for attempt in range(4):
    nfan, gfail = fanout(protect)
    boxed = boxed_in()
    log.append(f"GND fan-out try {attempt}: {nfan}/{len(gpads)} vias, no via for {gfail}; boxed-in signal pads: "
               f"{[(n, a['ref'] + '-' + a['num'], b['ref'] + '-' + b['num']) for n, a, b in boxed]}")
    print(log[-1], flush=True)
    if not boxed:
        break
    for n, a, b in boxed:                            # keep GND stubs/vias away from both ends of the blocked link
        for pd in (a, b):
            disk_mask(pd["x"], pd["y"], 1.5, protect)
_cache.clear()
log.append(f"GND fan-out done in {time.time() - t0:.0f} s")
print(log[-1], flush=True)

if os.environ.get("AR_DIAG"):                       # which pads of a net cannot be reached at all?
    dn = os.environ["AR_DIAG"]
    nid = NID[dn]
    ps = [p for p in pads if p["nid"] == nid and p["cells"]]
    for w in (0.4, 0.25, 0.15):
        fr, via = hard_masks(nid, w / 2, 0.15, use_cache=False)
        print("width", w, [(p["ref"] + "-" + p["num"], {LAY[li]: int(fr[li].reshape(-1)[cs].sum()) for li, cs in p["cells"].items()})
                           for p in ps])
        for a_ in range(len(ps)):
            for b_ in range(a_ + 1, len(ps)):
                src = np.zeros((NL, N), np.uint8); dst = np.zeros((NL, N), np.uint8)
                for li, cs in ps[a_]["cells"].items():
                    src[li, cs] = 1
                for li, cs in ps[b_]["cells"].items():
                    dst[li, cs] = 1
                src &= fr.reshape(NL, N); dst &= fr.reshape(NL, N)
                path, _ = run_astar(fr, via, src.reshape(NL, NY, NX), dst.reshape(NL, NY, NX), 0,
                                    [(ps[b_]["x"], ps[b_]["y"])], window_of([(0, 0)], 400))
                print("  ", ps[a_]["ref"] + "-" + ps[a_]["num"], "->", ps[b_]["ref"] + "-" + ps[b_]["num"], "ok" if path else "NO PATH")
    sys.exit()

# ---------------- 2. negotiated routing ----------------
order = [n for n in nets if n != GND and not n.startswith("unconnected")]
npads_of = {n: [p for p in pads if p["nid"] == NID[n] and p["cells"]] for n in order}
order = [n for n in order if len(npads_of[n]) >= 2]


def hpwl(n):
    ps = npads_of[n]
    return max(p["x"] for p in ps) - min(p["x"] for p in ps) + max(p["y"] for p in ps) - min(p["y"] for p in ps)


POWER_ORDER = [f"/G{a}{k}{c}" for k in "12" for a in "HL" for c in "AB"] + ["/SP1", "/SP2", "/VM", "/3V3"]
order = [n for n in POWER_ORDER if n in order] + sorted([n for n in order if n not in POWER_ORDER], key=hpwl)

routed = {n: [] for n in order}
cop = {n: np.zeros((NL, NY, NX), bool) for n in order}
count = np.zeros((NL, NY, NX), np.int16)
hist = np.zeros((NL, NY, NX), np.float32)
width_of = {}
nofit = set()


def route_net(net, pres):
    nid = NID[net]
    w_cls, clr = G["nets"][net]["w"], G["nets"][net]["clr"]
    count[:] -= cop[net]
    routed[net] = []
    foreign = count > 0
    soft_cache = {}

    def soft(hw):
        if hw not in soft_cache:
            sc = np.zeros((NL, NY, NX), np.float32)
            vs = np.zeros((NY, NX), bool)
            for li in range(NL):
                d = edt(foreign[li]) if foreign[li].any() else np.full((NY, NX), 1e9, np.float32)
                sc[li] = (d < hw + clr + MARGIN) * pres
                vs |= d < VIA_D / 2 + clr + VMARGIN
            soft_cache[hw] = (np.minimum(60000, sc + hist).astype(np.uint16),
                              np.minimum(60000, vs * pres + hist.max(0)).astype(np.uint16))
        return soft_cache[hw]

    ps = npads_of[net]
    done, todo = [ps[0]], list(ps[1:])
    items_all = []
    ok = True
    while todo:
        # a pad that overlaps copper already connected (e.g. USB-C A4/B9 share one land) is connected
        have = np.zeros((NL, N), bool)
        for pd in done:
            for li, cs in pd["cells"].items():
                have[li, cs] = True
        if items_all:
            have |= items_copper(items_all).reshape(NL, N)
        joined = [pd for pd in todo if any(have[li, cs].any() for li, cs in pd["cells"].items())]
        if joined:
            for pd in joined:
                todo.remove(pd); done.append(pd)
            continue
        hit = None
        for w in sorted({w_cls, min(w_cls, 0.25), 0.15}, reverse=True):
            fr, via = hard_masks(nid, w / 2, clr, use_cache=(w == w_cls))
            own_v = [it for it in items_all if it[0] == "v"]
            if own_v:                                 # hole-to-hole against this net's own new vias
                via = via.copy()
                for it in own_v:
                    via &= ~disk_mask(it[1], it[2], VIA_DR + HOLE2HOLE + MARGIN)
            src = np.zeros((NL, N), np.uint8)
            for pd in done:
                for li, cs in pd["cells"].items():
                    src[li, cs] = 1
            if items_all:
                src |= items_copper(items_all, rad=RES * 0.75).reshape(NL, N)
            src &= fr.reshape(NL, N)
            dst = np.zeros((NL, N), np.uint8)
            owner = {}
            for k, pd in enumerate(todo):
                for li, cs in pd["cells"].items():
                    good = cs[fr[li].reshape(-1)[cs].astype(bool)]
                    dst[li, good] = 1
                    for c in good:
                        owner[li * N + int(c)] = k
            if not dst.any() or not src.any():
                continue
            cost, vcost = soft(w / 2)
            pts = [(p["x"], p["y"]) for p in done + todo]
            path = None
            for mg in (3.0, 40.0):
                path, _ = run_astar(fr, via, src.reshape(NL, NY, NX), dst.reshape(NL, NY, NX), 0,
                                    [(p["x"], p["y"]) for p in todo], window_of(pts, mg), cost=cost, vcost=vcost)
                if path:
                    break
            if path:
                hit = (path, w)
                break
        if not hit:
            ok = False
            nofit.add(net)
            break
        path, w = hit
        k = owner[path[0]]
        items_all += path_items(path, w, 0)
        width_of[(net, todo[k]["ref"] + "-" + todo[k]["num"])] = w
        done.append(todo.pop(k))
    routed[net] = items_all
    cop[net] = items_copper(items_all)
    count[:] += cop[net]
    return ok


def conflicts():
    bad = {}
    for n in order:
        if not routed[n]:
            continue
        clr = G["nets"][n]["clr"]
        other = count - cop[n]
        hitm = np.zeros((NL, NY, NX), bool)
        for li in range(NL):
            if other[li].any() and cop[n][li].any():
                hitm[li] = cop[n][li] & (edt(other[li] > 0) < clr + MARGIN)
        if hitm.any():
            bad[n] = hitm
    return bad


t0 = time.time()
pres = 20.0
best = None
PMAX = float(os.environ.get('PMAX', '500'))
bad, again = {}, set()
import random
rnd = random.Random(int(os.environ.get('SEED', '1')))
for it in range(ITER):
    nofit.clear()
    for net in (order if it < 3 or it % 8 == 0 else sorted((n for n in order if n in bad or n in again), key=lambda n: rnd.random())):
        route_net(net, pres)
    again = set(nofit)
    bad = conflicts()
    if bad:                                          # 冲突点附近 0.5 mm 内的邻居也要让一让
        near = np.zeros((NL, NY, NX), bool)
        allbad = np.logical_or.reduce(list(bad.values()))
        for li in range(NL):
            if allbad[li].any(): near[li] = edt(allbad[li]) < 0.5
        again |= {n for n in order if n not in bad and (cop[n] & near).any() and rnd.random() < 0.6}
    ncell = sum(int(m.sum()) for m in bad.values())
    log.append(f"iter {it}: {len(bad)} nets in conflict ({ncell} cells), no-fit {sorted(nofit)}, "
               f"pres {pres:.0f}, {time.time() - t0:.0f} s")
    print(log[-1], flush=True)
    if it % 4 == 3 or len(bad) < 8:
        for li in range(NL):
            hm = np.zeros((NY, NX), bool)
            for m_ in bad.values(): hm |= m_[li]
            hh, ye, xe = np.histogram2d(*(np.nonzero(hm)[k] * RES + o for k, o in ((0, Y0), (1, X0))), bins=[np.arange(104, 154, 4), np.arange(97, 141, 4)])
            top = sorted(((int(hh[i, j]), LAY[li], int(xe[j] - 100), int(ye[i] - 150)) for i in range(hh.shape[0]) for j in range(hh.shape[1])), reverse=True)[:4]
            print('   where', top, flush=True)
        print('   nets', sorted(bad), flush=True)
    if best is None or (len(nofit), ncell) < best[0]:
        where = []
        for n_, m_ in bad.items():
            for li in range(NL):
                if m_[li].any():
                    jj, ii = np.nonzero(m_[li])
                    where.append(f"{n_}@{LAY[li]}({X0 + ii.mean() * RES:.1f},{Y0 + jj.mean() * RES:.1f})")
        best = ((len(nofit), ncell), {n: list(v) for n, v in routed.items()}, where, sorted(nofit))
        json.dump({'items': best[1], 'bad': where}, open(f'{HERE}/route/now.json', 'w'))
    if not bad and not nofit:
        break
    for m in bad.values():
        hist[m] += 40
    pres = min(pres * 1.4, PMAX)

score, routed_best, bad_nets, nofit_nets = best
narrow = sorted(f"{n} {w} mm to {p}" for (n, p), w in width_of.items() if w < G["nets"][n]["w"])
log.append(f"best: conflict cells {score[1]} in {bad_nets}; no-fit {nofit_nets}")
log.append("narrowed (last iteration): " + "; ".join(narrow))
print(log[-2], flush=True)

tracks = [list(t) for t in fixed_tracks]
vias = [[v[0], v[1], VIA_D, VIA_DR, v[2]] for v in fixed_vias]
for n, its in routed_best.items():
    for it in its:
        if it[0] == "t":
            tracks.append([LAY[it[1]], *it[2:6], it[6], n])
        else:
            vias.append([it[1], it[2], VIA_D, VIA_DR, n])
# ---------------- 3. 小焊盘的接地过孔：信号线布完后找空位 ----------------
for n, its in routed_best.items():
    if not its: continue
    m = items_copper(its)
    for l2 in range(NL):
        hard[l2][m[l2] & (hard[l2] == -1)] = NID[n]
    for it in its:
        if it[0] == "v": disk_mask(it[1], it[2], VIA_DR / 2, holes)
gpads = small
nt, nv = len(fixed_tracks), len(fixed_vias)
nfan, gfail = fanout(np.zeros((NY, NX), bool), base=1)
log.append(f"late GND: {nfan}/{len(small)}, no via for {gfail}"); print(log[-1], flush=True)
tracks += [list(t) for t in fixed_tracks[nt:]]
vias += [[v[0], v[1], VIA_D, VIA_DR, v[2]] for v in fixed_vias[nv:]]
json.dump({"tracks": tracks, "vias": vias, "conflict_nets": bad_nets, "nofit": nofit_nets, "log": log},
          open(f"{HERE}/route/result.json", "w"), indent=0)
open(f"{HERE}/route/route.log", "w").write("\n".join(log) + "\n")
print(len(tracks), "tracks", len(vias), "vias", flush=True)
