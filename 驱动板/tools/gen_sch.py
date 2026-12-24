"""Write the KiCad project (schematic with one net label per pin) from design.py."""
import copy
import os
import sys
import uuid

sys.path.insert(0, os.path.dirname(__file__))
import kisx
from kisx import Sym as S, find, find1
import design

OUT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
NAME = "rover_drive"
ROOT = str(uuid.uuid5(uuid.NAMESPACE_DNS, "rover-drive-root"))
_n = [0]


def uid():
    _n[0] += 1
    return str(uuid.uuid5(uuid.NAMESPACE_DNS, f"rvd-{_n[0]}"))


def font(sz=1.27):
    return [S("effects"), [S("font"), [S("size"), sz, sz]]]


# ---------- project symbol: DRV8701E, pins checked against SLVSCX5B section 5 ----------
def make_drv():
    L=[("1","VM","power_in"),("2","VCP","passive"),("3","CPH","passive"),("4","CPL","passive"),("5","GND","power_in"),("6","VREF","input"),("7","AVDD","power_out"),("8","DVDD","power_out"),
       ("9","nFAULT","open_collector"),("10","SNSOUT","open_collector"),("11","SO","output"),("12","IDRIVE","passive")]
    Rr=[("24","GH2","output"),("23","SH2","passive"),("22","GL2","output"),("21","SP","passive"),("20","SN","passive"),("19","GL1","output"),("18","SH1","passive"),("17","GH1","output"),
       ("16","GND","passive"),("15","PH","input"),("14","EN","input"),("13","nSLEEP","input"),("25","GND","passive")]
    pins=[]
    for side,lst in((-1,L),(1,Rr)):
        for i,(num,nm,et) in enumerate(lst):
            pins.append([S("pin"),S(et),S("line"),[S("at"),side*15.24,15.24-2.54*i,0 if side<0 else 180],[S("length"),2.54],[S("name"),nm,font()],[S("number"),num,font()]])
    def prop(k,v,hide=True):
        pr=[S("property"),k,v,[S("at"),0,20.32,0]]
        if hide: pr.append([S("hide"),S("yes")])
        pr.append(font());return pr
    return [S("symbol"),"DRV8701E",[S("pin_names"),[S("offset"),1.016]],[S("exclude_from_sim"),S("no")],[S("in_bom"),S("yes")],[S("on_board"),S("yes")],
        prop("Reference","U",False),prop("Value","DRV8701E",False),prop("Footprint",""),prop("Datasheet","https://www.ti.com/lit/gpn/drv8701"),prop("Description","H-bridge gate driver, PH/EN"),
        [S("symbol"),"DRV8701E_0_1",[S("rectangle"),[S("start"),-12.7,17.78],[S("end"),12.7,-17.78],[S("stroke"),[S("width"),0.254],[S("type"),S("default")]],[S("fill"),[S("type"),S("background")]]]],
        [S("symbol"),"DRV8701E_1_1"]+pins]
DRV=make_drv();PROJ={"DRV8701E":DRV}
open(f"{OUT}/{NAME}.kicad_sym", "w", encoding="utf-8").write(
    kisx.dump([S("kicad_symbol_lib"), [S("version"), 20241209], [S("generator"), "psc_gen"],
               [S("generator_version"), "1.0"], DRV]) + "\n")
open(f"{OUT}/sym-lib-table", "w").write(
    '(sym_lib_table\n\t(version 7)\n\t(lib (name "rover_drive")(type "KiCad")(uri "${KIPRJMOD}/rover_drive.kicad_sym")(options "")(descr ""))\n)\n')


def getsym(libid):
    lib, name = libid.split(":")
    if lib == "rover_drive":
        s = copy.deepcopy(PROJ[name]); s[1] = libid
        for sub in find(s, "symbol"):
            sub[1] = sub[1].replace(name + "_", libid.split(":")[1] + "_")
        return s
    return kisx.symbol(lib, name)


# ---------- layout: place parts in a grid of columns ----------
parts = list(design.PARTS)
for i, f in enumerate(design.FLAGS):
    parts.append(dict(ref=f"#FLG{i + 1:02d}", sym="power:PWR_FLAG", value="PWR_FLAG", fp="", pins={"1": f}, mpn=""))

libsyms = {}
items = []
lbl_items = []
used_nets = set()
G = 2.54


def snap(v):
    return round(v / G) * G


x0, y0 = 30.0, 30.0
colx, coly, colw = x0, y0, 0.0
PAGE_H = 400.0
for part in parts:
    sd = getsym(part["sym"])
    libsyms[part["sym"]] = sd
    pl = kisx.pins(sd)
    xs = [p[3] for p in pl] or [0]; ys = [p[4] for p in pl] or [0]
    w = max(xs) - min(xs) + 30; h = max(ys) - min(ys) + 12
    if coly + h > PAGE_H:
        colx += colw + 10; coly = y0; colw = 0
    X = snap(colx - min(xs) + 15); Y = snap(coly + max(ys) + 6)
    coly += h + 4; colw = max(colw, w)

    # pin -> net
    by_num = {p[0]: p for p in pl}
    assign = {}
    for k, net in part["pins"].items():
        if k in by_num:
            assign[k] = net
        else:
            hits = [p[0] for p in pl if p[1] == k]
            if not hits:
                raise SystemExit(f"{part['ref']}: no pin '{k}' in {part['sym']}")
            for h_ in hits:
                assign[h_] = net
    ref = part["ref"]
    inst = [S("symbol"), [S("lib_id"), part["sym"]], [S("at"), X, Y, 0], [S("unit"), 1],
            [S("exclude_from_sim"), S("no")], [S("in_bom"), S("no") if ref.startswith("#") else S("yes")],
            [S("on_board"), S("no") if ref.startswith("#") else S("yes")],
            [S("dnp"), S("yes") if part["value"] == "DNP" else S("no")], [S("uuid"), uid()]]
    props = [("Reference", ref, X, Y - 3), ("Value", part["value"], X, Y + 3), ("Footprint", part["fp"], X, Y),
             ("Datasheet", "", X, Y), ("Description", "", X, Y), ("MPN", part["mpn"], X, Y)]
    for k, v, px, py in props:
        pr = [S("property"), k, v, [S("at"), px, py, 0]]
        if k not in ("Reference", "Value"):
            pr.append([S("hide"), S("yes")])
        pr.append(font())
        inst.append(pr)
    seen = set()
    for p in pl:
        if p[0] in seen:
            continue
        seen.add(p[0])
        inst.append([S("pin"), p[0], [S("uuid"), uid()]])
    inst.append([S("instances"), [S("project"), NAME, [S("path"), "/" + ROOT, [S("reference"), ref], [S("unit"), 1]]]])
    items.append(inst)

    for (num, nm, et, px, py, rot, ln, unit) in pl:
        ax, ay = round(X + px, 4), round(Y - py, 4)
        net = assign.get(num)
        if net is None:
            if et == "no_connect" or nm == "NC" and num not in assign:
                if et == "no_connect":
                    continue
            lbl_items.append([S("no_connect"), [S("at"), ax, ay], [S("uuid"), uid()]])
            continue
        used_nets.add(net)
        ang = int((rot + 180) % 360)
        just = {0: "left", 180: "right", 90: "left", 270: "right"}[ang]
        lbl_items.append([S("label"), net, [S("at"), ax, ay, ang],
                          [S("effects"), [S("font"), [S("size"), 1.0, 1.0]], [S("justify"), S(just), S("bottom")]],
                          [S("uuid"), uid()]])

# de-duplicate labels sitting on the same point (stacked GND pins)
seen_pt = set(); dedup = []
for it in lbl_items:
    at = find1(it, "at"); key = (it[0], at[1], at[2], it[1] if it[0] == "label" else "")
    if key in seen_pt:
        continue
    seen_pt.add(key); dedup.append(it)

sch = [S("kicad_sch"), [S("version"), 20250610], [S("generator"), "eeschema"], [S("generator_version"), "9.99"],
       [S("uuid"), ROOT], [S("paper"), "A2"],
       [S("title_block"), [S("title"), "Rover dual motor driver (RoboClaw 2x7A socket)"], [S("date"), "2026-12-22"], [S("rev"), "0.1"],
        [S("comment"), 1, "Generated from tools/design.py - edit there, not here"]],
       [S("lib_symbols")] + list(libsyms.values())] + items + dedup + \
      [[S("sheet_instances"), [S("path"), "/", [S("page"), "1"]]], [S("embedded_fonts"), S("no")]]
open(f"{OUT}/{NAME}.kicad_sch", "w", encoding="utf-8").write(kisx.dump(sch) + "\n")

if not os.path.exists(f"{OUT}/{NAME}.kicad_pro"):
    open(f"{OUT}/{NAME}.kicad_pro", "w").write('{\n  "meta": {"filename": "%s.kicad_pro", "version": 3}\n}\n' % NAME)
print(f"parts {len(design.PARTS)}, nets {len(used_nets)}, labels/nc {len(dedup)}")
