"""Generate pcb/main.kicad_sch and pcb/main.kicad_pcb from parts.py.

Runs inside the KiCad Docker image (it needs KiCad's symbol and footprint libraries and pcbnew):
    pcb/gen/build.sh
The schematic connects every pin to a net label, so it reads as a netlist laid out by block.
The PCB gets the outline, the mounting holes, the placed footprints with their nets and the
GND pours; tracks are left to KiCad.
"""
import os
import re
import sys
import uuid

sys.path.insert(0, os.path.dirname(__file__))
from parts import BLOCKS, PARTS, PWR_FLAGS, SILK  # noqa: E402

SYMDIR = "/usr/share/kicad/symbols"
FPDIR = "/usr/share/kicad/footprints"
OUT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
PROJECT = "main"
NS = uuid.UUID("6f1c3a52-6a3e-4d1e-9a51-3c1f0b2e7a10")   # stable UUIDs between runs


def uid(*key):
    return str(uuid.uuid5(NS, "/".join(map(str, key))))


# ================================================================ S-expressions
class Q(str):
    """A quoted string token."""


def parse(text):
    toks = re.findall(r'\(|\)|"(?:\\.|[^"\\])*"|[^\s()]+', text)
    pos = 0

    def rd():
        nonlocal pos
        t = toks[pos]
        pos += 1
        if t == "(":
            out = []
            while toks[pos] != ")":
                out.append(rd())
            pos += 1
            return out
        if t.startswith('"'):
            return Q(t[1:-1].replace('\\"', '"').replace("\\\\", "\\"))
        return t
    return rd()


def dump(x, ind=0):
    if isinstance(x, list):
        if all(not isinstance(y, list) for y in x):
            return "(" + " ".join(dump(y) for y in x) + ")"
        s = "(" + dump(x[0])
        for y in x[1:]:
            s += "\n" + "\t" * (ind + 1) + dump(y, ind + 1)
        return s + "\n" + "\t" * ind + ")"
    if isinstance(x, Q):
        return '"' + x.replace("\\", "\\\\").replace('"', '\\"') + '"'
    if isinstance(x, float):
        return f"{x:.4f}".rstrip("0").rstrip(".")
    return str(x)


def q(s):
    return Q(s)


def child(node, key):
    return [c for c in node if isinstance(c, list) and c and c[0] == key]


# ================================================================ Symbol libraries
_libs = {}


def lib_symbol(lib_id):
    """The flattened library symbol, named lib_id, as the schematic embeds it."""
    lib, name = lib_id.split(":")
    if lib not in _libs:
        tree = parse(open(f"{SYMDIR}/{lib}.kicad_sym").read())
        _libs[lib] = {c[1]: c for c in child(tree, "symbol")}
    syms = _libs[lib]
    sym = syms[name]
    ext = child(sym, "extends")
    if not ext:
        out = [x for x in sym]
        out[1] = q(lib_id)
        return out
    parent = syms[ext[0][1]]
    props = {p[1]: p for p in child(sym, "property")}
    out = ["symbol", q(lib_id)]
    for c in parent[2:]:
        if isinstance(c, list) and c[0] == "property" and c[1] in props:
            out.append(props.pop(c[1]))
        elif isinstance(c, list) and c[0] == "symbol":
            sub = list(c)
            sub[1] = q(sub[1].replace(parent[1], name, 1))
            out.append(sub)
        else:
            out.append(c)
    # Child-only properties go before the unit sub-symbols
    idx = max(i for i, c in enumerate(out) if isinstance(c, list) and c[0] == "property") + 1
    out[idx:idx] = list(props.values())
    return out


def sym_pins(libsym):
    """[(number, x, y, angle, type)] in library coordinates (Y up), body style 1 only."""
    pins = []
    for sub in child(libsym, "symbol"):
        m = re.search(r"_(\d+)_(\d+)$", sub[1])
        if m and m.group(2) not in ("0", "1"):
            continue
        for p in child(sub, "pin"):
            at = child(p, "at")[0]
            pins.append((child(p, "number")[0][1], float(at[1]), float(at[2]),
                         float(at[3]) if len(at) > 3 else 0.0, p[1]))
    return pins


# ================================================================ Schematic
GRID = 2.54
STUB = 2.54
OUTWARD = {0: (-1, 0), 180: (1, 0), 90: (0, 1), 270: (0, -1)}   # schematic coords, Y down
LABEL_ANGLE = {(-1, 0): 180, (1, 0): 0, (0, 1): 270, (0, -1): 90}


def snap(v):
    return round(v / GRID) * GRID


def font(size=1.27, hide=False, justify=None):
    e = ["effects", ["font", ["size", size, size]]]
    if justify:
        e.append(["justify"] + justify.split())
    if hide:
        e.append(["hide", "yes"])
    return e


def build_schematic():
    root = uid("root")
    items, lib_syms = [], {}

    def place_symbol(part, x, y, ref, in_bom=True):
        lib_id = part["sym"]
        ls = lib_syms.setdefault(lib_id, lib_symbol(lib_id))
        su = uid("sym", ref)
        node = ["symbol", ["lib_id", q(lib_id)], ["at", x, y, 0], ["unit", 1],
                ["exclude_from_sim", "no"], ["in_bom", "yes" if in_bom else "no"],
                ["on_board", "yes" if part.get("fp") else "no"], ["dnp", "no"],
                ["uuid", q(su)]]
        values = {"Reference": ref, "Value": part["value"], "Footprint": part.get("fp") or "",
                  "Datasheet": None, "Description": None}
        for prop in child(ls, "property"):
            name = prop[1]
            if name not in values:
                continue
            p = list(prop)
            if values[name] is not None:
                p[2] = q(values[name])
            at = child(p, "at")[0]
            p[p.index(at)] = ["at", x + float(at[1]), y - float(at[2]), float(at[3]) if len(at) > 3 else 0]
            node.append(p)
        if part.get("lcsc"):
            node.append(["property", q("LCSC"), q(part["lcsc"]), ["at", x, y, 0], font(hide=True)])
        pins = sym_pins(ls)
        for num in sorted({p[0] for p in pins}):
            node.append(["pin", q(num), ["uuid", q(uid("pin", ref, num))]])
        node.append(["instances", ["project", q(PROJECT),
                                   ["path", q("/" + root), ["reference", q(ref)], ["unit", 1]]]])
        items.append(node)
        done = set()
        for num, px, py, ang, ptype in pins:
            sx, sy = x + px, y - py
            if (sx, sy) in done:
                continue
            done.add((sx, sy))
            net = part["pins"].get(num)
            if net is None:
                if ptype != "no_connect" and part.get("fp"):
                    items.append(["no_connect", ["at", sx, sy], ["uuid", q(uid("nc", ref, num))]])
                continue
            dx, dy = OUTWARD[int(ang) % 360]
            ex, ey = sx + dx * STUB, sy + dy * STUB
            items.append(["wire", ["pts", ["xy", sx, sy], ["xy", ex, ey]],
                          ["stroke", ["width", 0], ["type", "default"]], ["uuid", q(uid("w", ref, num))]])
            a = LABEL_ANGLE[(dx, dy)]
            items.append(["label", q(net), ["at", ex, ey, a],
                          font(justify="left bottom" if a in (0, 90) else "right bottom"),
                          ["uuid", q(uid("l", ref, num))]])

    def extent(part):
        ls = lib_syms.setdefault(part["sym"], lib_symbol(part["sym"]))
        pins = sym_pins(ls)
        xs = [p[1] for p in pins] or [0]
        ys = [-p[2] for p in pins] or [0]
        return min(xs), max(xs), min(ys), max(ys)

    # Lay the blocks out in rows across an A1 sheet
    x0, y0, width = 25.4, 30.48, 790.0
    bx, by, row_h = x0, y0, 0.0
    label_room = 22.86
    for title, parts in BLOCKS:
        cells = []
        for p in parts:
            l, r, t, b = extent(p)
            cells.append((p, l, r, t, b, (r - l) + 2 * label_room + 5.08, (b - t) + 15.24))
        block_w = sum(c[5] for c in cells)
        rows = []
        cur, cur_w = [], 0.0
        max_w = 240.0
        for c in cells:
            if cur and cur_w + c[5] > max_w:
                rows.append(cur)
                cur, cur_w = [], 0.0
            cur.append(c)
            cur_w += c[5]
        rows.append(cur)
        block_w = max(sum(c[5] for c in row) for row in rows)
        block_h = 10.16 + sum(max(c[6] for c in row) for row in rows)
        if bx + block_w > x0 + width:
            bx, by = x0, by + row_h + 7.62
            row_h = 0.0
        items.append(["text", q(title), ["exclude_from_sim", "no"], ["at", snap(bx), snap(by), 0],
                      font(2.0, justify="left bottom"), ["uuid", q(uid("t", title))]])
        cy = by + 7.62
        for row in rows:
            cx = bx
            h = max(c[6] for c in row)
            for p, l, r, t, b, w, _ in row:
                sx = snap(cx + label_room + 2.54 - l)
                sy = snap(cy + 5.08 - t)
                place_symbol(p, sx, sy, p["ref"], in_bom=bool(p.get("lcsc")))
                cx += w
            cy += h
        bx += block_w + 7.62
        row_h = max(row_h, block_h)

    # PWR_FLAGs in a row under everything
    fx, fy = x0, by + row_h + 12.7
    items.append(["text", q("Power flags"), ["exclude_from_sim", "no"], ["at", snap(fx), snap(fy), 0],
                  font(2.0, justify="left bottom"), ["uuid", q(uid("t", "flags"))]])
    for i, net in enumerate(PWR_FLAGS):
        place_symbol({"sym": "power:PWR_FLAG", "value": "PWR_FLAG", "pins": {"1": net}},
                     snap(fx + 10.16 + i * 25.4), snap(fy + 7.62), f"#FLG{i + 1:02d}")

    sch = ["kicad_sch", ["version", 20250114], ["generator", q("esp32-rover-gen")],
           ["generator_version", q("10.0")], ["uuid", q(root)], ["paper", q("A1")],
           ["title_block", ["title", q("esp32-rover main board v2 (JLCPCB assembly)")],
            ["rev", q("2")], ["comment", 1, q("Generated by pcb/gen/build.py from pcb/gen/parts.py")]],
           ["lib_symbols"] + list(lib_syms.values())]
    sch += items
    sch.append(["sheet_instances", ["path", q("/"), ["page", q("1")]]])
    sch.append(["embedded_fonts", "no"])
    with open(f"{OUT}/{PROJECT}.kicad_sch", "w") as f:
        f.write(dump(sch) + "\n")
    return {p["ref"]: uid("sym", p["ref"]) for p in PARTS}


# ================================================================ PCB
def comp_ref(comp):
    return child(comp, "ref")[0][1]


def trim_module_keepout(pcbnew, fp, holes, at, mm):
    """The WROOM-1 antenna keepout (and the courtyard drawn around it) is 48 mm wide and reaches
    the M3 holes in the top corners. Cut the holes out of the keepout and shrink the courtyard
    to the module body; the M3 screws stay about 7 mm from the antenna."""
    for z in fp.Zones():
        cut = pcbnew.SHAPE_POLY_SET()
        for h in holes:
            cut.NewOutline()
            for i in range(32):
                import math
                a = 2 * math.pi * i / 32
                cut.Append(pcbnew.VECTOR2I(int(h.x + mm(3.8) * math.cos(a)), int(h.y + mm(3.8) * math.sin(a))))
        z.Outline().BooleanSubtract(cut)
    for g in list(fp.GraphicalItems()):
        if g.GetLayer() == pcbnew.F_CrtYd:
            fp.Remove(g)
    cy = pcbnew.PCB_SHAPE(fp, pcbnew.SHAPE_T_RECTANGLE)
    cy.SetLayer(pcbnew.F_CrtYd)
    cy.SetWidth(mm(0.05))
    cy.SetStart(pcbnew.VECTOR2I(at.x - mm(9.78), at.y - mm(13.05)))
    cy.SetEnd(pcbnew.VECTOR2I(at.x + mm(9.78), at.y + mm(13.47)))
    fp.Add(cy)


def build_pcb(sym_uuids):
    import pcbnew
    mm = pcbnew.FromMM
    ORG = (100.0, 100.0)   # board top left on the page
    SIZE = 60.0

    def V(x, y):
        return pcbnew.VECTOR2I(mm(ORG[0] + x), mm(ORG[1] + y))

    path = f"{OUT}/{PROJECT}.kicad_pcb"
    if os.path.exists(path):
        os.remove(path)
    board = pcbnew.NewBoard(path)   # picks up the design rules in main.kicad_pro
    board.SetCopperLayerCount(2)

    # Pad nets and fields come from the netlist KiCad exports from the schematic (build.sh), so
    # the board matches the schematic exactly
    netlist = parse(open(f"{OUT}/gen/out/{PROJECT}.net").read())
    pad_net, fields = {}, {}
    for comp in child(child(netlist, "components")[0], "comp"):
        fields[comp_ref(comp)] = {k.capitalize(): (child(comp, k) or [[k, ""]])[0][1]
                                  for k in ("description", "datasheet")}
    nets = {}
    for n in child(child(netlist, "nets")[0], "net"):
        name = child(n, "name")[0][1]
        ni = pcbnew.NETINFO_ITEM(board, name)
        board.Add(ni)
        nets[name] = ni
        for node in child(n, "node"):
            pad_net[(child(node, "ref")[0][1], child(node, "pin")[0][1])] = ni

    holes = [p["at"] for p in PARTS if p["ref"].startswith("H")]
    for p in PARTS:
        lib, name = p["fp"].split(":")
        fp = pcbnew.FootprintLoad(f"{FPDIR}/{lib}.pretty", name)
        fp.SetReference(p["ref"])
        fp.SetValue(p["value"])
        fp.SetFPIDAsString(p["fp"])
        fp.SetPath(pcbnew.KIID_PATH("/" + sym_uuids[p["ref"]]))
        fp.SetSheetname("Root")
        fp.SetSheetfile(f"{PROJECT}.kicad_sch")
        for k, v in fields.get(p["ref"], {}).items():
            fp.SetField(k, v)
            fp.GetField(k).SetVisible(False)
        if p.get("lcsc"):
            fp.SetField("LCSC", p["lcsc"])
            fld = fp.GetField("LCSC")
            fld.SetVisible(False)
            fld.SetLayer(pcbnew.F_Fab)
        else:
            fp.SetExcludedFromBOM(True)
        board.Add(fp)
        fp.SetPosition(V(*p["at"]))
        fp.SetOrientationDegrees(p["rot"])
        for pad in fp.Pads():
            ni = pad_net.get((p["ref"], pad.GetNumber()))
            if ni:
                pad.SetNet(ni)
        fp.Reference().SetTextSize(pcbnew.VECTOR2I(mm(0.8), mm(0.8)))
        fp.Reference().SetTextThickness(mm(0.12))
        if p["ref"].startswith("SW"):
            fp.Reference().SetVisible(False)   # the silkscreen labels them RST and BOOT
        if p.get("solid_zone"):
            fp.SetLocalZoneConnection(pcbnew.ZONE_CONNECTION_FULL)
        if p.get("clearance"):
            fp.SetLocalClearance(mm(p["clearance"]))
        if p["ref"] == "U1":
            trim_module_keepout(pcbnew, fp, [V(*h) for h in holes], V(*p["at"]), mm)

    # Outline
    edge = pcbnew.PCB_SHAPE(board, pcbnew.SHAPE_T_RECTANGLE)
    edge.SetStart(V(0, 0))
    edge.SetEnd(V(SIZE, SIZE))
    edge.SetLayer(pcbnew.Edge_Cuts)
    edge.SetWidth(mm(0.1))
    board.Add(edge)

    for text, x, y, rot in SILK:
        t = pcbnew.PCB_TEXT(board)
        t.SetText(text)
        t.SetPosition(V(x, y))
        t.SetTextAngleDegrees(rot)
        t.SetLayer(pcbnew.F_SilkS)
        t.SetTextSize(pcbnew.VECTOR2I(mm(1.0), mm(1.0)))
        t.SetTextThickness(mm(0.15))
        board.Add(t)

    # GND pours on both layers
    for layer in (pcbnew.F_Cu, pcbnew.B_Cu):
        z = pcbnew.ZONE(board)
        z.SetLayer(layer)
        z.SetNet(nets["/GND"])
        z.SetLocalClearance(mm(0.3))
        z.SetMinThickness(mm(0.2))
        z.SetThermalReliefGap(mm(0.3))
        z.SetThermalReliefSpokeWidth(mm(0.4))
        z.SetPadConnection(pcbnew.ZONE_CONNECTION_THERMAL)
        z.SetAssignedPriority(0)
        ol = z.Outline()
        ol.NewOutline()
        for x, y in ((0.3, 0.3), (SIZE - 0.3, 0.3), (SIZE - 0.3, SIZE - 0.3), (0.3, SIZE - 0.3)):
            ol.Append(V(x, y))
        board.Add(z)

    pcbnew.ZONE_FILLER(board).Fill(board.Zones())
    board.Save(path)


if __name__ == "__main__":
    what = sys.argv[1] if len(sys.argv) > 1 else "all"
    uuids = build_schematic() if what in ("all", "sch") else {p["ref"]: uid("sym", p["ref"]) for p in PARTS}
    if what in ("all", "pcb"):
        build_pcb(uuids)


# ================================================================ JLCPCB BOM and CPL
def write_jlc():
    """gen/out/jlcpcb/bom.csv and cpl.csv for JLCPCB assembly (positions read from the board)."""
    import csv
    import pcbnew
    board = pcbnew.LoadBoard(f"{OUT}/{PROJECT}.kicad_pcb")
    d = f"{OUT}/gen/out/jlcpcb"
    os.makedirs(d, exist_ok=True)
    groups = {}
    for p in PARTS:
        if p.get("lcsc"):
            groups.setdefault((p["value"], p["fp"].split(":")[1], p["lcsc"]), []).append(p["ref"])
    with open(f"{d}/bom.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["Comment", "Designator", "Footprint", "LCSC Part #"])
        for (value, fp, lcsc), refs in sorted(groups.items(), key=lambda g: g[1][0]):
            w.writerow([value, ",".join(refs), fp, lcsc])
    with open(f"{d}/cpl.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["Designator", "Mid X", "Mid Y", "Layer", "Rotation"])
        org = board.GetBoardEdgesBoundingBox().GetOrigin()
        for fp in board.GetFootprints():
            if fp.IsExcludedFromBOM():
                continue
            pos = fp.GetPosition()
            # JLCPCB: Y up from the bottom left corner of the board
            h = board.GetBoardEdgesBoundingBox().GetHeight()
            w.writerow([fp.GetReference(), f"{pcbnew.ToMM(pos.x - org.x):.3f}mm",
                        f"{pcbnew.ToMM(org.y + h - pos.y):.3f}mm", "Top",
                        f"{fp.GetOrientationDegrees() % 360:.0f}"])


if __name__ == "__main__" and len(sys.argv) > 1 and sys.argv[1] == "jlc":
    write_jlc()
