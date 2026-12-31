#!/usr/bin/env python3
"""
EcoFlexAI — EasyEDA Pro (.epro) Electrical Netlist Compressor & Query Tool

Parses an EasyEDA Pro .epro archive (multi-MB PCB + schematic + symbol JSON),
strips all copper/silkscreen/polygon geometry, and builds a compact, cached
electrical netlist index (components, parts, values, symbol pin names, and
physical PCB PAD_NET connections).

Supports fast CLI queries for:
  --summary                      High-level board & IC inventory
  --search PATTERN               Search components by designator/part/value/desc
  --comp DES [DES ...]           Show full pin-to-net table for component(s)
  --net PATTERN [PATTERN ...]    Show all components connected to matching net(s)
  --between DES_A DES_B          Trace direct & 1-hop passive paths between 2 ICs
  --check-peri PERI.XML          Cross-check FPGA PCB netlist vs Efinity .peri.xml
  --export-json OUT.json         Write compressed netlist JSON for external scripts
"""

import argparse
import fnmatch
import hashlib
import json
import os
import re
import sys
import xml.etree.ElementTree as ET
import zipfile
from collections import defaultdict


def natural_key(s: str):
    return [int(t) if t.isdigit() else t.lower() for t in re.split(r"(\d+)", str(s))]


def parse_symbol_pins(zf: zipfile.ZipFile, sym_id: str) -> dict:
    """Extract {pin_number: pin_name} from SYMBOL/<sym_id>.esym (including multi-part)."""
    path = f"SYMBOL/{sym_id}.esym"
    if path not in zf.namelist():
        return {}
    pin_attrs = defaultdict(dict)
    with zf.open(path) as f:
        for raw in f:
            line = raw.decode("utf-8", errors="replace").strip()
            if not line.startswith('["ATTR"'):
                continue
            try:
                arr = json.loads(line)
            except Exception:
                continue
            # ["ATTR", elem_id, parent_pin_id, key, value, ...]
            if len(arr) >= 5 and arr[3] in ("NAME", "NUMBER"):
                pin_attrs[arr[2]][arr[3]] = str(arr[4])
    pins = {}
    for _, pa in pin_attrs.items():
        num = pa.get("NUMBER")
        name = pa.get("NAME", "")
        if num is not None:
            pins[num] = name
    return pins


def extract_netlist_from_epro(epro_path: str, board_name: str = "Board1") -> dict:
    """Parse .epro ZIP and return a compact electrical netlist dict."""
    with zipfile.ZipFile(epro_path, "r") as zf:
        pj = json.loads(zf.read("project.json").decode("utf-8"))
        boards = pj.get("boards", {})
        if board_name not in boards:
            board_name = next(iter(boards.keys()))
        pcb_id = boards[board_name]["pcb"]
        pcb_path = f"PCB/{pcb_id}.epcb"
        devices = pj.get("devices", {})
        footprints = pj.get("footprints", {})
        schematics = {k: v.get("name", k) for k, v in pj.get("schematics", {}).items()}

        in_pcb = False
        comp_meta = {}
        comp_attrs = defaultdict(dict)
        pad_nets = []

        with zf.open(pcb_path) as f:
            for raw in f:
                line = raw.decode("utf-8", errors="replace").strip()
                if not line.startswith("["):
                    continue
                # Fast prefix filter to skip 20k+ LINE/VIA/POUR/POLY records
                if line.startswith('["DOCTYPE"'):
                    arr = json.loads(line)
                    in_pcb = (len(arr) >= 2 and arr[1] == "PCB")
                    continue
                if not in_pcb:
                    continue
                if line.startswith('["COMPONENT"'):
                    arr = json.loads(line)
                    meta = arr[7] if len(arr) > 7 and isinstance(arr[7], dict) else {}
                    comp_meta[arr[1]] = {
                        "x": arr[4],
                        "y": arr[5],
                        "rot": arr[6],
                        "reuse_block": meta.get("Reuse Block", ""),
                        "value_meta": meta.get("Value", ""),
                        "desc_meta": meta.get("Description", ""),
                        "mpn_meta": meta.get("Manufacturer Part", ""),
                    }
                elif line.startswith('["ATTR"'):
                    arr = json.loads(line)
                    if len(arr) >= 9:
                        comp_attrs[arr[3]][arr[7]] = arr[8]
                elif line.startswith('["PAD_NET"'):
                    arr = json.loads(line)
                    # ["PAD_NET", comp_elem_id, pad_num, net_name, pad_id]
                    if len(arr) >= 4:
                        pad_nets.append((arr[1], str(arr[2]), str(arr[3])))

        # Cache symbol pin maps per symbol UUID
        sym_pin_cache = {}
        components = {}
        elem_to_des = {}

        for cid, meta in comp_meta.items():
            attrs = comp_attrs.get(cid, {})
            des = str(attrs.get("Designator", cid))
            # Handle rare duplicate designators cleanly
            if des in components:
                suffix = 2
                while f"{des}#{suffix}" in components:
                    suffix += 1
                des = f"{des}#{suffix}"
            elem_to_des[cid] = des

            dev_id = attrs.get("Device", "")
            dev = devices.get(dev_id, {})
            dev_attrs = dev.get("attributes", {})
            fp_id = attrs.get("Footprint", "")
            fp_info = footprints.get(fp_id, {})
            fp_title = fp_info.get("title", fp_id) if isinstance(fp_info, dict) else str(fp_info)

            sym_id = dev_attrs.get("Symbol", "")
            if sym_id and sym_id not in sym_pin_cache:
                sym_pin_cache[sym_id] = parse_symbol_pins(zf, sym_id)
            pin_names = sym_pin_cache.get(sym_id, {})

            part = (
                dev_attrs.get("Manufacturer Part")
                or meta.get("mpn_meta")
                or dev.get("title")
                or attrs.get("Name")
                or ""
            )
            value = dev_attrs.get("Value") or meta.get("value_meta") or ""
            desc = dev_attrs.get("Description") or meta.get("desc_meta") or ""

            components[des] = {
                "designator": des,
                "part": str(part),
                "title": str(dev.get("title", "")),
                "value": str(value),
                "description": str(desc),
                "footprint": str(fp_title),
                "reuse_block": str(meta.get("reuse_block", "")),
                "pin_names": pin_names,
                "pins": {},  # pad_num -> net_name
            }

        nets = defaultdict(list)
        for cid, pad_num, net_name in pad_nets:
            des = elem_to_des.get(cid)
            if not des:
                continue
            components[des]["pins"][pad_num] = net_name
            if net_name:
                nets[net_name].append([des, pad_num])

        # Sort net endpoints deterministically
        for n in nets:
            nets[n].sort(key=lambda x: (natural_key(x[0]), natural_key(x[1])))

        return {
            "project": pj.get("config", {}).get("title", os.path.basename(epro_path)),
            "board": board_name,
            "pcb_id": pcb_id,
            "schematics": sorted(schematics.values(), key=str.lower),
            "component_count": len(components),
            "net_count": len(nets),
            "components": components,
            "nets": dict(nets),
        }


def load_netlist(epro_path: str, board_name: str = "Board1", rebuild: bool = False) -> dict:
    st = os.stat(epro_path)
    key = hashlib.sha1(f"{os.path.abspath(epro_path)}:{st.st_mtime_ns}:{st.st_size}:{board_name}".encode()).hexdigest()[:12]
    cache_path = f"/tmp/easyeda_netlist_{key}.json"
    if not rebuild and os.path.exists(cache_path):
        with open(cache_path, "r") as f:
            return json.load(f)
    data = extract_netlist_from_epro(epro_path, board_name=board_name)
    with open(cache_path, "w") as f:
        json.dump(data, f, separators=(",", ":"))
    return data


def is_power_net(net: str) -> bool:
    u = net.upper()
    return (
        u in ("GND", "AGND", "PGND", "DGND", "3V3", "3.3V", "5V", "12V", "1V2", "1.2V", "1V8", "1.8V", "2V5", "2.5V", "VBUS", "VM")
        or u.startswith(("GND", "+3V3", "+5V", "+12V", "VCC", "VDD", "1V", "3V3", "3.3V", "5V_", "12V_", "VM_"))
    )


def cmd_summary(data: dict):
    comps = data["components"]
    print(f"Project: {data['project']}  |  Board: {data['board']}  |  Components: {data['component_count']}  |  Nets: {data['net_count']}")
    print(f"Schematic sheets ({len(data['schematics'])}): {', '.join(data['schematics'])}")
    print()

    # Group non-passive key components (U*, J*, P*, Q*, M*, Y*, X*, SW*, F*, CN*, CON*, H*, LED*)
    groups = defaultdict(list)
    for des, c in sorted(comps.items(), key=lambda kv: natural_key(kv[0])):
        m = re.match(r"^([A-Za-z]+)", des)
        prefix = m.group(1).upper() if m else "OTHER"
        groups[prefix].append(c)

    print("Component counts by prefix:")
    print("  " + ", ".join(f"{k}:{len(v)}" for k, v in sorted(groups.items())))
    print()

    # Show ICs (U*) grouped by part
    by_part = defaultdict(list)
    for c in groups.get("U", []):
        key = c["part"] or c["title"] or c["footprint"]
        by_part[key].append(c["designator"])
    print(f"=== ICs (U*: {len(groups.get('U', []))}) ===")
    for part, dlist in sorted(by_part.items(), key=lambda kv: natural_key(kv[1][0])):
        sample = comps[dlist[0]]
        print(f"  {', '.join(dlist):28s} | {part:32s} | {len(sample['pins']):3d} pads | {sample['reuse_block']}")

    # Show Connectors (J*, P*, CN*, H*, X*)
    conns = []
    for pref in ("J", "P", "CN", "CON", "H", "X", "USB", "ETH", "M"):
        conns.extend(groups.get(pref, []))
    if conns:
        print(f"\n=== Connectors / Headers / Crystals ({len(conns)}) ===")
        by_c = defaultdict(list)
        for c in conns:
            key = f"{c['part'] or c['title']} ({len(c['pins'])}p)"
            by_c[key].append(c["designator"])
        for part, dlist in sorted(by_c.items(), key=lambda kv: natural_key(kv[1][0])):
            print(f"  {', '.join(dlist):28s} | {part}")

    # Show Transistors / MOSFETs (Q*)
    if groups.get("Q"):
        print(f"\n=== MOSFETs / Transistors (Q*: {len(groups['Q'])}) ===")
        by_q = defaultdict(list)
        for c in groups["Q"]:
            by_q[c["part"] or c["title"]].append(c["designator"])
        for part, dlist in sorted(by_q.items()):
            print(f"  {len(dlist):2d}x {part:32s} : {', '.join(dlist)}")


def cmd_search(data: dict, patterns: list):
    comps = data["components"]
    regexes = [re.compile(p, re.IGNORECASE) for p in patterns]
    hits = []
    for des, c in sorted(comps.items(), key=lambda kv: natural_key(kv[0])):
        hay = " ".join([des, c["part"], c["title"], c["value"], c["description"], c["footprint"], c["reuse_block"]])
        if all(r.search(hay) for r in regexes):
            hits.append(c)
    print(f"Matched {len(hits)} components:")
    for c in hits:
        print(f"  {c['designator']:8s} | {c['part'] or c['title']:30s} | val={c['value']:10s} | {len(c['pins']):3d}p | blk={c['reuse_block']:18s} | {c['footprint']}")


def fmt_peers(data: dict, net: str, self_des: str, max_peers: int = 8) -> str:
    if not net:
        return "(NC)"
    if is_power_net(net):
        return f"[PWR {len(data['nets'].get(net, []))} pins]"
    eps = data["nets"].get(net, [])
    peers = []
    for d, p in eps:
        if d == self_des:
            continue
        c = data["components"].get(d, {})
        pname = c.get("pin_names", {}).get(p, "")
        label = f"{d}.{p}({pname})" if pname and pname != p else f"{d}.{p}"
        part = c.get("part") or c.get("value") or ""
        if d[0] in ("U", "J", "Q", "P") and part:
            label += f"[{part[:14]}]"
        elif d[0] in ("R", "C", "L") and c.get("value"):
            label += f"[{c['value']}]"
        peers.append(label)
    if len(peers) > max_peers:
        return ", ".join(peers[:max_peers]) + f" (+{len(peers) - max_peers} more)"
    return ", ".join(peers) if peers else "(single pin)"


def cmd_comp(data: dict, targets: list, skip_power: bool = False):
    comps = data["components"]
    matched = []
    for t in targets:
        if t in comps:
            matched.append(t)
        else:
            for des in sorted(comps.keys(), key=natural_key):
                if fnmatch.fnmatch(des.upper(), t.upper()):
                    if des not in matched:
                        matched.append(des)
    if not matched:
        print(f"No components matched: {targets}")
        return
    for des in matched:
        c = comps[des]
        print(f"\n=== {des}: {c['part'] or c['title']} (val={c['value']}, fp={c['footprint']}, blk={c['reuse_block']}) ===")
        for pad in sorted(c["pins"].keys(), key=natural_key):
            net = c["pins"][pad]
            if skip_power and net and is_power_net(net):
                continue
            pname = c["pin_names"].get(pad, "")
            peers = fmt_peers(data, net, des)
            print(f"  Pin {pad:4s} ({pname:16s}) -> {net or 'NC':28s} | {peers}")


def cmd_net(data: dict, patterns: list):
    nets = data["nets"]
    comps = data["components"]
    matched = []
    for n in sorted(nets.keys(), key=natural_key):
        if any(fnmatch.fnmatch(n.upper(), p.upper()) or re.search(p, n, re.IGNORECASE) for p in patterns):
            matched.append(n)
    print(f"Matched {len(matched)} nets:")
    for n in matched:
        eps = nets[n]
        parts = []
        for d, p in eps:
            c = comps.get(d, {})
            pname = c.get("pin_names", {}).get(p, "")
            lbl = f"{d}.{p}({pname})" if pname and pname != p else f"{d}.{p}"
            if d[0] in ("U", "J", "Q", "P"):
                lbl += f"[{c.get('part') or c.get('title')}]"
            elif c.get("value"):
                lbl += f"[{c['value']}]"
            parts.append(lbl)
        print(f"  {n:30s} ({len(eps):2d}): " + ", ".join(parts))


def cmd_between(data: dict, des_a: str, des_b: str):
    comps = data["components"]
    nets = data["nets"]
    if des_a not in comps or des_b not in comps:
        print(f"Component not found: {des_a} or {des_b}")
        return
    ca, cb = comps[des_a], comps[des_b]
    nets_a = {net: pad for pad, net in ca["pins"].items() if net and not is_power_net(net)}
    nets_b = {net: pad for pad, net in cb["pins"].items() if net and not is_power_net(net)}

    print(f"=== Connections between {des_a} ({ca['part']}) and {des_b} ({cb['part']}) ===")
    direct = sorted(set(nets_a.keys()) & set(nets_b.keys()), key=natural_key)
    print(f"Direct nets ({len(direct)}):")
    for n in direct:
        pa, pb = nets_a[n], nets_b[n]
        na, nb = ca["pin_names"].get(pa, ""), cb["pin_names"].get(pb, "")
        print(f"  {n:26s} : {des_a}.{pa}({na}) <--> {des_b}.{pb}({nb})")

    # 1-hop through 2-pin passive (R*, L*, FB*, D*)
    hops = []
    for n_a, pa in nets_a.items():
        if n_a in direct:
            continue
        for d, _ in nets.get(n_a, []):
            if d in (des_a, des_b):
                continue
            cd = comps.get(d, {})
            if len(cd.get("pins", {})) == 2 and d[0] in ("R", "L", "F", "D"):
                other_nets = [nx for nx in cd["pins"].values() if nx and nx != n_a]
                for n_b in other_nets:
                    if n_b in nets_b:
                        pb = nets_b[n_b]
                        hops.append((n_a, pa, d, cd.get("value") or cd.get("part"), n_b, pb))
    if hops:
        print(f"1-hop passive connections ({len(hops)}):")
        for n_a, pa, d, val, n_b, pb in sorted(hops, key=lambda x: natural_key(x[0])):
            na, nb = ca["pin_names"].get(pa, ""), cb["pin_names"].get(pb, "")
            print(f"  {des_a}.{pa}({na}) --[{n_a}]-- {d}({val}) --[{n_b}]-- {des_b}.{pb}({nb})")


def load_pinout_csv(csv_path: str):
    """Return ball->gpio_def (base name without _CLKN2 suffix) and gpio_def->ball."""
    ball_to_pin = {}
    pin_to_ball = {}
    with open(csv_path, "r") as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("#") or line.startswith("Pin Number,"):
                continue
            parts = line.split(",")
            if len(parts) < 2:
                continue
            ball = parts[0].strip()
            raw_name = parts[1].strip()
            # Normalize Efinity resource name: e.g. GPIOT_RXN29_CLKN2 -> GPIOT_RXN29, GPIOL_66_CLK0 -> GPIOL_66
            m = re.match(r"^(GPIO[LRTB]_(?:RX[PN]\d+|TX[PN]\d+|\d+))", raw_name)
            base_name = m.group(1) if m else raw_name
            ball_to_pin[ball] = (base_name, raw_name)
            pin_to_ball[base_name] = ball
            pin_to_ball[raw_name] = ball
    return ball_to_pin, pin_to_ball


def cmd_check_peri(data: dict, peri_xml: str, pinout_csv: str, fpga_des: str = None, filter_pat: str = None):
    comps = data["components"]
    if not fpga_des:
        # Auto-find T120F324
        for d, c in comps.items():
            if "T120F324" in (c["part"] + c["title"] + c["footprint"]).upper():
                fpga_des = d
                break
    if not fpga_des or fpga_des not in comps:
        print("Could not find T120F324 FPGA in netlist; pass --fpga <DES>")
        return

    ball_to_pin, pin_to_ball = load_pinout_csv(pinout_csv)

    # Parse Efinity .peri.xml GPIOs
    tree = ET.parse(peri_xml)
    root = tree.getroot()
    ns = {"efxpt": "http://www.efinixinc.com/peri_design_db"}
    peri_gpios = {}  # gpio_def -> (signal_name, mode)
    peri_by_sig = {}
    for g in root.findall(".//efxpt:gpio", ns):
        name = g.attrib.get("name", "")
        gdef = g.attrib.get("gpio_def", "")
        mode = g.attrib.get("mode", "")
        peri_gpios[gdef] = (name, mode)
        peri_by_sig[name] = (gdef, mode)

    fpga = comps[fpga_des]
    print(f"=== Cross-check: EasyEDA {fpga_des} ({fpga['part']}) vs {os.path.basename(peri_xml)} ===")
    print(f"FPGA PCB pads: {len(fpga['pins'])}  |  .peri.xml GPIOs: {len(peri_gpios)}\n")

    mismatches = []
    missing_in_peri = []
    matches = []

    for ball in sorted(fpga["pins"].keys(), key=natural_key):
        net = fpga["pins"][ball]
        if not net or is_power_net(net):
            continue
        if filter_pat and not re.search(filter_pat, net, re.IGNORECASE):
            # Also check if peri signal matches filter
            gdef_tmp = ball_to_pin.get(ball, ("", ""))[0]
            psig_tmp = peri_gpios.get(gdef_tmp, ("", ""))[0]
            if not re.search(filter_pat, psig_tmp, re.IGNORECASE):
                continue
        gdef, raw_name = ball_to_pin.get(ball, ("UNKNOWN", "UNKNOWN"))
        if gdef in peri_gpios:
            psig, pmode = peri_gpios[gdef]
            # Normalize names for comparison (- vs _, case)
            n_norm = re.sub(r"[^A-Z0-9]", "", net.upper())
            p_norm = re.sub(r"[^A-Z0-9]", "", psig.upper())
            if n_norm == p_norm or p_norm in n_norm or n_norm in p_norm:
                matches.append((ball, gdef, net, psig, pmode))
            else:
                mismatches.append((ball, gdef, net, psig, pmode))
        else:
            if gdef.startswith("GPIO"):
                missing_in_peri.append((ball, gdef, net))

    print(f"MATCHES ({len(matches)}):")
    for ball, gdef, net, psig, pmode in matches:
        print(f"  OK   Ball {ball:3s} = {gdef:14s} | PCB: {net:24s} | PERI: {psig:22s} ({pmode})")

    if mismatches:
        print(f"\n*** MISMATCHES ({len(mismatches)}) ***:")
        for ball, gdef, net, psig, pmode in mismatches:
            print(f"  DIFF Ball {ball:3s} = {gdef:14s} | PCB: {net:24s} | PERI: {psig:22s} ({pmode})")

    if missing_in_peri:
        print(f"\n--- IN PCB BUT NOT IN .peri.xml ({len(missing_in_peri)}) ---")
        for ball, gdef, net in missing_in_peri:
            print(f"  NEW  Ball {ball:3s} = {gdef:14s} | PCB: {net:24s} | peers: {fmt_peers(data, net, fpga_des, 4)}")


def main():
    ap = argparse.ArgumentParser(description="EasyEDA Pro (.epro) Electrical Netlist Parser & Query Tool")
    ap.add_argument("epro", nargs="?", default="/home/olle/EcoFlexAI/EasyEDA/ProPrj_FPGA_motors_V3_0_4_2026-12-31.epro",
                    help="Path to .epro file")
    ap.add_argument("--board", default="Board1", help="Board name in project.json (default: Board1)")
    ap.add_argument("--rebuild", action="store_true", help="Ignore cache and re-parse .epro")
    ap.add_argument("--export-json", metavar="FILE", help="Export compressed electrical netlist to JSON file")
    ap.add_argument("--summary", action="store_true", help="Print high-level board summary")
    ap.add_argument("--search", nargs="+", metavar="REGEX", help="Search components matching all regexes")
    ap.add_argument("--comp", nargs="+", metavar="DES", help="Show full pinout & net connections for component(s)")
    ap.add_argument("--no-power", action="store_true", help="Hide GND/power pins in --comp output")
    ap.add_argument("--net", nargs="+", metavar="PAT", help="Show all pins connected to matching net(s)")
    ap.add_argument("--between", nargs=2, metavar=("DES_A", "DES_B"), help="Trace connections between two components")
    ap.add_argument("--check-peri", metavar="PERI_XML", help="Cross-check T120F324 PCB netlist vs Efinity .peri.xml")
    ap.add_argument("--pinout", default="/home/olle/EcoFlexAI/fpga/T120F324/outflow/EcoFlexAI_T120.pinout.csv",
                    help="Efinity pinout.csv for ball->GPIO mapping")
    ap.add_argument("--fpga", help="FPGA designator override for --check-peri")
    ap.add_argument("--filter", help="Regex filter on net/signal name for --check-peri")

    args = ap.parse_args()
    data = load_netlist(args.epro, board_name=args.board, rebuild=args.rebuild)

    if args.export_json:
        with open(args.export_json, "w") as f:
            json.dump(data, f, indent=2)
        print(f"Exported compressed netlist ({os.path.getsize(args.export_json):,} bytes) to {args.export_json}")

    did_any = bool(args.export_json)
    if args.summary:
        cmd_summary(data)
        did_any = True
    if args.search:
        cmd_search(data, args.search)
        did_any = True
    if args.comp:
        cmd_comp(data, args.comp, skip_power=args.no_power)
        did_any = True
    if args.net:
        cmd_net(data, args.net)
        did_any = True
    if args.between:
        cmd_between(data, args.between[0], args.between[1])
        did_any = True
    if args.check_peri:
        cmd_check_peri(data, args.check_peri, args.pinout, fpga_des=args.fpga, filter_pat=args.filter)
        did_any = True

    if not did_any:
        cmd_summary(data)


if __name__ == "__main__":
    main()
