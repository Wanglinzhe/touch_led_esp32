#!/usr/bin/env python3
"""
4-Layer PCB Router + Copper Pour + Gerber/Drill Exporter for Grating Lower Board v6.
  - Compiles & runs astar_router.cpp (C++17 0.125 mm grid, 45-deg traces, F.Cu/B.Cu signals)
  - Keeps In1.Cu (solid GND plane) and In2.Cu (split V5_A/V5_SYS/V3V3_D) 100% unbroken
  - Routes critical nets first: 24MHz HSE -> USB 2.0 -> ADC/DAC diff pairs -> Power -> Digital
  - Adds GND stitching vias + fills all 4 copper pour layers via KiCad pcbnew ZONE_FILLER
  - Verifies connectivity and exports JLCPCB Gerbers + Excellon drill files
Must be run with system /usr/bin/python3 (which has KiCad 7 pcbnew bindings).
"""
import math
import os
import subprocess
import pcbnew

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
KICAD_DIR = os.path.normpath(os.path.join(SCRIPT_DIR, "..", "kicad"))
EXPORT_DIR = os.path.normpath(os.path.join(SCRIPT_DIR, "..", "exports"))
GERBER_DIR = os.path.join(EXPORT_DIR, "gerbers")
PCB_PATH = os.path.join(KICAD_DIR, "grating_lower_g431.kicad_pcb")
CPP_SRC = os.path.join(SCRIPT_DIR, "astar_router.cpp")
ROUTER_BIN = "/tmp/astar_router"

P0_XTAL = {"OSC_IN", "OSC_OUT"}
P1_USB = {"USB_DP", "USB_DM", "USB_DP_C", "USB_DM_C"}
P2_ANALOG = {
    "J1_SIN_P", "J1_SIN_N", "J1_COS_P", "J1_COS_N",
    "J1_SIN_IP", "J1_SIN_IN", "J1_COS_IP", "J1_COS_IN",
    "AFE_SIN_P", "AFE_SIN_N", "AFE_COS_P", "AFE_COS_N",
    "ADC_SIN_P", "ADC_SIN_N", "ADC_COS_P", "ADC_COS_N",
    "DAC_SIN", "DAC_COS", "DAC_SIN_F", "DAC_COS_F",
    "J3_SIN_P", "J3_SIN_N", "J3_COS_P", "J3_COS_N",
    "J3_SIN_OP", "J3_SIN_ON", "J3_COS_OP", "J3_COS_ON",
    "J3_SIN_IP", "J3_SIN_IN", "J3_COS_IP", "J3_COS_IN",
    "VOCM_1V25", "VOCM_2V5", "VREF_2V5",
}
P3_POWER = {
    "VBAT_IN", "VBAT_PROT", "V5_RAW", "V5_SYS", "VBUS_USB", "VBUS_CHG",
    "V5_J1", "V5_J2", "V5_J3", "V5_A", "V3V3_D", "V3V3_A",
}


def net_priority_and_width(name: str):
    if name in P0_XTAL:
        return (0, 0.20)
    if name in P1_USB:
        return (1, 0.20)
    if name in P2_ANALOG:
        return (2, 0.20)
    if name in P3_POWER:
        return (3, 0.35)
    return (4, 0.20)


def add_gnd_vias(board: pcbnew.BOARD, step_mm: float = 11.0, clearance_mm: float = 0.75):
    """Add GND stitching vias across open board areas + near any isolated SMD GND pad."""
    gnd_net = board.FindNet("GND")
    if gnd_net is None:
        return 0

    obstacles = []
    for fp in board.GetFootprints():
        for pad in fp.Pads():
            pos = pad.GetPosition()
            sz = pad.GetSize()
            r = max(pcbnew.ToMM(sz.x), pcbnew.ToMM(sz.y)) * 0.5
            obstacles.append((pcbnew.ToMM(pos.x), pcbnew.ToMM(pos.y), r, pad.GetNetname()))
    for tr in board.GetTracks():
        nname = tr.GetNetname()
        if isinstance(tr, pcbnew.PCB_VIA):
            pos = tr.GetPosition()
            obstacles.append((pcbnew.ToMM(pos.x), pcbnew.ToMM(pos.y), pcbnew.ToMM(tr.GetWidth()) * 0.5, nname))
        else:
            s, e = tr.GetStart(), tr.GetEnd()
            w = pcbnew.ToMM(tr.GetWidth()) * 0.5
            sx, sy = pcbnew.ToMM(s.x), pcbnew.ToMM(s.y)
            ex, ey = pcbnew.ToMM(e.x), pcbnew.ToMM(e.y)
            dist = math.hypot(ex - sx, ey - sy)
            n = max(2, int(dist / 0.8) + 1)
            for k in range(n + 1):
                t = k / n
                obstacles.append((sx + (ex - sx) * t, sy + (ey - sy) * t, w, nname))

    added = 0
    via_r = 0.275
    xs = [16.5 + i * step_mm for i in range(8)]
    ys = [11.5 + j * step_mm for j in range(8)]
    for vx in xs:
        for vy in ys:
            if not (15.0 <= vx <= 91.5 and 10.0 <= vy <= 83.5):
                continue
            ok = True
            for ox, oy, orad, _ in obstacles:
                if math.hypot(vx - ox, vy - oy) < (orad + via_r + clearance_mm):
                    ok = False
                    break
            if ok:
                via = pcbnew.PCB_VIA(board)
                via.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(vx), pcbnew.FromMM(vy)))
                via.SetWidth(pcbnew.FromMM(0.55))
                via.SetDrill(pcbnew.FromMM(0.30))
                via.SetViaType(pcbnew.VIATYPE_THROUGH)
                via.SetNet(gnd_net)
                board.Add(via)
                obstacles.append((vx, vy, via_r, "GND"))
                added += 1
    return added


def main():
    # Compile C++17 router
    print("Compiling C++17 A* PCB router...", flush=True)
    subprocess.run(["g++", "-O3", "-std=c++17", CPP_SRC, "-o", ROUTER_BIN], check=True)

    print(f"Loading {PCB_PATH}...", flush=True)
    board = pcbnew.LoadBoard(PCB_PATH)

    # Clear any existing tracks/vias
    for tr in list(board.GetTracks()):
        board.Remove(tr)

    # Collect pads and nets (skip GND — handled by F.Cu + In1.Cu + B.Cu copper pours + stitching vias)
    pads_data = []
    nets_map = {}  # net_code -> (net_name, [pad_idx])
    net_by_code = {}
    for fp in board.GetFootprints():
        for pad in fp.Pads():
            nc = pad.GetNetCode()
            nname = pad.GetNetname()
            pos = pad.GetPosition()
            bbox = pad.GetBoundingBox()
            hx = pcbnew.ToMM(bbox.GetWidth()) * 0.5
            hy = pcbnew.ToMM(bbox.GetHeight()) * 0.5
            tht = 1 if pad.GetAttribute() in (pcbnew.PAD_ATTRIB_PTH, pcbnew.PAD_ATTRIB_NPTH) else 0
            pidx = len(pads_data)
            pads_data.append((nc, pcbnew.ToMM(pos.x), pcbnew.ToMM(pos.y), hx, hy, tht))
            if nc > 0:
                net_by_code[nc] = pad.GetNet()
                if nname != "GND":
                    nets_map.setdefault(nc, (nname, []))[1].append(pidx)

    gnd_net = board.FindNet("GND")
    gnd_code = gnd_net.GetNetCode() if gnd_net else 0
    routable_nets = [(nc, nname, pids) for nc, (nname, pids) in nets_map.items() if len(pids) >= 2]
    lines = [f"{len(pads_data)} {len(routable_nets)}"]
    for nc, x, y, hx, hy, tht in pads_data:
        lines.append(f"{nc} {x:.4f} {y:.4f} {hx:.4f} {hy:.4f} {tht}")
    lines.append(str(gnd_code))
    for nc, nname, pids in routable_nets:
        prio, w = net_priority_and_width(nname)
        lines.append(f"{nc} {prio} {w:.3f} {len(pids)} " + " ".join(str(i) for i in pids))

    print(f"Routing {len(routable_nets)} signal/power nets across {len(pads_data)} pads on 0.125 mm grid...", flush=True)
    res = subprocess.run([ROUTER_BIN], input="\n".join(lines) + "\n", capture_output=True, text=True, check=True)
    if res.stderr.strip():
        print(res.stderr.strip(), flush=True)

    out_lines = res.stdout.strip().splitlines()
    n_segs, n_vias, n_routed, n_failed = map(int, out_lines[0].split())
    print(f"A* router finished: {n_routed} connections routed, {n_failed} failed, {n_segs} segments, {n_vias} vias.", flush=True)

    for ln in out_lines[1:]:
        toks = ln.split()
        if toks[0] == "S":
            nc = int(toks[1])
            layer = pcbnew.F_Cu if int(toks[2]) == 0 else pcbnew.B_Cu
            x1, y1, x2, y2, w = map(float, toks[3:8])
            tr = pcbnew.PCB_TRACK(board)
            tr.SetStart(pcbnew.VECTOR2I(pcbnew.FromMM(x1), pcbnew.FromMM(y1)))
            tr.SetEnd(pcbnew.VECTOR2I(pcbnew.FromMM(x2), pcbnew.FromMM(y2)))
            tr.SetWidth(pcbnew.FromMM(w))
            tr.SetLayer(layer)
            tr.SetNet(net_by_code[nc])
            board.Add(tr)
        elif toks[0] == "V":
            nc = int(toks[1])
            vx, vy = float(toks[2]), float(toks[3])
            via = pcbnew.PCB_VIA(board)
            via.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(vx), pcbnew.FromMM(vy)))
            via.SetWidth(pcbnew.FromMM(0.55))
            via.SetDrill(pcbnew.FromMM(0.30))
            via.SetViaType(pcbnew.VIATYPE_THROUGH)
            via.SetNet(net_by_code[nc])
            board.Add(via)

    # Add GND stitching vias across open areas
    gnd_vias = add_gnd_vias(board)
    print(f"Added {gnd_vias} GND stitching vias.", flush=True)

    # Fill all 4 copper pour layers!
    print("Filling all 4 copper pour zones (F.Cu GND, In1.Cu GND, In2.Cu PWR, B.Cu GND)...", flush=True)
    filler = pcbnew.ZONE_FILLER(board)
    filler.Fill(board.Zones())

    # Check connectivity
    board.BuildConnectivity()
    conn = board.GetConnectivity()
    unconn = conn.GetUnconnectedCount(False)
    tracks_cnt = sum(1 for t in board.GetTracks() if not isinstance(t, pcbnew.PCB_VIA))
    vias_cnt = sum(1 for t in board.GetTracks() if isinstance(t, pcbnew.PCB_VIA))
    print(f"Final PCB stats: {tracks_cnt} track segments, {vias_cnt} vias, {unconn} unconnected ratsnest items.", flush=True)

    pcbnew.SaveBoard(PCB_PATH, board)
    print(f"Saved routed & poured PCB -> {PCB_PATH}", flush=True)

    # Export production JLCPCB Gerbers + Excellon Drill
    os.makedirs(GERBER_DIR, exist_ok=True)
    pctl = pcbnew.PLOT_CONTROLLER(board)
    popt = pctl.GetPlotOptions()
    popt.SetOutputDirectory(GERBER_DIR)
    popt.SetPlotFrameRef(False)
    popt.SetPlotValue(True)
    popt.SetPlotReference(True)
    popt.SetSketchPadsOnFabLayers(False)
    popt.SetUseGerberProtelExtensions(False)
    popt.SetCreateGerberJobFile(True)
    popt.SetSubtractMaskFromSilk(True)
    popt.SetUseAuxOrigin(False)
    popt.SetUseGerberX2format(True)

    for suffix, lid in [
        ("F_Cu", pcbnew.F_Cu), ("In1_Cu", pcbnew.In1_Cu),
        ("In2_Cu", pcbnew.In2_Cu), ("B_Cu", pcbnew.B_Cu),
        ("F_SilkS", pcbnew.F_SilkS), ("B_SilkS", pcbnew.B_SilkS),
        ("F_Mask", pcbnew.F_Mask), ("B_Mask", pcbnew.B_Mask),
        ("F_Paste", pcbnew.F_Paste), ("B_Paste", pcbnew.B_Paste),
        ("Edge_Cuts", pcbnew.Edge_Cuts),
    ]:
        pctl.SetLayer(lid)
        pctl.OpenPlotfile(suffix, pcbnew.PLOT_FORMAT_GERBER, suffix)
        pctl.PlotLayer()
    pctl.ClosePlot()

    drl = pcbnew.EXCELLON_WRITER(board)
    drl.SetMapFileFormat(pcbnew.PLOT_FORMAT_PDF)
    drl.SetFormat(True, pcbnew.EXCELLON_WRITER.DECIMAL_FORMAT, 3, 3)
    drl.SetOptions(False, False, pcbnew.VECTOR2I(0, 0), False)
    drl.CreateDrillandMapFilesSet(GERBER_DIR, True, False)
    print(f"Exported JLCPCB Gerber + Drill files -> {GERBER_DIR}", flush=True)


if __name__ == "__main__":
    main()
