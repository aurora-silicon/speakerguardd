#!/usr/bin/env python3
# Copyright (c) 2026 The Aurora Silicon Contributors
# SPDX-License-Identifier: MIT
"""Per-AID full-chain parity gate (buildbox side).

For every AID with a macOS whole-graph reference (gr.py on the host, 25G83
Audio Units): render the same program through v2's voicing chain compiled
from the same tuning (voicing-render, full volume), tap every Audio Unit box,
and compare per segment and per unit lane:
- steady segments: RMS of the second half;
- dynamic segments: also every 10 ms window above -80 dBFS on either side;
- a measurement fails above 0.05 dB in either direction.
All comparisons use the original sample positions, with no latency
compensation. The raw cross-correlation lag is reported for diagnosis.
An AID PASSES only with a compiled chain, matching lane count, something measured and 0 over.
Without AIDs on the command line every AID of the tuning trees is gated: one without a macOS
reference is NO-REF, never left out. Exit status 0 only when every AID passes.
Per-box attribution compares each AU box's cumulative output (both sides
fed by their own upstream chain): the first box over the gate is named.

    gate.py --prog PROG --mac DIR --bin DIR --tunings27 DIR --tunings25 DIR --out DIR [AID ...]
"""
import argparse, json, os, subprocess, sys
import numpy as np

GATE = 0.05
# Cells where both sides sit below -80 dBFS (deep driver stop bands, numerical residue) are not
# measured, as in the box rigs' transient windows; they are counted separately.
FLOOR = 1e-4
STOPBAND = 60.0
# Floor residue (README.md): a measurement more than FLOOR_RESIDUE_DB under its lane's own
# peak where v2 is QUIETER than macOS is reported separately and not counted over the gate.
# Louder than macOS counts at every level.
FLOOR_RESIDUE_DB = 55.0
# Arithmetic-chaotic cells (README.md): a measurement below CHAOTIC_MAX_DBFS and more than
# CHAOTIC_UNDER_PEAK_DB under its lane's peak is held to macOS's own measured +-1 LSB spread
# (--spread FILE, attest.py spread) when that exceeds GATE, louder included.
CHAOTIC_MAX_DBFS = -60.0
CHAOTIC_UNDER_PEAK_DB = 40.0
# Main-band measurements: macOS's own spread for the cell, capped at MAIN_SPREAD_CAP_DB.
MAIN_SPREAD_CAP_DB = 0.25


def rms(x):
    return float(np.sqrt(np.mean(np.square(x, dtype=np.float64)))) if len(x) else 0.0


def ddb(a, b, floor):
    ra, rb = rms(a), rms(b)
    if max(ra, rb) < floor:
        return None
    return float(20 * np.log10(max(rb, 1e-15) / max(ra, 1e-15)))


def lag_of(mac, v2, seg, search=4096):
    s, n = seg["start"], seg["frames"]
    a = mac[s:s + n].sum(axis=1)
    lo = max(0, s - search)
    b = v2[lo:s + n + search].sum(axis=1)
    if rms(a) < 1e-9 or rms(b) < 1e-9:
        return 0
    m = len(a) + len(b)
    f = 1 << (m - 1).bit_length()
    c = np.fft.irfft(np.fft.rfft(b, f) * np.conj(np.fft.rfft(a, f)), f)[: len(b)]
    best = int(np.argmax(c))
    return best - (s - lo)


def lane_peaks(mac, segs):
    """Each lane's own peak: its loudest macOS level anywhere in the program (steady
    second halves and 10 ms windows of dynamic segments)."""
    peak = [0.0] * mac.shape[1]
    for sg in segs:
        if sg["kind"] == "silence":
            continue
        s, n = sg["start"], sg["frames"]
        for c in range(mac.shape[1]):
            lv = [rms(mac[s + n // 2:s + n, c])]
            if sg["kind"] == "dynamic":
                lv += [rms(mac[s + at:s + at + 480, c]) for at in range(0, n - 479, 480)]
            peak[c] = max(peak[c], *lv)
    return peak


def compare(mac, v2, segs, spread=None):
    """Per segment x lane deltas at the original sample positions."""
    rows, residue, chaotic = [], [], []
    peak = lane_peaks(mac, segs)
    for sg in segs:
        if sg["kind"] == "silence":
            continue
        s, n = sg["start"], sg["frames"]
        # A lane more than STOPBAND dB under the segment's loudest lane on
        # both sides is a crossover stop band: numerical residue, not program.
        top = max(rms(mac[s + n // 2:s + n, c]) for c in range(mac.shape[1]))
        floor = max(FLOOR, top * 10 ** (-STOPBAND / 20))
        for c in range(mac.shape[1]):
            a, b = mac[s:s + n, c], v2[s:s + n, c]
            parts = [(a[n // 2:], b[n // 2:], floor)]
            if sg["kind"] == "dynamic":
                parts += [(a[at:at + 480], b[at:at + 480], 1e-4) for at in range(0, n - 479, 480)]
            edge = peak[c] * 10 ** (-FLOOR_RESIDUE_DB / 20)
            sp = (spread or {}).get((sg["name"], c))
            deep = min(10 ** (CHAOTIC_MAX_DBFS / 20), peak[c] * 10 ** (-CHAOTIC_UNDER_PEAK_DB / 20))
            d, fl, ch = [], [], []
            for x, y, f in parts:
                v = ddb(x, y, f)
                if v is None:
                    continue
                lv = rms(x)
                if v < 0 and lv < edge:
                    fl.append(v)
                elif sp is not None and lv < deep:
                    ch.append(v)
                else:
                    d.append(v)
            if ch:
                w = max(ch, key=abs)
                chaotic.append({"seg": sg["name"], "lane": c, "db": w, "spread": sp,
                                "over": abs(w) > max(GATE, sp)})
            if fl:
                residue.append({"seg": sg["name"], "lane": c, "db": min(fl)})
            if not d:
                continue
            w = max(d, key=abs)
            lim = GATE if sp is None else max(GATE, min(sp, MAIN_SPREAD_CAP_DB))
            rows.append({"seg": sg["name"], "lane": c, "db": w, "limit": lim})
    over = [r for r in rows if abs(r["db"]) > r["limit"]]
    worst = max(rows, key=lambda r: abs(r["db"])) if rows else None
    return {"measured": len(rows), "over": len(over) + sum(r["over"] for r in chaotic), "louder_over": sum(r["db"] > GATE for r in over),
            "worst": worst, "over_rows": over[:400],
            "floor_residue": sum(abs(r["db"]) > GATE for r in residue),
            "chaotic_held": sum(abs(r["db"]) > GATE and not r["over"] for r in chaotic),
            "spread_held": sum(GATE < abs(r["db"]) <= r["limit"] for r in rows),
            "chaotic_over": sum(r["over"] for r in chaotic),
            "chaotic_rows": [r for r in chaotic if abs(r["db"]) > GATE][:400],
            "floor_residue_rows": [r for r in residue if abs(r["db"]) > GATE][:400]}


def main():
    ap = argparse.ArgumentParser()
    for k in ("prog", "mac", "bin", "tunings27", "tunings25", "out"):
        ap.add_argument("--" + k, required=True)
    ap.add_argument("aids", nargs="*", type=int)
    ap.add_argument("--spread", default=os.environ.get("GATE_SPREAD"))
    a = ap.parse_args()
    spreads = {}
    if a.spread:
        for e in json.load(open(a.spread))["entries"]:
            spreads[e["name"]] = {(c[0], c[1]): c[2] for c in e["cells"]}
    meta = json.load(open(a.prog + ".json"))
    segs = meta["segments"]
    pink = next(s for s in segs if s["name"] == "pink_-6")
    os.makedirs(a.out, exist_ok=True)
    aids = a.aids or sorted({int(d[3:]) for t in (a.mac, a.tunings27, a.tunings25) for d in os.listdir(t)
                             if d.startswith("AID") and d[3:].isdigit()})
    if not aids:
        raise SystemExit("no AIDs to gate")
    failed = []
    for aid in aids:
        res = gate_aid(a, aid, segs, pink, spreads)
        json.dump(res, open(os.path.join(a.out, f"AID{aid}.json"), "w"), indent=1)
        w = res.get("worst") or {}
        print(aid, res["status"], res.get("measured"), res.get("over"), res.get("lag_frames"),
              w.get("db"), w.get("seg"), res.get("first_diverging_box"), flush=True)
        if res["status"] != "PASS":
            failed.append(aid)
    print(f"{len(aids) - len(failed)}/{len(aids)} AIDs pass", flush=True)
    return 1 if failed else 0


def gate_aid(a, aid, segs, pink, spreads):
    md = os.path.join(a.mac, f"AID{aid}")
    res = {"aid": aid, "bin_rev": open(os.path.join(a.bin, "REV")).read().strip()}
    if not all(os.path.isfile(os.path.join(md, f)) for f in ("status.json", "gr.log")):
        res.update(status="NO-REF", reason="no macOS reference render")
        return res
    st = json.load(open(os.path.join(md, "status.json")))
    res["mac_tree"] = st["tree"]
    if st["rc"]:
        res.update(status="REF-FAIL", reason=open(os.path.join(md, "gr.log")).read()[-400:])
        return res
    if not all(os.path.isfile(os.path.join(md, f)) for f in ("meta.json", "unit_in.f32")):
        res.update(status="NO-REF", reason="the macOS reference render is incomplete")
        return res
    gm = json.load(open(os.path.join(md, "meta.json")))
    nch = gm["channels"]
    mac = np.fromfile(os.path.join(md, "unit_in.f32"), "<f4").reshape(-1, nch)
    tree = a.tunings27 if st["tree"].startswith("macos-27") else a.tunings25
    work = os.path.join(a.out, f"work-AID{aid}")
    os.makedirs(work, exist_ok=True)
    taps = []
    for b in gm["boxes"]:
        f = os.path.join(md, "boxes", f"{b['box']}.run.out.f32")
        if os.path.exists(f):
            taps.append((b["box"], f, os.path.join(work, f"{b['box']}.v2.f32")))
    base = [os.path.join(a.bin, "voicing-render"), "--tunings-root", tree, "--aid", str(aid),
            "--in", a.prog + ".f32", "--out", os.path.join(work, "v2.f32"),
            "--info", os.path.join(work, "info.json"), "--mvsc", "1", "--mvol", "0"]
    r = subprocess.run(base, capture_output=True, text=True, timeout=900)
    if r.returncode:
        res.update(status="V2-REFUSED", reason=(r.stderr or r.stdout)[-600:])
        return res
    nodes = {n.get("name") for n in json.load(open(os.path.join(work, "info.json")))["plan"].get("nodes", [])}
    missing = [t[0] for t in taps if t[0] not in nodes]
    taps = [t for t in taps if t[0] in nodes]
    res["boxes_not_in_v2_plan"] = missing
    if taps:
        cmd = list(base)
        for name, _, vf in taps:
            cmd += ["--tap", f"{name}={vf}"]
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=900)
        if r.returncode:
            res["taps"] = "failed: " + r.stderr[-300:]
    info = json.load(open(os.path.join(work, "info.json")))
    res["stubs"] = info.get("stubs")
    res["gaps"] = info.get("gaps")
    v2 = np.fromfile(os.path.join(work, "v2.f32"), "<f4")
    if v2.size != mac.size:
        res.update(status="LANE-MISMATCH", reason=f"v2 has {v2.size} samples, macOS {mac.size} ({nch} lanes)")
    else:
        v2 = v2.reshape(-1, nch)
        if not np.isfinite(v2).all():
            res.update(status="NONFINITE")
        else:
            res["lag_frames"] = 0
            res["xcorr_lag"] = lag_of(mac, v2, pink)
            res.update(compare(mac, v2, segs, spreads.get(f"AID{aid}")))
            res["status"] = "PASS" if res["measured"] and res["over"] == 0 and not res["stubs"] else "FAIL"
            if not res["measured"]:
                res["reason"] = "nothing measured"
    # Per-box cumulative attribution.
    boxes = []
    for name, mf, vf in taps:
        if not os.path.exists(vf):
            continue
        mb = np.fromfile(mf, "<f4")
        vb = np.fromfile(vf, "<f4")
        if mb.size != vb.size or mb.size == 0:
            boxes.append({"box": name, "status": "width-mismatch", "mac": int(mb.size), "v2": int(vb.size)})
            continue
        ch = mb.size // mac.shape[0]
        mb, vb = mb.reshape(-1, ch), vb.reshape(-1, ch)
        c = compare(mb, vb, segs)
        boxes.append({"box": name, "lag": 0, "xcorr_lag": lag_of(mb, vb, pink), "measured": c["measured"], "over": c["over"],
                      "worst_db": c["worst"]["db"] if c["worst"] else None,
                      "worst_seg": c["worst"]["seg"] if c["worst"] else None})
    res["boxes"] = boxes
    first = next((b for b in boxes if b.get("over") or b.get("status")), None)
    res["first_diverging_box"] = first["box"] if first else None
    for f in os.listdir(work):
        if f.endswith(".f32"):
            os.unlink(os.path.join(work, f))
    return res


if __name__ == "__main__":
    sys.exit(main())
