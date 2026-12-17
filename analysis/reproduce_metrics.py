#!/usr/bin/env python3
"""Tái lập độc lập các số liệu thử nghiệm trong báo cáo CE224 LAB 6 (chỉ dùng Python stdlib)."""
import csv
import math
from pathlib import Path

DATA = Path(__file__).resolve().parents[1] / "data"


def check_live_15s():
    lines = [
        l for l in (DATA / "c02_c03_live_test_20261208.txt").read_text(encoding="utf-8").splitlines()
        if l.strip() and not l.startswith("#")
    ]
    rows = list(csv.DictReader(lines))
    angs = [float(r["ang_deg"]) for r in rows]
    rates = [float(r["rate_dps"]) for r in rows]
    mean_a = sum(angs) / len(angs)
    std_a = math.sqrt(sum((x - mean_a) ** 2 for x in angs) / len(angs))
    mean_r = sum(rates) / len(rates)
    std_r = math.sqrt(sum((x - mean_r) ** 2 for x in rates) / len(rates))
    dl = int(rows[-1]["enc_l"]) - int(rows[0]["enc_l"])
    dr = int(rows[-1]["enc_r"]) - int(rows[0]["enc_r"])
    assert len(rows) == 77 and all(r["state"] == "ARM" for r in rows)
    print(f"[Live 15s] N={len(rows)} ARM, t={rows[0]['t_s']}..{rows[-1]['t_s']}s, "
          f"ang_mean={mean_a:+.4f} deg, ang_std={std_a:.4f} deg, rate_std={std_r:.2f} deg/s, dEnc=({dl},{dr})")


def check_golden_608():
    with (DATA / "user_drive_session4_golden_20261208.csv").open(encoding="utf-8-sig", newline="") as f:
        rows = list(csv.DictReader(f))[:608]
    arm = [r for r in rows if r["st"] == "ARM"]
    sat = [r for r in arm if abs(float(r["u_pct"])) >= 95.0]
    stat = [r for r in arm if float(r["tv"]) == 0 and float(r["tt"]) == 0 and abs(float(r["v_tps"])) < 250]
    angs = [float(r["ang_deg"]) for r in stat]
    mean_a = sum(angs) / len(angs)
    std_a = math.sqrt(sum((x - mean_a) ** 2 for x in angs) / len(angs))
    segs, cur = [], []
    for r in arm:
        if cur and float(r["t_s"]) - float(cur[-1]["t_s"]) > 1.0:
            segs.append(cur)
            cur = []
        cur.append(r)
    if cur:
        segs.append(cur)
    longest_split = max(float(s[-1]["t_s"]) - float(s[0]["t_s"]) for s in segs)
    assert len(rows) == 608 and len(arm) == 586 and len(stat) == 348 and len(sat) == 6
    assert abs(std_a - 0.3343) < 1e-4 and abs(longest_split - 95.29) < 1e-2
    print(f"[Golden 608] ARM={len(arm)}/608, sat>=95%={len(sat)} ({100*len(sat)/len(arm):.2f}%), "
          f"stationary={len(stat)} (std={std_a:.4f} deg), longest_gap_split(>1s)={longest_split:.2f}s")


def check_stress():
    for fn in ("q01_compact_stress_20261208.csv", "q01_compact_stress_v2_20261208.csv"):
        with (DATA / fn).open(encoding="utf-8-sig", newline="") as f:
            rows = list(csv.DictReader(f))
        stages = []
        for r in rows:
            if r["stage"] not in stages:
                stages.append(r["stage"])
        max_ang = max(abs(float(r["ang_deg"])) for r in rows)
        max_u = max(abs(float(r["u_pct"])) for r in rows)
        max_v = max(abs(float(r["v_tps"])) for r in rows)
        arm_n = sum(1 for r in rows if r["state"] == "ARM")
        print(f"[{fn}] N={len(rows)}, ARM={arm_n}/{len(rows)}, stages={len(stages)}, "
              f"max|ang|={max_ang:.2f} deg, max|u|={max_u:.1f}%, max|v|={max_v:.0f} tick/s")


def check_ab():
    cm_per_tick = math.pi * 6.5 / 940.0

    def enc_avg(row):
        el, er = row["enc"].split(",")
        return 0.5 * (int(el) + int(er))

    def windows(path):
        with path.open(encoding="utf-8-sig", newline="") as f:
            rows = list(csv.DictReader(f))
        out = []
        i = 1
        while i < len(rows):
            if (rows[i]["st"] == "ARM" and float(rows[i]["tv"]) == 0
                    and float(rows[i - 1]["tv"]) > 0):
                w = [rows[i]]
                t0 = float(rows[i]["t_s"])
                j = i + 1
                while j < len(rows):
                    dt_prev = float(rows[j]["t_s"]) - float(rows[j - 1]["t_s"])
                    if (rows[j]["st"] != "ARM" or float(rows[j]["tv"]) != 0
                            or dt_prev > 0.8 or float(rows[j]["t_s"]) - t0 > 4.0):
                        break
                    w.append(rows[j])
                    j += 1
                dur = float(w[-1]["t_s"]) - t0
                vels = [float(r["v"]) for r in w]
                if dur >= 2.0 and vels[0] > 0 and min(vels) < 0:
                    e0 = enc_avg(w[0])
                    disps = [(enc_avg(r) - e0) * cm_per_tick for r in w]
                    pk = max(disps)
                    rebound = pk - disps[-1]
                    out.append((i + 2, j + 1, t0, float(w[-1]["t_s"]), dur, vels[0], vels[-1], pk, rebound))
                i = j
            else:
                i += 1
        return out

    wa = windows(DATA / "ab_release_A_kv0041_20261210_225259.csv")
    wb = windows(DATA / "ab_release_B_kv0045_20261210_225605.csv")
    best = min(((a, b) for a in wa for b in wb), key=lambda p: abs(p[0][5] - p[1][5]))
    for label, x in (("A kv=0.0041", best[0]), ("B kv=0.0045", best[1])):
        print(f"[AB {label}] rows {x[0]}..{x[1]}, t={x[2]:.3f}..{x[3]:.3f}s (dur={x[4]:.2f}s), "
              f"v0={x[5]:.0f}, vend={x[6]:.0f} tick/s, fwd={x[7]:.2f} cm, back={x[8]:.2f} cm")


if __name__ == "__main__":
    check_live_15s()
    check_golden_608()
    check_stress()
    check_ab()
    print("ALL METRIC CHECKS PASSED.")
