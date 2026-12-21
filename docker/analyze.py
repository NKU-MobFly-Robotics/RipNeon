#!/usr/bin/env python3
"""Summarise the two RIPNEON demo runs written by docker/run_demo.sh and print [demo] RESULT: PASS|FAIL.

Per run: scans processed by pbmap_test, per-scan update time (the node's own "update t:" lines), map memory
(the node's own "memory:" lines, MiB, Ripneon::GetMemory), process peak RSS, local-set shifts (t_r_num, ResetLocalMap returned true) and block
files on disk. Then the voxel classes of the two maps saved on disk are compared block by block; the 2-bit
encoding is the one of Ripneon::SaveData (voxel_io.cpp): 0 unknown, 1 occupied, 2 free, 3 free frontier.
"""
import argparse
import os
import re
import sys

import numpy as np

VOX_PER_BLOCK = 20 * 20 * 20  # blockX * blockY * blockZ in pbmap_kitti04.yaml
BYTES_PER_VOXEL_BOUND = 4 + 1 + 2  # float log-odds + uint8 flags + uint16 occ/frontier index (GetMemory)
SAVEALL_WINDOW_S = 2.0  # block files written in the last 2 s come from the final SaveAll


def parse_run(run_dir):
    log = open(os.path.join(run_dir, "node.log"), errors="replace").read()
    res = {
        "scans": len(re.findall(r"^pt num:", log, re.M)),
        "update": np.array([float(x) for x in re.findall(r"^update t:([-\d.eE+]+)", log, re.M)]),
        "memory": np.array([float(x) for x in re.findall(r"^memory:([-\d.eE+]+)", log, re.M)]),
    }
    for key in ("t_num", "t_r_num", "t update mean", "t reload mean", "t update max"):
        m = re.search(r"^%s:([-\d.eE+]+)" % re.escape(key), log, re.M)
        res[key] = float(m.group(1)) if m else float("nan")
    res["hwm_mib"] = float("nan")
    status = os.path.join(run_dir, "proc_status.txt")
    if os.path.exists(status):
        m = re.search(r"VmHWM:\s+(\d+)\s*kB", open(status).read())
        if m:
            res["hwm_mib"] = int(m.group(1)) / 1024.0
    maps = [os.path.join(run_dir, "map", d) for d in sorted(os.listdir(os.path.join(run_dir, "map")))]
    res["map_dir"] = maps[-1] if maps else None
    res["blocks"] = sorted(os.listdir(res["map_dir"])) if res["map_dir"] else []
    mtimes = [os.path.getmtime(os.path.join(res["map_dir"], b)) for b in res["blocks"]]
    # blocks written while mapping, i.e. swapped out of the local set, not by the final SaveAll at shutdown
    res["swapped"] = sum(1 for t in mtimes if t < max(mtimes) - SAVEALL_WINDOW_S) if mtimes else 0
    res["disk_kib"] = sum(os.path.getsize(os.path.join(res["map_dir"], b)) for b in res["blocks"]) / 1024.0
    return res


def decode(path):
    raw = np.fromfile(path, dtype=np.uint8)
    cls = np.stack([(raw >> 6) & 3, (raw >> 4) & 3, (raw >> 2) & 3, raw & 3], axis=1).reshape(-1)
    return cls[:VOX_PER_BLOCK]


def compare(a, b):
    common = sorted(set(a["blocks"]) & set(b["blocks"]))
    both_known = agree = occ_a = occ_b = occ_both = 0
    for blk in common:
        ca, cb = decode(os.path.join(a["map_dir"], blk)), decode(os.path.join(b["map_dir"], blk))
        known = (ca > 0) & (cb > 0)
        oa, ob = (ca == 1) & known, (cb == 1) & known
        both_known += int(known.sum())
        agree += int((oa == ob)[known].sum())
        occ_a += int(oa.sum())
        occ_b += int(ob.sum())
        occ_both += int((oa & ob).sum())
    return {
        "common_blocks": len(common),
        "both_known": both_known,
        "agreement": agree / both_known if both_known else float("nan"),
        "occ_iou": occ_both / (occ_a + occ_b - occ_both) if occ_a + occ_b - occ_both else float("nan"),
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--bag-scans", type=int, default=271, help="point clouds in the bag (kitti_04.bag: 271)")
    ap.add_argument("--min-agreement", type=float, default=0.90)
    args = ap.parse_args()

    runs = {}
    for name, nxy in (("small", 17), ("large", 33)):
        r = parse_run(os.path.join(args.out, name))
        r["nblocks"] = nxy * nxy * 5
        r["mem_bound"] = r["nblocks"] * VOX_PER_BLOCK * BYTES_PER_VOXEL_BOUND / 2 ** 20
        runs[name] = r
        upd = r["update"] * 1000
        print("[demo] %s (%dx%dx5 blocks): scans %d/%d, update mean %.1f ms, max %.1f ms; local-set shifts %d "
              "(mean %.1f ms); map memory max %.1f MiB (bound %.1f MiB), last %.1f MiB; peak RSS %.1f MiB; "
              "%d block files on disk (%.0f KiB), %d of them written while mapping" % (
                  name, nxy, nxy, r["scans"], args.bag_scans, upd.mean() if upd.size else float("nan"),
                  upd.max() if upd.size else float("nan"), r["t_r_num"], r["t reload mean"] * 1000,
                  r["memory"].max() if r["memory"].size else float("nan"), r["mem_bound"],
                  r["memory"][-1] if r["memory"].size else float("nan"), r["hwm_mib"], len(r["blocks"]),
                  r["disk_kib"], r["swapped"]))
    cmp_ = compare(runs["small"], runs["large"])
    print("[demo] small vs large map: %d common blocks, %d voxels known in both, occupied/free agreement %.2f %%, "
          "occupied IoU %.2f %%" % (cmp_["common_blocks"], cmp_["both_known"], 100 * cmp_["agreement"],
                                    100 * cmp_["occ_iou"]))

    s, big = runs["small"], runs["large"]
    checks = {
        "all scans processed (>=95 %) in both runs": all(r["scans"] >= 0.95 * args.bag_scans for r in runs.values()),
        "local set shifted (t_r_num > 0) in the small run": s["t_r_num"] > 0,
        "block files written to disk while mapping in the small run": s["swapped"] > 0,
        "small-run map memory within its local-set bound": s["memory"].size > 0
        and s["memory"].max() <= s["mem_bound"],
        "small-run map memory below the large run": s["memory"].size > 0 and big["memory"].size > 0
        and s["memory"].max() < big["memory"].max(),
        "maps agree on >= %.0f %% of voxels known in both" % (100 * args.min_agreement):
        cmp_["agreement"] >= args.min_agreement,
    }
    for text, ok in checks.items():
        print("[demo] check: %-60s %s" % (text, "ok" if ok else "FAILED"))
    ok = all(checks.values())
    print("[demo] RESULT: %s" % ("PASS" if ok else "FAIL"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
