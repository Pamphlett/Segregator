#!/usr/bin/env python3
"""Compare a Segregator solution with the KITTI ground-truth relative pose.

Usage: eval_pose.py <segregator log> <src frame> <tgt frame> <yaw rate> <gt dir> [<src.bin> <tgt.bin>]

The log must contain "solution is:" followed by the 4x4 matrix printed by
segregator_example. The ground-truth source->target transform in the LiDAR
frame is Tr^-1 * P_tgt^-1 * P_src * Tr (KITTI poses P are camera-0 poses,
Tr is the velodyne->camera calibration). When the source scan was rotated by
the example's yaw perturbation (inital_yaw_rate * pi about z), the expected
solution is T_gt * Rz^-1. Errors follow the paper (Sec. IV):
dT = T_est * T_gt^-1, e_trans = |dt|, e_rot = arccos((trace(dR) - 1) / 2).

In our tests the raw KITTI poses did not align these scans exactly (registration benchmarks such
as FCGF's refine them with ICP). When the two .bin scans are given, the ground
truth is also refined by point-to-point ICP started from it (points 3-60 m,
every 3rd point, correspondence gates 2.0/1.0/0.5 m, 40 iterations each) and
the errors against the refined pose are printed as well.
Prints one line: "<e_trans_m> <e_rot_deg> [<e_trans_icp_m> <e_rot_icp_deg>]";
exit code 2 if no solution found.
"""
import math
import re
import sys

import numpy as np


def read_solution(path):
    text = open(path, encoding="utf-8", errors="replace").read()
    text = re.sub(r"\x1b\[[0-9;]*m", "", text)
    idx = text.rfind("solution is:")
    if idx < 0:
        return None
    nums = re.findall(r"[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?|[-+]?nan|[-+]?inf",
                      text[idx + len("solution is:"):])
    if len(nums) < 16:
        return None
    return np.array([float(v) for v in nums[:16]]).reshape(4, 4)


def to44(row):
    mat = np.eye(4)
    mat[:3, :4] = np.asarray(row, dtype=float).reshape(3, 4)
    return mat


def read_calib(path):
    with open(path, encoding="utf-8") as handle:
        for line in handle:
            if line.startswith("Tr:"):
                return to44(line.split()[1:13])
    raise ValueError("no Tr line in " + path)


def load_scan(path):
    pts = np.fromfile(path, dtype=np.float32).reshape(-1, 4)[:, :3].astype(float)
    rng = np.linalg.norm(pts, axis=1)
    return pts[(rng > 3.0) & (rng < 60.0)][::3]


def icp(src, tgt, init):
    from scipy.spatial import cKDTree  # pylint: disable=import-outside-toplevel
    tree = cKDTree(tgt)
    mat = init.copy()
    for gate in (2.0, 1.0, 0.5):
        for _ in range(40):
            moved = src @ mat[:3, :3].T + mat[:3, 3]
            dist, idx = tree.query(moved)
            keep = dist < gate
            a_pts, b_pts = moved[keep], tgt[idx[keep]]
            ca, cb = a_pts.mean(0), b_pts.mean(0)
            u_mat, _, vt_mat = np.linalg.svd((a_pts - ca).T @ (b_pts - cb))
            if np.linalg.det(vt_mat.T @ u_mat.T) < 0:
                vt_mat[-1] *= -1
            rot = vt_mat.T @ u_mat.T
            step = np.eye(4)
            step[:3, :3] = rot
            step[:3, 3] = cb - rot @ ca
            mat = step @ mat
    return mat


def errors(est, ref):
    delta = est @ np.linalg.inv(ref)
    e_trans = float(np.linalg.norm(delta[:3, 3]))
    cos_r = max(-1.0, min(1.0, (np.trace(delta[:3, :3]) - 1.0) / 2.0))
    return e_trans, math.degrees(math.acos(cos_r))


def main():
    log, src, tgt, yaw_rate, gt_dir = sys.argv[1:6]
    scans = sys.argv[6:8]
    est = read_solution(log)
    if est is None or not np.all(np.isfinite(est)):
        print("nan nan nan nan" if scans else "nan nan")
        return 2
    poses = np.loadtxt(gt_dir + "/00.txt")
    tr = read_calib(gt_dir + "/calib_00.txt")
    p_src = to44(poses[int(src)])
    p_tgt = to44(poses[int(tgt)])
    t_gt = np.linalg.inv(tr) @ np.linalg.inv(p_tgt) @ p_src @ tr
    yaw = float(yaw_rate) * math.pi
    rz = np.eye(4)
    rz[:2, :2] = [[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]]
    out = "%.3f %.3f" % errors(est, t_gt @ np.linalg.inv(rz))
    if len(scans) == 2:
        t_icp = icp(load_scan(scans[0]), load_scan(scans[1]), t_gt)
        out += " %.3f %.3f" % errors(est, t_icp @ np.linalg.inv(rz))
    print(out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
