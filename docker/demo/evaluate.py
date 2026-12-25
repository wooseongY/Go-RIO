#!/usr/bin/env python3
"""Trajectory errors with evo (the tool of the paper) and a cross-check with interpolated ground truth.

Run with the Python of the evo environment: evaluate.py <ground truth> <estimate> [positions]
"positions": the ground truth has no orientation, so no relative errors are given. Prints JSON."""
import copy
import json
import sys

import numpy as np
from evo.core import metrics, sync
from evo.core.units import Unit
from evo.tools import file_interface


def rmse(metric, pair):
    metric.process_data(pair)
    return float(metric.get_statistic(metrics.StatisticsType.rmse))


def interpolated(gt_file, est_file):
    """ATE with the ground truth interpolated at every estimated pose, SE(3) alignment (Kabsch)."""
    gt, est = np.loadtxt(gt_file), np.loadtxt(est_file)
    est = est[(est[:, 0] >= gt[0, 0]) & (est[:, 0] <= gt[-1, 0])]
    ref = np.stack([np.interp(est[:, 0], gt[:, 0], gt[:, k]) for k in (1, 2, 3)], 1)
    pos = est[:, 1:4]
    u, _, vt = np.linalg.svd((ref - ref.mean(0)).T @ (pos - pos.mean(0)))
    rot = u @ np.diag([1, 1, np.sign(np.linalg.det(u @ vt))]) @ vt
    res = (pos - pos.mean(0)) @ rot.T + ref.mean(0) - ref
    return dict(ate=float(np.sqrt((res ** 2).sum(1).mean())), n=len(est),
                rms_xyz=[round(float(v), 3) for v in np.sqrt((res ** 2).mean(0))],
                gt_length=float(np.linalg.norm(np.diff(ref, axis=0), axis=1).sum()),
                est_length=float(np.linalg.norm(np.diff(pos, axis=0), axis=1).sum()))


def main():
    gt = file_interface.read_tum_trajectory_file(sys.argv[1])
    est = file_interface.read_tum_trajectory_file(sys.argv[2])
    ref, raw = sync.associate_trajectories(gt, est, max_diff=0.01)      # evo's default
    out = dict(poses=est.num_poses, matched=raw.num_poses)
    ape = metrics.PoseRelation.translation_part
    aligned = copy.deepcopy(raw)
    aligned.align(ref)
    out['ate'] = rmse(metrics.APE(ape), (ref, aligned))
    scaled = copy.deepcopy(raw)
    scaled.align(ref, correct_scale=True)
    out['ate_sim3'] = rmse(metrics.APE(ape), (ref, scaled))
    if 'positions' not in sys.argv[3:]:
        first = copy.deepcopy(raw)
        first.align_origin(ref)
        out['ate_first_pose'] = rmse(metrics.APE(ape), (ref, first))
        out['ate_no_alignment'] = rmse(metrics.APE(ape), (ref, raw))
        ref2, raw2 = sync.associate_trajectories(gt, est, max_diff=0.05)
        for name, delta, unit in (('frame', 1, Unit.frames), ('1m', 1, Unit.meters), ('10m', 10, Unit.meters)):
            for relation, key in ((ape, 'trans_m'), (metrics.PoseRelation.rotation_angle_deg, 'rot_deg')):
                rpe = metrics.RPE(relation, delta, unit, all_pairs=unit is Unit.meters)
                out['rpe_%s_%s' % (name, key)] = rmse(rpe, (ref2, raw2))
    out['interpolated'] = interpolated(sys.argv[1], sys.argv[2])
    print(json.dumps(out))


if __name__ == '__main__':
    main()
