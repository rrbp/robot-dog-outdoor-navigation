"""Bounded depth/LiDAR calibration using only the saved 300 s and 480 s captures.

Fixed factory intrinsics/internal extrinsics; CAD optical orientation is a seed.
No ROS, live sensors, global map poses, or runtime configuration changes.
Run from the existing .venv_gpu with BLAS/OMP threads set to one.
"""
import csv
import hashlib
import json
from pathlib import Path

import numpy as np
from PIL import Image
from scipy.optimize import least_squares
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation, Slerp

PROJECT = Path('/home/zhaolab/outdoor_navigation')
OUTPUT = PROJECT / 'tests/output/recent_camera_calibration'
DATA = Path('/home/zhaolab/Data/benchmark_data')
RECORDINGS = {
    '300': ('20261105_104314_691780_lite3_remote_20261105_024236_284700', 1793846636),
    '480': ('20261105_105228_966340_lite3_remote_20261105_025222_140066', 1793847187),
}
# These are separate low-motion episodes, not randomly split points of one wall.
SPATIAL_SECONDS = {'300': [5.07, 104.184, 297.887],
                   '480': [2.5, 191.732, 216.811, 433.998]}
HOLDOUT_SECONDS = {'300': [39.077, 73.286, 168.487, 255.463],
                   '480': [38.646, 119.504, 268.575, 399.79]}
# Final round: candidates ranked every 5 s by nominal common-FOV point count /
# (1 + speed + 2*angular rate), then separated by >20 s. No fitted residual was
# used for selection. Saved single-unit angle correction spans -4.623..88.915 deg.
COMMON_SECONDS = {'300': [95.001, 19.990, 64.970],
                  '480': [229.993, 310.008, 200.029]}
COMMON_HOLDOUT = {'300': [194.970, 259.971], '480': [250.013, 330.029]}
TIME_OFFSETS_S = [-.10, -.05, -.02, 0., .02, .05, .10]
DEPTH_RANGE_M = [.5, 8.]
DEPTH_STRIDE = 4
VOXEL_M = .05
MATCH_M = .15
POINT_DTYPE = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'),
                       ('intensity', '<f4'), ('timestamp', '<f8'), ('ring', '<u2')])
R_BL = np.array([[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]])
T_BL = np.array([.10011, 0., .09874])
R_BC_SEED = np.array([[0., 0., 1.], [-1., 0., 0.], [0., -1., 0.]])
T_BC_SEED = np.array([.19711, 0., .0658988])
# x contains a small BODY-axis rotation applied on the left of the seed, then
# BODY-axis translation in metres. +/- 0.25 m / 0.15 rad is the local search box.
LOWER = np.r_[[-.15] * 3, T_BC_SEED - .25]
UPPER = np.r_[[.15] * 3, T_BC_SEED + .25]


def pose(context, seconds):
    """Interpolate existing local LIO poses; these are motion aids, not truth."""
    a = context['odometry']
    rotation = context['slerp'](seconds).as_matrix()
    translation = np.column_stack([np.interp(seconds, a[:, 0], a[:, k]) for k in [1, 2, 3]])
    return rotation, translation


def prepare_recording(name):
    dataset_name, epoch = RECORDINGS[name]
    dataset = DATA / dataset_name
    inp = PROJECT / f'tests/output/lite3_{name}s_input'
    decoded = inp / 'decoded'
    timing = PROJECT / f'tests/output/recording_timing/lite3_{name}s'
    calibration_file = dataset / 'calibration/camera.json'
    calibration = json.loads(calibration_file.read_text())
    depth_rows = list(csv.DictReader((dataset / 'depth.csv').open()))
    if name == '300':
        times = np.array([int(r['timestamp_ns']) - epoch * 10**9
                          for r in csv.DictReader((timing / 'depth_timing.csv').open())]) * 1e-9
        scans = list(csv.DictReader((inp / 'corrected_scans.csv').open()))
        segments = list(csv.DictReader((timing / 'lidar_timing_segments.csv').open()))
        boundaries = np.array([int(r['row_index_start']) for r in segments])
        offsets = np.array([int(r['offset_ns']) for r in segments]) * 1e-9
    else:
        times = np.array([int(r['global_us']) * 1000 - epoch * 10**9 for r in depth_rows]) * 1e-9
        scans = list(csv.DictReader((decoded / 'scans.csv').open()))
        boundaries, offsets = np.array([0]), np.array([0.])
    counts = np.array([int(r['point_count']) for r in scans])
    ordinal = np.r_[0, np.cumsum(counts)[:-1]]
    scan_start = np.array([int(r['start_utc_ns']) - epoch * 10**9 for r in scans]) * 1e-9
    scan_end = np.array([int(r['end_utc_ns']) - epoch * 10**9 for r in scans]) * 1e-9
    odometry = np.array(json.loads((PROJECT / f'tests/output/lite3_{name}s_run/odometry.json').read_text()))
    odometry[:, 0] -= epoch
    rotations = Rotation.from_quat(odometry[:, 4:8])
    context = dict(odometry=odometry, slerp=Slerp(odometry[:, 0], rotations))
    dt = odometry[6:, 0] - odometry[:-6, 0]
    speed = np.linalg.norm(odometry[6:, 1:4] - odometry[:-6, 1:4], axis=1) / dt
    angular = (rotations[:-6].inv() * rotations[6:]).magnitude() / dt
    motion_times = odometry[3:-3, 0]
    # Three spatially separated turning windows expose timing sensitivity.
    turn_seconds = []
    for lo, hi in zip(np.linspace(15., float(name) - 15., 4)[:-1],
                      np.linspace(15., float(name) - 15., 4)[1:]):
        ids = np.flatnonzero((motion_times >= lo) & (motion_times < hi))
        selected = ids[np.argmax(angular[ids])]
        turn_seconds.append(float(motion_times[selected]))
    selection = [('spatial', s) for s in SPATIAL_SECONDS[name]]
    selection += [('holdout', s) for s in HOLDOUT_SECONDS[name]]
    selection += [('turn', s) for s in turn_seconds]
    selection += [('common_train', s) for s in COMMON_SECONDS[name]]
    selection += [('common_holdout', s) for s in COMMON_HOLDOUT[name]]
    k = calibration['depth']['intrinsic']
    factory = calibration['depth_to_rgb']
    r_cd = np.array(factory['rotation']).reshape(3, 3)
    t_cd = np.array(factory['translation_mm']) * .001
    pairs, metadata = [], []
    for group, requested in selection:
        di = int(np.argmin(abs(times - requested)))
        row, tc = depth_rows[di], float(times[di])
        z = np.asarray(Image.open(dataset / row['path']), dtype=float) * float(row['depth_scale_mm']) * .001
        v, u = np.indices(z.shape)
        selected = ((u % DEPTH_STRIDE == 0) & (v % DEPTH_STRIDE == 0)
                    & (u >= 32) & (u < 608) & (v >= 16) & (v < 464)
                    & (z >= DEPTH_RANGE_M[0]) & (z <= DEPTH_RANGE_M[1]))
        depth_xyz = np.column_stack(((u[selected] - k['cx']) * z[selected] / k['fx'],
                                    (v[selected] - k['cy']) * z[selected] / k['fy'], z[selected]))
        source = depth_xyz @ r_cd.T + t_cd
        _, first = np.unique(np.floor(source / VOXEL_M), axis=0, return_index=True)
        source = source[np.sort(first)]
        relative = source @ R_BC_SEED.T + T_BC_SEED - T_BL
        elevation = np.arctan2(relative[:, 2], np.linalg.norm(relative[:, :2], axis=1)) * 180 / np.pi
        # Fixed nominal FOV eligibility, not a candidate-dependent inlier mask.
        common = (elevation >= -4.623) & (elevation <= 88.915)
        selected_scans = np.flatnonzero((scan_end >= tc - .15) & (scan_start <= tc + .15))
        clouds, cloud_times = [], []
        for scan_i in selected_scans:
            raw = np.fromfile(decoded / scans[scan_i]['path'], dtype=POINT_DTYPE)
            # Packet ordinal is the source record order, not ambiguous old UTC.
            packet_ids = (ordinal[scan_i] + np.arange(len(raw))) // 256
            point_offsets = offsets[np.searchsorted(boundaries, packet_ids, side='right') - 1]
            tp = raw['timestamp'] - epoch + point_offsets
            xyz = np.column_stack((raw['x'], raw['y'], raw['z'])) @ R_BL.T + T_BL
            keep = ((abs(tp - tc) <= .15) & (xyz[:, 0] > .3)
                    & (np.linalg.norm(xyz, axis=1) < 10.)
                    & (tp >= odometry[0, 0]) & (tp <= odometry[-1, 0]))
            clouds.append(xyz[keep])
            cloud_times.append(tp[keep])
        xyz, tp = np.concatenate(clouds), np.concatenate(cloud_times)
        r_ob, t_ob = pose(context, tp)
        world = np.einsum('nij,nj->ni', r_ob, xyz) + t_ob
        r_ob, t_ob = pose(context, [tc])
        target = (world - t_ob[0]) @ r_ob[0]
        _, first = np.unique(np.floor(target / VOXEL_M), axis=0, return_index=True)
        target = target[np.sort(first)]
        tree = cKDTree(target)
        distance, neighbors = tree.query(target, k=20, workers=1)
        patch = target[neighbors] - target[neighbors].mean(axis=1, keepdims=True)
        eigenvalues, eigenvectors = np.linalg.eigh(np.einsum('nki,nkj->nij', patch, patch) / 20)
        planar = (eigenvalues[:, 0] / eigenvalues.sum(axis=1) < .03) & (distance[:, -1] < .35)
        target, normals = target[planar], eigenvectors[planar, :, 0]
        key = f'{name}_{group}_{tc:.3f}'
        mi = int(np.argmin(abs(motion_times - tc)))
        info = dict(key=key, recording=name, group=group, camera_seconds=tc,
                    depth_row=di, depth_frame=int(row['frame_id']), depth_path=row['path'],
                    lidar_frames=selected_scans.tolist(),
                    source_points=len(source), planar_target_points=len(target),
                    nominal_common_fov_points=int(common.sum()),
                    normal_axis_counts=np.bincount(np.argmax(abs(normals), axis=1), minlength=3).tolist(),
                    speed_m_s=float(speed[mi]), angular_rad_s=float(angular[mi]))
        metadata.append(info)
        pairs.append(dict(info=info, source=source, common=common, target=target, normals=normals,
                          world=target @ r_ob[0].T + t_ob[0], world_normals=normals @ r_ob[0].T,
                          tree=cKDTree(target), context=context))
        print('prepared', key, len(source), len(target), flush=True)
    return pairs, dict(dataset=str(dataset), camera_sha256=hashlib.sha256(calibration_file.read_bytes()).hexdigest(),
                       fixed_camera_calibration=calibration, samples=metadata)


def correspondences(pairs, x):
    rotation = Rotation.from_rotvec(x[:3]).as_matrix() @ R_BC_SEED
    sources, targets, normals = [], [], []
    for pair in pairs:
        predicted = pair['source'] @ rotation.T + x[3:]
        distance, ids = pair['tree'].query(predicted, workers=1)
        selected = distance < MATCH_M
        sources.append(pair['source'][selected])
        targets.append(pair['target'][ids[selected]])
        normals.append(pair['normals'][ids[selected]])
    return np.concatenate(sources), np.concatenate(targets), np.concatenate(normals)


def residual(x, source, target, normals):
    predicted = source @ (Rotation.from_rotvec(x[:3]).as_matrix() @ R_BC_SEED).T + x[3:]
    return np.einsum('ij,ij->i', predicted - target, normals)


def fit(pairs, initial):
    x = initial.copy()
    for _ in range(15):
        source, target, normals = correspondences(pairs, x)
        solved = least_squares(residual, x, args=(source, target, normals),
                               bounds=(LOWER, UPPER), loss='soft_l1', f_scale=.02, max_nfev=20)
        step = np.linalg.norm(solved.x - x)
        x = solved.x
        if step < 1e-6:
            break
    # Translation information after eliminating rotation is a directional
    # observability diagnostic, not a physical uncertainty certificate.
    source, target, normals = correspondences(pairs, x)
    rotated = source @ (Rotation.from_rotvec(x[:3]).as_matrix() @ R_BC_SEED).T
    jr = np.cross(rotated, normals)
    jt = normals - jr @ np.linalg.lstsq(jr, normals, rcond=None)[0]
    _, singular, directions = np.linalg.svd(jt / np.sqrt(len(jt)), full_matrices=False)
    return x, dict(translation_information_singular_values=singular.tolist(),
                   weakest_body_direction=directions[-1].tolist(), matched_points=len(source))


def metrics(pairs, x):
    rotation = Rotation.from_rotvec(x[:3]).as_matrix() @ R_BC_SEED
    rows = []
    for pair in pairs:
        predicted = pair['source'] @ rotation.T + x[3:]
        distance, ids = pair['tree'].query(predicted, workers=1)
        selected = distance < MATCH_M
        error = np.einsum('ij,ij->i', predicted - pair['target'][ids], pair['normals'][ids])
        rows.append(dict(key=pair['info']['key'], recording=pair['info']['recording'], group=pair['info']['group'],
                         source_count=len(pair['source']), matched_count=int(selected.sum()),
                         coverage=float(selected.mean()),
                         all_nearest_p50_m=float(np.median(distance)),
                         all_nearest_p90_m=float(np.quantile(distance, .9)),
                         clipped_nearest_mean_m=float(np.minimum(distance, MATCH_M).mean())))
        # An unsupported frame has zero coverage, not a fabricated small error.
        # Match-only statistics are mathematically undefined without matches.
        rows[-1].update(plane_rmse_m=None, plane_p50_m=None, plane_p90_m=None)
        if selected.any():
            rows[-1].update(plane_rmse_m=float(np.sqrt(np.mean(error[selected] ** 2))),
                            plane_p50_m=float(np.median(abs(error[selected]))),
                            plane_p90_m=float(np.quantile(abs(error[selected]), .9)))
        common = pair['common']
        rows[-1].update(common_source_count=int(common.sum()), common_matched_count=int((common & selected).sum()),
                        common_coverage=None, common_nearest_p50_m=None,
                        common_nearest_p90_m=None, common_clipped_mean_m=None)
        if common.any():
            rows[-1].update(common_coverage=float(selected[common].mean()),
                            common_nearest_p50_m=float(np.median(distance[common])),
                            common_nearest_p90_m=float(np.quantile(distance[common], .9)),
                            common_clipped_mean_m=float(np.minimum(distance[common], MATCH_M).mean()))
        matched_common = selected & common
        rows[-1].update(common_plane_rmse_m=None, common_plane_p50_m=None, common_plane_p90_m=None)
        if matched_common.any():
            rows[-1].update(common_plane_rmse_m=float(np.sqrt(np.mean(error[matched_common] ** 2))),
                            common_plane_p50_m=float(np.median(abs(error[matched_common]))),
                            common_plane_p90_m=float(np.quantile(abs(error[matched_common]), .9)))
    return rows


def at_offset(pairs, delta):
    shifted = []
    for pair in pairs:
        r_ob, t_ob = pose(pair['context'], [pair['info']['camera_seconds'] + delta])
        target = (pair['world'] - t_ob[0]) @ r_ob[0]
        normals = pair['world_normals'] @ r_ob[0]
        shifted.append(dict(pair, target=target, normals=normals, tree=cKDTree(target)))
    return shifted


def transform_record(x):
    r_bc = Rotation.from_rotvec(x[:3]).as_matrix() @ R_BC_SEED
    t_bc = x[3:]
    r_lc, t_lc = R_BL.T @ r_bc, R_BL.T @ (t_bc - T_BL)
    return dict(x=x.tolist(), rotation_correction_deg=(x[:3] * 180 / np.pi).tolist(),
                translation_correction_m=(t_bc - T_BC_SEED).tolist(),
                T_lidar_from_color=dict(rotation=r_lc.tolist(), translation_m=t_lc.tolist(),
                                        quaternion_xyzw=Rotation.from_matrix(r_lc).as_quat().tolist()),
                T_body_from_color_nominal_chain=dict(rotation=r_bc.tolist(), translation_m=t_bc.tolist(),
                                                     quaternion_xyzw=Rotation.from_matrix(r_bc).as_quat().tolist()))


def main():
    OUTPUT.mkdir(parents=True, exist_ok=True)
    pairs, provenance = [], {}
    for name in RECORDINGS:
        loaded, provenance[name] = prepare_recording(name)
        pairs.extend(loaded)
    initial = np.r_[np.zeros(3), T_BC_SEED]
    result = dict(status='DIAGNOSTIC_ONLY_NOT_ACCEPTED', equation='p_L = R_LC p_color + t_LC',
                  delta_definition='t_LIO = t_camera_corrected + delta_seconds',
                  source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                  provenance=provenance, settings=dict(depth_range_m=DEPTH_RANGE_M, depth_stride=DEPTH_STRIDE,
                    voxel_m=VOXEL_M, match_m=MATCH_M, lidar_window_s=.3, normal_neighbors=20,
                    normal_max_radius_m=.35, normal_min_eigenvalue_ratio=.03,
                    rotation_bound_rad=.15, translation_bound_m=.25,
                    common_fov_elevation_deg=[-4.623, 88.915], time_profile_transform='common_joint'),
                  fits={}, time_profiles={})
    result['fits']['cad_seed'] = dict(transform=transform_record(initial), metrics=metrics(pairs, initial))
    solutions = {}
    for name, group, recording in [('300', 'spatial', '300'), ('480', 'spatial', '480'),
                                   ('joint', 'spatial', 'both'), ('common300', 'common_train', '300'),
                                   ('common480', 'common_train', '480'), ('common_joint', 'common_train', 'both')]:
        selected = [p for p in pairs if p['info']['group'] == group
                    and (recording == 'both' or p['info']['recording'] == recording)]
        if group == 'common_train':
            selected = [dict(p, source=p['source'][p['common']]) for p in selected]
        x, information = fit(selected, initial)
        solutions[name] = x
        result['fits'][name] = dict(transform=transform_record(x), information=information,
                                   training_keys=[p['info']['key'] for p in selected], metrics=metrics(pairs, x))
        print('fit', name, x.tolist(), information, flush=True)
        (OUTPUT / 'result.json').write_text(json.dumps(result, indent=2))
    # Evaluate identical world surfaces for each offset. A changed offset never
    # switches scans or removes hard-to-match source points from the denominator.
    moving = [p for p in pairs if p['info']['group'] in ['holdout', 'turn', 'common_holdout']]
    for delta in TIME_OFFSETS_S:
        shifted = at_offset(moving, delta)
        result['time_profiles'][str(delta)] = metrics(shifted, solutions['common_joint'])
        print('offset', delta, flush=True)
    # A second spatial initialization checks whether the local fit has a basin.
    shifted_initial = initial.copy()
    shifted_initial[3] -= .05
    selected = [dict(p, source=p['source'][p['common']]) for p in pairs if p['info']['group'] == 'common_train']
    x, information = fit(selected, shifted_initial)
    result['fits']['common_joint_seed_minus5cm'] = dict(transform=transform_record(x), information=information,
                                               metrics=metrics(pairs, x))
    (OUTPUT / 'result.json').write_text(json.dumps(result, indent=2))
    # All-source nearest-surface distances use a common 0--15 cm scale. They show the
    # geometric fit of the same observations, not a visually colored ground truth.
    from PIL import ImageDraw
    tiles = []
    for pair in [p for p in pairs if p['info']['group'] == 'common_holdout']:
        canvas = Image.new('RGB', (640, 300), 'white')
        draw = ImageDraw.Draw(canvas)
        for column, (label, x) in enumerate([('CAD seed', initial), ('common-FOV joint fit', solutions['common_joint'])]):
            prediction = pair['source'] @ (Rotation.from_rotvec(x[:3]).as_matrix() @ R_BC_SEED).T + x[3:]
            distance, _ = pair['tree'].query(prediction, workers=1)
            source = pair['source']
            u = (366.2335510253906 * source[:, 0] / source[:, 2] + 322.04290771484375) / 2
            v = (366.3181457519531 * source[:, 1] / source[:, 2] + 232.9751434326172) / 2
            for px, py, error in zip(u, v, distance):
                q = min(error / MATCH_M, 1.)
                draw.ellipse((column*320+px-1, py+44-1, column*320+px+1, py+44+1),
                             fill=(int(255*q), int(150*(1-q)), 30))
            draw.text((column*320+8, 24), label, fill='black')
        draw.text((8, 5), pair['info']['key']+' | green=0cm; red=>=15cm', fill='black')
        tiles.append(canvas)
    contact = Image.new('RGB', (640, 300 * len(tiles)), 'white')
    for i, tile in enumerate(tiles):
        contact.paste(tile, (0, i*300))
    contact.save(OUTPUT / 'depth_lidar_error.png')
    print('saved', OUTPUT / 'result.json', flush=True)


if __name__ == '__main__':
    main()
