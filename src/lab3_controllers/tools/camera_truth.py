#!/usr/bin/env python3
"""An INDEPENDENT measurement of the robot: a phone films printed markers from above; no tape measure needed.

    python3 camera_truth.py sheets  [folder]                 make the PDF pages to print (100 %, "actual size")
    python3 camera_truth.py video   film.mp4                 marker poses -> film_poses.csv, with its accuracy figures
    python3 camera_truth.py compare film.mp4 <trace.csv>     the robot's odometry trace against the film
    python3 camera_truth.py calibrate pairs.txt              wheel radius / separation corrections from several runs
                                                             (pairs.txt: one "film.mp4 trace.csv" per line, squares BOTH ways)

SET UP (it matters):
  * print all pages at 100 %; check that the bar on each page is exactly as long as a bank card (85.6 mm)
  * robot marker (id 10, 100 mm) flat ON TOP of the robot, any orientation
  * 4 floor markers (ids 0-3, 150 mm) flat on identical supports AT THE SAME HEIGHT AS THE ROBOT MARKER (otherwise
    perspective shifts the robot by several percent), around the driving area, not moved during filming
  * phone fixed above the area (shelf, tripod), looking down, sees all five markers all the time; 30 frames/s; lock focus
  * start filming, keep the robot still 3 s, run the test, stop filming after it has stopped
The floor markers' positions are NOT measured by hand: they are solved from their own known size.
"""
import csv
import math
import os
import sys

import cv2
import numpy as np
from scipy.optimize import least_squares

DICT = cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_50)
FLOOR_IDS, ROBOT_ID = (0, 1, 2, 3), 10
FLOOR_MM, ROBOT_MM = 150.0, 100.0
SEPARATION = 0.177046


# ------------------------------------------------------------------ printing
def sheets(folder):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.backends.backend_pdf import PdfPages
    os.makedirs(folder, exist_ok=True)
    path = os.path.join(folder, 'markers_A4.pdf')
    with PdfPages(path) as pdf:
        for mid in FLOOR_IDS + (ROBOT_ID,):
            size = ROBOT_MM if mid == ROBOT_ID else FLOOR_MM
            fig = plt.figure(figsize=(210 / 25.4, 297 / 25.4))
            ax = fig.add_axes([0, 0, 1, 1])
            ax.set_xlim(0, 210)
            ax.set_ylim(0, 297)
            ax.axis('off')
            x0, y0 = (210 - size) / 2, 100
            image = cv2.aruco.drawMarker(DICT, mid, 600)
            ax.imshow(image, cmap='gray', vmin=0, vmax=255, extent=(x0, x0 + size, y0, y0 + size), interpolation='nearest')
            ax.set_xlim(0, 210)
            ax.set_ylim(0, 297)
            ax.set_aspect('auto')
            what = 'ROBOT (flat on top of the robot)' if mid == ROBOT_ID else 'FLOOR reference (at the robot marker\'s height)'
            ax.text(105, y0 + size + 18, f'marker {mid}: {what}', ha='center', fontsize=12)
            ax.plot([(210 - 85.6) / 2, (210 + 85.6) / 2], [50, 50], color='black', linewidth=2)
            for x in ((210 - 85.6) / 2, (210 + 85.6) / 2):
                ax.plot([x, x], [46, 54], color='black', linewidth=1)
            ax.text(105, 36, 'this bar must be exactly as long as a bank card (85.6 mm)', ha='center', fontsize=10)
            pdf.savefig(fig)
            plt.close(fig)
    print(f'print every page at 100 % (actual size): {os.path.abspath(path)}')
    return path


# ------------------------------------------------------------------ geometry
def square(size_m):
    """Corner order of ArUco (top-left, top-right, bottom-right, bottom-left) in the marker's own frame, metres."""
    h = size_m / 2
    return np.array([[-h, h], [h, h], [h, -h], [-h, -h]], float)


def apply(H, points):
    p = np.c_[points, np.ones(len(points))] @ H.T
    return p[:, :2] / p[:, 2:3]


def place(pose, points):
    x, y, th = pose
    c, s = math.cos(th), math.sin(th)
    return points @ np.array([[c, s], [-s, c]]) + [x, y]


def pose_of(corners):
    """(x, y, heading) of a marker from its four corners in floor coordinates."""
    centre = corners.mean(axis=0)
    right = (corners[1] - corners[0]) + (corners[2] - corners[3])
    return centre[0], centre[1], math.atan2(right[1], right[0])


def solve_floor(floor_corners):
    """floor_corners {id: 4x2 pixels, averaged over the film}. Finds the image->floor homography AND where the other floor
    markers lie, using only that every marker is a square of known size (marker 0 defines the frame).
    -> (H, {id: pose}, rms in mm of all floor corners)"""
    ids = sorted(floor_corners)
    if len(ids) < 3 or 0 not in ids:
        raise ValueError(f'at least 3 floor markers including id 0 are needed, saw {ids}')
    model = square(FLOOR_MM / 1000)
    H0, _ = cv2.findHomography(floor_corners[0].astype(float), model)
    start = list((H0 / H0[2, 2]).ravel()[:8])
    for i in ids[1:]:
        start += list(pose_of(apply(H0, floor_corners[i])))

    def unpack(p):
        H = np.append(p[:8], 1.0).reshape(3, 3)
        poses = {0: (0.0, 0.0, 0.0)}
        for k, i in enumerate(ids[1:]):
            poses[i] = tuple(p[8 + 3 * k:11 + 3 * k])
        return H, poses

    pixel_per_m = np.linalg.norm(floor_corners[0][1] - floor_corners[0][0]) / (FLOOR_MM / 1000)

    def residuals(p):                                # in PIXELS: compare where each model corner should appear
        H, poses = unpack(p)
        back = np.linalg.inv(H)
        return np.concatenate([(apply(back, place(poses[i], model)) - floor_corners[i]).ravel() for i in ids])

    best = least_squares(residuals, np.array(start), loss='soft_l1', x_scale='jac', max_nfev=4000)
    H, poses = unpack(best.x)
    rms_px = math.sqrt(np.mean(best.fun ** 2))
    return H, poses, 1000 * rms_px / pixel_per_m


def detect(frame):
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame
    params = cv2.aruco.DetectorParameters_create()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    corners, ids, _ = cv2.aruco.detectMarkers(gray, DICT, parameters=params)
    return {} if ids is None else {int(i): c.reshape(4, 2) for i, c in zip(ids.ravel(), corners)}


def read_video(path):
    """-> (times s, robot poses (x, y, heading) in the floor frame, info)"""
    cap = cv2.VideoCapture(path)
    if not cap.isOpened():
        raise ValueError(f'cannot open the film {path}')
    fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
    floor, frames, n = {}, [], 0
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        found = detect(frame)
        for i in FLOOR_IDS:
            if i in found:
                floor.setdefault(i, []).append(found[i])
        if ROBOT_ID in found:
            t = cap.get(cv2.CAP_PROP_POS_MSEC) / 1000.0
            frames.append((t if t > 0 or n == 0 else n / fps, found[ROBOT_ID]))
        n += 1
    cap.release()
    if not frames:
        raise ValueError('the robot marker (id 10) was never seen')
    floor_median = {i: np.median(np.array(c), axis=0) for i, c in floor.items() if len(c) > 0.2 * n}
    H, poses, rms_mm = solve_floor(floor_median)
    times = np.array([t for t, _ in frames])
    robot = np.array([pose_of(apply(H, c)) for _, c in frames])
    robot[:, 2] = np.unwrap(robot[:, 2])
    sizes = [np.mean(np.linalg.norm(apply(H, c) - np.roll(apply(H, c), 1, axis=0), axis=1)) for _, c in frames]
    still = robot[times < times[0] + 2.0]
    info = dict(frames=n, seen=len(frames), floor_markers=sorted(floor_median), floor_fit_mm=rms_mm,
                robot_marker_mm=1000 * float(np.median(sizes)),
                still_noise_mm=1000 * float(np.hypot(*still[:, :2].std(axis=0))), still_noise_deg=math.degrees(float(still[:, 2].std())))
    return times, robot, info


def quality(info):
    """-> list of problems that make the film unfit as a reference."""
    bad = []
    if info['seen'] < 0.9 * info['frames']:
        bad.append(f"the robot marker is missing in {info['frames'] - info['seen']} of {info['frames']} frames")
    if len(info['floor_markers']) < 4:
        bad.append(f"only floor markers {info['floor_markers']} were usable (4 expected)")
    if info['floor_fit_mm'] > 3.0:
        bad.append(f"floor markers fit to {info['floor_fit_mm']:.1f} mm only: not flat, moved, or strong lens distortion")
    if abs(info['robot_marker_mm'] - ROBOT_MM) > 2.0:
        bad.append(f"the robot marker measures {info['robot_marker_mm']:.1f} mm instead of {ROBOT_MM:.0f}: the floor markers are "
                   'NOT at its height, or a page was not printed at 100 %')
    if info['still_noise_mm'] > 2.0 or info['still_noise_deg'] > 0.3:
        bad.append(f"noise at rest {info['still_noise_mm']:.1f} mm / {info['still_noise_deg']:.2f} deg (keep still for the first 2 s)")
    return bad


def describe(info):
    return (f"frames {info['frames']}, robot seen in {info['seen']} | floor markers {info['floor_markers']}, fit {info['floor_fit_mm']:.2f} mm"
            f" | robot marker measures {info['robot_marker_mm']:.1f} mm (true {ROBOT_MM:.0f}) | at rest: {info['still_noise_mm']:.2f} mm,"
            f" {info['still_noise_deg']:.3f} deg")


# ------------------------------------------------------------------ comparing with the robot's odometry
def read_trace(path):
    """A trace written by robot_path.py or robot_test.py: t, x, y, yaw in the start frame."""
    with open(path, newline='') as f:
        rows = list(csv.DictReader(f))
    t = np.array([float(r['t']) for r in rows])
    pose = np.array([[float(r['x']), float(r['y']), float(r['yaw'])] for r in rows])
    pose[:, 2] = np.unwrap(pose[:, 2])
    return t, pose


def time_shift(tv, pv, to, po, step=0.05):
    """Seconds to ADD to odometry time to get film time: where the two turning-rate (and speed) histories line up best."""
    def activity(t, p):
        grid = np.arange(t[0], t[-1], step)
        x, y, th = (np.interp(grid, t, p[:, k]) for k in range(3))
        a = np.abs(np.gradient(th, step)) + 4.0 * np.hypot(np.gradient(x, step), np.gradient(y, step))
        return grid, np.convolve(a, np.ones(3) / 3, mode='same')

    gv, av = activity(tv, pv)
    go, ao = activity(to, po)
    best = (None, None)
    for shift in np.arange(gv[0] - go[-1] + 2.0, gv[-1] - go[0] - 2.0, step):
        inside = (go + shift >= gv[0]) & (go + shift <= gv[-1])
        if inside.sum() < 0.9 * len(go):
            continue
        err = np.mean((np.interp(go[inside] + shift, gv, av) - ao[inside]) ** 2)
        if best[0] is None or err < best[0]:
            best = (err, shift)
    if best[1] is None:
        raise ValueError('the film is shorter than the odometry trace: film from before the start until after the end')
    return float(best[1])


def increments(pose):
    """Wheel travel (left, right) between samples, as the robot's odometry computed it with SEPARATION."""
    d = np.diff(pose, axis=0)
    mid = pose[:-1, 2] + d[:, 2] / 2
    forward = d[:, 0] * np.cos(mid) + d[:, 1] * np.sin(mid)
    return forward - d[:, 2] * SEPARATION / 2, forward + d[:, 2] * SEPARATION / 2


def integrate(left, right, kl, kr, kb):
    """Poses (start at 0) if the wheels really travelled kl, kr times as far and the separation is kb times the nominal."""
    fwd = (kl * left + kr * right) / 2
    dth = (kr * right - kl * left) / (SEPARATION * kb)
    th = np.concatenate([[0.0], np.cumsum(dth)])
    mid = th[:-1] + dth / 2
    return np.c_[np.concatenate([[0.0], np.cumsum(fwd * np.cos(mid))]), np.concatenate([[0.0], np.cumsum(fwd * np.sin(mid))]), th]


def marker_path(robot, offset):
    """Where a marker mounted at `offset` (ahead, left) of the wheel axle's middle goes when the robot does `robot`."""
    c, s = np.cos(robot[:, 2]), np.sin(robot[:, 2])
    return np.c_[robot[:, 0] + c * offset[0] - s * offset[1], robot[:, 1] + s * offset[0] + c * offset[1], robot[:, 2]]


def fit_runs(runs, free_wheels=True):
    """runs: [(film times, film marker poses, odo times, odo poses)]. Solves ONE set of (left, right, separation) factors and
    one marker offset, plus where each run started on the floor. -> dict (with the leftover error of every run)."""
    prepared = []
    for tv, pv, to, po in runs:
        shift = time_shift(tv, pv, to, po)
        left, right = increments(po)
        seen = np.c_[[np.interp(to + shift, tv, pv[:, k]) for k in range(3)]].T
        prepared.append((left, right, seen, shift))

    def residuals(p):
        kl, kr, kb, ox, oy = p[:5]
        if not free_wheels:
            kl = kr = kb = 1.0
        out = []
        for i, (left, right, seen, _) in enumerate(prepared):
            x0, y0, th0, mount = p[5 + 4 * i: 9 + 4 * i]
            body = integrate(left, right, kl, kr, kb)
            body = np.c_[place((x0, y0, th0), body[:, :2]), body[:, 2] + th0]
            model = marker_path(body, (ox, oy))
            dth = np.angle(np.exp(1j * (model[:, 2] + mount - seen[:, 2])))
            out.append(np.concatenate([(model[:, 0] - seen[:, 0]) / 0.005, (model[:, 1] - seen[:, 1]) / 0.005, dth / math.radians(0.5)]))
        return np.concatenate(out)

    start = [1.0, 1.0, 1.0, 0.0, 0.0]
    for _, _, seen, _ in prepared:
        start += [seen[0, 0], seen[0, 1], seen[0, 2], 0.0]
    # the mounting angle and the start heading only appear as a sum at the start: keep the mounting angle tied to the first run
    def with_prior(p):
        mounts = p[8::4]
        return np.concatenate([residuals(p), (mounts - mounts[0]) / math.radians(0.3), [p[3] / 0.3, p[4] / 0.3]])

    best = least_squares(with_prior, np.array(start), loss='soft_l1', max_nfev=3000)
    kl, kr, kb, ox, oy = best.x[:5] if free_wheels else (1.0, 1.0, 1.0, best.x[3], best.x[4])
    per_run = []
    r = residuals(best.x)
    pos = 0
    for left, right, seen, shift in prepared:
        n = len(seen)
        block = r[pos: pos + 3 * n]
        pos += 3 * n
        per_run.append(dict(position_mm=5.0 * float(np.sqrt(np.mean(block[:2 * n] ** 2) * 2)),
                            heading_deg=0.5 * float(np.sqrt(np.mean(block[2 * n:] ** 2))), time_shift=shift))
    return dict(left=float(kl), right=float(kr), separation=float(kb), offset=(float(ox), float(oy)), runs=per_run, params=best.x)


def spans(mask, least=8):
    """Index ranges where mask stays true for at least `least` samples."""
    out, start = [], None
    for i, on in enumerate(list(mask) + [False]):
        if on and start is None:
            start = i
        elif not on and start is not None:
            if i - start >= least:
                out.append((start, i))
            start = None
    return out


def mounting(to, po, seen):
    """Where the marker sits on the robot, from the FILM ALONE. The odometry only says WHEN the robot was turning on the spot or
    driving straight, never how far.
    Turning on the spot, the axle stays put and the marker circles it:  marker = centre + R(marker angle) o   (linear in
    centre and o). Driving straight, the axle moves along the robot's heading, which gives the angle of the marker.
    -> (o in the marker's frame, angle of the marker relative to the robot, found_offset, found_angle)"""
    d = np.diff(po, axis=0)
    forward = d[:, 0] * np.cos(po[:-1, 2]) + d[:, 1] * np.sin(po[:-1, 2])
    dt = np.diff(to)
    speed, rate = forward / dt, d[:, 2] / dt
    turning = spans((np.abs(rate) > 0.15) & (np.abs(speed) < 0.012))
    straight = spans((np.abs(speed) > 0.03) & (np.abs(rate) < 0.15), least=12)
    o, found_offset = np.zeros(2), False
    rows, rhs = [], []
    useful = [(i, j) for i, j in turning if abs(seen[j, 2] - seen[i, 2]) > math.radians(30)]
    for k, (i, j) in enumerate(useful):
        for t in range(i, j + 1):
            c, sn = math.cos(seen[t, 2]), math.sin(seen[t, 2])
            for axis, row in enumerate(((c, -sn), (sn, c))):
                line = np.zeros(2 + 2 * len(useful))
                line[:2] = row
                line[2 + 2 * k + axis] = 1.0
                rows.append(line)
                rhs.append(seen[t, axis])
    if rows:
        o = np.linalg.lstsq(np.array(rows), np.array(rhs), rcond=None)[0][:2]
        found_offset = True
    c, sn = np.cos(seen[:, 2]), np.sin(seen[:, 2])
    axle = seen[:, :2] - np.c_[c * o[0] - sn * o[1], sn * o[0] + c * o[1]]
    angles = []
    for i, j in straight:
        move = axle[j] - axle[i]
        if np.hypot(*move) < 0.08:
            continue
        direction = math.atan2(move[1], move[0]) + (math.pi if forward[i:j].sum() < 0 else 0.0)
        angles.append((np.mean(seen[i: j + 1, 2]) - direction, np.hypot(*move)))
    mount, found_angle = 0.0, False
    if angles:
        z = sum(w * np.exp(1j * ang) for ang, w in angles)
        mount, found_angle = float(np.angle(z)), True
    return o, mount, found_offset, found_angle


def compare_one(tv, pv, to, po):
    """The odometry trace against the film for ONE run. -> (true poses of the axle's middle in the robot's start frame at the
    odometry's times, time shift, marker offset (ahead, left) in the robot frame, what could be determined)."""
    shift = time_shift(tv, pv, to, po)
    seen = np.c_[[np.interp(to + shift, tv, pv[:, k]) for k in range(3)]].T
    o, mount, found_offset, found_angle = mounting(to, po, seen)
    c, sn = np.cos(seen[:, 2]), np.sin(seen[:, 2])
    axle = seen[:, :2] - np.c_[c * o[0] - sn * o[1], sn * o[0] + c * o[1]]
    start_heading = np.median(seen[:5, 2]) - mount
    rel = axle - axle[:5].mean(axis=0)
    c0, s0 = math.cos(start_heading), math.sin(start_heading)
    truth = np.c_[c0 * rel[:, 0] + s0 * rel[:, 1], -s0 * rel[:, 0] + c0 * rel[:, 1], seen[:, 2] - np.median(seen[:5, 2])]
    robot_offset = np.array([math.cos(mount) * o[0] - math.sin(mount) * o[1], math.sin(mount) * o[0] + math.cos(mount) * o[1]])
    return truth, shift, robot_offset, dict(offset=found_offset, direction=found_angle)


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if not argv:
        print(__doc__)
        return 2
    cmd = argv[0]
    if cmd == 'sheets':
        sheets(argv[1] if len(argv) > 1 else '.')
        return 0
    if cmd == 'video':
        t, p, info = read_video(argv[1])
        out = os.path.splitext(argv[1])[0] + '_poses.csv'
        with open(out, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['t', 'x', 'y', 'yaw'])
            w.writerows([[f'{a:.3f}', f'{b[0]:.4f}', f'{b[1]:.4f}', f'{b[2]:.5f}'] for a, b in zip(t, p)])
        print(describe(info))
        for problem in quality(info):
            print('  PROBLEM: ' + problem)
        print('usable as a reference' if not quality(info) else 'NOT usable as a reference yet')
        return 0 if not quality(info) else 1
    if cmd == 'compare':
        tv, pv, info = read_video(argv[1])
        to, po = read_trace(argv[2])
        print(describe(info))
        problems = quality(info)
        for problem in problems:
            print('  PROBLEM: ' + problem)
        truth, shift, off, known = compare_one(tv, pv, to, po)
        gap = np.hypot(truth[:, 0] - (po[:, 0] - po[0, 0]), truth[:, 1] - (po[:, 1] - po[0, 1]))
        turned_true, turned_odo = math.degrees(truth[-1, 2]), math.degrees(po[-1, 2] - po[0, 2])
        print(f'time aligned by {shift:.2f} s | marker offset from the axle: {100 * off[0]:.1f} cm ahead, {100 * off[1]:.1f} cm left')
        if not known['offset']:
            print('  NOTE: no turn on the spot in this run: the marker offset is unknown, positions may include it')
        if not known['direction']:
            print('  NOTE: no straight drive in this run: only the HEADING change is meaningful, not the position')
        print(f'heading change: film {turned_true:+.2f} deg, odometry {turned_odo:+.2f} deg  (odometry error {turned_odo - turned_true:+.2f} deg)')
        print(f'position: film and odometry apart by up to {100 * gap.max():.2f} cm, at the end {100 * gap[-1]:.2f} cm')
        out = os.path.splitext(argv[2])[0] + '_truth.csv'
        np.savetxt(out, np.c_[to, truth], delimiter=',', header='t,x,y,yaw', comments='', fmt='%.5f')
        print(f'true path written to {out}' + ('   (film has problems: do not quote these numbers)' if problems else ''))
        return 0 if not problems else 1
    if cmd == 'calibrate':
        runs = []
        with open(argv[1]) as f:
            pairs = [line.split() for line in f if line.strip() and not line.startswith('#')]
        base = os.path.dirname(os.path.abspath(argv[1]))
        for film, trace in pairs:
            tv, pv, info = read_video(os.path.join(base, film))
            print(f'{film}: {describe(info)}')
            if quality(info):
                print('  NOT used: ' + '; '.join(quality(info)))
                continue
            to, po = read_trace(os.path.join(base, trace))
            runs.append((tv, pv, to, po))
        turns = [math.degrees(po[-1, 2] - po[0, 2]) for _, _, _, po in runs]
        if len(runs) < 4 or not (any(t > 180 for t in turns) and any(t < -180 for t in turns)):
            print('need at least 4 usable runs including squares in BOTH directions (square and square_cw)')
            return 1
        # every second run is held out: the corrections must also improve runs they were not fitted on
        train, test = runs[0::2] + runs[1:2], runs[3::2]
        fit = fit_runs(train)
        print(f"fitted on {len(train)} runs: left wheel x{fit['left']:.4f}, right wheel x{fit['right']:.4f}, separation x{fit['separation']:.4f}")
        corrected, nominal = [], []
        for run in test:
            to, po = run[2], run[3]
            left, right = increments(po)
            again = integrate(left, right, fit['left'], fit['right'], fit['separation'])
            truth = compare_one(run[0], run[1], to, po)[0]
            for label, path, sink in (('as now', po - po[0], nominal), ('corrected', again, corrected)):
                sink.append((np.hypot(truth[-1, 0] - path[-1, 0], truth[-1, 1] - path[-1, 1]), abs(math.degrees(truth[-1, 2] - path[-1, 2]))))
        if test:
            m = lambda v, k: float(np.mean([x[k] for x in v]))  # noqa: E731
            print(f'runs NOT used for the fit ({len(test)}): end error as now {100 * m(nominal, 0):.2f} cm / {m(nominal, 1):.2f} deg, '
                  f'corrected {100 * m(corrected, 0):.2f} cm / {m(corrected, 1):.2f} deg')
        better = bool(test) and np.mean([c[1] for c in corrected]) < np.mean([n[1] for n in nominal])
        print('\nfor the robot\'s hardware_controllers.yaml (diff_cont):')
        print(f"  wheel_separation_multiplier: {fit['separation']:.4f}\n  left_wheel_radius_multiplier: {fit['left']:.4f}\n"
              f"  right_wheel_radius_multiplier: {fit['right']:.4f}")
        print('APPLY them (on OUR robot only), then film new runs to confirm.' if better else
              'DO NOT apply: they did not improve the runs that were held out.')
        return 0 if better else 1
    print(__doc__)
    return 2


if __name__ == '__main__':
    sys.exit(main())
