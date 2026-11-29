"""The camera reference on FILMS RENDERED from a known motion: a tilted camera, printed-size markers, a robot whose wheels
and separation differ from what its odometry assumes. The tool must recover the motion and those factors."""
import math
import os
import sys

import numpy as np
import pytest

cv2 = pytest.importorskip('cv2')
ROOT = os.path.join(os.path.dirname(__file__), '..')
sys.path.insert(0, os.path.join(ROOT, 'tools'))
import camera_truth as ct  # noqa: E402

SIZE = (1920, 1080)
FPS = 15.0                       # half a phone film: the test runs twice as fast
FLOOR = {0: (-0.35, -0.25, 0.0), 1: (1.05, -0.28, 0.4), 2: (1.02, 0.85, -0.7), 3: (-0.32, 0.82, 1.9)}


def camera():
    """floor metres -> pixels, for a camera looking down with a clear tilt."""
    floor = np.array([[-0.65, -0.55], [1.35, -0.55], [1.35, 1.1], [-0.65, 1.1]], float)
    pixels = np.array([[250, 1040], [1700, 1010], [1560, 60], [380, 90]], float)
    H, _ = cv2.findHomography(floor, pixels)
    return H


def draw(canvas, H, pose, mid, size_m):
    h = size_m / 2
    white = ct.apply(H, ct.place(pose, np.array([[-h * 1.35, h * 1.35], [h * 1.35, h * 1.35], [h * 1.35, -h * 1.35], [-h * 1.35, -h * 1.35]])))
    cv2.fillConvexPoly(canvas, white.astype(np.int32), 255, lineType=cv2.LINE_AA)
    image = cv2.aruco.drawMarker(ct.DICT, mid, 400)
    source = np.array([[0, 0], [399, 0], [399, 399], [0, 399]], float)
    target = ct.apply(H, ct.place(pose, ct.square(size_m)))
    M = cv2.getPerspectiveTransform(source.astype(np.float32), target.astype(np.float32))
    warped = cv2.warpPerspective(image, M, SIZE, flags=cv2.INTER_LINEAR, borderValue=0)
    mask = cv2.warpPerspective(np.full_like(image, 255), M, SIZE, flags=cv2.INTER_NEAREST)
    canvas[mask > 0] = warped[mask > 0]


def odometry(direction):
    """What the robot REPORTS while it drives a 0.5 m square: (times, poses), 20 per second."""
    steps = [(0.0, 0.0)] * 30
    for _ in range(4):
        steps += [(0.1, 0.0)] * 100 + [(0.0, 0.0)] * 10 + [(0.0, direction * math.pi / 2 / 3.0)] * 60 + [(0.0, 0.0)] * 10
    steps += [(0.0, 0.0)] * 30
    pose = [(0.0, 0.0, 0.0)]
    for v, w in steps:
        x, y, th = pose[-1]
        pose.append((x + v * 0.05 * math.cos(th + w * 0.025), y + v * 0.05 * math.sin(th + w * 0.025), th + w * 0.05))
    return 0.05 * np.arange(len(pose)), np.array(pose)


def film(path, direction, kl, kr, kb, offset, start, mount, lead_in=2.5):
    to, po = odometry(direction)
    left, right = ct.increments(po)
    real = ct.integrate(left, right, kl, kr, kb)                   # what the robot REALLY did
    body = np.c_[ct.place(start, real[:, :2]), real[:, 2] + start[2]]
    marker = ct.marker_path(body, offset)
    H = camera()
    writer = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*'MJPG'), FPS, SIZE)
    base = np.full((SIZE[1], SIZE[0]), 120, np.uint8)
    for i, pose in FLOOR.items():
        draw(base, H, pose, i, ct.FLOOR_MM / 1000)
    rng = np.random.default_rng(3)
    duration = to[-1] + lead_in + 1.0
    for k in range(int(duration * FPS)):
        t = k / FPS - lead_in
        pose = (np.interp(t, to, marker[:, 0]), np.interp(t, to, marker[:, 1]), np.interp(t, to, marker[:, 2]) + mount)
        frame = base.copy()
        draw(frame, H, pose, ct.ROBOT_ID, ct.ROBOT_MM / 1000)
        frame = cv2.GaussianBlur(frame, (3, 3), 0.7)
        noisy = np.clip(frame.astype(np.int16) + rng.integers(-3, 4, frame.shape), 0, 255).astype(np.uint8)
        writer.write(cv2.cvtColor(noisy, cv2.COLOR_GRAY2BGR))
    writer.release()
    return to, po, real, lead_in


@pytest.fixture(scope='module')
def films(tmp_path_factory):
    folder = tmp_path_factory.mktemp('films')
    out = []
    for k, direction in enumerate((1, -1, 1, -1)):
        path = str(folder / f'run{k}.avi')
        out.append((path,) + film(path, direction, 1.012, 0.994, 1.035, (0.04, -0.015), (0.05 * k, 0.03 * k, 0.2 * k), 0.8))
    return out


def test_the_film_measures_the_robot_to_millimetres_and_passes_its_own_checks(films):
    path, to, po, real, lead = films[0]
    t, robot, info = ct.read_video(path)
    assert ct.quality(info) == [], (ct.describe(info), ct.quality(info))
    assert info['floor_fit_mm'] < 1.5 and abs(info['robot_marker_mm'] - 100) < 1.0
    still = robot[t < 1.5]
    assert 1000 * np.hypot(*still[:, :2].std(axis=0)) < 1.0 and math.degrees(still[:, 2].std()) < 0.2


def test_one_run_heading_and_time_alignment(films):
    path, to, po, real, lead = films[0]
    tv, pv, _ = ct.read_video(path)
    shift = ct.time_shift(tv, pv, to, po)
    assert shift == pytest.approx(lead, abs=0.12)
    truth, _, offset, known = ct.compare_one(tv, pv, to, po)
    assert known == dict(offset=True, direction=True)
    assert math.degrees(truth[-1, 2]) == pytest.approx(math.degrees(real[-1, 2]), abs=0.5)
    assert offset[0] == pytest.approx(0.04, abs=0.008) and offset[1] == pytest.approx(-0.015, abs=0.008)
    # the whole TRUE path, although the odometry given to the tool is wrong by several centimetres
    gap = np.hypot(truth[:, 0] - real[:, 0], truth[:, 1] - real[:, 1])
    assert np.hypot(po[-1, 0] - real[-1, 0], po[-1, 1] - real[-1, 1]) > 0.015 or abs(math.degrees(po[-1, 2] - real[-1, 2])) > 5
    assert gap.max() < 0.012 and gap[-1] < 0.012, (gap.max(), gap[-1])


def test_squares_both_ways_recover_the_wheel_factors(films):
    runs = []
    for path, to, po, real, lead in films:
        tv, pv, info = ct.read_video(path)
        assert ct.quality(info) == []
        runs.append((tv, pv, to, po))
    fit = ct.fit_runs(runs)
    assert fit['separation'] == pytest.approx(1.035, abs=0.006)
    assert fit['left'] == pytest.approx(1.012, abs=0.006) and fit['right'] == pytest.approx(0.994, abs=0.006)
    assert max(r['position_mm'] for r in fit['runs']) < 8.0 and max(r['heading_deg'] for r in fit['runs']) < 0.8


def test_markers_not_at_the_robot_height_are_rejected():
    info = dict(frames=100, seen=100, floor_markers=[0, 1, 2, 3], floor_fit_mm=0.5, robot_marker_mm=108.0, still_noise_mm=0.3,
                still_noise_deg=0.05)
    assert any('NOT at its height' in p for p in ct.quality(info))
    info.update(robot_marker_mm=100.2, floor_markers=[0, 1])
    assert any('floor markers' in p for p in ct.quality(info))


def test_marker_sheets_are_made(tmp_path):
    path = ct.sheets(str(tmp_path))
    assert os.path.getsize(path) > 3000
