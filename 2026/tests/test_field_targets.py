"""
field_positions: every target a camera sees, as field coordinates, for the robot's
DriveThroughTargets command.  See vision/field_targets.py.

Needs no camera and no robot.  Run from the 2026/ directory, in any environment with
robotpy (ntcore, wpimath), opencv and pytest:

    python -m pytest tests/test_field_targets.py -v

Three layers, each checked on its own:
  1. the geometry (camera reading -> robot frame -> field frame)
  2. the NetworkTables topic, read back the way the robot's subsystems/vision.py reads it
  3. the whole thing from a synthetic image through the real HSV detector
"""

import math
import os
import sys
import time
import types

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import ntcore
from wpimath.geometry import Pose2d, Rotation2d, Translation2d

from vision.field_targets import robot_relative, to_field_positions, fresh_robot_pose, MAX_FIELD_TARGETS

FRONT = {"tx": 0, "ty": 0, "tz": 0, "rx": 0, "ry": 0, "rz": 0}
LEFT = {"tx": 0, "ty": 0, "tz": 0, "rx": 0, "ry": 0, "rz": 90}


def close(p, x, y, tol=1e-6):
    return abs(p.X() - x) < tol and abs(p.Y() - y) < tol


# ------------------------------------------------------------------ 1. geometry
def test_front_camera_straight_ahead():
    # the robot repo's sim test: robot at (5.5, 4.1) facing +x, a piece 2 m dead ahead is at (7.5, 4.1)
    robot = Pose2d(5.5, 4.1, Rotation2d())
    assert close(to_field_positions([2.0], [0.0], FRONT, robot)[0], 7.5, 4.1)


def test_rotation_is_left_positive():
    # 90 degrees left of the lens, robot facing +x: the target is at +y
    assert close(robot_relative(1.0, 90.0, FRONT), 0.0, 1.0)
    assert close(robot_relative(1.0, -90.0, FRONT), 0.0, -1.0)


def test_left_camera_and_robot_heading():
    # a camera looking left sees something dead ahead of IT: that is to the robot's left
    assert close(robot_relative(2.0, 0.0, LEFT), 0.0, 2.0)
    # ...and with the robot itself facing +y (90 deg), the robot's left is field -x
    robot = Pose2d(3.0, 3.0, Rotation2d.fromDegrees(90))
    assert close(to_field_positions([2.0], [0.0], LEFT, robot)[0], 1.0, 3.0)


def test_camera_offset_from_robot_centre():
    # camera 0.3 m forward and 0.2 m left of centre, looking forward
    mount = dict(FRONT, tx=0.3, ty=0.2)
    assert close(robot_relative(1.0, 0.0, mount), 1.3, 0.2)


def test_nearest_first_capped_and_bad_readings_dropped():
    robot = Pose2d(0, 0, Rotation2d())
    out = to_field_positions([3.0, 1.0, 0.0, float('inf'), 2.0], [0, 0, 0, 0, 0], FRONT, robot)
    assert [round(p.X(), 6) for p in out] == [1.0, 2.0, 3.0]
    many = to_field_positions([1.0 + 0.01 * i for i in range(50)], [0.0] * 50, FRONT, robot)
    assert len(many) == MAX_FIELD_TARGETS


def test_no_robot_pose_means_no_positions():
    assert to_field_positions([2.0], [0.0], FRONT, None) == []
    assert fresh_robot_pose({}) is None
    assert fresh_robot_pose(None) is None


# ------------------------------------------------------------------ 2. NetworkTables
def _nt_pair():
    """A private NT server (the "robot") and a client (the "coprocessor"), on a spare port."""
    server = ntcore.NetworkTableInstance.create()
    server.startServer(port4=57811, port3=57810)
    client = ntcore.NetworkTableInstance.create()
    client.setServer("127.0.0.1", 57811)
    client.startClient4("field-targets-test")
    for _ in range(100):
        if client.isConnected():
            break
        time.sleep(0.05)
    assert client.isConnected(), "the test NT client never connected to the test server"
    return server, client


def test_topic_round_trip_as_the_robot_reads_it():
    from vision import network
    server, client = _nt_pair()
    try:
        # robot side: publishes its pose, subscribes to the list (subsystems/vision.py does this)
        pose_pub = server.getStructTopic("/SmartDashboard/Swerve/drive_pose", Pose2d).publish()
        list_sub = server.getStructArrayTopic(
            "/Cameras/LogitechFront/yellow/field_positions", Translation2d).subscribe([])
        pose_pub.set(Pose2d(5.5, 4.1, Rotation2d()))

        # coprocessor side: exactly what the pipeline does each frame
        nt_global = network.init_global_flags(client)
        ctx = types.SimpleNamespace(table_name="Cameras/LogitechFront", colors=["yellow"], nt={},
                                    orientation=FRONT)
        network.init_cam_entries(client, ctx)

        robot_pose = None
        for _ in range(100):
            client.flush(); server.flush()
            robot_pose = fresh_robot_pose(nt_global)
            if robot_pose is not None:
                break
            time.sleep(0.05)
        assert robot_pose is not None, "the coprocessor never received the robot pose"

        detector_result = {"targets": 2, "ids": [0, 0], "distances": [2.5, 2.0],
                           "rotations": [10.0, 0.0], "strafes": [0.4, 0.0]}
        detector_result["field_positions"] = to_field_positions(
            detector_result["distances"], detector_result["rotations"], ctx.orientation, robot_pose)

        def publish_and_read(colors):
            before = list_sub.getAtomic().time
            time.sleep(0.002)                        # so the new value cannot share a timestamp
            ctx.nt["field_positions_last"] = 0.0     # do not wait out the 10 Hz throttle
            network.update_cam_entries(ctx, {}, colors, client)
            deadline = time.time() + 3.0
            while time.time() < deadline:
                server.flush()
                atomic = list_sub.getAtomic()
                if atomic.time != before:
                    return atomic
                time.sleep(0.02)
            raise AssertionError("no new field_positions value reached the robot side")

        atomic = publish_and_read({"yellow": detector_result})
        got = atomic.value
        assert len(got) == 2
        assert close(got[0], 7.5, 4.1)                                   # nearest first
        assert close(got[1], 5.5 + 2.5 * math.cos(math.radians(10)), 4.1 + 2.5 * math.sin(math.radians(10)))
        assert (ntcore._now() - atomic.time) / 1e6 < 1.0, "the robot would call this list stale"

        # the same list again still moves the timestamp (keepDuplicates) - the robot's freshness test
        again = publish_and_read({"yellow": detector_result})
        assert again.time > atomic.time and len(again.value) == 2

        # nothing seen -> an EMPTY list, not the old one left behind.  (robotpy reads an empty
        # struct array back as the default with time 0, exactly like a topic never published -
        # so there is no new timestamp to wait for here, only the value going empty.)
        for nothing in ({"yellow": {"targets": 0}}, {}):
            publish_and_read({"yellow": detector_result})
            ctx.nt["field_positions_last"] = 0.0
            network.update_cam_entries(ctx, {}, nothing, client)
            deadline = time.time() + 3.0
            while time.time() < deadline and len(list_sub.getAtomic().value) != 0:
                server.flush()
                time.sleep(0.02)
            assert list_sub.getAtomic().value == [], "the old list was left on the topic"
    finally:
        client.stopClient()
        server.stopServer()
        ntcore.NetworkTableInstance.destroy(client)
        ntcore.NetworkTableInstance.destroy(server)


def test_throttled_to_about_ten_hz():
    from vision import network
    sent = []
    fake_pub = types.SimpleNamespace(set=lambda value: sent.append(value))
    quiet = types.SimpleNamespace(set=lambda value: None)
    ctx = types.SimpleNamespace(colors=["yellow"], nt={
        "targets": {"yellow": dict(id=quiet, targets=quiet, distance=quiet, rotation=quiet, strafe=quiet,
                                   field_positions=fake_pub),
                    "tags": dict(id=quiet, targets=quiet, distance=quiet, rotation=quiet, strafe=quiet)},
        "multi_tag": quiet, "tag_poses": [quiet, quiet], "field_positions_last": 0.0})
    ntinst = types.SimpleNamespace(flush=lambda: None)
    start = time.monotonic()
    calls = 0
    while time.monotonic() - start < 0.55:           # the NT thread calls this at 50 Hz
        network.update_cam_entries(ctx, {}, {"yellow": {"targets": 0}}, ntinst)
        calls += 1
        time.sleep(0.005)
    assert calls > 20
    assert 4 <= len(sent) <= 7, f"{len(sent)} field_positions messages in 0.55 s - expected about 6"


# ------------------------------------------------------------------ 3. from an image
def test_fuel_config_sees_a_ball_at_four_metres_and_gets_the_distance_right():
    """The 'fuel' colour: a 5.91 in ball drawn the size it appears at a known distance must be
    found, and the distance worked back from its width must be that distance.  Also checks
    the 2023 cone settings ('yellow') really do miss the far one - the reason 'fuel' exists."""
    import cv2
    import numpy as np
    from vision.camera_model import CameraModel
    from vision.detect_hsv import HSVDetector
    from vision.hsv_config import get_target_dimensions

    assert abs(get_target_dimensions('fuel') - 0.1501) < 0.0005      # 5.91 in

    width, height = 640, 360
    cam = CameraModel(width, height, 'c920')
    detector = HSVDetector(cam)
    ball = get_target_dimensions('fuel')
    fov = math.radians(cam.get_fov())

    def pixels_wide(distance):
        # the inverse of detect_hsv's distance formula
        return 2 * math.atan(ball / (2 * distance)) / fov * width

    # a colour inside both the 'fuel' and the 'yellow' thresholds, as BGR
    yellow = cv2.cvtColor(np.uint8([[[21, 220, 220]]]), cv2.COLOR_HSV2BGR)[0][0].tolist()
    image = np.zeros((height, width, 3), dtype=np.uint8)
    placed = [(1.0, 200), (4.0, 480)]                 # (distance in m, centre x in pixels)
    for distance, cx in placed:
        cv2.circle(image, (cx, 180), int(round(pixels_wide(distance) / 2)), yellow, -1)

    result = detector.process(image, 'fuel')
    assert result['targets'] == 2, f"'fuel' found {result.get('targets')} of 2 balls"
    for (distance, _), measured in zip(placed, result['distances']):     # largest (nearest) first
        assert abs(measured - distance) / distance < 0.15,             f"ball drawn for {distance} m measured as {measured:.2f} m"

    assert detector.process(image, 'yellow')['targets'] < 2,         "the 2023 cone settings now see a ball at 4 m too - is 'fuel' still needed?"


def test_fuel_config_rejects_a_row_of_touching_balls():
    import cv2
    import numpy as np
    from vision.camera_model import CameraModel
    from vision.detect_hsv import HSVDetector

    cam = CameraModel(640, 360, 'c920')
    yellow = cv2.cvtColor(np.uint8([[[21, 220, 220]]]), cv2.COLOR_HSV2BGR)[0][0].tolist()
    image = np.zeros((360, 640, 3), dtype=np.uint8)
    for cx in (200, 236, 272, 308):                   # four balls 40 px across, overlapping
        cv2.circle(image, (cx, 180), 20, yellow, -1)
    cv2.circle(image, (500, 180), 20, yellow, -1)     # and one on its own
    result = HSVDetector(cam).process(image, 'fuel')
    assert result['targets'] == 1, "the merged row should be rejected and the single ball kept"


def test_hsv_detector_to_field_positions():
    import cv2
    import numpy as np
    from vision.camera_model import CameraModel
    from vision.detect_hsv import HSVDetector
    from vision.hsv_config import get_target_dimensions

    width, height = 640, 360
    cam = CameraModel(width, height, 'c920')
    detector = HSVDetector(cam)
    fov = cam.get_fov()

    # a colour inside the 'yellow' thresholds, as BGR
    yellow = cv2.cvtColor(np.uint8([[[20, 200, 200]]]), cv2.COLOR_HSV2BGR)[0][0].tolist()
    image = np.zeros((height, width, 3), dtype=np.uint8)
    # two blobs: a big one right of centre (near), a smaller one left of centre (far)
    blobs = [(460, 200, 50), (160, 200, 30)]          # centre x, centre y, radius in pixels
    for cx, cy, radius in blobs:
        cv2.circle(image, (cx, cy), radius, yellow, -1)

    result = detector.process(image, 'yellow')
    assert result['targets'] == 2, f"the HSV detector found {result.get('targets')} blobs, expected 2"

    robot = Pose2d(2.0, 3.0, Rotation2d())
    positions = to_field_positions(result['distances'], result['rotations'], FRONT, robot)
    assert len(positions) == 2

    real_width = get_target_dimensions('yellow')
    for (cx, cy, radius), position in zip(blobs, positions):   # blobs are listed nearest first
        # the detector's own formulas, worked by hand for this blob
        distance = real_width / (2 * math.tan((2 * radius / width) * math.radians(fov) / 2))
        bearing = math.radians(-((2.0 * cx / width) - 1.0) * fov / 2)
        expected = (2.0 + distance * math.cos(bearing), 3.0 + distance * math.sin(bearing))
        assert abs(position.X() - expected[0]) < 0.05 and abs(position.Y() - expected[1]) < 0.05, \
            f"blob at x={cx}: got ({position.X():.2f}, {position.Y():.2f}), expected {expected}"
    # right of centre in the image is to the robot's RIGHT, which is -y for a robot facing +x
    assert positions[0].Y() < 3.0 < positions[1].Y()
