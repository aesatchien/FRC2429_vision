"""
Turn "this far away, this many degrees left of the lens" into a position on the FIELD.

The classic per-colour topics (targets / distance / rotation / strafe) describe only the
nearest target, relative to the camera.  The robot's DriveThroughTargets command wants every
target, as field coordinates, on

    /Cameras/<Camera>/<label>/field_positions      Translation2d[]  (struct array)

This module is the geometry for that topic.  It is plain math on numbers already produced by
a detector (vision/detect_hsv.py today, an ML detector later - anything that returns
'distances' and 'rotations' lists), so it has no camera or OpenCV dependency and is tested
by tests/test_field_targets.py.

THE CHAIN
---------
  camera frame  ->  robot frame  ->  field frame
  (distance,        (camera mount:    (robot pose, read from the robot on
   rotation)         tx, ty, rz)       /SmartDashboard/Swerve/drive_pose)

- rotation is degrees, LEFT positive, from the camera's optical axis (what detect_hsv gives).
- the mount is this camera's "orientation" in config/vision.json: tx, ty in metres from the
  robot centre (x forward, y left) and rz in degrees of yaw (90 = looking left).
- distance is used as the distance ALONG THE FLOOR.  The detectors measure it from apparent
  width, which is really the straight-line range from the lens; for a camera mounted low
  the two are close.  rx / ry / tz are not used here.

WHAT THE ROBOT EXPECTS (comp_system_core/docs/ORANGE_PI_ML_MODELS.md, section 5)
- nearest first;
- an EMPTY list when nothing is seen, or when we have no recent robot pose to place it with
  (robotpy reads an empty struct array back with timestamp 0, the same as a topic that was
  never published - the robot treats both as "no targets", which is what we want);
- published with keepDuplicates, so the timestamp keeps moving while the list is unchanged
  (the robot ignores a list older than 1 s).  vision/network.py does that, at about 10 Hz.
"""

import math

import ntcore
from wpimath.geometry import Pose2d, Translation2d

# most targets in one list - a field full of game pieces is still a small NT message
MAX_FIELD_TARGETS = 20
# a robot pose older than this is not used: the robot may have moved (same limit as tag solving)
MAX_ROBOT_POSE_AGE_US = 500000


def robot_relative(distance: float, rotation_deg: float, orientation: dict = None) -> Translation2d:
    """Where a target is in the ROBOT's frame (x forward, y left), from one camera's reading."""
    so = orientation or {}
    bearing = math.radians(so.get("rz", 0.0) + rotation_deg)   # camera yaw + angle off its axis
    return Translation2d(so.get("tx", 0.0) + distance * math.cos(bearing),
                         so.get("ty", 0.0) + distance * math.sin(bearing))


def to_field_positions(distances, rotations, orientation, robot_pose: Pose2d,
                       max_targets: int = MAX_FIELD_TARGETS) -> list:
    """Field positions (Translation2d) of every target, nearest to the camera first.

    distances, rotations   parallel lists from a detector (metres, degrees left-positive)
    orientation            this camera's mount, config/vision.json "orientation"
    robot_pose             the robot's own pose estimate, or None -> returns []
    """
    if robot_pose is None:
        return []
    readings = sorted((d, r) for d, r in zip(distances, rotations) if d > 0 and math.isfinite(d))
    return [robot_pose.translation() + robot_relative(d, r, orientation).rotateBy(robot_pose.rotation())
            for d, r in readings[:max_targets]]


def fresh_robot_pose(nt_global: dict):
    """The robot's latest pose from NetworkTables, or None if there is none or it is stale."""
    sub = nt_global.get("robot_pose") if nt_global else None
    if sub is None:
        return None
    atomic = sub.getAtomic()   # .time is microseconds on the 2026 ntcore the coprocessors run
    if atomic.value is None or atomic.time == 0 or ntcore._now() - atomic.time > MAX_ROBOT_POSE_AGE_US:
        return None
    return atomic.value
