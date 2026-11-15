import time

from ntcore import PubSubOptions
from wpimath.geometry import Pose2d, Translation2d

# field_positions is read by the robot when a driver asks for a path through the targets,
# and it only needs the list to be under 1 s old - so 10 Hz, not the 50 Hz of the NT thread.
# The robot logs every NT value to disk; an array at 50 Hz per camera is a lot of log.
FIELD_POSITIONS_PERIOD_S = 0.1

def init_global_flags(ntinst):
    cams = ntinst.getTable("Cameras")

    # Publish global flags so they appear on the dashboard
    # We keep the publishers in the return dict to prevent garbage collection
    train_pub = cams.getBooleanTopic("_training").publish()
    train_pub.set(False)

    debug_pub = cams.getBooleanTopic("_debug").publish()
    debug_pub.set(False)

    # Use an Entry for _training_box so it is writable from Glass/Dashboard
    box_entry = cams.getEntry("_training_box")
    box_entry.setDefaultDoubleArray([0.5, 0.5])

    tag_avg_sub = cams.getBooleanTopic("tag_averaging").subscribe(False)
    training_sub = cams.getBooleanTopic("_training").subscribe(False)
    debug_sub    = cams.getBooleanTopic("_debug").subscribe(False)
    
    # Robot Pose Subscriber (from Swerve)
    robot_pose_sub = ntinst.getStructTopic("/SmartDashboard/Swerve/drive_pose", Pose2d).subscribe(None)

    # ts_sub       = ntinst.getDoubleTopic("/SmartDashboard/_timestamp").subscribe(0)
    return {
        "tag_averaging": tag_avg_sub,
        "training": training_sub,
        "debug": debug_sub,
        "training_box": box_entry,
        "robot_pose": robot_pose_sub,
        # "timestamp": ts_sub,
        "_pubs": [train_pub, debug_pub]
    }

def init_cam_entries(ntinst, ctx):
    t = ntinst.getTable(ctx.table_name)
    ctx.nt["frames"]      = t.getIntegerTopic("_frames").publish()
    # ctx.nt["timestamp"]   = t.getIntegerTopic("_timestamp").publish()
    ctx.nt["fps"] = t.getDoubleTopic("_fps").publish()
    ctx.nt["averaging_enabled"] = t.getBooleanTopic("averaging_enabled").publish()
    ctx.nt["multi_tag"] = t.getBooleanTopic("multi_tag").publish()
    ctx.nt["connections_pub"] = t.getDoubleTopic("_connections").publish(PubSubOptions(keepDuplicates=True))
    ctx.nt["connections_sub"] = t.getDoubleTopic("_connections").subscribe(0)
    ctx.nt["colors"]      = t.getStringArrayTopic("colors").publish()
    ctx.nt["colors"].set(ctx.colors)

    # per target color + tags
    ctx.nt["targets"] = {}
    keys = list(ctx.colors)
    if "tags" not in keys:
        keys.append("tags")
    # Only force updates on the 'targets' count for latency checks to save bandwidth
    heartbeat_options = PubSubOptions(keepDuplicates=True)
    for key in keys:
        ctx.nt["targets"][key] = {
            "id":       t.getDoubleTopic(f"{key}/id").publish(),
            "targets":  t.getDoubleTopic(f"{key}/targets").publish(heartbeat_options),
            "distance": t.getDoubleTopic(f"{key}/distance").publish(),
            "rotation": t.getDoubleTopic(f"{key}/rotation").publish(),
            "strafe":   t.getDoubleTopic(f"{key}/strafe").publish(),
        }
        if key != "tags":
            # EVERY target of this colour, in field coordinates (see vision/field_targets.py).
            # keepDuplicates so the timestamp advances while the list does not change - the
            # robot uses the timestamp to tell a live list from a stale one.
            ctx.nt["targets"][key]["field_positions"] = t.getStructArrayTopic(
                f"{key}/field_positions", Translation2d).publish(heartbeat_options)
    ctx.nt["field_positions_last"] = 0.0
    # tag pose slots
    ctx.nt["tag_poses"] = [
        t.getDoubleArrayTopic("poses/tag1").publish(),
        t.getDoubleArrayTopic("poses/tag2").publish()
    ]

def update_cam_entries(ctx, tags, colors, ntinst):
    """
    Shared logic to update NetworkTables from detection results.
    Used by both threaded_pipeline.py (production) and local_tester.py (dev).
    """
    # Update Colors
    now = time.monotonic()
    send_field_positions = now - ctx.nt.get("field_positions_last", 0.0) >= FIELD_POSITIONS_PERIOD_S
    if send_field_positions:
        ctx.nt["field_positions_last"] = now
    for key in ctx.colors:
        tgt = colors.get(key, {})
        if send_field_positions and "field_positions" in ctx.nt["targets"][key]:
            # an empty list when nothing is seen (or the robot pose is unknown) - never stale data
            ctx.nt["targets"][key]["field_positions"].set(tgt.get("field_positions", []))
        ctx.nt["targets"][key]["targets"].set(tgt.get("targets", 0))
        if tgt.get("targets", 0) > 0:
            ids = tgt.get("ids", [])
            dists = tgt.get("distances", [])
            rots = tgt.get("rotations", [])
            strafes = tgt.get("strafes", [])
            ctx.nt["targets"][key]["id"].set(ids[0] if ids else 0)
            ctx.nt["targets"][key]["distance"].set(dists[0] if dists else 0)
            ctx.nt["targets"][key]["rotation"].set(rots[0] if rots else 0)
            ctx.nt["targets"][key]["strafe"].set(strafes[0] if strafes else 0)
        else:
            ctx.nt["targets"][key]["id"].set(0)
            ctx.nt["targets"][key]["distance"].set(0)
            ctx.nt["targets"][key]["rotation"].set(0)
            ctx.nt["targets"][key]["strafe"].set(0)

    # Update Tags Summary
    # Count only actual physical tags (ignore 'raw_detections' and 'multi_tag')
    target_tags = [t for k, t in tags.items() if k.startswith('tag')]
    tag_count = len(target_tags)
    ctx.nt["targets"]["tags"]["targets"].set(tag_count)

    if tag_count > 0:
        best_tag = min(target_tags, key=lambda x: x.get('dist', 1e9))
        ctx.nt["targets"]["tags"]["id"].set(best_tag['id'])
        ctx.nt["targets"]["tags"]["distance"].set(best_tag['dist'])
        ctx.nt["targets"]["tags"]["rotation"].set(best_tag.get('rotation', 0))
        ctx.nt["targets"]["tags"]["strafe"].set(best_tag.get('strafe', 0))
    else:
        ctx.nt["targets"]["tags"]["id"].set(0)
        ctx.nt["targets"]["tags"]["distance"].set(0)
        ctx.nt["targets"]["tags"]["rotation"].set(0)
        ctx.nt["targets"]["tags"]["strafe"].set(0)

    # Update Tag Poses (Odometry)
    all_tags = [t for t in tags.values() if t.get("in_layout", False)]
    
    # Check for multi-tag solution
    has_multi = any(t.get("is_multi_tag", False) for t in all_tags)
    ctx.nt["multi_tag"].set(has_multi)

    # Deduplicate by ID, preferring the multi-tag result if available
    unique_tags = {}
    for t in all_tags:
        tid = t['id']
        if tid in unique_tags:
            if t.get("is_multi_tag", False):
                unique_tags[tid] = t
        else:
            unique_tags[tid] = t
            
    odo_tags = list(unique_tags.values())
    odo_tags.sort(key=lambda x: x['dist'])
    
    if len(odo_tags) > 0:
        for i in range(2):
            if i < len(odo_tags):
                d = odo_tags[i]
                ctx.nt["tag_poses"][i].set([d["id"], d["tx"], d["ty"], d["tz"], d["rx"], d["ry"], d["rz"]])
            else:
                ctx.nt["tag_poses"][i].set([0]*7)
    else:
        for i in range(2): ctx.nt["tag_poses"][i].set([0]*7)

    ntinst.flush()
