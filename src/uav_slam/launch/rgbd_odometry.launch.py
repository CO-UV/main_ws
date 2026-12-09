"""Visual odometry from registered RGB-D data, initialised against gravity.

Publishes /vo/odom and owns the odom -> base_link TF. No external odometry
filter is part of this pipeline: the IMU is used only to decide which way is
down, never to estimate position.

With imu:=true the node waits for /uav/imu before it starts and aligns the
odom frame with gravity. Without it, odom inherits whatever attitude the
vehicle happened to hold at the first frame, and keeps it for the whole run -
measured at 4.6 to 32 degrees of floor tilt across recent flights, and it is
re-rolled from scratch on every odometry reset.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _make_node(context, *args, **kwargs):
    max_interval = float(
        LaunchConfiguration("approx_sync_max_interval").perform(context)
    )
    topic_queue_size = int(
        LaunchConfiguration("topic_queue_size").perform(context)
    )
    sync_queue_size = int(
        LaunchConfiguration("sync_queue_size").perform(context)
    )
    reset_countdown = int(
        LaunchConfiguration("odom_reset_countdown").perform(context)
    )
    use_imu = (
        LaunchConfiguration("imu").perform(context).lower() == "true"
    )
    feature_type = LaunchConfiguration("feature_type").perform(context)
    cor_nndr = LaunchConfiguration("cor_nndr").perform(context)
    odom_strategy = LaunchConfiguration("odom_strategy").perform(context)

    params = {
        "frame_id": "base_link",
        "approx_sync": True,
        # Keep this wide while validating the UAV's DQBUF timestamps. Tighten
        # it only after the independent stamp monitor reports a stable p95.
        "approx_sync_max_interval": max_interval,
        "topic_queue_size": topic_queue_size,
        "sync_queue_size": sync_queue_size,
        "publish_tf": True,
        # Frames arrive over WiFi in bursts (arrival gap << stamp gap), so the
        # default "keep only newest" drops intermediate frames and compares
        # non-consecutive frames -> VO can't get inliers. false = process in
        # order so tracking sees consecutive frames.
        "always_process_most_recent_frame": False,
        # 0=Frame-to-Map, 1=Frame-to-Frame. The other thirteen values the
        # parameter advertises are stubs in this build -- every one of them
        # raises "RTAB-Map is not built with X support" -- so these two are
        # the whole choice.
        #
        # F2M registers against a rolling map of words accumulated from
        # several keyframes, which is steadier and drifts less, and is why
        # it is the default. Its cost is the registration time, and the
        # local map freezing where tracking was lost. F2F compares against
        # the previous keyframe alone: far cheaper and with nothing to
        # freeze, but every frame's error accumulates with no older
        # observation to pull it back, so it leans on loop closure.
        "Odom/Strategy": odom_strategy,
        # RTAB-Map clamps this parameter to 8, so use the real minimum instead
        # of requesting 6 and relying on a runtime correction.
        "Vis/MinInliers": "8",
        "Vis/MaxFeatures": "1000",
        # GFTT/ORB by default: the ORB descriptor orients itself from the
        # patch, so matching already survives the vehicle yawing. What GFTT
        # has no answer for is scale -- it runs on one image level, and a
        # drone changing altitude sees the same corner at a different size.
        # Full ORB (2) adds a pyramid, SIFT (1) handles scale best and costs
        # the most time per frame. Exposed so the three can be compared on
        # one recording rather than by editing this file.
        "Vis/FeatureType": feature_type,
        # OdomF2M/MaxSize is left at the default 2000. Raising it to 4000 to
        # carry VO over thin stretches of scene was measured and backfired:
        # registration time per frame went 41 -> 53 ms against a ~77 ms frame
        # interval, taking occupancy from 53% to 69% and to 92% on the worst
        # run. VO then fell behind the bursty link, the frames it did process
        # sat further apart (127 ms before a failure against 77 ms before a
        # good one), and the correspondence fell outside the guess window. It
        # caused the failures it was meant to absorb. Do not raise it again
        # without first getting registration time down.
        #
        # Correspondences are searched this far (pixels) from where the
        # motion guess puts them. Frames reach this machine in WiFi bursts
        # and some are dropped outright, so consecutive processed frames can
        # be further apart than the guess expects, and at 40 px the true
        # match falls outside the window and the frame registers as a
        # failure that has nothing to do with texture.
        "Vis/CorGuessWinSize": "60",
        # Average the recent velocity instead of taking the last transform
        # alone. The same bursty arrival makes a single-step guess jump
        # around; this steadies what CorGuessWinSize is searching around.
        "Odom/GuessSmoothingDelay": "0.15",
        # Ratio between the best and second-best descriptor distance a match
        # must beat to be kept. Lower is stricter.
        #
        # Odometry was not running out of features, it was matching the wrong
        # ones. Across 815 registration failures the matcher had found a
        # median of 72 candidate pairs and geometry kept a median of zero of
        # them; 72% of failures happened on 50 or more candidates and only
        # 10% on fewer than 20. Entering a failure the inlier count goes
        # 143 -> 111 -> 87 -> 59 -> 0, and the frame before the failure was
        # never once below the threshold of 8. It does not run down to the
        # threshold, it collapses - which is what a scene of near-identical
        # cones and repeating ground texture does to a descriptor.
        #
        # Replaying one 64 s recording three times, so the input is the same
        # in every run, with the repeat in brackets:
        #
        #   0.70   failures 9.5%   resets 30        maps 3
        #   0.75   failures 0.6%   resets  4 (3)    maps 1 (1)
        #   0.80   failures 8.4%   resets 37 (56)   maps 4 (2)
        #
        # 0.80 lets ambiguous pairs in and they outvote the true ones in
        # RANSAC. 0.70 throws away the good ones with them: a quarter of its
        # failures had fewer than 20 candidates at all, successful frames
        # kept 95 inliers against 141, and it processed half as many frames
        # because every reset stops to re-initialise against the IMU. At
        # 0.75 the recording maps as a single map_id with no split, and all
        # three cost the same 34 ms per frame.
        "Vis/CorNNDR": cor_nndr,
        # Failures that recover do so within three or four frames; past that
        # they never come back. Replaying one recording with the reset
        # disabled, odometry died 2.5 s in and stayed dead for the remaining
        # 58 s -- 5 nodes against 119 with the reset on -- because the local
        # map freezes where tracking was lost and only re-registers if the
        # camera returns there. So this is a safety net, not a tuning knob:
        # 10 already waits well past any recovery that was going to happen,
        # and raising it only spends longer dead. The previous default of 3
        # was under the natural recovery length and converted recoverable
        # failures into map splits.
        "Odom/ResetCountdown": str(reset_countdown),
    }
    if use_imu:
        # Hold initialisation until an IMU sample has fixed the gravity
        # direction, so odom starts level instead of tilted by however the
        # vehicle was sitting. This also re-runs after an odometry reset,
        # which is where the worst tilts came from.
        params["wait_imu_to_init"] = True

    remappings = [
        ("rgb/image", LaunchConfiguration("rgb_topic")),
        ("depth/image", LaunchConfiguration("depth_topic")),
        ("rgb/camera_info", LaunchConfiguration("camera_info_topic")),
        ("odom", "/vo/odom"),
    ]
    if use_imu:
        remappings.append(("imu", LaunchConfiguration("imu_topic")))
    return [
        Node(
            package="rtabmap_odom",
            executable="rgbd_odometry",
            name="rgbd_odometry",
            output="screen",
            parameters=[params],
            remappings=remappings,
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "rgb_topic", default_value="/main/uav/camera/color/image_raw"
            ),
            DeclareLaunchArgument(
                # Registered depth (aligned to color) from depth_registration.launch.py.
                # Use the raw /main/uav/camera/depth/image_rect_raw only if depth is
                # already aligned to color upstream.
                "depth_topic",
                default_value="/main/uav/camera/depth_registered/image_rect",
            ),
            DeclareLaunchArgument(
                "camera_info_topic",
                default_value="/main/uav/camera/color/camera_info",
            ),
            DeclareLaunchArgument(
                "approx_sync_max_interval",
                default_value="0.05",
                description="Maximum RGB-depth stamp difference in seconds.",
            ),
            DeclareLaunchArgument("topic_queue_size", default_value="10"),
            DeclareLaunchArgument("sync_queue_size", default_value="5"),
            DeclareLaunchArgument(
                "odom_reset_countdown",
                default_value="10",
                description="Consecutive VO failures before automatic reset. "
                "0 disables it, which strands odometry on the first real "
                "loss.",
            ),
            DeclareLaunchArgument(
                "odom_strategy",
                default_value="0",
                description="Odom/Strategy: 0=Frame-to-Map, 1=Frame-to-"
                "Frame. Everything else is a stub in this build.",
            ),
            DeclareLaunchArgument(
                "cor_nndr",
                default_value="0.75",
                description="Vis/CorNNDR. Lower is stricter about ambiguous "
                "descriptor matches. 0.8 is the RTAB-Map default; 0.75 was "
                "measured best on a replayed recording.",
            ),
            DeclareLaunchArgument(
                "feature_type",
                default_value="8",
                description="Vis/FeatureType: 8=GFTT/ORB (default), "
                "2=ORB, 1=SIFT. Higher scale tolerance costs frame time.",
            ),
            DeclareLaunchArgument(
                "imu",
                default_value="true",
                description="Wait for the IMU and start odom gravity-aligned.",
            ),
            DeclareLaunchArgument(
                "imu_topic",
                default_value="/uav/imu",
                description="FC IMU. Its frame_id must exist in the URDF.",
            ),
            OpaqueFunction(function=_make_node),
        ]
    )
