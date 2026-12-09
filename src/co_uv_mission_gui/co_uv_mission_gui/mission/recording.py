"""What the mission records, and the command that records it."""

# Everything the UAV publishes - the compressed source stream and the local
# decompressed copies - plus the ArUco detector's annotated view. A regex
# rather than a topic list: the UAV's set is not fixed, and a topic that
# appears mid-flight still lands in the bag.
RECORD_PATTERN = r"^/(uav|main/uav)/.*|^/main/aruco/debug_image$"


def record_command(bag_path):
    """`ros2 bag record` argv for one mission, bag named after the run."""
    return ["bag", "record", "-o", str(bag_path), "-e", RECORD_PATTERN]
