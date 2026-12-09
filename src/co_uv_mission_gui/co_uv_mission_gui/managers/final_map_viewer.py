"""Publish the processed mission cloud and own its dedicated RViz window."""
import argparse
import json
import signal
import subprocess
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from slam_experiment_gui.map_cloud_viewer import (
    CloudPublisher, rviz_command,
)


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("manifest", type=Path)
    parser.add_argument("--publisher-only", action="store_true")
    args = parser.parse_args(argv)
    manifest_path = args.manifest.resolve()
    payload = json.loads(manifest_path.read_text(encoding="utf-8"))
    # Match the old GUI's "all maps" view: retain the complete aligned 3-D
    # cloud. The 2.5-D surface remains an input asset for Nav2 only.
    cloud = Path(payload["raw_aligned_cloud"])
    if not cloud.is_file():
        raise FileNotFoundError(cloud)
    topic = "/mission/final_cloud"
    rclpy.init()
    node = CloudPublisher(
        cloud, topic, label="CO-UV aligned all-map 3-D cloud",
        markers=payload.get("markers") or None,
    )
    source_config = (
        Path(get_package_share_directory("slam_experiment_gui"))
        / "rviz" / "map_2p5d.rviz"
    )
    rviz = None if args.publisher_only else subprocess.Popen(
        rviz_command(source_config, topic))

    def shutdown(_signum=None, _frame=None):
        if rclpy.ok():
            rclpy.shutdown()

    signal.signal(signal.SIGINT, shutdown)
    signal.signal(signal.SIGTERM, shutdown)
    try:
        while rclpy.ok() and (rviz is None or rviz.poll() is None):
            rclpy.spin_once(node, timeout_sec=0.2)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if rviz is not None and rviz.poll() is None:
            rviz.terminate()
            try:
                rviz.wait(timeout=3)
            except subprocess.TimeoutExpired:
                rviz.kill()


if __name__ == "__main__":
    main()
