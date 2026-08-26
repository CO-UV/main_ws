from setuptools import find_packages, setup


package_name = "slam_experiment_gui"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        (
            "share/ament_index/resource_index/packages",
            ["resource/" + package_name],
        ),
        ("share/" + package_name, ["package.xml"]),
        (
            "share/" + package_name + "/rviz",
            ["rviz/all_maps.rviz", "rviz/map_2p5d.rviz"],
        ),
    ],
    install_requires=["setuptools", "numpy"],
    zip_safe=True,
    maintainer="duhun",
    maintainer_email="dhsecretid@gmail.com",
    description="Camera-only SLAM experiment launcher and diagnostics GUI",
    license="Apache-2.0",
    extras_require={
        "test": [
            "pytest",
        ],
    },
    entry_points={
        "console_scripts": [
            "slam_experiment_gui = slam_experiment_gui.app:main",
            "slam_map_viewer = slam_experiment_gui.map_cloud_viewer:main",
        ],
    },
)
