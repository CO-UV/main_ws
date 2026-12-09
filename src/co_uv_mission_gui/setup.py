from glob import glob
from setuptools import find_packages, setup

package_name = "co_uv_mission_gui"
setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/rviz", glob("rviz/*.rviz")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="duhun",
    maintainer_email="dhsecretid@gmail.com",
    description="CO-UV PyQt5 mission control with embedded RViz",
    license="Apache-2.0",
    entry_points={"console_scripts": [
        "mission_control = co_uv_mission_gui.app:main",
        "mission_map_postprocess = co_uv_mission_gui.managers.map_postprocess:main",
        "mission_final_map_viewer = co_uv_mission_gui.managers.final_map_viewer:main",
    ]},
)
