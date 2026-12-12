from glob import glob
from setuptools import setup

package_name = "parking_guard"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name, package_name + ".plate", package_name + ".tools"],
    package_data={package_name + ".plate": ["weights/*"]},
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/tools", glob("tools/*")),
        ("share/" + package_name + "/dashboard", glob("dashboard/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=False,
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "vehicle_observer = parking_guard.vehicle_observer:main",
            "lap_tracker = parking_guard.lap_tracker_node:main",
            "alarm = parking_guard.alarm_node:main",
            "play_alarm = parking_guard.play_alarm:main",
            "fake_scene = parking_guard.fake_scene:main",
            "origin_node = parking_guard.origin_node:main",
            "patrol_node = parking_guard.patrol_node:main",
            "dashboard_server = parking_guard.dashboard_server:main",
            "sim_world = parking_guard.sim_node:main",
            "odom_drift_test = parking_guard.tools.odom_drift_test:main",
            "plate_range_test = parking_guard.tools.plate_range_test:main",
            "site_from_sheet = parking_guard.tools.site_from_sheet:main",
            "estop_key = parking_guard.tools.estop_key:main",
            "walk_test = parking_guard.tools.walk_test:main",
            "imu_check = parking_guard.tools.imu_check:main",
            "marker_node = parking_guard.marker_node:main",
            "make_markers = parking_guard.tools.make_markers:main",
        ],
    },
)
