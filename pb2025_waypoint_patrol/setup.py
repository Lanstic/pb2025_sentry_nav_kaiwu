from setuptools import setup

package_name = "pb2025_waypoint_patrol"

setup(
    name=package_name,
    version="0.0.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", ["config/waypoints_example.csv"]),
        ("share/" + package_name + "/launch", ["launch/patrol.launch.py"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="paimiomio",
    maintainer_email="paimiomio@example.com",
    description="Multi-waypoint patrol driven by publishing goals on /goal_pose",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "waypoint_patrol = pb2025_waypoint_patrol.patrol_node:main",
        ],
    },
)
