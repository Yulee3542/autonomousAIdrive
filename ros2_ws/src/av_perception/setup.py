from setuptools import setup
from glob import glob

package_name = "av_perception"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="team",
    maintainer_email="yulee3542@gmail.com",
    description="Lane detection + lane-follow controller for the AI 자율주행 twin.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "lane_detector = av_perception.lane_detector:main",
            "lane_follow = av_perception.lane_follow:main",
            "path_tracker = av_perception.path_tracker:main",
            "obstacle_detector = av_perception.obstacle_detector:main",
        ],
    },
)
