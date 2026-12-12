from glob import glob
from setuptools import setup

package_name = "maze_dqn"

setup(
    name=package_name,
    version="1.0.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/models", glob("models/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="IE4060 Robotics Team",
    maintainer_email="ie4060@sliit.lk",
    description="Deep Q-Learning autonomous navigation package for TurtleBot3 Burger in Gazebo",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "train_dqn = maze_dqn.train_dqn:main",
            "dqn_navigation = maze_dqn.dqn_navigation_node:main",
        ],
    },
)
