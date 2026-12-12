from setuptools import setup

package_name = "goal_interface"

setup(
    name=package_name,
    version="1.0.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="IE4060 Robotics Team",
    maintainer_email="ie4060@sliit.lk",
    description="Interactive click-to-goal manager and automated VIVA benchmark runner",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "goal_manager = goal_interface.goal_manager:main",
            "viva_demo = goal_interface.viva_demo:main",
        ],
    },
)
