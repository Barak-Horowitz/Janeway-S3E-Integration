from setuptools import find_packages, setup

package_name = "s3e_ros"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", ["launch/sim.launch.py"]),
        ("share/" + package_name + "/config", ["config/sim.yaml"]),
    ],
    install_requires=["setuptools", "numpy"],
    zip_safe=True,
    entry_points={
        "console_scripts": [
            "world_sim_node = s3e_ros.world_sim_node:main",
            "s3e_node = s3e_ros.s3e_node:main",
            "belief_view_node = s3e_ros.belief_view_node:main",
            "robot_sim_node = s3e_ros.robot_sim_node:main",
        ],
    },
)
