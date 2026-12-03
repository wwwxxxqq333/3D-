from glob import glob
from setuptools import find_packages, setup

setup(
    name="pose_memory",
    version="0.1.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/pose_memory"]),
        ("share/pose_memory", ["package.xml"]),
        ("share/pose_memory/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Robot project maintainer",
    maintainer_email="maintainer@example.com",
    description="Persistent map pose and AMCL restore for ROS 2 Humble",
    license="MIT",
    entry_points={"console_scripts": ["pose_memory = pose_memory.node:main"]},
)
