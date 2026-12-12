from setuptools import setup

setup(
    name="px4_mission",
    version="0.1.0",
    packages=["px4_mission"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/px4_mission"]),
        ("share/px4_mission", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    entry_points={"console_scripts": [
        "offboard_hover = px4_mission.offboard_hover:main",
        "rviz_bridge = px4_mission.rviz_bridge:main",
    ]},
)
