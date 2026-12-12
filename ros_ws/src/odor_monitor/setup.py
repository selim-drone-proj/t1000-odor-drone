from glob import glob
from setuptools import setup

setup(
    name="odor_monitor",
    version="0.1.0",
    packages=["odor_monitor"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/odor_monitor"]),
        ("share/odor_monitor", ["package.xml"]),
        ("share/odor_monitor/launch", glob("launch/*.py")),
        ("share/odor_monitor/rviz", glob("rviz/*.rviz")),
        ("share/odor_monitor/web", glob("web/*")),
    ],
    install_requires=["setuptools"],
    entry_points={"console_scripts": [
        "odor_sensor = odor_monitor.odor_sensor:main",
        "odor_mapper = odor_monitor.odor_mapper:main",
        "battery_monitor = odor_monitor.battery_monitor:main",
        "survey_planner = odor_monitor.survey_planner:main",
        "mission_runner = odor_monitor.mission_runner:main",
        "web_dashboard = odor_monitor.web_dashboard:main",
        "stream_rate = odor_monitor.stream_rate:main",
        "lora_receiver = odor_monitor.lora_receiver:main",
    ]},
)
