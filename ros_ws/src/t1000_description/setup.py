from glob import glob
from setuptools import setup

setup(
    name="t1000_description",
    version="0.1.0",
    packages=[],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/t1000_description"]),
        ("share/t1000_description", ["package.xml"]),
        ("share/t1000_description/urdf", glob("urdf/*.urdf")),
        ("share/t1000_description/launch", glob("launch/*.py")),
        ("share/t1000_description/rviz", glob("rviz/*.rviz")),
    ],
    install_requires=["setuptools"],
)
