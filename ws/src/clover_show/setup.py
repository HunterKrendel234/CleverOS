from glob import glob
from setuptools import find_packages, setup

package_name = "clover_show"

setup(
    name=package_name,
    version="1.0.0",
    packages=find_packages(exclude=["test"]),
    test_suite="tests",
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="CloverOS Maintainers",
    maintainer_email="maintainer@example.com",
    description="Clever Show TCP/UDP client and failsafe for ROS 2 Jazzy.",
    license="MIT",
    entry_points={"console_scripts": [
        "clover-show-client = clover_show.client:main",
        "clover-show-failsafe = clover_show.failsafe:main",
    ]},
)
