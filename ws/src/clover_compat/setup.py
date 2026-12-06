from setuptools import find_packages, setup

package_name = "clover_compat"

setup(
    name=package_name,
    version="1.0.0",
    packages=find_packages(exclude=["tests", "tests.*"]),
    test_suite="tests",
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="CloverOS Maintainers",
    maintainer_email="maintainer@example.com",
    description="ROS 1 compatibility layer for running original Clover Python scripts on ROS 2 Jazzy.",
    license="MIT",
)
