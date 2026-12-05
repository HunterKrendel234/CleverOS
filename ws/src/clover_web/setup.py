import os

from setuptools import find_packages, setup


package_name = "clover_web"
web_data = []
for root, _directories, files in os.walk("www"):
    if files:
        web_data.append(
            (
                os.path.join("share", package_name, root),
                [os.path.join(root, filename) for filename in files],
            )
        )

setup(
    name=package_name,
    version="1.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        *web_data,
    ],
    install_requires=["setuptools", "aiohttp", "PyYAML"],
    zip_safe=False,
    maintainer="CloverOS Maintainers",
    maintainer_email="maintainer@example.com",
    description="Offline Clover dashboard UI and lightweight ROS 2 telemetry backend.",
    license="MIT",
    test_suite="tests",
    entry_points={
        "console_scripts": [
            "clover_web_backend = clover_web.backend:main",
        ],
    },
)
