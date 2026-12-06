from setuptools import find_packages, setup


package_name = "clover_peripherals"

setup(
    name=package_name,
    version="1.0.0",
    packages=find_packages(exclude=["test"]),
    test_suite="tests",
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="CloverOS Maintainers",
    maintainer_email="maintainer@example.com",
    description="ROS 2 Python drivers and health checks for Clover peripherals.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "vl53l1x_node = clover_peripherals.vl53l1x_node:main",
            "led_node = clover_peripherals.led_node:main",
            "autocalib_node = clover_peripherals.autocalib_node:main",
            "selfcheck = clover_peripherals.selfcheck:main",
            "selfcheck.py = clover_peripherals.selfcheck:main",
            "clover-led = clover_peripherals.cli_tools:led_main",
            "clover-telemetry = clover_peripherals.cli_tools:telemetry_main",
            "clover-land = clover_peripherals.cli_tools:land_main",
        ],
    },
)
