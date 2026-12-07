from setuptools import setup

package_name = "dog_nav_map"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="zhaolab",
    maintainer_email="zhaolab@example.com",
    description="Map package loading and validation for the robot-dog navigation agent",
    license="Proprietary",
    entry_points={"console_scripts": ["validate_map = dog_nav_map.map_package:main"]},
)
