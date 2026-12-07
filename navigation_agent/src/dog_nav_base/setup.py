from setuptools import setup

package_name = "dog_nav_base"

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
    description="Base bridge: Nav2 /cmd_vel <-> DEEP Robotics Lite3 high-level UDP (jy_exe)",
    license="Proprietary",
    tests_require=["pytest"],
    entry_points={"console_scripts": [
        "lite3_base_bridge = dog_nav_base.lite3_base_bridge:main",
        "fake_lite3 = dog_nav_base.fake_lite3:main",
    ]},
)
