from setuptools import setup

package_name = "dog_nav_nodes"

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
    description="place_registry, nav_executive and the fake localization node",
    license="Proprietary",
    tests_require=["pytest"],
    entry_points={"console_scripts": [
        "place_registry = dog_nav_nodes.place_registry:main",
        "nav_executive = dog_nav_nodes.nav_executive:main",
        "fake_localization = dog_nav_nodes.fake_localization:main",
        "sim_ground_truth = dog_nav_nodes.sim_ground_truth:main",
    ]},
)
