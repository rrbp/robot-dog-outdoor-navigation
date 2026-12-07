from glob import glob
from pathlib import Path
from setuptools import setup

setup(
    name="outdoor_navigation", version="0.1.0", packages=["outdoor_navigation"],
    data_files=[("share/ament_index/resource_index/packages", ["resource/outdoor_navigation"]),
                ("share/outdoor_navigation", ["package.xml"])] +
               [("share/outdoor_navigation/" + folder, [file for file in glob(folder + "/*") if Path(file).is_file()])
                for folder in ["launch", "config", "config/sensors", "rviz", "scripts"]],
    install_requires=["setuptools"], zip_safe=True,
    maintainer="zhaolab", maintainer_email="zhaolab@example.invalid", description="Saved-map outdoor mapping coordination", license="MIT",
    entry_points={"console_scripts": [
        "planar_navigation = outdoor_navigation.planar_navigation:main",
        "local_traversability_25d = outdoor_navigation.local_traversability_25d:main",
        "terrain_obstacles = outdoor_navigation.terrain_obstacles:main",
        "localization_state = outdoor_navigation.localization_state:main",
        "navigation_startup = outdoor_navigation.navigation_startup:main",
        "annotations = outdoor_navigation.annotations:main",
        "semantic_mapping = outdoor_navigation.semantic_mapping:main",
        "terrain_layers = outdoor_navigation.terrain_layers:main",
        "export_map = outdoor_navigation.export_map:main",
    ]},
)
