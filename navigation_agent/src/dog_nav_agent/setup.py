from setuptools import setup

package_name = "dog_nav_agent"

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
    description="agent_core: local LLM + tool calling for the robot-dog language navigation",
    license="Proprietary",
    tests_require=["pytest"],
    entry_points={"console_scripts": [
        "agent_node = dog_nav_agent.agent_node:main",
        "evaluate = dog_nav_agent.evaluate:main",
    ]},
)
