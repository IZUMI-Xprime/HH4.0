from setuptools import find_packages, setup

package_name = "modular_hand_bridge"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test", "test.*"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", ["launch/twin.launch.py"]),
    ],
    install_requires=["setuptools", "PyYAML", "websockets>=12"],
    zip_safe=True,
    maintainer="Modular Hand Project",
    maintainer_email="maintainer@example.com",
    description="Read-only telemetry bridge to /joint_states for the modular hand digital twin.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "joint_state_bridge = modular_hand_bridge.joint_state_bridge:main",
        ],
    },
)
