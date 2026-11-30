from setuptools import setup

package_name = "slam_robot_survey_manager"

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
    maintainer="slam-robot",
    maintainer_email="dev@slam-robot.local",
    description="Stop-and-scan WiFi survey manager",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "survey_manager = slam_robot_survey_manager.manager_node:main",
        ],
    },
)
