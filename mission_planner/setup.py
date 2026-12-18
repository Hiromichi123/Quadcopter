from setuptools import setup

setup(
    name="mission_planner", version="0.1.0", packages=["mission_planner"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/mission_planner"]),
        ("share/mission_planner", ["package.xml"]),
    ],
    install_requires=["setuptools", "jsonschema"],
    maintainer="Hiromichi123", maintainer_email="2271612727@qq.com",
    description="Adaptive mission planning and evidence review", license="Apache-2.0",
    entry_points={"console_scripts": ["mission_planner = mission_planner.cli:main"]},
)
