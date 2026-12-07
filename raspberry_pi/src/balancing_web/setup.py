from setuptools import setup

setup(
    name="balancing_web", version="0.0.1",
    packages=["balancing_web"],
    package_data={"balancing_web": ["templates/*.html", "static/*.css", "static/*.js"]},
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/balancing_web"]),
        ("share/balancing_web", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=False,
    maintainer="kou-pen", maintainer_email="maintainer@example.invalid",
    description="ROS 2 web monitor and recording",
    license="License not yet specified",
    entry_points={"console_scripts": ["monitor = balancing_web.monitor:main"]},
)
