from setuptools import find_packages, setup

name = "raspigibbon_python_driver"

setup(
    name=name,
    version="0.1.0",
    maintainer="YusukeKato",
    maintainer_email="yusukekato.contact@gmail.com",
    license="MIT",
    description="Python driver for the Raspberry Pi Gibbon servo arm",
    packages=find_packages(include=[name, name + ".*"]),
    python_requires=">=3.11",
    install_requires=["pyserial>=3.3"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + name]),
        ("share/" + name, ["package.xml", "LICENSE"]),
        ("share/" + name + "/config", ["config/gibbon.toml"]),
    ],
    entry_points={"console_scripts": ["raspigibbon = raspigibbon_python_driver.tools.cli:main"]},
)
