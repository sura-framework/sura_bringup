from glob import glob
import os

from setuptools import find_packages, setup


package_name = "sura_bringup"

setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "config"), glob("config/*")),
        (os.path.join("share", package_name, "launch"), glob("launch/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="usuario",
    maintainer_email="barajas@uji.es",
    description="SURA bringup package",
    license="TODO: License declaration",
    entry_points={
        "console_scripts": [
            "controller_loader = sura_bringup.controller_loader:main",
        ],
    },
    extras_require={
        "test": [
            "pytest",
        ],
    },
)
