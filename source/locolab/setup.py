# Copyright (c) 2022-2026, The Isaac Lab Project Developers.
# All rights reserved.
# Original code is licensed under BSD-3-Clause.
#
# Copyright (c) 2025-2026, The Loco Lab Project Developers.
# All rights reserved.
# Modifications are licensed under BSD-3-Clause.

"""Installation script for the 'locolab' python package."""

import os

import toml
from setuptools import find_packages, setup

# Obtain the extension data from the extension.toml file
EXTENSION_PATH = os.path.dirname(os.path.realpath(__file__))
# Read the extension.toml file
EXTENSION_TOML_DATA = toml.load(os.path.join(EXTENSION_PATH, "config", "extension.toml"))

# Minimum dependencies required prior to installation
INSTALL_REQUIRES = [
    "psutil",
    # Imported lazily by --viser and reference motion ghosts.
    "viser>=1.0.27",
    "mjviser==0.0.14",
    "assetx @ git+https://github.com/btx0424/assetx.git",
]


# Installation operation
setup(
    name="locolab",
    packages=find_packages(),
    author=EXTENSION_TOML_DATA["package"]["author"],
    maintainer=EXTENSION_TOML_DATA["package"]["maintainer"],
    url=EXTENSION_TOML_DATA["package"]["repository"],
    version=EXTENSION_TOML_DATA["package"]["version"],
    description=EXTENSION_TOML_DATA["package"]["description"],
    keywords=EXTENSION_TOML_DATA["package"]["keywords"],
    install_requires=INSTALL_REQUIRES,
    license="BSD-3-Clause",
    license_files=["LICENSE"],
    include_package_data=True,
    package_data={
        "locolab": [
            "assets/sensors/mid360/mid360.npy",
            "assets/sensors/mid360/LICENSE",
            "assets/sensors/mid360/README.md",
            "assets/terrains/checker_ground/*.usda",
            "assets/terrains/checker_ground/Materials/Textures/*.png",
            "utils/deployment/templates/*.yaml",
            "utils/deployment/templates/*/*.yaml",
            "utils/deployment/templates/*/*.md",
            "utils/viewer/studio/index.html",
            "utils/viewer/studio/studio.css",
            "utils/viewer/studio/studio.js.gz",
            "utils/viewer/studio/THREE-LICENSE.txt",
        ],
    },
    python_requires=">=3.10",
    extras_require={"studio": ["playwright"]},
    entry_points={
        "console_scripts": ["locolab-studio = locolab.utils.viewer.studio_render:main"],
        "locolab.tasks": [
            "locolab = locolab.tasks",
        ],
    },
    classifiers=[
        "Natural Language :: English",
        "Programming Language :: Python :: 3.10",
        "Programming Language :: Python :: 3.11",
    ],
    zip_safe=False,
)
