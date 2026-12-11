"""Settings of the robot cell, read once from config.yaml.

The file is config.yaml in the repository root, or the file named by
the environment variable NEUROSTUN_CONFIG.

CONFIG
    the settings as a dict (sections paths, robot, table, cameras,
    detection, follow, run)

"""

import os
from pathlib import Path

import yaml

FILE = Path(os.environ.get("NEUROSTUN_CONFIG")
            or Path(__file__).resolve().parent / "config.yaml").expanduser()
with open(FILE) as _f:
    CONFIG = yaml.safe_load(_f)


def path(p):
    """Turn a path from the config file into an absolute path.

    p
        path as written in config.yaml; "~" is expanded, a relative
        path starts at the folder of the config file

    return
        absolute path as a string

    """
    p = Path(p).expanduser()
    return str(p if p.is_absolute() else FILE.parent / p)
