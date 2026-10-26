"""Let the tests run from anywhere, not only from the package directory.

``colcon test`` runs pytest with the package root as its working directory,
so the package imports without help. A developer typing
``pytest ros2_ws/src/imdl_fake_robot/test`` from the top of the repository
does not get that, and the import error it produces says nothing useful.
"""

import sys
from pathlib import Path

PACKAGE_ROOT = Path(__file__).resolve().parents[1]

if str(PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_ROOT))
