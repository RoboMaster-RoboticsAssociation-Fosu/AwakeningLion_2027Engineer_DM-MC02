#!/usr/bin/env python3
"""Launch the real-arm planner with this project's bench configuration."""
from pathlib import Path
import sys

# The standalone plugin embeds the owner beside this entry; source checkouts share tools/.
sys.path.append(str(Path(__file__).resolve().parents[2]))
from h7_control_common import H7Control, run


if __name__ == "__main__":
    run(H7Control)
