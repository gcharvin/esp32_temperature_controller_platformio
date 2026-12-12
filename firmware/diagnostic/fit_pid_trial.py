"""Compatibility entry point for the bench heat-trial fitting tool."""
import sys
from pathlib import Path

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src" / "pc_control"))
    from lab_instruments.pid_calibration import main

    sys.exit(main())
