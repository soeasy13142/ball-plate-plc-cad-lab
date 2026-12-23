"""Task 11 CLI launcher for the L2 Ball-and-Plate Digital Twin (PLCSIM Advanced / Mock + SW COM + Web HMI).

Usage:
  # Live PLCSIM Advanced + SolidWorks 2026 COM + Web HMI on http://127.0.0.1:8765/
  .venv/Scripts/python.exe projects/ball-plate/bridge/run_l2.py --backend plcsim --host 192.168.0.1 --sw

  # Offline MockPLC + Web HMI (no TIA / SolidWorks required)
  .venv/Scripts/python.exe projects/ball-plate/bridge/run_l2.py --backend mock
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import uvicorn

SUBPROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(SUBPROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(SUBPROJECT_ROOT))

from bridge.engine import CoSimEngine
from bridge.kinematics import LinkageGeometry
from bridge.physics import BallPlatePhysics, PhysicsConfig
from bridge.plc_client import MockPLCClient, Snap7PLCClient
from bridge.sw_driver import AsyncSolidWorksDriver
from bridge.web_server import create_app

SPECS_PATH = SUBPROJECT_ROOT / "specs" / "dimensions.yaml"


def main() -> None:
    ap = argparse.ArgumentParser(description="Run 2-DOF Ball-and-Plate L2 Digital Twin")
    ap.add_argument("--backend", choices=("plcsim", "mock"), default="mock")
    ap.add_argument("--host", default="192.168.0.1", help="S7-1500 / PLCSIM Advanced IP")
    ap.add_argument("--rack", type=int, default=0)
    ap.add_argument("--slot", type=int, default=1)
    ap.add_argument("--sw", action="store_true", help="Attach live AsyncSolidWorksDriver to SolidWorks 2026")
    ap.add_argument("--bind", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8765)
    args = ap.parse_args()

    plc = Snap7PLCClient(args.host, args.rack, args.slot) if args.backend == "plcsim" else MockPLCClient()
    plc.connect()

    sw_drv = AsyncSolidWorksDriver(specs_path=SPECS_PATH) if args.sw else None
    physics = BallPlatePhysics(PhysicsConfig.from_yaml(SPECS_PATH), LinkageGeometry.from_yaml(SPECS_PATH))
    engine = CoSimEngine(plc=plc, physics=physics, sw_driver=sw_drv)
    # Put PLC in external sensor mode for L2 HIL
    engine.send_cmd({"use_external_sensor": True})

    app = create_app(engine=engine, auto_start_engine=True, sw_driver=sw_drv)
    try:
        uvicorn.run(app, host=args.bind, port=args.port, log_level="info")
    finally:
        plc.disconnect()


if __name__ == "__main__":
    main()
