"""Source assets are independent of the launch directory."""
from pathlib import Path

PACKAGE = Path(__file__).resolve().parent
ROOT = PACKAGE.parent
ROS = PACKAGE / "ros"
WEB = ROOT / "web"
