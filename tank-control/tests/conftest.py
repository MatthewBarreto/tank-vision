import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))        # pico/, raspberry_pi/
sys.path.insert(0, str(HERE.parent.parent))  # tank_vision/
