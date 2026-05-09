"""
Work envelope configuration -- persisted to config.json beside the script.
All values in mm (XYZ) or degrees (T).

Z coordinate system:
  Z = 0   -> base plate / table surface level
  Z = 62  -> shoulder pivot height (arm home Z)
  Z = -50 -> 50mm below table (allows EoAT near surface at far X positions)
  Z = 400 -> high in the air
"""

import json
from pathlib import Path

# Default envelope matching user's 300x300mm table setup
# Z min = -50 allows near-table reach at X > 300mm (firmware IK handles it)
DEFAULTS = {
    "ws_x_min":   50,
    "ws_x_max":  350,
    "ws_y_min": -150,
    "ws_y_max":  150,
    "ws_z_min": -100,   # -100mm allows EoAT to reach near table surface at far X positions
    "ws_z_max":  400,   # 400mm = EoAT high in the air
    "ws_t_min":  -90,
    "ws_t_max":   90,
    "ws_enabled": True,
}

_CONFIG_PATH = Path(__file__).parent.parent / "config.json"


def load() -> dict:
    cfg = dict(DEFAULTS)
    if _CONFIG_PATH.exists():
        try:
            with open(_CONFIG_PATH) as f:
                cfg.update(json.load(f))
        except Exception:
            pass
    return cfg


def save(cfg: dict):
    with open(_CONFIG_PATH, "w") as f:
        json.dump(cfg, f, indent=2)
