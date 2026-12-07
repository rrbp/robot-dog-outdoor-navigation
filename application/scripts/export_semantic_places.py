#!/usr/bin/env python3
"""Export real named annotations without inventing navigation arrival poses."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).parents[1]))
from outdoor_navigation.map_catalog import export_catalog


ROOT = Path(__file__).parents[2]
MAP_META = ROOT / "maps/lite3_480s_b/map_meta.yaml"


if __name__ == "__main__":
    print(export_catalog(MAP_META))
