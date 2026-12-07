"""Reuse the existing header-only probe without changing its contract."""
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).parents[1] / 'adaptive_lio'))
from probe import main

if __name__ == '__main__':
    main()
