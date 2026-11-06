"""Make the package importable when pytest runs from any folder, built or not."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
