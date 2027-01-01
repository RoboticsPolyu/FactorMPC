"""Reference duration shared by the SITL dashboard and reports."""
import csv
from functools import lru_cache
from pathlib import Path

# Compare reference(t) with telemetry(t + 0.2 s).
FIXED_SHIFT_S = 0.2


def reference_path(folder):
    """Prefer the exact trajectory flown, even after regenerating a circle."""
    name = Path((folder / 'source.txt').read_text().strip()).name
    saved = folder / name
    if saved.is_file():
        return saved
    return Path(__file__).resolve().parents[1] / 'outdoor/with_history' / name


def reference_end(folder):
    source = folder / 'source.txt'
    if source.exists():
        path = reference_path(folder)
        if path.is_file():
            return _end(path, path.stat().st_mtime_ns)
    return 6.0  # Legacy logs without a source CSV.


@lru_cache(maxsize=32)
def _end(path, modified):
    with path.open() as stream:
        return float(list(csv.DictReader(stream))[-1]['t_s'])
