"""Support existing file-path commands for the maintenance tools."""
from importlib import import_module
from pathlib import Path
import sys


def run(module):
    if not __package__:
        # Direct scripts put tools/ on sys.path. The package lives one level up.
        sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    return import_module(module).main()
