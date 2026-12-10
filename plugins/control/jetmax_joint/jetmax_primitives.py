"""Catalog of the four registered joint primitives."""
import json
from pathlib import Path


def catalog():
    return json.loads(Path(__file__).with_name('primitives.json').read_text(encoding='utf-8'))
