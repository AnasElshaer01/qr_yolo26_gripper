import json
from pathlib import Path


REGISTRY_PATH = Path(__file__).resolve().parents[1] / "config" / "object_registry.json"


def load_registry(path=REGISTRY_PATH):
    with open(path, "r", encoding="utf-8") as file:
        return json.load(file)
