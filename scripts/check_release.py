"""Validate release metadata without importing Home Assistant."""
import ast
import json
import os
from pathlib import Path
import re

root = Path(__file__).resolve().parents[1]
component = root / "custom_components" / "meetup"
manifest = json.loads((component / "manifest.json").read_text())
constants = ast.parse((component / "const.py").read_text())
versions = [
    ast.literal_eval(node.value)
    for node in constants.body
    if isinstance(node, ast.Assign)
    and any(isinstance(t, ast.Name) and t.id == "VERSION" for t in node.targets)
]
version = manifest["version"]
assert re.fullmatch(r"[0-9]+\.[0-9]+\.[0-9]+", version), version
assert versions == [version], (versions, version)
assert manifest["domain"] == component.name
assert json.loads((root / "hacs.json").read_text())["name"] == manifest["name"]
assert f"Version {version} supports" in (root / "README.md").read_text()
ref = os.environ.get("GITHUB_REF", "")
if ref.startswith("refs/tags/v"):
    assert ref == f"refs/tags/v{version}", (ref, version)
for path in component.rglob("*.json"):
    json.loads(path.read_text())
print(f"MeetUp {version}: metadata valid")
