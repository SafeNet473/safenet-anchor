#!/usr/bin/env python3
"""Merge every project's compile_commands.json into one at the repo root,
so clangd (nvim) understands all the firmware projects at once.

Run after building a new project (or changing a board/config):
    python3 tools/compdb.py
"""
import json
import pathlib

ROOT = pathlib.Path(__file__).resolve().parent.parent
# Images we never edit: ESP bootloader, nRF5340 network-core radio.
SKIP = {"bootloader", "ipc_radio"}

merged, seen = [], set()
for db in sorted(ROOT.glob("**/build*/**/compile_commands.json")):
    rel = db.relative_to(ROOT)
    if "CMakeFiles" in rel.parts or SKIP & set(rel.parts):
        continue
    entries = json.loads(db.read_text())
    for e in entries:
        f = str(pathlib.Path(e["directory"], e["file"]).resolve())
        if f not in seen:  # first project wins for shared files
            seen.add(f)
            merged.append(e)
    print(f"{rel}: {len(entries)} entries")

(ROOT / "compile_commands.json").write_text(json.dumps(merged, indent=1))
print(f"-> compile_commands.json: {len(merged)} entries")
