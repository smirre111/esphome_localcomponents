#!/usr/bin/env python3
"""Negative and positive checks of the room-group YAML (lora_group, `type: group`).

Takes loradevices.yml, applies one edit per case, runs `esphome config` on the result
(from this directory, so `external_components` resolves) and compares the outcome.
Slow (a few seconds a case) and needs ESPHome, so it is not part of ctest:

    python tools/group_yaml_check.py
"""
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BASE = open(os.path.join(ROOT, "loradevices.yml"), encoding="utf-8").read().replace("\r\n", "\n")

GROUP = """lora_group:
  - id: room_wohnzimmer
    subnet_address: 2
    members: [rol_1, rol_2]
"""

CASES = [
    # (name, edits [(old, new)], expect: None = valid, else substring of the error)
    ("the shipped config is valid", [], None),
    ("a member may leave subnet_address out",
     [("    short_address: 17\n    subnet_address: 02\n", "    short_address: 17\n")], None),
    ("a member's subnet_address must equal its room's",
     [("    short_address: 17\n    subnet_address: 02\n", "    short_address: 17\n    subnet_address: 03\n")],
     "has subnet_address 3 but its group"),
    ("a blind is in one room only",
     [(GROUP, GROUP + "  - id: room_two\n    subnet_address: 4\n    members: [rol_1, rol_2]\n")],
     "is in two groups"),
    ("room addresses are unique",
     [(GROUP, GROUP + "  - id: room_two\n    subnet_address: 2\n    members: [rol_1, rol_2]\n")],
     "is already used by"),
    ("a room has at least two members",
     [("members: [rol_1, rol_2]", "members: [rol_1]")], "at least 2"),
    ("a member is listed once",
     [("members: [rol_1, rol_2]", "members: [rol_1, rol_1]")], "listed twice"),
    ("subnet_address is required outside a room",
     [(GROUP, ""), ("    short_address: 17\n    subnet_address: 02\n", "    short_address: 17\n"),
      ("  - platform: loracover\n    type: group\n    lora_group_id: room_wohnzimmer\n"
       "    name: \"Rollladen Wohnzimmer\"\n    id: room_wohnzimmer_cover\n"
       "    invert_position: false   # as both blinds' own\n\n", "")],
     "subnet_address is required"),
    ("the room cover's invert_position must match its members'",
     [("    invert_position: false   # as both blinds' own", "    invert_position: true")],
     "invert_position must equal"),
    ("a room cover needs a known room",
     [("lora_group_id: room_wohnzimmer", "lora_group_id: nowhere")], "nowhere"),
]


def run(edits):
    text = BASE
    for old, new in edits:
        if old not in text:
            raise SystemExit(f"edit anchor not found: {old[:60]!r}")
        text = text.replace(old, new, 1)
    with tempfile.NamedTemporaryFile("w", suffix=".yml", dir=ROOT, delete=False, encoding="utf-8") as f:
        f.write(text)
        path = f.name
    try:
        r = subprocess.run(["esphome", "config", os.path.basename(path)], cwd=ROOT,
                           capture_output=True, text=True)
    finally:
        os.unlink(path)
    return r.returncode, (r.stdout + r.stderr)


def main():
    bad = 0
    for name, edits, expect in CASES:
        rc, out = run(edits)
        ok = (rc == 0) if expect is None else (rc != 0 and expect in out)
        print(("ok   " if ok else "FAIL ") + name)
        if not ok:
            bad += 1
            print("      expected:", "valid" if expect is None else repr(expect))
            print("      got rc", rc, "|", out.strip().splitlines()[-1] if out.strip() else "")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
