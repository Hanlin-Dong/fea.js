# SPDX-License-Identifier: MIT OR Apache-2.0
#!/usr/bin/env python3
"""Oracle: run OpenSeesPy cases and write golden JSON into tests/golden/.

Dev-only tool — never shipped, never a runtime dependency.
Needs the oracle venv (Python 3.12 + openseespy 3.8.x; see oracle/requirements.txt).

Usage:
    oracle/.venv/Scripts/python.exe oracle/gen.py               # all L*.py cases
    oracle/.venv/Scripts/python.exe oracle/gen.py L1_example1_1 # just one
"""
from __future__ import annotations

import datetime
import importlib.util
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
CASES = HERE / "cases"
OUT = ROOT / "tests" / "golden"

DEFAULT_TOLERANCE = {"rtol": 1e-10, "atol": 1e-12}


def load_case(name: str):
    path = CASES / f"{name}.py"
    spec = importlib.util.spec_from_file_location(f"oracle_case_{name}", path)
    mod = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(mod)
    return mod


def oracle_version() -> str:
    try:
        import openseespy.opensees as ops

        return f"openseespy {ops.version()}"
    except Exception as exc:  # pragma: no cover
        return f"unknown ({exc})"


def main(argv: list[str]) -> int:
    names = argv or sorted(p.stem for p in CASES.glob("L*.py"))
    if not names:
        print("no cases in", CASES)
        return 1
    OUT.mkdir(parents=True, exist_ok=True)
    ver = oracle_version()
    for name in names:
        mod = load_case(name)
        values = mod.run()
        golden = {
            "case": name,
            "oracle": ver,
            "generated": datetime.date.today().isoformat(),
            "tolerance": getattr(mod, "TOLERANCE", DEFAULT_TOLERANCE),
            "values": values,
        }
        path = OUT / f"{name}.json"
        path.write_text(json.dumps(golden, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
        print(f"wrote {path.relative_to(ROOT).as_posix()} ({len(values)} value groups)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
