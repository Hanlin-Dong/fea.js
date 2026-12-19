# oracle (dev-only)

Generates golden values by running the same problem in OpenSeesPy (`openseespy`).

- **Never shipped / never committed as a dependency**: dev machine only.
- `python3 -m venv oracle/.venv && oracle/.venv/bin/pip install openseespy`
- M0: fill `gen.py` + first case → `tests/golden/L1_example1_1.json`.

See `docs/02-feajs-开发计划.md` §2.3.
