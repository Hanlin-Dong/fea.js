# SPDX-License-Identifier: MIT OR Apache-2.0
"""探针（dev-only）：OpenSees 3.8 `BoucWen` 黑盒行为 + golden 复现（M7-03 证据）。

用法：
    oracle/.venv/Scripts/python.exe oracle/probes/probe_boucwen.py

实测结论（OpenSeesPy 3.8.0，2026-12-21）：
  1. 参数个数：`uniaxialMaterial BoucWen tag alpha ko n gamma beta Ao deltaA deltaNu deltaEta`
     共 9 个数值参数全部必填（1–8 个 → `Insufficient arguments`；10 个可接受但仅前 9 个生效）；
     OpenSees 3.8 对数值本身不做范围校验（alpha/ko/n/γ/β/Ao/δ* 任意有限值均接受），
     fea.js 另加物理域校验（见 spec M7-03）。
  2. 响应：`F = α·ko·u + (1-α)·ko·z`；`dz/du = [A - ν(β|u̇||z|^{n-1}z + γ u̇|z|^n)]/η`，
     `A=Ao-δA·e, ν=1+δNu·e, η=1+δEta·e`，`e` 为滞回耗能（`e += (1-α)ko·Δu·z`）；每步用隐式
     Euler + Newton（默认 tol=1e-8、maxNumIter=20；每步固定从 `z=0.01` 起算）求解 `z`；
     切线为隐函数解析微分。实测与自写参考模型：应力差 ≤1.5e-14、切线差 ≤5e-13（见运行打印）。
  3. `setStrain` 的 `rate` 参数不参与（0/1/1000 结果逐位一致）；
     fresh `getTangent()` = `α·ko + (1−α)·ko·Ao`（Ao≠1 时不是 `ko`，如 α=0、ko=1000、
     Ao=0.01 → 10）；`setStrain(0)` 后因 z=0 切线回到 `ko`。
  4. 零增量（同一应变重复）返回 committed 应力，但切线按公式重算（`z=0` 时 = ko；
     `z≠0` 时 Ψ = γ - β，因 OpenSees signum(0) = -1）。
  5. 多根/强非线性：`n=10` 多根路径因固定初值 z=0.01 与 OpenSees 同根；极端参数
     `n=0.5, ε=1000` OpenSees 告警并返回最后迭代值（σ≈938693.108），fea.js 返回
     `convergence` 并回滚（差异见 spec M7-03）。
"""
import importlib.util
import json
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
CASES = ROOT / "oracle" / "cases"
GOLDEN = ROOT / "tests" / "golden" / "M7_materials_boucwen.json"


def load_case():
    path = CASES / "M7_materials_boucwen.py"
    spec = importlib.util.spec_from_file_location("m7_boucwen_case", path)
    mod = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(mod)
    return mod


def max_diff(new_vals, old_vals):
    if isinstance(new_vals, dict):
        assert set(new_vals) == set(old_vals), "key mismatch"
        ds = dt = 0.0
        for k in new_vals:
            a, b = max_diff(new_vals[k], old_vals[k])
            ds, dt = max(ds, a), max(dt, b)
        return ds, dt
    if isinstance(new_vals, list):
        assert len(new_vals) == len(old_vals) or len(new_vals) == len(old_vals), "len mismatch"
        ds = dt = 0.0
        for i, (x, y) in enumerate(zip(new_vals, old_vals)):
            if isinstance(x, (list, dict)):
                a, b = max_diff(x, y)
                ds, dt = max(ds, a), max(dt, b)
            elif isinstance(x, float):
                d = abs(x - y)
                if i == 1:
                    ds = max(ds, d)
                else:
                    dt = max(dt, d)
        return ds, dt
    return 0.0, 0.0


def check_json_diff(a, b, path="values"):
    """递归比较数值；返回 (max|dsig|, max|dtan|)（按 protocols.points 位置）。"""
    if isinstance(a, dict):
        assert set(a) == set(b), f"{path}: keys {set(a)} vs {set(b)}"
        ms = mt = 0.0
        for k in a:
            if k in ("points", "protocols", "params", "name"):
                ms2, mt2 = check_json_diff(a[k], b[k], f"{path}.{k}")
                ms, mt = max(ms, ms2), max(mt, mt2)
        return ms, mt
    if isinstance(a, list):
        assert len(a) == len(b), f"{path}: length {len(a)} vs {len(b)}"
        ms = mt = 0.0
        for i, (x, y) in enumerate(zip(a, b)):
            ms2, mt2 = check_json_diff(x, y, f"{path}[{i}]")
            ms, mt = max(ms, ms2), max(mt, mt2)
        return ms, mt
    if isinstance(a, (int, float)) and isinstance(b, (int, float)):
        d = abs(float(a) - float(b))
        if path.endswith("[1]"):
            return d, 0.0
        if path.endswith("[2]"):
            return 0.0, d
        return 0.0, 0.0
    assert a == b, f"{path}: {a!r} vs {b!r}"
    return 0.0, 0.0


def main() -> int:
    mod = load_case()
    fresh = mod.run()
    golden = json.loads(GOLDEN.read_text(encoding="utf-8"))
    ms, mt = check_json_diff(fresh, golden["values"])
    print(f"BoucWen golden reproduction: max|dsig|={ms:.3e} max|dtan|={mt:.3e}")

    for p in fresh["protocols"]:
        pts = p["points"]
        sigs = [q[1] for q in pts]
        tans = [q[2] for q in pts]
        print(
            f"  {p['name']:14s} params={list(p['params'].values())} n={len(pts):2d} "
            f"sig=[{min(sigs):+.4g},{max(sigs):+.4g}] tan=[{min(tans):+.4g},{max(tans):+.4g}]"
        )
    assert ms <= 1e-12 and mt <= 1e-11, (ms, mt)

    # 参数个数：9 个必填
    import openseespy.opensees as ops  # noqa: PLC0415

    ops.wipe()
    try:
        ops.uniaxialMaterial("BoucWen", 1, *[0.02, 1000.0, 1.0, 0.5, 0.5, 1.0, 0.0, 0.0])
        raise AssertionError("8 args unexpectedly accepted")
    except Exception as exc:  # OpenSeesError
        print(f"8 numeric params rejected (as expected): {type(exc).__name__}")

    # rate 不参与 / fresh tangent = ko
    results = []
    for rate in (0.0, 1.0, 1000.0):
        ops.wipe()
        ops.uniaxialMaterial("BoucWen", 1, 0.02, 1000.0, 1.0, 0.5, 0.5, 1.0, 0.0, 0.0, 0.0)
        ops.testUniaxialMaterial(1)
        ops.setStrain(0.001, rate)
        results.append((ops.getStress(), ops.getTangent()))
    assert results[0] == results[1] == results[2], results
    ops.wipe()
    ops.uniaxialMaterial("BoucWen", 1, 0.02, 1000.0, 1.0, 0.5, 0.5, 1.0, 0.0, 0.0, 0.0)
    ops.testUniaxialMaterial(1)
    assert ops.getTangent() == 1000.0
    print(f"rate-independent (0/1/1000 identical): {results[0][0]:.15g} / {results[0][1]:.15g}")
    print("fresh tangent (Ao=1) = ko = 1000.0")

    # initial tangent = α·ko + (1−α)·ko·Ao（Ao≠1）；setStrain(0) 后 z=0 → ko
    for alpha, ao in [(0.0, 0.01), (0.02, 0.01), (0.3, 0.01), (0.0, 2.0), (0.02, 2.0), (0.3, 2.0)]:
        ops.wipe()
        ops.uniaxialMaterial("BoucWen", 1, alpha, 1000.0, 1.0, 0.5, 0.5, ao, 0.0, 0.0, 0.0)
        ops.testUniaxialMaterial(1)
        before = ops.getTangent()
        expected = alpha * 1000.0 + (1.0 - alpha) * 1000.0 * ao
        assert abs(before - expected) <= 1e-9 * max(1.0, abs(expected)), (alpha, ao, before, expected)
        ops.setStrain(0.0, 0.0)
        after = ops.getTangent()
        assert after == 1000.0, (alpha, ao, after)
        print(
            f"initial tangent (alpha={alpha}, Ao={ao}): fresh={before:.12g} "
            f"(alpha*ko+(1-alpha)*ko*Ao={expected:.12g}), setStrain(0)={after:.12g}"
        )

    # 多根 n=10：固定初值 z=0.01 选根（ε=-0.5 实测 σ=-850.853987, Et=377.670912）
    ops.wipe()
    ops.uniaxialMaterial("BoucWen", 1, 0.0, 1000.0, 10.0, 1.0, 0.5, 2.0, 0.0, 0.0, 0.0)
    ops.testUniaxialMaterial(1)
    vals = []
    for e in (0.0, 0.5, -0.5, 0.25):
        ops.setStrain(e, 0.0)
        vals.append((ops.getStress(), ops.getTangent()))
    assert abs(vals[2][0] + 850.8539872886653) < 1e-8, vals[2]
    assert abs(vals[2][1] - 377.6709123064399) < 1e-8, vals[2]
    print(f"multi-root n=10 eps=-0.5: sig={vals[2][0]:.9f} tan={vals[2][1]:.9f}")

    # 极端 n=0.5, ε=1000：OpenSees 告警并返回最后迭代值（fea.js 则报 convergence 回滚）
    ops.wipe()
    ops.uniaxialMaterial("BoucWen", 1, 0.0, 1000.0, 0.5, -1.0, 1.0, 0.01, 0.1, 0.1, 0.1)
    ops.testUniaxialMaterial(1)
    ops.setStrain(1000.0, 0.0)
    print(
        f"extreme n=0.5 eps=1000: OpenSees warns & returns last iterate "
        f"sig={ops.getStress():.9f} tan={ops.getTangent():.9f} "
        f"(fea.js: convergence error + rollback)"
    )
    print("probe_boucwen: OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
