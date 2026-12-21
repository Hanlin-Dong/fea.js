# SPDX-License-Identifier: MIT OR Apache-2.0
"""探针（dev-only）：OpenSees 3.8 `Concrete04` 黑盒行为 + golden 复现（M7-03 证据）。

用法：
    oracle/.venv/Scripts/python.exe oracle/probes/probe_concrete04.py

实测结论（OpenSeesPy 3.8.0，2026-12-21）：
  1. 参数：`uniaxialMaterial Concrete04 tag fpc epsc0 epscu Ec0 <ft etu <beta>>`
     （4 必填；ft/etu 成对可选；beta 需与 ft/etu 同给）。默认 `ft=0, etu=0, beta=0.1`；
     仅给 ft（5 参数）时受拉被忽略（等效 ft=etu=0，与显式 6 参数 etu=0 不同！）。
     显式 etu=0 且 ft>0：线性受拉到 eps_cr=ft/Ec0 后，ε>eps_cr 即受拉失效。
     OpenSees 3.8 对正值 fpc/epsc0/epscu 静默取负、对值域不做校验（fpc=4 与 -4 同响应）；
     fea.js 按 fpc<0/epsc0<0/epscu<epsc0/Ec0>|fpc/epsc0|/ft≥0/etu≥0/0<beta≤1 校验并 `badArgs`。
  2. 受压包络 Popovics：`r=Ec0/(Ec0-fpc/epsc0)`，
     `σ=fpc·r·x/(r-1+x^r)`，`E_t=(fpc/epsc0)·r(r-1)(1-x^r)/(r-1+x^r)^2`（x=ε/epsc0）。
     卸载/再加载 Karsan–Jirsa：`εp=ρ·epsc0`（ρ=0.145η²+0.13η，η<2；否则 0.707(η-2)+0.834），
     线性卸载斜率 `E_un=min(σ_min/(ε_min-εp), Ec0)`；若被 Ec0 截断（峰前早期卸载）则
     有效 `εp=ε_min−σ_min/Ec0`（`0→-0.001→-0.0005`: σ=-1.2, E_t=4000）；εp<ε<0 间隙应力 0。
  3. 受拉：ε≤εcr=ft/Ec0 线性 `Ec0·ε`；εcr<ε≤etu 指数 `ft·beta^((ε-εcr)/(etu-εcr))`；
     ε>etu 受拉失效（此后受拉恒 0）；受拉卸载/再加载为过原点割线（斜率 σ_tmax/ε_tmax）。
     受压 ε<epscu 压碎（此后受压恒 0，受拉仍可用）；压碎/受拉失效互相独立。
  4. `setStrain` 的 `rate` 不参与（0/1/1000 逐位一致）；fresh `getTangent()` = Ec0。
  5. ε==0 的切线由进入方向与历史决定（从正侧/负侧规则见 spec M7-03 §3.2；零增量
     `|Δε| < DBL_EPSILON` 保持 committed 状态与 trial 应变/切线）。
"""
import importlib.util
import json
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
CASES = ROOT / "oracle" / "cases"
GOLDEN = ROOT / "tests" / "golden" / "M7_materials_concrete04.json"


def load_case():
    path = CASES / "M7_materials_concrete04.py"
    spec = importlib.util.spec_from_file_location("m7_c04_case", path)
    mod = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(mod)
    return mod


def check_json_diff(a, b, path="values"):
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
    print(f"Concrete04 golden reproduction: max|dsig|={ms:.3e} max|dtan|={mt:.3e}")

    for p in fresh["protocols"]:
        pts = p["points"]
        sigs = [q[1] for q in pts]
        tans = [q[2] for q in pts]
        print(
            f"  {p['name']:18s} keys={list(p['params'])} n={len(pts):2d} "
            f"sig=[{min(sigs):+.4g},{max(sigs):+.4g}] tan=[{min(tans):+.4g},{max(tans):+.4g}]"
        )
    assert ms <= 1e-12 and mt <= 1e-11, (ms, mt)

    import openseespy.opensees as ops  # noqa: PLC0415

    # 5 参数（仅 ft）受拉忽略；显式 etu=0 线性到 eps_cr 后失效
    ops.wipe()
    ops.uniaxialMaterial("Concrete04", 1, -4.0, -0.002, -0.02, 4000.0, 0.4)
    ops.testUniaxialMaterial(1)
    ops.setStrain(0.0001, 0.0)
    assert ops.getStress() == 0.0 and ops.getTangent() == 0.0
    print("5-arg (ft only): tensile response disabled (stress 0 @ 1e-4)")

    ops.wipe()
    ops.uniaxialMaterial("Concrete04", 1, -4.0, -0.002, -0.02, 4000.0, 0.4, 0.0)
    ops.testUniaxialMaterial(1)
    ops.setStrain(0.0001, 0.0)
    s1 = ops.getStress()
    ops.setStrain(0.0002, 0.0)
    s2 = ops.getStress()
    assert abs(s1 - 0.4) < 1e-12 and s2 == 0.0
    print(f"6-arg explicit etu=0: linear tension to eps_cr ({s1}), then 0 ({s2})")

    # 正值 fpc/epsc0/epscu 静默取负
    def comp(args):
        ops.wipe()
        ops.uniaxialMaterial("Concrete04", 1, *args)
        ops.testUniaxialMaterial(1)
        ops.setStrain(-0.001, 0.0)
        return ops.getStress(), ops.getTangent()

    neg = comp([-4.0, -0.002, -0.02, 4000.0])
    pos = comp([4.0, 0.002, 0.02, 4000.0])
    assert neg == pos
    print(f"positive fpc/epsc0/epscu silently negated: {pos[0]:.12g} / {pos[1]:.12g}")

    # rate 不参与 / fresh tangent = Ec0
    results = []
    for rate in (0.0, 1.0, 1000.0):
        ops.wipe()
        ops.uniaxialMaterial("Concrete04", 1, -4.0, -0.002, -0.02, 4000.0, 0.4, 0.001, 0.5)
        ops.testUniaxialMaterial(1)
        ops.setStrain(0.001, rate)
        results.append((ops.getStress(), ops.getTangent()))
    assert results[0] == results[1] == results[2], results
    ops.wipe()
    ops.uniaxialMaterial("Concrete04", 1, -4.0, -0.002, -0.02, 4000.0)
    ops.testUniaxialMaterial(1)
    assert ops.getTangent() == 4000.0
    print(f"rate-independent (0/1/1000 identical): {results[0][0]:.15g} / {results[0][1]:.15g}")
    print("fresh tangent = Ec0 = 4000.0")

    # 峰前早期卸载：E_un 被 Ec0 截断并重算有效 ε_p（OpenSees 实测 σ=-1.2, E_t=4000）
    ops.wipe()
    ops.uniaxialMaterial("Concrete04", 1, -4.0, -0.002, -0.02, 4000.0, 0.4, 0.001, 0.5)
    ops.testUniaxialMaterial(1)
    ops.setStrain(0.0, 0.0)
    ops.setStrain(-0.001, 0.0)
    s_pre, t_pre = ops.getStress(), ops.getTangent()
    ops.setStrain(-0.0005, 0.0)
    s_un, t_un = ops.getStress(), ops.getTangent()
    assert abs(s_pre + 3.2) < 1e-12 and abs(s_un + 1.2) < 1e-12 and t_un == 4000.0, (s_pre, s_un, t_un)
    print(
        f"prepeak unload Ec0 cap: -0.001 -> sig={s_pre:.12g} tan={t_pre:.6f}; "
        f"-0.0005 -> sig={s_un:.12g} tan={t_un:.6f}"
    )

    # 零增量阈值 DBL_EPSILON：|Δε|=1e-17 保持状态（getStrain 不更新）
    ops.wipe()
    ops.uniaxialMaterial("Concrete04", 1, -4.0, -0.002, -0.02, 4000.0, 0.4, 0.001, 0.5)
    ops.testUniaxialMaterial(1)
    ops.setStrain(-0.001, 0.0)
    ops.setStrain(-0.001 + 1e-17, 0.0)
    assert ops.getStrain() == -0.001 and ops.getStress() == -3.2 and ops.getTangent() == 1920.0
    print("zero increment |deps|<DBL_EPSILON: state kept (getStrain=-0.001, sig=-3.2, tan=1920)")
    print("probe_concrete04: OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
