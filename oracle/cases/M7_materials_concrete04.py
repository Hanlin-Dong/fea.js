# SPDX-License-Identifier: MIT OR Apache-2.0
"""M7-03 · Concrete04（Popovics 受压 + Karsan–Jirsa 卸载/再加载 + 指数受拉软化）黑盒参考协议。

Oracle: OpenSeesPy 3.8.0（dev-only；不随包发布）。参数：
`uniaxialMaterial Concrete04 tag fpc epsc0 epscu Ec0 <ft etu <beta>>`。
values.protocols = 多组参数（按实际传入的可选参数个数记录 `params` 键）+ 应变历史：
每个点 `[strain, stress, tangent]`（`testUniaxialMaterial` + `setStrain` → `getStress/getTangent`；
逐点提交）。覆盖：受压包络/卸载/再加载/压碎；受拉线性/指数软化/割线卸载/失效；
默认 ft/etu/0.1；5 参数（仅 ft、缺 etu → 受拉忽略）；显式 etu=0；不同 Ec0/beta；过零点；
峰前早期卸载（Karsan–Jirsa ε_p 给出 E_un > Ec0 时 OpenSees 封顶 Ec0 并重算有效 ε_p）。
"""
TOLERANCE = {"rtol": 1e-8, "atol": 1e-8}


def _material_path(params: list[float], path: list[float]):
    from openseespy.opensees import (  # noqa: PLC0415
        getStress,
        getTangent,
        setStrain,
        testUniaxialMaterial,
        uniaxialMaterial,
        wipe,
    )

    wipe()
    uniaxialMaterial("Concrete04", 1, *params)
    testUniaxialMaterial(1)
    pts = []
    for e in path:
        setStrain(e, 0.0)
        pts.append([e, getStress(), getTangent()])
    wipe()
    return pts


def _protocol(name: str, keys: list[str], values: list[float], path: list[float]) -> dict:
    return {
        "name": name,
        "params": dict(zip(keys, values)),
        "points": _material_path(values, path),
    }


BASE_KEYS = ["fpc", "epsc0", "epscu", "Ec0", "ft", "etu", "beta"]


def run():
    protocols = [
        _protocol(
            "base_cyclic",
            BASE_KEYS,
            [-4.0, -0.002, -0.02, 4000.0, 0.4, 0.001, 0.5],
            [
                0.0,
                -0.0005,
                -0.001,
                -0.002,
                -0.003,
                -0.004,
                -0.005,
                -0.01,
                -0.008,
                -0.005,
                -0.003,
                -0.002,
                -0.001,
                0.0,
                -0.001,
                -0.002,
                -0.003,
                -0.004,
                0.00005,
                0.0001,
                0.0002,
                0.0005,
                0.0008,
                0.001,
                0.0005,
                0.0002,
                0.0001,
                0.0,
                -0.0005,
                -0.0015,
                -0.003,
                -0.004,
                0.0,
                0.0002,
                0.0005,
                0.0009,
                0.0012,
                0.0005,
                0.0,
                -0.005,
                -0.01,
                0.0,
            ],
        ),
        _protocol(
            "defaults_ft0",
            BASE_KEYS[:4],
            [-4.0, -0.002, -0.02, 4000.0],
            [
                0.0,
                -0.001,
                -0.002,
                -0.003,
                -0.001,
                0.0,
                0.0001,
                0.0005,
                -0.002,
                -0.006,
                -0.001,
                -0.0005,
                0.0,
                -0.022,
                -0.01,
                0.0,
            ],
        ),
        _protocol(
            "ft_only_5args",
            BASE_KEYS[:5],
            [-4.0, -0.002, -0.02, 4000.0, 0.4],
            [0.0, 0.0001, 0.0005, 0.001, -0.001, -0.002, 0.0],
        ),
        _protocol(
            "beta_default_6args",
            BASE_KEYS[:6],
            [-4.0, -0.002, -0.02, 4000.0, 0.4, 0.001],
            [
                0.0,
                0.00005,
                0.0001,
                0.0002,
                0.0005,
                0.001,
                0.00101,
                0.0005,
                0.0,
                -0.001,
                -0.002,
                -0.004,
                0.0,
            ],
        ),
        _protocol(
            "Ec3000_beta05",
            BASE_KEYS,
            [-4.0, -0.002, -0.02, 3000.0, 0.4, 0.001, 0.5],
            [
                0.0,
                -0.0005,
                -0.001,
                -0.002,
                -0.003,
                -0.004,
                -0.002,
                0.0,
                0.00005,
                0.0001,
                0.0002,
                0.0005,
                0.001,
                0.0005,
                0.0,
                -0.001,
                -0.002,
            ],
        ),
        _protocol(
            "etu0_explicit",
            BASE_KEYS[:6],
            [-4.0, -0.002, -0.02, 4000.0, 0.4, 0.0],
            [0.0, 0.00002, 0.00005, 0.0001, 0.0002, 0.0005, 0.0, -0.001, -0.002],
        ),
        _protocol(
            "crush_tension",
            BASE_KEYS,
            [-4.0, -0.002, -0.02, 4000.0, 0.4, 0.001, 0.5],
            [
                0.0,
                -0.005,
                -0.015,
                -0.02,
                -0.021,
                -0.015,
                0.0,
                0.0001,
                0.0005,
                0.001,
                0.0011,
                0.0,
                -0.002,
            ],
        ),
        _protocol(
            "prepeak_ec0_cap",
            BASE_KEYS,
            [-4.0, -0.002, -0.02, 4000.0, 0.4, 0.001, 0.5],
            [
                0.0,
                -0.001,
                -0.0005,
                -0.00025,
                -0.0001,
                0.0,
                -0.0003,
                -0.001,
                -0.0015,
                -0.0005,
            ],
        ),
        _protocol(
            "prepeak_ec0_cap_Ec3000",
            BASE_KEYS,
            [-4.0, -0.002, -0.02, 3000.0, 0.4, 0.001, 0.5],
            [
                0.0,
                -0.0003,
                -0.001,
                -0.0006,
                -0.0002,
                0.0,
                -0.002,
                -0.0005,
                -0.0012,
                -0.0004,
                0.0,
            ],
        ),
    ]
    return {"protocols": protocols}
