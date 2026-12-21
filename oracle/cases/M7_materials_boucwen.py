# SPDX-License-Identifier: MIT OR Apache-2.0
"""M7-03 · BoucWen（Bouc–Wen–Baber–Noori 光滑滞回 + 退化）黑盒参考协议。

Oracle: OpenSeesPy 3.8.0（dev-only；不随包发布）。参数顺序：
`uniaxialMaterial BoucWen tag alpha ko n gamma beta Ao deltaA deltaNu deltaEta`。

values.protocols = 多组参数 + 应变历史（含起始 0 点）：每个点
`[strain, stress, tangent]`（`testUniaxialMaterial` + `setStrain` → `getStress/getTangent`；
`setStrain` 逐点提交）。覆盖：
  - base_n1：n=1 基本循环（大应变 2–3 圈、过零/反向）；
  - n2_softening：n=2 与软化组合；
  - degradation：Ao/deltaA/deltaNu/deltaEta 非零退化；
  - hard_gamma_neg：alpha=0、Ao=2、n=1.5、gamma<0 刚度/强度退化；
  - hardening：beta+gamma<0 且 beta-gamma>0 硬化组合；
  - ao_lt1_initial：Ao=0.01 的非 1 初始切线参数响应；
  - multiroot_n10：n=10、Ao=2、大增量/多根路径（含重复点零增量重算切线）；
  - big_reverse：n=1 大步长反向。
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
    uniaxialMaterial("BoucWen", 1, *params)
    testUniaxialMaterial(1)
    pts = []
    for e in path:
        setStrain(e, 0.0)
        pts.append([e, getStress(), getTangent()])
    wipe()
    return pts


def _protocol(name: str, keys: list[str], values: list[float], path: list[float]) -> dict:
    params = dict(zip(keys, values))
    return {
        "name": name,
        "params": params,
        "points": _material_path(values, path),
    }


KEYS = [
    "alpha",
    "ko",
    "n",
    "gamma",
    "beta",
    "Ao",
    "deltaA",
    "deltaNu",
    "deltaEta",
]


def run():
    protocols = [
        _protocol(
            "base_n1",
            KEYS,
            [0.02, 1000.0, 1.0, 0.5, 0.5, 1.0, 0.0, 0.0, 0.0],
            [
                0.0,
                0.0005,
                0.001,
                0.002,
                0.005,
                0.01,
                0.02,
                0.05,
                0.1,
                0.05,
                0.02,
                0.0,
                -0.01,
                -0.02,
                -0.05,
                -0.1,
                -0.05,
                -0.02,
                0.0,
                0.02,
                0.05,
                0.1,
                0.05,
                0.0,
                -0.05,
                -0.1,
                -0.05,
                0.0,
            ],
        ),
        _protocol(
            "n2_softening",
            KEYS,
            [0.05, 800.0, 2.0, 0.3, 0.4, 1.0, 0.0, 0.0, 0.0],
            [
                0.0,
                0.001,
                0.005,
                0.01,
                0.02,
                0.04,
                0.02,
                0.0,
                -0.01,
                -0.02,
                -0.04,
                -0.02,
                0.0,
                0.02,
                0.04,
                0.0,
            ],
        ),
        _protocol(
            "degradation",
            KEYS,
            [0.02, 1000.0, 1.0, 0.5, 0.5, 1.0, 0.05, 0.05, 0.05],
            [
                0.0,
                0.0005,
                0.001,
                0.002,
                0.005,
                0.01,
                0.02,
                0.03,
                0.02,
                0.01,
                0.0,
                -0.01,
                -0.02,
                -0.03,
                -0.02,
                -0.01,
                0.0,
                0.01,
                0.02,
                0.03,
                0.0,
            ],
        ),
        _protocol(
            "hard_gamma_neg",
            KEYS,
            [0.0, 500.0, 1.5, -0.3, 0.7, 2.0, 0.02, 0.01, 0.04],
            [
                0.0,
                0.0005,
                0.001,
                0.002,
                0.005,
                0.01,
                0.02,
                0.01,
                0.0,
                -0.005,
                -0.01,
                -0.02,
                -0.01,
                0.0,
                0.01,
                0.02,
                0.0,
            ],
        ),
        _protocol(
            "hardening",
            KEYS,
            [0.05, 200.0, 2.0, -0.6, 0.3, 1.0, 0.0, 0.0, 0.0],
            [
                0.0,
                0.001,
                0.002,
                0.004,
                0.002,
                0.001,
                0.0,
                -0.002,
                -0.004,
                -0.002,
                -0.001,
                0.0,
            ],
        ),
        _protocol(
            "ao_lt1_initial",
            KEYS,
            [0.0, 1000.0, 1.0, 0.5, 0.5, 0.01, 0.0, 0.0, 0.0],
            [0.0, 0.001, 0.005, 0.02, 0.005, -0.002, 0.0],
        ),
        _protocol(
            "multiroot_n10",
            KEYS,
            [0.0, 1000.0, 10.0, 1.0, 0.5, 2.0, 0.0, 0.0, 0.0],
            [0.0, 0.5, 0.5, -0.5, 0.25, 0.0, -0.5],
        ),
        _protocol(
            "big_reverse",
            KEYS,
            [0.02, 1000.0, 1.0, 0.5, 0.5, 1.0, 0.0, 0.0, 0.0],
            [0.0, 0.25, -0.35, 0.5, -0.1, 0.2],
        ),
    ]
    return {"protocols": protocols}
