"""소켓 위치 예측(AR)과 Wilson 신뢰구간 확인."""

import ast
import math
from pathlib import Path

import numpy as np

from plugbot.control import ar_predict

ROOT = Path(__file__).resolve().parents[1]


def test_AR_예측은_주기_운동의_0_3초_뒤를_맞힌다():
    dt, steps = 1 / 30, 9  # 카메라 30 Hz, 0.3초 앞
    t = np.arange(0, 6, dt)
    wave = lambda x: 0.015 * np.sin(2 * np.pi * x / 2.0) + 0.3
    pred = ar_predict(wave(t), order=6, steps=steps)
    future = wave(t[-1] + dt * np.arange(1, steps + 1))
    assert pred.shape == (steps,)
    assert np.abs(pred - future).max() < 1e-3  # 1 mm
    # 마지막으로 본 위치를 그대로 쓰면(따라가기) 같은 시점에 훨씬 크게 틀린다
    assert np.abs(wave(t[-1]) - future[-1]) > 10 * np.abs(pred[-1] - future[-1])


def test_AR_예측은_자료가_모자라면_마지막_값을_돌려준다():
    out = ar_predict([0.1, 0.2, 0.3], order=6, steps=4)
    assert np.allclose(out, 0.3)


def test_Wilson_구간은_README에_쓴_하한과_같다():
    """tools/tally_rollouts.py는 불러오면 바로 집계를 시작하므로, wilson 함수만 떼어 내 확인한다."""
    tree = ast.parse((ROOT / "tools" / "tally_rollouts.py").read_text(encoding="utf-8"))
    func = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == "wilson")
    scope = {"math": math}
    exec(compile(ast.Module(body=[func], type_ignores=[]), "tally_rollouts.py", "exec"), scope)
    wilson = scope["wilson"]
    assert wilson(20, 20) == (84, 100)  # 20번 모두 성공해도 하한은 84%
    assert wilson(19, 20)[0] == 76
    assert wilson(0, 0) == (0.0, 0.0)
