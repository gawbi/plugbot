"""MuJoCo 삽입 실험이 저장소에 올린 결과표와 같은 값을 내는지 확인한다.

outputs/experiment_side.json(조건당 30회)의 모형 파고 6 cm 줄을 처음부터 다시 돌려 비교한다.
같은 시드로도 MuJoCo 버전이 다르면 접촉 계산이 달라 성공 횟수가 바뀌므로, 결과를 낸 3.17.0에서만 숫자를 맞춰 본다.
"""

import json
from pathlib import Path

import mujoco
import pytest

from plugbot.control import Params, run_trial
from plugbot.scene import Scene
from plugbot.waves import ShipMotion

ROOT = Path(__file__).resolve().parents[1]
N = 30


@pytest.fixture(scope="module")
def scene():
    return Scene("ship", "side")


def successes(scene, strategy, hs, n=N):
    p = Params()
    return sum(run_trial(scene, strategy, ShipMotion(hs, seed=k, berth="alongside"), p, seed=k).inserted for k in range(n))


def test_정지_소켓에는_세_전략_모두_꽂는다(scene):
    for strategy in ("static", "reactive", "predictive"):
        assert successes(scene, strategy, 0.0, n=5) == 5


def test_파고_6cm에서_예측이_따라가기보다_많이_꽂는다(scene):
    """버전과 상관없이 성립해야 하는 순서. 3.17.0과 4.2.0 모두에서 확인했다."""
    assert successes(scene, "predictive", 0.06) > successes(scene, "reactive", 0.06) > successes(scene, "static", 0.06)


@pytest.mark.skipif(mujoco.__version__ != "3.17.0", reason="결과표는 MuJoCo 3.17.0에서 낸 값이다")
def test_파고_6cm_결과표를_그대로_재현한다(scene):
    table = json.loads((ROOT / "outputs" / "experiment_side.json").read_text())["결과"]
    row = next(v for k, v in table.items() if k.startswith("Hs=6cm"))
    for strategy in ("static", "reactive", "predictive"):
        assert successes(scene, strategy, 0.06) == round(row[strategy]["성공률"] * N)
