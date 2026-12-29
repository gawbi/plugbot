"""파도 모형(plugbot/waves.py) 확인. MuJoCo 없이 돈다."""

import numpy as np

from plugbot.waves import ShipMotion


def heave(motion, seconds=400.0, dt=0.02):
    return np.array([motion(t)[0][2] for t in np.arange(0.0, seconds, dt)])


def test_유의파고는_상하_변위_표준편차의_4배():
    for hs in (0.02, 0.06, 0.08):
        z = heave(ShipMotion(hs, seed=1))
        assert abs(4 * z.std() - hs) < 0.1 * hs


def test_파고가_0이면_배는_움직이지_않는다():
    disp, rx, ry = ShipMotion(0.0, seed=3)(1.23)
    assert np.allclose(disp, 0.0) and rx == 0.0 and ry == 0.0


def test_같은_시드는_같은_파도_다른_시드는_다른_파도():
    a, b, c = ShipMotion(0.06, seed=7), ShipMotion(0.06, seed=7), ShipMotion(0.06, seed=8)
    assert np.allclose(a(2.5)[0], b(2.5)[0])
    assert not np.allclose(a(2.5)[0], c(2.5)[0])


def test_옆으로_댄_배는_롤이_y축_회전이다():
    """같은 시드에서 계류 방향만 바꾸면 상하 변위는 같고, 롤과 피치가 도는 축이 서로 바뀐다."""
    bow, along = ShipMotion(0.06, seed=5, berth="bow"), ShipMotion(0.06, seed=5, berth="alongside")
    (d1, rx1, ry1), (d2, rx2, ry2) = bow(3.0), along(3.0)
    assert np.isclose(d1[2], d2[2])
    assert np.isclose(rx1, ry2) and np.isclose(ry1, rx2)
    assert np.isclose(d1[0], d2[1]) and np.isclose(d1[1], d2[0])
