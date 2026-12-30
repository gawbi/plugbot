"""흔들림 갑판이 실제로 움직였는지 관절 기록으로 다시 보기.

앞 카메라는 갑판과 같이 움직여서 deck_motion.py로는 흔들림 실행 40회 중 21회를 가리지 못했다.
꽂은 뒤에는 플러그가 소켓에 물려 있으므로, 갑판이 움직이면 팔 관절(state.npy, 30 Hz)이 같은 주기(기본 설정 2.5 s)로
끌려 움직인다. 실행 끝의 몇 초(꽂힌 채로 버티는 구간)에서 관절마다 그 주기가 잡히는지 본다.
정지 실행도 같이 재서 잡음의 기준으로 삼는다. 관절 값의 단위는 기록 그대로이고 길이로 바꾸지 않는다.

실행(data/rollouts가 있는 노트북에서): ~/lerobot_env/bin/python tools/research/deck_motion_joints.py
결과: outputs/research/deck_motion_joints.json
자체 점검(기록 없이): python3 tools/research/deck_motion_joints.py --selftest
"""

import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
FPS = 30.0
TAIL_S = 8.0  # 실행 끝에서 이만큼만 본다
DECK_PERIOD = (2.2, 2.8)  # 갑판 기본 주기 2.5 s 둘레


def period_s(x):
    """자기상관의 첫 봉우리로 본 주기(s). 뚜렷하지 않으면 None. deck_motion.py와 같은 방법"""
    x = x - np.polyval(np.polyfit(np.arange(len(x)), x, 1), np.arange(len(x)))  # 천천히 흐르는 값은 뺀다
    if len(x) < 90 or x.std() < 1e-9:
        return None
    ac = np.correlate(x, x, "full")[len(x) - 1:]
    lo, hi = int(1.2 * FPS), min(len(ac) - 1, int(4.5 * FPS))
    k = lo + int(np.argmax(ac[lo:hi]))
    return round(k / FPS, 2) if ac[k] > 0.2 * ac[0] else None


def tail_motion(state):
    """state: [t, 관절]. 끝 TAIL_S초에서 관절별 (왕복 폭, 주기)와 갑판 주기가 잡힌 관절 수"""
    tail = np.asarray(state, float)[-int(TAIL_S * FPS):]
    p2p = [round(float(np.percentile(c, 97) - np.percentile(c, 3)), 2) for c in tail.T]
    per = [period_s(c) for c in tail.T]
    hit = sum(1 for p in per if p and DECK_PERIOD[0] <= p <= DECK_PERIOD[1])
    return p2p, per, hit


def selftest():
    rng = np.random.default_rng(0)
    t = np.arange(int(26 * FPS)) / FPS
    noise = lambda: rng.normal(0, 0.2, (len(t), 6))
    moving = noise() + 2.0 * np.sin(2 * np.pi * t / 2.5)[:, None] * [1, 1, 0, 0, 0, 0]
    drift = noise() + np.linspace(0, 5, len(t))[:, None]
    assert tail_motion(moving)[2] == 2, tail_motion(moving)
    assert tail_motion(noise())[2] == 0 and tail_motion(drift)[2] == 0
    print("자체 점검 통과: 2.5 s 흔들림은 잡고, 잡음과 느린 흐름은 잡지 않는다")


if __name__ == "__main__":
    if "--selftest" in sys.argv:
        selftest()
        sys.exit(0)
    audit = json.loads((ROOT / "outputs/research/rollout_audit.json").read_text())["runs"]
    rows = []
    for r in audit:
        f = ROOT / "data/rollouts" / r["run"] / "state.npy"
        if r["ok"] is None or r["model"] not in ("act_real_v4", "act_twin_v4") or not f.exists():
            continue
        p2p, per, hit = tail_motion(np.load(f))
        rows.append({"run": r["run"], "model": r["model"], "ckpt": r["ckpt"], "cond": r["cond"], "ok": r["ok"],
                     "joints_with_deck_period": hit, "period_s": per, "p2p": p2p})
    if not rows:
        sys.exit("data/rollouts/*/state.npy가 없다. 실행 기록이 있는 노트북에서 돌린다")
    summary = {}
    for cond in ("static", "moving"):
        xs = [x for x in rows if x["cond"] == cond]
        summary[cond] = {"runs": len(xs), "runs_with_deck_period": sum(1 for x in xs if x["joints_with_deck_period"])}
    out = {"note": f"실행 끝 {TAIL_S:.0f}초의 관절 값에서 주기 {DECK_PERIOD[0]}~{DECK_PERIOD[1]} s가 잡힌 관절 수. "
                   "꽂힌 채로 버티는 구간이라 갑판이 움직이면 관절이 같이 움직인다. 정지 실행은 잡음 기준",
           "summary": summary, "runs": rows}
    (ROOT / "outputs/research/deck_motion_joints.json").write_text(json.dumps(out, ensure_ascii=False, indent=1))
    print(json.dumps(summary, ensure_ascii=False, indent=1))
