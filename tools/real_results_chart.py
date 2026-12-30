"""실물 결과 그림: outputs/real_results.json을 읽어 outputs/real_results_chart.png를 다시 그린다.

실행: python3 tools/real_results_chart.py
숫자는 json에서만 읽는다. 표를 고치면 이 스크립트를 다시 돌려 그림을 맞춘다.
"""

import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[1]
D = json.loads((ROOT / "outputs/real_results.json").read_text())
R = {(r["pipeline"], r["socket"]): r for r in D["results"]}

plt.rcParams["font.family"] = ["Noto Sans CJK KR", "Apple SD Gothic Neo", "Malgun Gothic"]
plt.rcParams["axes.unicode_minus"] = False
DARK, PURPLE, GRAY = "#26262e", "#6a3fd9", "#6b6b6b"
PIPES = [("real_to_real", DARK, "Real-to-Real  사람 원격조종 시범"),
         ("sim_to_real", PURPLE, "Sim-to-Real  Isaac 트윈 화면만(실물 사진 0장)")]
SOCKETS = [("static", "정지 소켓"), ("moving", "흔들림 소켓")]

fig, ax = plt.subplots(figsize=(12.8, 7.2), dpi=150)
fig.subplots_adjust(left=0.08, right=0.97, top=0.84, bottom=0.2)
for gi, (sock, _) in enumerate(SOCKETS):
    for pi, (pipe, color, label) in enumerate(PIPES):
        r = R[(pipe, sock)]
        x, pct = gi + (pi - 0.5) * 0.4, 100 * r["ok"] / r["n"]
        lo, hi = r["wilson95_pct"]
        ax.bar(x, pct, width=0.36, color=color, label=label if gi == 0 else None)
        ax.errorbar(x, pct, yerr=[[pct - lo], [hi - pct]], color="#8a8a8a", lw=1.4, capsize=7)
        ax.text(x, 103, f"{r['ok']}/{r['n']}", ha="center", va="bottom", fontsize=21, fontweight="bold", color=color)
        ax.text(x, 9, f"95% 구간\n{lo:.0f}~{hi:.0f}%", ha="center", va="bottom", fontsize=10, color="white", linespacing=1.0)
ax.set_xticks(range(len(SOCKETS)), [s for _, s in SOCKETS], fontsize=15)
ax.set_ylim(0, 118)
ax.set_yticks(range(0, 101, 20))
ax.set_ylabel("혼자 꽂은 비율(%)", fontsize=12)
ax.yaxis.grid(True, color="#e6e6e6", lw=0.8)
ax.set_axisbelow(True)
ax.spines[["top", "right"]].set_visible(False)
ax.tick_params(axis="x", length=0, pad=8)
ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.11), ncol=2, frameon=False, fontsize=12.5, handlelength=2.2)

tot = {p: [sum(R[(p, s)][k] for s, _ in SOCKETS) for k in ("ok", "n")] for p, _, _ in PIPES}
runs = D.get("real_to_real_runs", {})
extra = f"({runs['executed']}번 실행, 판정 {runs['judged']}번)" if runs else ""
fig.text(0.07, 0.945, "실물 SO-101 혼자 꽂기: 학습 방식 두 가지, 소켓 두 가지", fontsize=19, fontweight="bold")
fig.text(0.07, 0.9, "사람 판정, 2026-11-09~10 배 위. 막대 위 숫자 = 성공/판정한 시도, 가는 선 = 95% 신뢰구간", fontsize=11.5, color=GRAY)
fig.text(0.07, 0.03, f"모델: Real-to-Real act_real_v4 8만 스텝{extra}, Sim-to-Real act_twin_v4 1천 스텝. "
         f"합계 Real-to-Real {tot['real_to_real'][0]}/{tot['real_to_real'][1]}, Sim-to-Real {tot['sim_to_real'][0]}/{tot['sim_to_real'][1]}",
         fontsize=10, color=GRAY)
fig.savefig(ROOT / "outputs/real_results_chart.png")
print("saved", ROOT / "outputs/real_results_chart.png")
