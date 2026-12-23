"""Track and height of the ArduPilot-in-the-loop mission -> docs/figures/sitl.png"""
import json; from pathlib import Path
import numpy as np, matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
R = Path(__file__).resolve().parents[1]; L = np.load(R / "results/sitl/mission.npz")["log"]; d = json.loads((R / "results/sitl/mission.json").read_text())["drop"]
L = L[np.argmax(L[:, 3] > 2):]; t = (L[:, 0] - L[0, 0]) / 60
plt.rcParams.update({"font.size": 10, "axes.spines.top": False, "axes.spines.right": False, "axes.grid": True, "grid.alpha": .25})
f, a = plt.subplots(1, 2, figsize=(10, 4.4)); a[0].plot(L[:, 2], L[:, 1], color="#2a78d6", lw=1); a[0].add_patch(plt.Rectangle((-100, 0), 200, 200, fill=False, ec="#6b7280", ls="--"))
a[0].plot(-145, 40, "x", color="#c2571a", ms=9, mew=2); a[0].text(-150, 60, "drop target", color="#c2571a", ha="center", fontsize=9); a[0].plot(0, 0, "s", color="#1f3a5f", ms=5); a[0].text(8, -22, "home", fontsize=9)
a[0].set(aspect="equal", xlabel="East (m)", ylabel="North (m)", title="ArduPilot ground track"); a[1].plot(t, L[:, 3], color="#2a78d6"); a[1].plot((d["t"] - L[0, 0]) / 60, d["height"], "o", color="#c2571a"); a[1].annotate("release", ((d["t"] - L[0, 0]) / 60, d["height"]), (0, -18), textcoords="offset points", ha="center", color="#c2571a")
a[1].axhline(105, color="#6b7280", ls="--", lw=1); a[1].text(0, 107, "height fence", fontsize=9, color="#6b7280"); a[1].set(xlabel="Time since launch (min)", ylabel="Height (m)", title="Height", ylim=(0, 118))
f.tight_layout(); f.savefig(R / "docs/figures/sitl.png", dpi=130)
