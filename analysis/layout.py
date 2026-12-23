"""Dimensioned top and side views from aircraft.yaml -> docs/figures/layout.png"""
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from model import *


def main():
    c = load(); g = c["geometry"]; w, h, v, f, bm = (g[k] for k in ("wing", "htail", "vtail", "fuselage", "boom"))
    S = json.loads((ROOT / "results/summary.json").read_text())["balance"]; mm = 1000
    fig, ax = plt.subplots(2, 1, figsize=(10, 9.2), height_ratios=[2.1, 1]); ln = dict(ec="#1f3a5f", lw=1.3); R = plt.Rectangle
    a = ax[0]
    a.add_patch(R((-w["span"]/2*mm, w["x_le"]*mm), w["span"]*mm, w["chord"]*mm, fc="#cde2fb", **ln))
    for s in (-1, 1):
        y0, y1 = s*w["flat_span"]/2*mm, s*w["span"]/2*mm; hx = (w["x_le"] + w["chord"]*(1-w["aileron_chord_frac"]))*mm
        a.plot([y0, y0], [w["x_le"]*mm, (w["x_le"]+w["chord"])*mm], "--", color="#1f3a5f", lw=.9); a.plot([y0, y1], [hx, hx], color="#1f3a5f", lw=.9)
    a.plot([-w["span"]/2*mm, w["span"]/2*mm], [(w["x_le"]+.3*w["chord"])*mm]*2, color="#c2571a", lw=1.5, ls=":")
    fw = f["width"]*mm; a.add_patch(R((-fw/2, 0), fw, f["length"]*mm, fc="#e8edf3", alpha=.85, **ln)); a.plot([0, 0], [f["length"]*mm, bm["x_end"]*mm], color="#1f3a5f", lw=4)
    a.add_patch(R((-h["span"]/2*mm, h["x_le"]*mm), h["span"]*mm, h["chord"]*mm, fc="#cde2fb", **ln))
    def dim(p, q, t, off=(0, 0), **k): a.annotate("", p, q, arrowprops=dict(arrowstyle="<->", color="#6b7280", lw=.9)); a.text((p[0]+q[0])/2+off[0], (p[1]+q[1])/2+off[1], t, ha="center", va="center", fontsize=9, backgroundcolor="white")
    dim((-w["span"]/2*mm, 120), (w["span"]/2*mm, 120), f"span {w['span']*mm:.0f} mm"); dim((w["span"]/2*mm+45, w["x_le"]*mm), (w["span"]/2*mm+45, (w["x_le"]+w["chord"])*mm), f"{w['chord']*mm:.0f}", (45, 0))
    dim((-h["span"]/2*mm, 1235), (h["span"]/2*mm, 1235), f"{h['span']*mm:.0f} mm"); xe = (v["x_le"] + v["chord"])*mm; dim((-1060, 0), (-1060, xe), f"length {xe:.0f} mm", (125, 260))
    a.text(700, 385, "aileron", fontsize=9); a.text(-650, 385, "aileron", fontsize=9); a.text(560, 255, "carbon spar", fontsize=9, color="#c2571a"); a.text(330, 440, f"outer panels: {w['dihedral_deg']:.0f} deg dihedral", fontsize=9)
    a.plot(0, S["x_cg"]*mm, "o", color="#c2571a"); a.set_title("Top view (nose at top)"); a.set(xlim=(-1180, 1180), ylim=(1300, -60), aspect="equal"); a.axis("off")
    b = ax[1]; z0 = w["z"]*mm; H = f["height"]*mm; L = f["length"]*mm
    b.add_patch(plt.Polygon([(0, -18), (.12*L, -.465*H), (.65*L, -.5*H), (L, -8), (L, 12), (.65*L, .45*H), (.2*L, .45*H), (0, 18)], fc="#e8edf3", **ln)); b.plot([L*.9, bm["x_end"]*mm], [2, 2], color="#1f3a5f", lw=4)
    b.add_patch(R((w["x_le"]*mm, z0-6), w["chord"]*mm, 18, fc="#cde2fb", **ln)); b.add_patch(R((v["x_le"]*mm, 4), v["chord"]*mm, v["height"]*mm, fc="#cde2fb", **ln))
    b.plot([-48, -48], [-140, 140], color="#6b7280", lw=1.2, ls=":"); b.text(-40, 128, "folding prop", fontsize=9)
    for n, x, y, d in (("motor", -.02, 0, -100), ("battery", S["x_batt"], -18, -100), ("payload + CG", S["x_cg"], -30, -140), ("camera", .347, -30, -100)):
        b.plot(x*mm, y, "s", color="#c2571a", ms=6); b.annotate(n, (x*mm, y), (x*mm + {"motor": 35, "battery": -20, "camera": 100, "payload + CG": 30}.get(n, 0), d), ha="center", fontsize=9, arrowprops=dict(arrowstyle="-", color="#6b7280", lw=.8))
    b.set_title("Side view"); b.set(xlim=(-80, 1260), ylim=(-165, 290), aspect="equal"); b.axis("off")
    fig.tight_layout(); fig.savefig(ROOT / "docs/figures/layout.png", dpi=130)


if __name__ == "__main__": main()
