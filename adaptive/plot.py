"""Show both outcomes at the same XY coordinates from the paired CSV."""

import argparse
import csv
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.lines import Line2D


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path)
    parser.add_argument("figure", type=Path)
    args = parser.parse_args()
    with args.csv.open(encoding="utf-8", newline="") as source:
        edge = [r for r in csv.DictReader(source) if r["region"] == "edge"]

    fig, axes = plt.subplots(1, 2, figsize=(10, 4.5), sharex=True, sharey=True)
    for ax, policy, title in zip(axes, ["vertical", "adaptive"], ["Vertical only", "Adaptive pitch"]):
        rows = [r for r in edge if r["policy"] == policy]
        wins = sum(int(r["success"]) for r in rows)
        ax.set_title(f"{title}     {wins}/{len(rows)}", loc="left", weight="bold", pad=12)
        ax.grid(True, color="#e4e9ee", linewidth=.75)
        ax.set_axisbelow(True)
        ax.spines[["top", "right"]].set_visible(False)
        ax.set_xlabel("Target x (mm)")
        for row in rows:
            success = row["success"] == "1"
            changed = bool(row["pregrasp_deg"] or row["approach_deg"] or row["lift_deg"])
            color = ("#07756a" if changed else "#35578d") if success else "#c64a24"
            ax.scatter(1000*float(row["x"]), 1000*float(row["y"]), color=color,
                       marker="o" if success else "x", s=29, linewidths=1.4)
    axes[0].set_ylabel("Target y (mm)")
    labels = [("o", "#35578d", "Vertical success"), ("x", "#c64a24", "Failed"),
              ("o", "#07756a", "Success with pitch adjustment")]
    handles = [Line2D([], [], color=c, marker=m, linestyle="", label=t) for m, c, t in labels]
    fig.legend(handles=handles, loc="lower center", ncol=3, frameon=False)
    fig.tight_layout(rect=(0, .09, 1, 1), w_pad=2.5)
    fig.savefig(args.figure, dpi=145)


if __name__ == "__main__":
    main()
