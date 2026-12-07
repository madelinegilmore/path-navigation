"""Draws a planner output file (out.planner) as a PNG image.

This is a quick offline alternative to the navigation web app. It shows the
map (obstacles in black), visited cells (grey), the path (red), and the start
(green) and goal (blue). Row j = 0 is drawn at the top, matching the map PNGs
in the data/ folder.

Usage:
    python scripts/plot_plan.py [-i out.planner] [-o plan.png]
"""
import argparse
import json

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


def parse_args():
    parser = argparse.ArgumentParser(description="Draw a planner file as an image.")
    parser.add_argument("-i", "--input", type=str, default="out.planner", help="Planner file to read.")
    parser.add_argument("-o", "--output", type=str, default="plan.png", help="Image file to write.")
    parser.add_argument("--threshold", type=int, default=-100,
                        help="Cells at or above this value are drawn as obstacles.")
    return parser.parse_args()


def load_plan(path):
    with open(path, "r") as f:
        plan = json.load(f)

    # The map string is: origin_x origin_y width height meters_per_cell, then cell odds row by row.
    values = plan["map"].split()
    width, height = int(float(values[2])), int(float(values[3]))
    odds = np.array(values[5:], dtype=int).reshape(height, width)
    return plan, odds


def draw(plan, odds, threshold, out_path):
    height, width = odds.shape
    # Image colors: white = free, black = obstacle, grey = visited.
    img = np.ones((height, width, 3))
    for i, j in plan["visited_cells"]:
        img[j, i] = 0.75
    img[odds >= threshold] = 0.0

    fig, ax = plt.subplots(figsize=(6, 6))
    ax.imshow(img, origin="upper", interpolation="nearest")

    path = np.array(plan["path"])
    if len(path) > 0:
        ax.plot(path[:, 0], path[:, 1], color="red", linewidth=2, label=f"path ({len(path)} cells)")
    ax.plot(*plan["start"], "o", color="green", markersize=8, label="start")
    ax.plot(*plan["goal"], "*", color="blue", markersize=12, label="goal")

    algo = plan.get("planning_algo") or "plan"
    ax.set_title(f"{algo}: {len(plan['visited_cells'])} cells visited")
    ax.set_xlabel("i (column)")
    ax.set_ylabel("j (row)")
    ax.legend(loc="upper right", fontsize=8)
    fig.tight_layout()
    fig.savefig(out_path, dpi=120)
    print(f"Saved image to: {out_path}")


if __name__ == "__main__":
    args = parse_args()
    plan, odds = load_plan(args.input)
    draw(plan, odds, args.threshold, args.output)
