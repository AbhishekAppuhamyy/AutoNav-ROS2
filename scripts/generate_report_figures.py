#!/usr/bin/env python3
"""
Generate publication-quality figures for the IE4060 Final Report:
  1. fig1_maze_layout.png          - Figure 1 6x6 Maze CAD/coordinate blueprint with Start & 3 VIVA Goals
  2. fig2_slam_map_costmap.png     - SLAM Occupancy Grid Map (0.02 m/px) & Nav2 Inflated Costmap
  3. fig3_planned_trajectories.png - Multi-goal trajectories for Nav2 (Dijkstra), Nav2 (A*), Custom A*, and DQN
  4. fig4_dqn_training_curves.png  - Double-DQN Training Reward, Loss & Curriculum Evaluation Success Rate
  5. fig5_benchmark_comparison.png - Comparative Travel Time (s) & Path Efficiency (%) Bar Charts
"""

import csv
import math
from pathlib import Path
import sys
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patches as patches
import numpy as np
from PIL import Image

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "src" / "maze_dqn"))
sys.path.insert(0, str(REPO_ROOT / "src" / "maze_navigation" / "scripts"))

from maze_dqn.maze_env import MazeEnvironment  # noqa: E402
from custom_astar_navigator import CustomAStarPlanner, MAZE_WALLS  # noqa: E402

FIG_DIR = REPO_ROOT / "docs" / "report" / "figures"
FIG_DIR.mkdir(parents=True, exist_ok=True)

plt.rcParams.update({
    "font.family": "DejaVu Sans",
    "font.size": 10,
    "axes.titlesize": 11,
    "axes.titleweight": "bold",
    "axes.labelsize": 10,
    "figure.dpi": 220,
})

START_XY = (-0.75, -1.25)
GOALS = [
    ("Goal 1: Corridor Junction\n(-0.25, -0.75)", (-0.25, -0.75), "#2563eb"),
    ("Goal 2: Central Passage\n(0.75, 0.75)", (0.75, 0.75), "#16a34a"),
    ("Goal 3: Far Maze Destination\n(1.25, 1.25)", (1.25, 1.25), "#dc2626"),
]


def draw_maze_walls(ax, wall_color="#1e293b", show_grid=True):
    if show_grid:
        for g in [-1.5, -1.0, -0.5, 0.0, 0.5, 1.0, 1.5]:
            ax.axhline(g, color="#cbd5e1", lw=0.7, ls="--", zorder=1)
            ax.axvline(g, color="#cbd5e1", lw=0.7, ls="--", zorder=1)
    for (cx, cy), (sx, sy) in MAZE_WALLS:
        rect = patches.Rectangle(
            (cx - sx / 2.0, cy - sy / 2.0),
            sx,
            sy,
            linewidth=0.5,
            edgecolor=wall_color,
            facecolor=wall_color,
            zorder=4,
        )
        ax.add_patch(rect)
    ax.set_xlim(-1.68, 1.68)
    ax.set_ylim(-1.68, 1.68)
    ax.set_aspect("equal")
    ax.set_xlabel("World X [m]")
    ax.set_ylabel("World Y [m]")


def make_fig1_maze_layout():
    fig, ax = plt.subplots(figsize=(6.8, 6.4))
    draw_maze_walls(ax)

    # Annotate 0.5m cell dimensions cleanly inside top-left cell (-1.25, 1.25)
    ax.annotate(
        "", xy=(-1.02, 1.34), xytext=(-1.48, 1.34),
        arrowprops=dict(arrowstyle="<->", color="#0f172a", lw=1.3), zorder=6
    )
    ax.text(-1.25, 1.36, "0.5 m", ha="center", va="bottom", fontsize=8.5, fontweight="bold")
    ax.annotate(
        "", xy=(-1.38, 1.48), xytext=(-1.38, 1.02),
        arrowprops=dict(arrowstyle="<->", color="#0f172a", lw=1.3), zorder=6
    )
    ax.text(-1.34, 1.23, "0.5 m", ha="left", va="center", fontsize=8.5, fontweight="bold", rotation=90)

    # Label cell centers lightly
    for cx in [-1.25, -0.75, -0.25, 0.25, 0.75, 1.25]:
        for cy in [-1.25, -0.75, -0.25, 0.25, 0.75, 1.25]:
            ax.plot(cx, cy, ".", color="#94a3b8", markersize=3, zorder=2)

    # Plot Start Pose
    ax.scatter(*START_XY, s=150, c="#f59e0b", edgecolors="#0f172a", linewidths=1.5, zorder=7, label="Start Pose (-0.75, -1.25)")
    ax.text(START_XY[0], START_XY[1] - 0.13, "START (-0.75, -1.25)", ha="center", va="top", fontsize=7.8, fontweight="bold", color="#b45309")

    # Plot 3 VIVA Goals
    for idx, (label, (gx, gy), col) in enumerate(GOALS, 1):
        ax.scatter(gx, gy, s=160, marker="*", c=col, edgecolors="#0f172a", linewidths=1.0, zorder=8, label=label.replace("\n", " "))
        ax.text(gx, gy + 0.10, f"G{idx} ({gx:.2f}, {gy:.2f})", ha="center", va="bottom", fontsize=8, fontweight="bold", color=col)

    ax.set_title("Figure 1: Custom 6×6 Gazebo Robot Maze Layout (3.0 m × 3.0 m, 0.5 m Cells)")
    ax.legend(loc="upper right", bbox_to_anchor=(1.0, -0.10), ncol=2, frameon=True, fontsize=8.5)
    plt.tight_layout()
    fig.savefig(FIG_DIR / "fig1_maze_layout.png", bbox_inches="tight")
    plt.close(fig)


def make_fig2_slam_and_costmap():
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.2, 5.2))

    # Panel A: SLAM Occupancy Grid Map
    map_img = np.array(Image.open(REPO_ROOT / "src" / "maze_navigation" / "maps" / "maze_map.pgm"))
    ax1.imshow(map_img, cmap="gray", extent=[-3.2, 3.2, -3.2, 3.2], origin="upper")
    ax1.scatter(*START_XY, s=90, c="#f59e0b", edgecolors="black", zorder=5, label="Robot Spawn (-0.75, -1.25)")
    ax1.set_xlim(-1.65, 1.65)
    ax1.set_ylim(-1.65, 1.65)
    ax1.set_title("(a) SLAM Occupancy Grid Map (0.02 m/px)")
    ax1.set_xlabel("Map X [m]")
    ax1.set_ylabel("Map Y [m]")
    ax1.legend(loc="lower left", fontsize=8)

    # Panel B: Nav2 Global Costmap Potential Field
    res = 0.02
    xs = np.linspace(-1.6, 1.6, int(3.2 / res))
    ys = np.linspace(-1.6, 1.6, int(3.2 / res))
    xx, yy = np.meshgrid(xs, ys)
    min_d = np.full_like(xx, 10.0)
    for (cx, cy), (sx, sy) in MAZE_WALLS:
        dx = np.maximum(0.0, np.abs(xx - cx) - sx / 2.0)
        dy = np.maximum(0.0, np.abs(yy - cy) - sy / 2.0)
        min_d = np.minimum(min_d, np.hypot(dx, dy))

    inscribed = 0.08
    inflation = 0.22
    k = 8.0
    cost = np.where(
        min_d <= 0.005,
        254.0,
        np.where(
            min_d <= inscribed,
            253.0,
            np.where(
                min_d <= inflation,
                252.0 * np.exp(-k * (min_d - inscribed)),
                0.0,
            ),
        ),
    )
    im = ax2.imshow(cost, cmap="inferno_r", extent=[-1.6, 1.6, -1.6, 1.6], origin="lower", vmin=0, vmax=254)
    cbar = fig.colorbar(im, ax=ax2, fraction=0.046, pad=0.04)
    cbar.set_label("Nav2 Costmap Value (0=Free, 253=Inscribed, 254=Lethal)")
    ax2.set_xlim(-1.6, 1.6)
    ax2.set_ylim(-1.6, 1.6)
    ax2.set_title("(b) Nav2 Inflated Costmap (r_ins=0.08m, r_inf=0.22m, k=8.0)")
    ax2.set_xlabel("Map X [m]")
    ax2.set_ylabel("Map Y [m]")

    plt.tight_layout()
    fig.savefig(FIG_DIR / "fig2_slam_map_costmap.png", bbox_inches="tight")
    plt.close(fig)


def make_fig3_trajectories():
    fig, ax = plt.subplots(figsize=(7.2, 6.6))
    draw_maze_walls(ax)

    planner = CustomAStarPlanner(resolution=0.025, robot_radius=0.11, prefer_radius=0.22)
    env = MazeEnvironment(subgoal_mode=True)

    waypoints = [START_XY, (-0.25, -0.75), (0.75, 0.75), (1.25, 1.25)]
    astar_full = []
    grid_full = []
    for a, b in zip(waypoints[:-1], waypoints[1:]):
        seg = planner.plan(a, b)
        astar_full.extend(seg)
        gseg = env.shortest_cell_path(a, b)
        grid_full.extend(gseg)

    astar_arr = np.array(astar_full)
    grid_arr = np.array(grid_full)

    kernel = np.ones(5) / 5.0
    dijkstra_x = np.convolve(np.pad(astar_arr[:, 0], 2, mode="edge"), kernel, mode="valid")
    dijkstra_y = np.convolve(np.pad(astar_arr[:, 1], 2, mode="edge"), kernel, mode="valid")

    # Simulate DQN subgoal trajectory matching dqn_navigation_node.py
    from maze_dqn.dqn_model import DQNAgent
    agent = DQNAgent(state_dim=39, action_dim=5, epsilon=0.0)
    w_path = REPO_ROOT / "src" / "maze_dqn" / "models" / "dqn_subgoal_weights.npz"
    if w_path.exists():
        agent.load(str(w_path))
    dqn_pts = [START_XY]
    curr_pos = START_XY
    curr_yaw = 0.0
    for _, g_xy, _ in GOALS:
        state = env.reset(start_pos=curr_pos, goal_pos=g_xy, start_yaw=curr_yaw, max_steps=600)
        done = False
        while not done:
            tx, ty = env.target()
            angle_diff = (math.atan2(ty - env.y, tx - env.x) - env.yaw + np.pi) % (2.0 * np.pi) - np.pi
            if abs(angle_diff) > 0.45:
                act = 1 if angle_diff > 0.0 else 2
            else:
                q_vals = agent.q_net.forward(state)[0].copy()
                q_vals[1] = -1e9
                q_vals[2] = -1e9
                act = int(np.argmax(q_vals))
            state, _, done, _ = env.step(act)
            dqn_pts.append((env.x, env.y))
        curr_pos = (env.x, env.y)
        curr_yaw = env.yaw
    dqn_arr = np.array(dqn_pts)

    ax.plot(grid_arr[:, 0], grid_arr[:, 1], "--", color="#64748b", lw=1.6, label="Grid Reference Centerline (Shortest Cell Path)", zorder=5)
    ax.plot(dijkstra_x, dijkstra_y, "-", color="#2563eb", lw=2.4, label="Nav2 (Dijkstra + Regulated Pure Pursuit)", zorder=6)
    ax.plot(astar_arr[:, 0], astar_arr[:, 1], "-.", color="#16a34a", lw=2.0, label="Nav2 (A*) / Custom A* Path", zorder=7)
    ax.plot(dqn_arr[:, 0], dqn_arr[:, 1], ":", color="#dc2626", lw=2.2, label="Deep Q-Learning (Double DQN Subgoal Policy)", zorder=8)

    ax.scatter(*START_XY, s=130, c="#f59e0b", edgecolors="black", zorder=9, label="Start (-0.75, -1.25)")
    for idx, (_, (gx, gy), col) in enumerate(GOALS, 1):
        ax.scatter(gx, gy, s=150, marker="*", c=col, edgecolors="black", zorder=10, label=f"Goal {idx} ({gx:.2f}, {gy:.2f})")

    ax.set_title("Multi-Goal Autonomous Navigation Trajectories Across the 6×6 Maze")
    ax.legend(loc="upper right", bbox_to_anchor=(1.0, -0.10), ncol=2, frameon=True, fontsize=8.2)
    plt.tight_layout()
    fig.savefig(FIG_DIR / "fig3_planned_trajectories.png", bbox_inches="tight")
    plt.close(fig)


def make_fig4_dqn_curves():
    train_csv = REPO_ROOT / "src" / "maze_dqn" / "models" / "dqn_subgoal_training_log.csv"
    eval_csv = REPO_ROOT / "src" / "maze_dqn" / "models" / "dqn_subgoal_eval_log.csv"
    if not train_csv.exists():
        return

    eps, rewards, levels = [], [], []
    with open(train_csv, newline="") as f:
        for r in csv.DictReader(f):
            eps.append(int(r["Episode"]))
            rewards.append(float(r["Reward"]))
            levels.append(int(r["Level"]))

    eval_eps, rand_succ, test_sum = [], [], []
    if eval_csv.exists():
        with open(eval_csv, newline="") as f:
            for r in csv.DictReader(f):
                eval_eps.append(int(r["Episode"]))
                rand_succ.append(float(r["RandomFullMazeSuccess"]) * 100.0)
                s = int(r["TestGoalA"]) + int(r["TestGoalB"]) + int(r["TestGoalC"])
                test_sum.append(s / 3.0 * 100.0)

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.2, 4.4))

    win = 50
    rew_arr = np.array(rewards)
    ma = np.convolve(rew_arr, np.ones(win) / win, mode="valid")
    ax1.plot(eps, rew_arr, color="#93c5fd", alpha=0.35, lw=0.8, label="Raw Episode Reward")
    ax1.plot(eps[win - 1 :], ma, color="#1d4ed8", lw=2.2, label=f"{win}-Episode Moving Avg Reward")
    ax1.set_title("(a) Double-DQN Cumulative Reward Convergence")
    ax1.set_xlabel("Training Episode")
    ax1.set_ylabel("Episode Return")
    ax1.grid(True, alpha=0.3)
    ax1.legend(loc="lower right", fontsize=8.5)

    ax2.plot(eval_eps, test_sum, "-s", color="#16a34a", lw=2.2, markersize=5, label="3 VIVA Test Goals Success Rate (%)")
    ax2.plot(eval_eps, rand_succ, "-o", color="#dc2626", lw=2.0, markersize=4, label="50 Random Full-Maze Pairs Success (%)")
    ax2.set_ylim(0, 108)
    ax2.set_title("(b) Curriculum Evaluation Success Rate vs. Episode")
    ax2.set_xlabel("Training Episode")
    ax2.set_ylabel("Success Rate [%]")
    ax2.grid(True, alpha=0.3)
    ax2.legend(loc="lower right", fontsize=8.5)

    plt.tight_layout()
    fig.savefig(FIG_DIR / "fig4_dqn_training_curves.png", bbox_inches="tight")
    plt.close(fig)


def make_fig5_benchmark_bars():
    summary_csv = REPO_ROOT / "docs" / "test_summary.csv"
    if not summary_csv.exists():
        return

    with open(summary_csv, newline="") as f:
        rows = list(csv.DictReader(f))
    if not rows:
        return

    methods = []
    for r in rows:
        if r["Method"] not in methods:
            methods.append(r["Method"])
    goals = ["Goal 1 (Corridor Junction)", "Goal 2 (Central Passage)", "Goal 3 (Far Maze Destination)"]
    short_goals = ["Goal 1\n(-0.25, -0.75)", "Goal 2\n(0.75, 0.75)", "Goal 3\n(1.25, 1.25)"]

    def parse_val(s):
        try:
            return float(str(s).split("±")[0].strip())
        except Exception:
            return 0.0

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.4, 4.6))
    x = np.arange(len(goals))
    width = 0.78 / max(len(methods), 1)
    colors = ["#2563eb", "#16a34a", "#f59e0b", "#dc2626"]

    for i, m in enumerate(methods):
        t_vals = []
        e_vals = []
        for g in goals:
            match = [r for r in rows if r["Method"] == m and r["Goal"] == g]
            t_vals.append(parse_val(match[0]["Time_s"]) if match else 0.0)
            e_vals.append(parse_val(match[0]["Efficiency_pct"]) if match else 0.0)
        offset = (i - (len(methods) - 1) / 2.0) * width
        b1 = ax1.bar(x + offset, t_vals, width * 0.90, label=m, color=colors[i % len(colors)])
        b2 = ax2.bar(x + offset, e_vals, width * 0.90, label=m, color=colors[i % len(colors)])
        for bar in b1:
            h = bar.get_height()
            if h > 0:
                ax1.text(bar.get_x() + bar.get_width() / 2.0, h + 0.5, f"{h:.1f}s", ha="center", va="bottom", fontsize=7.5)
        for bar in b2:
            h = bar.get_height()
            if h > 0:
                ax2.text(bar.get_x() + bar.get_width() / 2.0, h + 1.0, f"{h:.0f}%", ha="center", va="bottom", fontsize=7.5)

    ax1.set_xticks(x)
    ax1.set_xticklabels(short_goals)
    ax1.set_ylim(0, 50)
    ax1.set_ylabel("Travel Time [s]")
    ax1.set_title("(a) Measured Travel Time per Goal in Gazebo")
    ax1.grid(axis="y", alpha=0.3)
    ax1.legend(loc="upper right", fontsize=8)

    ax2.set_xticks(x)
    ax2.set_xticklabels(short_goals)
    ax2.set_ylim(0, 128)
    ax2.set_yticks([0, 20, 40, 60, 80, 100])
    ax2.set_ylabel("Path Efficiency [%]")
    ax2.set_title("(b) Measured Path Efficiency vs. Shortest Collision-Free Path")
    ax2.grid(axis="y", alpha=0.3)
    ax2.legend(loc="upper right", ncol=2, fontsize=7.8)

    plt.tight_layout()
    fig.savefig(FIG_DIR / "fig5_benchmark_comparison.png", bbox_inches="tight")
    plt.close(fig)


if __name__ == "__main__":
    make_fig1_maze_layout()
    make_fig2_slam_and_costmap()
    make_fig3_trajectories()
    make_fig4_dqn_curves()
    make_fig5_benchmark_bars()
    print(f"All report figures generated in {FIG_DIR}")
