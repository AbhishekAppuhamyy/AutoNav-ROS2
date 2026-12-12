#!/usr/bin/env python3
"""
Curriculum Double-DQN Training Pipeline for IE4060 Assignment 02.
Trains the 39-D -> 128 -> 128 -> 64 -> 5 Double-DQN policy in the 2D kinematic
Figure 1 Maze environment and saves trained weights (.npz) and training/evaluation CSV logs.
"""

import argparse
import csv
from pathlib import Path
import random
import time
import numpy as np

from maze_dqn.dqn_model import DQNAgent
from maze_dqn.maze_env import MazeEnvironment

DEFAULT_MODELS_DIR = Path(__file__).resolve().parents[1] / "models"
START_POS = (-0.75, -1.25)
TEST_GOALS = [
    ("Goal 1 (Corridor Junction)", (-0.25, -0.75)),
    ("Goal 2 (Central Passage)", (0.75, 0.75)),
    ("Goal 3 (Far Maze Destination)", (1.25, 1.25)),
]


def run_episode(env, agent, start, goal, yaw=0.0, batch_size=64, evaluate=False):
    state = env.reset(start_pos=start, goal_pos=goal, start_yaw=yaw)
    total_reward = 0.0
    losses = []
    done = False
    while not done:
        action = agent.select_action(state, evaluate=evaluate)
        next_state, reward, done, info = env.step(action)
        if not evaluate:
            agent.memory.push(state, action, reward, next_state, done)
            loss = agent.train_step(batch_size=batch_size)
            if loss > 0:
                losses.append(loss)
        state = next_state
        total_reward += reward
    return total_reward, info, (float(np.mean(losses)) if losses else 0.0)


def sample_task(env, max_cell_dist, rng):
    pairs = [
        (s, g)
        for s in env.cells
        for g in env.cells
        if 1 <= env.bfs[g][s] <= max_cell_dist
    ]
    start_cell, goal_cell = rng.choice(pairs)
    sx, sy = env.cell_centre(start_cell)
    start = (sx + rng.uniform(-0.08, 0.08), sy + rng.uniform(-0.08, 0.08))
    return start, env.cell_centre(goal_cell), rng.uniform(-np.pi, np.pi), env.bfs[goal_cell][start_cell]


def evaluate(env, agent, rng, n_random=50):
    test = []
    for _, goal in TEST_GOALS:
        _, info, _ = run_episode(env, agent, START_POS, goal, evaluate=True)
        test.append(int(info["success"]))
    max_level = max(max(d.values()) for d in env.bfs.values())
    succ = 0
    for _ in range(n_random):
        start, goal, yaw, _ = sample_task(env, max_level, rng)
        _, info, _ = run_episode(env, agent, start, goal, yaw=yaw, evaluate=True)
        succ += int(info["success"])
    return test, succ / n_random


def main():
    parser = argparse.ArgumentParser(description="Train Double-DQN agent in the 6x6 Figure 1 maze")
    parser.add_argument("--episodes", type=int, default=2000)
    parser.add_argument("--subgoal", action="store_true", help="Train in subgoal mode")
    parser.add_argument("--out-dir", type=str, default=str(DEFAULT_MODELS_DIR))
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--eval-every", type=int, default=100)
    args = parser.parse_args()

    print("=" * 68)
    print("       STARTING DOUBLE DEEP Q-LEARNING (DQN) TRAINING PIPELINE")
    print(f"       Mode: {'Hierarchical Subgoal' if args.subgoal else 'End-to-End Final Goal'} | Episodes: {args.episodes}")
    print("=" * 68)

    np.random.seed(args.seed)
    random.seed(args.seed)
    rng = random.Random(args.seed + 1)

    env = MazeEnvironment(subgoal_mode=args.subgoal)
    agent = DQNAgent(
        state_dim=39,
        action_dim=5,
        lr=0.0005,
        gamma=0.98,
        epsilon=1.0,
        epsilon_decay=0.997,
        epsilon_min=0.05,
    )

    tag = "dqn_subgoal" if args.subgoal else "dqn"
    save_dir = Path(args.out_dir)
    save_dir.mkdir(parents=True, exist_ok=True)
    log_csv = save_dir / f"{tag}_training_log.csv"
    eval_csv = save_dir / f"{tag}_eval_log.csv"
    weights_path = save_dir / f"{tag}_weights.npz"

    max_level = max(max(d.values()) for d in env.bfs.values())
    level = 1
    level_hist = []
    best_score = (-1, -1.0)

    with open(log_csv, "w", newline="") as f, open(eval_csv, "w", newline="") as fe:
        writer = csv.writer(f)
        writer.writerow(["Episode", "Level", "Reward", "Steps", "Success", "Collision", "Epsilon", "Loss"])
        ewriter = csv.writer(fe)
        ewriter.writerow(["Episode", "Level", "TestGoalA", "TestGoalB", "TestGoalC", "RandomFullMazeSuccess"])

        start_time = time.time()
        for ep in range(1, args.episodes + 1):
            start, goal, yaw, _ = sample_task(env, level, rng)
            total_reward, info, mean_loss = run_episode(env, agent, start, goal, yaw=yaw)
            agent.decay_epsilon()

            level_hist.append(int(info["success"]))
            writer.writerow([
                ep, level, f"{total_reward:.2f}", info["steps"],
                int(info["success"]), int(info["collision"]),
                f"{agent.epsilon:.3f}", f"{mean_loss:.4f}",
            ])

            if len(level_hist) >= 80 and np.mean(level_hist[-80:]) >= 0.70 and level < max_level:
                level += 1
                level_hist = []

            if ep % args.eval_every == 0 or ep == args.episodes:
                test, rand_succ = evaluate(env, agent, rng)
                ewriter.writerow([ep, level] + test + [f"{rand_succ:.2f}"])
                fe.flush()
                f.flush()
                score = (sum(test), rand_succ)
                if score >= best_score:
                    best_score = score
                    agent.save(str(weights_path))
                print(
                    f"Episode {ep:4d}/{args.episodes} | Level {level:2d} | "
                    f"Eps {agent.epsilon:.3f} | Test Goals {test} | "
                    f"Random Maze {rand_succ * 100:5.1f}% | {time.time() - start_time:5.1f}s",
                    flush=True,
                )

    print("-" * 68)
    print(f"Best weights (Test Goals {best_score[0]}/3, Random {best_score[1] * 100:.1f}%) saved to: {weights_path}")
    print("=" * 68)


if __name__ == "__main__":
    main()
