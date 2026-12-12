#!/usr/bin/env python3
"""
Double Deep Q-Network (Double DQN) Architecture for TurtleBot3 Burger Navigation.
Implements:
  - 4-layer MLP (39 -> 128 -> 128 -> 64 -> 5) with He initialization and ReLU activations
  - Experience Replay Buffer (capacity 100,000 transitions)
  - Double Q-learning target evaluation with Huber (smooth-L1) loss and Adam optimizer
"""

from collections import deque
import random
import numpy as np


class NumpyMLP:
    """Pure NumPy Multi-Layer Perceptron for portable, zero-overhead ROS 2 inference & training."""

    def __init__(self, state_dim=39, action_dim=5):
        self.state_dim = state_dim
        self.action_dim = action_dim
        self.W1 = np.random.randn(state_dim, 128) * np.sqrt(2.0 / state_dim)
        self.b1 = np.zeros(128)
        self.W2 = np.random.randn(128, 128) * np.sqrt(2.0 / 128)
        self.b2 = np.zeros(128)
        self.W3 = np.random.randn(128, 64) * np.sqrt(2.0 / 128)
        self.b3 = np.zeros(64)
        self.W4 = np.random.randn(64, action_dim) * np.sqrt(2.0 / 64)
        self.b4 = np.zeros(action_dim)

    def forward(self, x):
        x = np.atleast_2d(x)
        h1 = np.maximum(0.0, x @ self.W1 + self.b1)
        h2 = np.maximum(0.0, h1 @ self.W2 + self.b2)
        h3 = np.maximum(0.0, h2 @ self.W3 + self.b3)
        return h3 @ self.W4 + self.b4

    def save_weights(self, path):
        np.savez_compressed(
            path,
            W1=self.W1, b1=self.b1,
            W2=self.W2, b2=self.b2,
            W3=self.W3, b3=self.b3,
            W4=self.W4, b4=self.b4,
        )

    def load_weights(self, path):
        data = np.load(path)
        self.W1 = data["W1"]
        self.b1 = data["b1"]
        self.W2 = data["W2"]
        self.b2 = data["b2"]
        self.W3 = data["W3"]
        self.b3 = data["b3"]
        self.W4 = data["W4"]
        self.b4 = data["b4"]


class ReplayBuffer:
    def __init__(self, capacity=100000):
        self.buffer = deque(maxlen=capacity)

    def push(self, state, action, reward, next_state, done):
        self.buffer.append((state, action, reward, next_state, done))

    def sample(self, batch_size):
        batch = random.sample(self.buffer, batch_size)
        states, actions, rewards, next_states, dones = zip(*batch)
        return (
            np.array(states, dtype=np.float32),
            np.array(actions, dtype=np.int64),
            np.array(rewards, dtype=np.float32),
            np.array(next_states, dtype=np.float32),
            np.array(dones, dtype=np.float32),
        )

    def __len__(self):
        return len(self.buffer)


class DQNAgent:
    """Double DQN Agent with Huber loss, Adam optimizer, and target network synchronization."""

    def __init__(
        self,
        state_dim=39,
        action_dim=5,
        lr=0.0005,
        gamma=0.98,
        epsilon=1.0,
        epsilon_decay=0.996,
        epsilon_min=0.05,
        target_sync_steps=1000,
        double_dqn=True,
    ):
        self.state_dim = state_dim
        self.action_dim = action_dim
        self.lr = lr
        self.gamma = gamma
        self.epsilon = epsilon
        self.epsilon_decay = epsilon_decay
        self.epsilon_min = epsilon_min
        self.target_sync_steps = target_sync_steps
        self.double_dqn = double_dqn
        self.train_steps = 0

        self._names = ["W1", "b1", "W2", "b2", "W3", "b3", "W4", "b4"]
        self.memory = ReplayBuffer(100000)
        self.q_net = NumpyMLP(state_dim, action_dim)
        self.target_net = NumpyMLP(state_dim, action_dim)
        self.sync_target()

        self._m = {n: np.zeros_like(getattr(self.q_net, n)) for n in self._names}
        self._v = {n: np.zeros_like(getattr(self.q_net, n)) for n in self._names}
        self._t = 0

    def sync_target(self):
        for n in self._names:
            setattr(self.target_net, n, np.copy(getattr(self.q_net, n)))

    def select_action(self, state, evaluate=False):
        if not evaluate and np.random.rand() < self.epsilon:
            return np.random.randint(self.action_dim)
        q_vals = self.q_net.forward(state)[0]
        return int(np.argmax(q_vals))

    def decay_epsilon(self):
        self.epsilon = max(self.epsilon_min, self.epsilon * self.epsilon_decay)

    def train_step(self, batch_size=64):
        if len(self.memory) < max(batch_size, 1000):
            return 0.0

        states, actions, rewards, next_states, dones = self.memory.sample(batch_size)
        net = self.q_net

        h1 = np.maximum(0.0, states @ net.W1 + net.b1)
        h2 = np.maximum(0.0, h1 @ net.W2 + net.b2)
        h3 = np.maximum(0.0, h2 @ net.W3 + net.b3)
        q_vals = h3 @ net.W4 + net.b4

        next_q_target = self.target_net.forward(next_states)
        if self.double_dqn:
            next_a = np.argmax(net.forward(next_states), axis=1)
            next_q = next_q_target[np.arange(batch_size), next_a]
        else:
            next_q = np.max(next_q_target, axis=1)
        y = rewards + self.gamma * next_q * (1.0 - dones)

        idx = np.arange(batch_size)
        td = q_vals[idx, actions] - y
        loss = float(np.mean(np.where(np.abs(td) < 1.0, 0.5 * td ** 2, np.abs(td) - 0.5)))

        error = np.zeros_like(q_vals)
        error[idx, actions] = np.clip(td, -1.0, 1.0) / batch_size

        grads = {}
        grads["W4"] = h3.T @ error
        grads["b4"] = np.sum(error, axis=0)
        dh3 = error @ net.W4.T
        dh3[h3 <= 0] = 0.0
        grads["W3"] = h2.T @ dh3
        grads["b3"] = np.sum(dh3, axis=0)
        dh2 = dh3 @ net.W3.T
        dh2[h2 <= 0] = 0.0
        grads["W2"] = h1.T @ dh2
        grads["b2"] = np.sum(dh2, axis=0)
        dh1 = dh2 @ net.W2.T
        dh1[h1 <= 0] = 0.0
        grads["W1"] = states.T @ dh1
        grads["b1"] = np.sum(dh1, axis=0)

        self._t += 1
        b1, b2, eps = 0.9, 0.999, 1e-8
        for n in self._names:
            g = grads[n]
            self._m[n] = b1 * self._m[n] + (1.0 - b1) * g
            self._v[n] = b2 * self._v[n] + (1.0 - b2) * (g * g)
            m_hat = self._m[n] / (1.0 - b1 ** self._t)
            v_hat = self._v[n] / (1.0 - b2 ** self._t)
            setattr(net, n, getattr(net, n) - self.lr * m_hat / (np.sqrt(v_hat) + eps))

        self.train_steps += 1
        if self.train_steps % self.target_sync_steps == 0:
            self.sync_target()

        return loss

    def save(self, filepath):
        self.q_net.save_weights(filepath)

    def load(self, filepath):
        self.q_net.load_weights(filepath)
        self.sync_target()
