"""Bindings to the Gazebo server and the Humble Nav2 MPPI optimizer."""
import ctypes as c
import os
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
BUILD = Path(os.environ['WALL_BUILD'])
D = np.ctypeslib.ndpointer(dtype=np.float64, flags='C_CONTIGUOUS')
B = np.ctypeslib.ndpointer(dtype=np.uint8, flags='C_CONTIGUOUS')


class Arena:
    def __init__(self, file):
        self.lib = c.CDLL(str(BUILD / 'libarena.so'))
        self.lib.arena_open.restype = c.c_void_p
        self.lib.arena_step.argtypes = [c.c_void_p, D, D, c.c_int]
        self.lib.arena_close.argtypes = [c.c_void_p]
        self.handle = self.lib.arena_open(os.fsencode(file))

    def step(self, u, n=10):
        out = np.zeros((n, 8))
        u = np.asarray(u, dtype=float).reshape(-1)
        if u.size == 4:
            u = np.r_[u, 0.0, 0.0, 0.0, 0.0]
        if u.size != 8:
            raise ValueError("arena step expects 4 or 8 control values")
        u = np.ascontiguousarray(u)
        if self.lib.arena_step(self.handle, u, out, n) != n:
            raise RuntimeError("Gazebo step failed")
        return out

    def close(self):
        self.lib.arena_close(self.handle)


class Planner:
    def __init__(self, file):
        self.lib = c.CDLL(str(BUILD / 'libplanner.so'))
        self.lib.planner_open.restype = c.c_void_p
        self.lib.plan_step.argtypes = [c.c_void_p, D, D, c.c_int, B, D]
        self.lib.planner_close.argtypes = [c.c_void_p]
        self.handle = self.lib.planner_open(os.fsencode(file))

    def step(self, state, path, grid):
        out = np.zeros(2)
        assert grid.shape == (100, 100) and path.shape[1] == 2 and state.shape == (6,)
        if not self.lib.plan_step(self.handle, state, path, len(path), grid, out):
            raise RuntimeError('MPPI rejected trajectory')
        return out

    def close(self):
        self.lib.planner_close(self.handle)
