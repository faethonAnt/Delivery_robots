import copy
import math

import numpy as np

import world


class GridMap:
    def __init__(self, resolution=0.1, inflation=world.INFLATION,
                 tight_inflation=world.ROBOT_RADIUS + 0.04):
        self.res = resolution
        self.x0 = self.y0 = world.WORLD_MIN
        size = world.WORLD_MAX - world.WORLD_MIN
        self.n = int(round(size / resolution))          # cells per side
        self.inflate_cells = math.ceil(inflation / resolution - 1e-9)
        self.tight_cells = math.ceil(tight_inflation / resolution - 1e-9)   # squeeze margin

        # occ[row, col]: row follows y, col follows x
        self.occ = np.zeros((self.n, self.n), dtype=bool)
        self.occ[0, :] = self.occ[-1, :] = self.occ[:, 0] = self.occ[:, -1] = True  # walls
        for _, cx, cy, sx, sy, _ in world.BUILDINGS:
            self.mark_rect(cx - sx / 2, cy - sy / 2, cx + sx / 2, cy + sy / 2)

        self.static_occ = self.occ.copy()
        self.known = self._inflate(self.static_occ, 2)
        self.refresh()

    def refresh(self):
        self.inflated = self._inflate(self.occ, self.inflate_cells)
        self.inflated_tight = self._inflate(self.occ, self.tight_cells)
        near = [self._inflate(self.inflated, k) for k in (1, 2, 3)]
        self.penalty = sum(n.astype(np.int8) for n in near) + self.inflated.astype(np.int8)

    def is_known_obstacle(self, x, y):
        return bool(self.known[self.world_to_cell(x, y)])

    def nearest_free(self, row, col, max_radius=10, tight=False):
        if self.is_free(row, col, tight):
            return row, col
        for r in range(1, max_radius + 1):
            ring = [(row + dr, col + dc) for dr in range(-r, r + 1) for dc in range(-r, r + 1)
                    if max(abs(dr), abs(dc)) == r]
            free = [c for c in ring if self.is_free(*c, tight)]
            if free:
                return min(free, key=lambda c: (c[0] - row) ** 2 + (c[1] - col) ** 2)
        return None

    # ---- coordinate conversion ------------------------------------------------
    def world_to_cell(self, x, y):
        col = int((x - self.x0) / self.res)
        row = int((y - self.y0) / self.res)
        return min(max(row, 0), self.n - 1), min(max(col, 0), self.n - 1)

    def cell_to_world(self, row, col):
        """Centre of a cell in world coordinates."""
        return self.x0 + (col + 0.5) * self.res, self.y0 + (row + 0.5) * self.res

    # ---- queries ----------------------------------------------------------------
    def in_bounds(self, row, col):
        return 0 <= row < self.n and 0 <= col < self.n

    def is_free(self, row, col, tight=False):
        layer = self.inflated_tight if tight else self.inflated
        return self.in_bounds(row, col) and not layer[row, col]

    def is_free_world(self, x, y, tight=False):
        return self.is_free(*self.world_to_cell(x, y), tight)

    # ---- editing ----------------------------------------------------------------
    def mark_rect(self, x_min, y_min, x_max, y_max):
        c0 = max(int(math.floor((x_min - self.x0) / self.res)), 0)
        c1 = min(int(math.ceil((x_max - self.x0) / self.res)), self.n)
        r0 = max(int(math.floor((y_min - self.y0) / self.res)), 0)
        r1 = min(int(math.ceil((y_max - self.y0) / self.res)), self.n)
        self.occ[r0:r1, c0:c1] = True

    def mark_obstacle(self, x, y, radius):
        r = math.ceil(radius / self.res)
        row, col = self.world_to_cell(x, y)
        r0, r1 = max(row - r, 0), min(row + r + 1, self.n)
        c0, c1 = max(col - r, 0), min(col + r + 1, self.n)
        rows, cols = np.ogrid[r0:r1, c0:c1]
        disc = (rows - row) ** 2 + (cols - col) ** 2 <= r * r
        patch = self.occ[r0:r1, c0:c1]
        new = bool((disc & ~patch).any())
        patch |= disc
        return new

    def learned_points(self):
        rows, cols = np.nonzero(self.occ & ~self.static_occ)
        return [self.cell_to_world(r, c) for r, c in zip(rows, cols)]

    def copy(self):
        return copy.deepcopy(self)

    @staticmethod
    def _inflate(occ, r):
        out = occ.copy()
        h, w = occ.shape
        for di in range(-r, r + 1):
            for dj in range(-r, r + 1):
                if di * di + dj * dj > r * r:
                    continue
                src = occ[max(0, -di):h - max(0, di), max(0, -dj):w - max(0, dj)]
                out[max(0, di):h - max(0, -di), max(0, dj):w - max(0, -dj)] |= src
        return out
