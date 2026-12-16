import math
import numpy as np

import world


class GridMap:
    def __init__(self, resolution=0.1, inflation=world.INFLATION):
        self.res = resolution
        self.x0 = self.y0 = world.WORLD_MIN
        size = world.WORLD_MAX - world.WORLD_MIN
        self.n = int(round(size / resolution))          # cells per side
        self.inflate_cells = math.ceil(inflation / resolution - 1e-9)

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
        near = [self._inflate(self.inflated, k) for k in (1, 2, 3)]
        self.penalty = sum(n.astype(np.int8) for n in near) - 3 * self.inflated.astype(np.int8)

    def is_known_obstacle(self, x, y):
        return bool(self.known[self.world_to_cell(x, y)])

    def nearest_free(self, row, col, max_radius=10):
        if self.is_free(row, col):
            return row, col
        for r in range(1, max_radius + 1):
            ring = [(row + dr, col + dc) for dr in range(-r, r + 1) for dc in range(-r, r + 1)
                    if max(abs(dr), abs(dc)) == r]
            free = [c for c in ring if self.is_free(*c)]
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

    def is_free(self, row, col):
        return self.in_bounds(row, col) and not self.inflated[row, col]

    def is_free_world(self, x, y):
        return self.is_free(*self.world_to_cell(x, y))

    # ---- editing ----------------------------------------------------------------
    def mark_rect(self, x_min, y_min, x_max, y_max):
        c0 = max(int(math.floor((x_min - self.x0) / self.res)), 0)
        c1 = min(int(math.ceil((x_max - self.x0) / self.res)), self.n)
        r0 = max(int(math.floor((y_min - self.y0) / self.res)), 0)
        r1 = min(int(math.ceil((y_max - self.y0) / self.res)), self.n)
        self.occ[r0:r1, c0:c1] = True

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
