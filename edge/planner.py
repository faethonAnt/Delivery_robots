import heapq
import math

SQRT2 = math.sqrt(2)
NEIGHBOURS = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
              (-1, -1, SQRT2), (-1, 1, SQRT2), (1, -1, SQRT2), (1, 1, SQRT2)]


def astar(grid, start_xy, goal_xy, clearance_weight=0.5, tight=False):
    """Plan from start_xy to goal_xy (world coordinates).

    Returns a list of (x, y) points spaced one cell apart, or None if no path exists.
    """
    start = grid.nearest_free(*grid.world_to_cell(*start_xy), tight=tight)
    goal = grid.nearest_free(*grid.world_to_cell(*goal_xy), tight=tight)
    if start is None or goal is None:
        return None

    def h(cell):
        dr, dc = abs(cell[0] - goal[0]), abs(cell[1] - goal[1])
        return (dr + dc) + (SQRT2 - 2) * min(dr, dc)

    open_heap = [(h(start), 0.0, start)]
    came_from = {start: None}
    best = {start: 0.0}
    while open_heap:
        _, cost, cur = heapq.heappop(open_heap)
        if cur == goal:
            break
        if cost > best[cur]:
            continue
        r, c = cur
        for dr, dc, step in NEIGHBOURS:
            nxt = (r + dr, c + dc)
            if not grid.is_free(*nxt, tight):
                continue
            if dr and dc and not (grid.is_free(r + dr, c, tight) and grid.is_free(r, c + dc, tight)):
                continue
            new_cost = cost + step * (1 + clearance_weight * grid.penalty[nxt])
            if new_cost < best.get(nxt, math.inf):
                best[nxt] = new_cost
                came_from[nxt] = cur
                heapq.heappush(open_heap, (new_cost + h(nxt), new_cost, nxt))
    else:
        return None

    cells = []
    node = goal
    while node is not None:
        cells.append(node)
        node = came_from[node]
    cells.reverse()
    points = [grid.cell_to_world(*cell) for cell in cells]
    points[-1] = tuple(goal_xy)
    return points


def path_length(points):
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))
