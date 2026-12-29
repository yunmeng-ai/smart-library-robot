from heapq import heappop, heappush
from typing import Optional

GRID_ROWS = 7
GRID_COLS = 7
OBSTACLE_THRESHOLD = 0.3
Coord = tuple[int, int]


def in_bounds(r: int, c: int) -> bool:
    return 0 <= r < GRID_ROWS and 0 <= c < GRID_COLS


def astar(grid: list[list[int]], start: Coord, goal: Coord) -> Optional[list[Coord]]:
    if grid[start[0]][start[1]] == 1 or grid[goal[0]][goal[1]] == 1:
        return None

    def h(r: int, c: int) -> int:
        return abs(r - goal[0]) + abs(c - goal[1])

    open_set = []
    heappush(open_set, (h(*start), 0, start))
    came_from: dict[Coord, Coord] = {}
    g_score = {start: 0}

    while open_set:
        _, g, current = heappop(open_set)
        if current == goal:
            path = [current]
            while current in came_from:
                current = came_from[current]
                path.append(current)
            return list(reversed(path))

        r, c = current
        for dr, dc in [(-1, 0), (1, 0), (0, -1), (0, 1)]:
            nr, nc = r + dr, c + dc
            if not in_bounds(nr, nc) or grid[nr][nc] == 1:
                continue

            new_g = g + 1
            if (nr, nc) not in g_score or new_g < g_score[(nr, nc)]:
                g_score[(nr, nc)] = new_g
                heappush(open_set, (new_g + h(nr, nc), new_g, (nr, nc)))
                came_from[(nr, nc)] = current

    return None


def update_grid_with_lidar(grid: list[list[int]], pos: Coord, lidar: dict):
    directions = {
        "left": (-1, 0),
        "right": (1, 0),
        "back": (0, -1),
        "front": (0, 1),
    }
    for key, (dr, dc) in directions.items():
        distance = lidar.get(key, float("inf"))
        nr, nc = pos[0] + dr, pos[1] + dc
        if not in_bounds(nr, nc):
            continue

        if distance is None or distance < OBSTACLE_THRESHOLD:
            grid[nr][nc] = 1
        elif grid[nr][nc] == 1:
            grid[nr][nc] = 0

    print("当前可达矩阵：")
    for row in grid:
        print(row)

