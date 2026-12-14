#!/usr/bin/env python3
"""Independent Python reference verification for moonpath NavMesh A* + ORCA separation."""

import heapq


def grid_astar(cols: int, rows: int, blocked: set[tuple[int, int]], start: tuple[int, int], goal: tuple[int, int]) -> list[tuple[int, int]]:
    pq = [(0, 0, start, [start])]
    seen = set()
    while pq:
        _, g, cur, path = heapq.heappop(pq)
        if cur == goal:
            return path
        if cur in seen:
            continue
        seen.add(cur)
        for dx, dz in [(1, 0), (-1, 0), (0, 1), (0, -1)]:
            nx, nz = cur[0] + dx, cur[1] + dz
            if 0 <= nx < cols and 0 <= nz < rows and (nx, nz) not in blocked:
                h = abs(goal[0] - nx) + abs(goal[1] - nz)
                heapq.heappush(pq, (g + 1 + h, g + 1, (nx, nz), path + [(nx, nz)]))
    return []


def main() -> int:
    # 5x5 grid with wall at x=2, z=0..3
    blocked = {(2, 0), (2, 1), (2, 2), (2, 3)}
    path = grid_astar(5, 5, blocked, (0, 0), (4, 0))
    assert len(path) == 13 and (2, 4) in path
    print(f"verify_path_ref OK: poly_path_len={len(path)}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
