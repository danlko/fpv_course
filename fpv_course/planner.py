import heapq
import math

NEIGHBORS = [
    (0, 1, 1.0), (1, 0, 1.0), (0, -1, 1.0), (-1, 0, 1.0),
    (1, 1, math.sqrt(2)), (1, -1, math.sqrt(2)),
    (-1, 1, math.sqrt(2)), (-1, -1, math.sqrt(2)),
]


def dijkstra(grid, start, goal, safe_distance, unknown_cost):
    if not grid.contains(*start) or not grid.contains(*goal):
        return [], 0

    cells = grid.cells.tolist()
    clearance = grid.clearance.tolist()

    def can_move(cell, neighbor):
        if not grid.contains(*neighbor):
            return False
        row, col = neighbor
        distance = clearance[row][col]
        return distance >= safe_distance or distance > clearance[cell[0]][cell[1]]

    costs = {start: 0.0}
    parents = {start: None}
    visited = set()
    queue = [(0.0, start)]

    while queue:
        cost, cell = heapq.heappop(queue)
        if cell in visited:
            continue
        visited.add(cell)

        if cell == goal:
            return restore_path(parents, goal), len(visited)

        row, col = cell
        for d_row, d_col, step in NEIGHBORS:
            neighbor = (row + d_row, col + d_col)
            if neighbor in visited or not can_move(cell, neighbor):
                continue
            if d_row and d_col and not (
                can_move(cell, (row + d_row, col))
                and can_move(cell, (row, col + d_col))
            ):
                continue

            if cells[neighbor[0]][neighbor[1]] < 0:
                step *= unknown_cost
            new_cost = cost + step
            if new_cost < costs.get(neighbor, math.inf):
                costs[neighbor] = new_cost
                parents[neighbor] = cell
                heapq.heappush(queue, (new_cost, neighbor))

    return [], len(visited)


def restore_path(parents, cell):
    path = []
    while cell is not None:
        path.append(cell)
        cell = parents[cell]
    return path[::-1]


PLANNERS = {
    "dijkstra": dijkstra,
}
