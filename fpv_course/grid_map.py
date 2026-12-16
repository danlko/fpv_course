import math

import numpy as np
from scipy.ndimage import distance_transform_edt


class GridMap:
    OCCUPIED = 50

    def __init__(self, cells, resolution, origin_x, origin_y):
        self.cells = cells
        self.resolution = resolution
        self.origin_x = origin_x
        self.origin_y = origin_y
        self.update_clearance()

    @classmethod
    def from_message(cls, message):
        info = message.info
        cells = np.array(message.data, dtype=np.int8)
        return cls(
            cells.reshape(info.height, info.width),
            info.resolution,
            info.origin.position.x,
            info.origin.position.y,
        )

    def update_clearance(self):
        free = self.cells < self.OCCUPIED
        if free.all():
            self.clearance = np.full(self.cells.shape, np.inf)
        else:
            self.clearance = distance_transform_edt(free) * self.resolution

    def to_cell(self, x, y):
        col = math.floor((x - self.origin_x) / self.resolution)
        row = math.floor((y - self.origin_y) / self.resolution)
        return row, col

    def to_world(self, row, col):
        x = self.origin_x + (col + 0.5) * self.resolution
        y = self.origin_y + (row + 0.5) * self.resolution
        return x, y

    def contains(self, row, col):
        rows, cols = self.cells.shape
        return 0 <= row < rows and 0 <= col < cols

    def include(self, x, y):
        row, col = self.to_cell(x, y)
        rows, cols = self.cells.shape
        margin = 10
        top, left = max(0, margin - row), max(0, margin - col)
        bottom = max(0, row + margin - rows + 1)
        right = max(0, col + margin - cols + 1)
        self.cells = np.pad(
            self.cells, ((top, bottom), (left, right)), constant_values=-1
        )
        self.origin_x -= left * self.resolution
        self.origin_y -= top * self.resolution
        self.update_clearance()

    def add_obstacles(self, points):
        for x, y in points:
            cell = self.to_cell(x, y)
            if self.contains(*cell):
                self.cells[cell] = 100
        self.update_clearance()

    def segment_is_free(self, start, end, safe_distance):
        length = math.dist(start, end)
        steps = max(1, math.ceil(2 * length / self.resolution))
        for i in range(steps + 1):
            x = start[0] + (end[0] - start[0]) * i / steps
            y = start[1] + (end[1] - start[1]) * i / steps
            cell = self.to_cell(x, y)
            if (
                not self.contains(*cell)
                or self.cells[cell] < 0
                or self.clearance[cell] < safe_distance
            ):
                return False
        return True
