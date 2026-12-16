import math

import numpy as np


def smooth(path, is_free, iterations):
    done = 0
    while done != iterations:
        shorter = smooth_once(path, is_free)
        if len(shorter) == len(path):
            break
        path = shorter
        done += 1
    return path


def smooth_once(path, is_free):
    result = [path[0]]
    i = 0
    while i < len(path) - 1:
        if i + 2 < len(path) and is_free(path[i], path[i + 2]):
            i += 2
        else:
            i += 1
        result.append(path[i])
    return result


def path_length(path):
    return sum(math.dist(a, b) for a, b in zip(path, path[1:]))


def count_turns(path):
    turns = 0
    for a, b, c in zip(path, path[1:], path[2:]):
        before = math.atan2(b[1] - a[1], b[0] - a[0])
        after = math.atan2(c[1] - b[1], c[0] - b[0])
        if abs(math.remainder(after - before, math.tau)) > 0.01:
            turns += 1
    return turns


def count_moves(cells):
    diagonal = sum(
        a[0] != b[0] and a[1] != b[1] for a, b in zip(cells, cells[1:])
    )
    return max(0, len(cells) - 1) - diagonal, diagonal


def velocity_to(position, target, max_speed, gain):
    distance = math.dist(position, target)
    if distance == 0.0:
        return 0.0, 0.0
    speed = min(max_speed, gain * distance)
    return (
        speed * (target[0] - position[0]) / distance,
        speed * (target[1] - position[1]) / distance,
    )


def distance_to_segment(points, start, end):
    start, end = np.array(start), np.array(end)
    direction = end - start
    length_squared = direction @ direction
    if length_squared == 0.0:
        return np.linalg.norm(points - start, axis=1)
    t = np.clip((points - start) @ direction / length_squared, 0.0, 1.0)
    return np.linalg.norm(points - start - t[:, None] * direction, axis=1)


def is_blocked(path, obstacles, stop_distance):
    obstacles = np.reshape(obstacles, (-1, 2))
    to_drone = np.linalg.norm(obstacles - path[0], axis=1)
    limits = np.minimum(stop_distance, to_drone - 0.05)
    return any(
        (distance_to_segment(obstacles, start, end) < limits).any()
        for start, end in zip(path, path[1:])
    )
