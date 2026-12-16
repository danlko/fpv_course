import csv
import math
import os


class MissionLog:
    def __init__(self):
        self.planned_length = 0.0
        self.planning_ms = 0.0
        self.expanded = 0
        self.straight_moves = 0
        self.diagonal_moves = 0
        self.turns = 0
        self.replans = 0
        self.travelled = 0.0
        self.min_distance = math.inf
        self.point_errors = []
        self.errors = []
        self.duration = 0.0
        self.last_position = None

    def add_plan(self, length, planning_ms, expanded, straight, diagonal, turns):
        self.planned_length += length
        self.planning_ms += planning_ms
        self.expanded += expanded
        self.straight_moves += straight
        self.diagonal_moves += diagonal
        self.turns += turns

    def add_position(self, position):
        if self.last_position is not None:
            self.travelled += math.dist(self.last_position, position)
        self.last_position = position

    def add_scan_distance(self, distance):
        self.min_distance = min(self.min_distance, distance)

    def summary(self):
        errors = self.point_errors
        return {
            "planned_length_m": round(self.planned_length, 2),
            "travelled_m": round(self.travelled, 2),
            "planning_ms": round(self.planning_ms, 1),
            "expanded_cells": self.expanded,
            "replans": self.replans,
            "straight_moves": self.straight_moves,
            "diagonal_moves": self.diagonal_moves,
            "turns": self.turns,
            "mission_time_s": round(self.duration, 1),
            "min_distance_m": round(self.min_distance, 2),
            "points_reached": len(errors),
            "mean_error_m": round(sum(errors) / len(errors), 3) if errors else "",
            "max_error_m": round(max(errors), 3) if errors else "",
            "error": "; ".join(self.errors),
        }

    def save(self, file_name, landed, parameters):
        success = landed and not self.errors
        row = {**parameters, **self.summary(), "success": success}
        is_new = not os.path.exists(file_name)
        with open(file_name, "a", newline="", encoding="utf-8") as file:
            writer = csv.DictWriter(file, fieldnames=row)
            if is_new:
                writer.writeheader()
            writer.writerow(row)
