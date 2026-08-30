from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class FastSimNavigationConfig:
    minimum_turning_radius: float = 0.4
    allow_in_place_rotation: bool = True
    allow_reverse: bool = True
    angle_bins: int = 72
    position_tolerance: float = 0.025
    yaw_tolerance: float = 0.05
    collision_check_step: float = 0.025
    path_output_spacing: float = 0.05
    cost_penalty: float = 2.0
    non_straight_penalty: float = 1.05
    reverse_penalty: float = 2.0
    direction_switch_penalty: float = 2.0
    steering_change_penalty: float = 0.05
    retrospective_penalty: float = 0.0
    max_expanded_nodes: int = 1_000_000
    max_planning_time_seconds: float = 5.0
    terminal_check_interval: int = 256
    allow_unknown: bool = False
    cache_obstacle_heuristic: bool = True
    analytic_expansion_ratio: float = 3.5
    analytic_expansion_max_length: float = 3.0
    analytic_expansion_max_cost: int = 200
    smooth_path: bool = True
    smoother_max_iterations: int = 1000
    smoother_weight_data: float = 0.2
    smoother_weight_smooth: float = 0.3
    smoother_tolerance: float = 1e-10
