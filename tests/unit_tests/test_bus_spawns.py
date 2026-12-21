"""Gigaflow spawns car-sized boxes, and the configured share of them bus-sized ones."""

import os
import sys

import numpy as np
import pytest

from data_utils.mirror_map_bin import write_bin
from opengigaflow.ocean.drive.drive import Drive

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "data_utils"))
from lanelet2_to_map_bin import ROAD_EDGE_BOUNDARY, build_lane, build_line  # noqa: E402

LANE_LENGTH_M = 2000.0
CAR_LENGTH_RANGE_M = (2.0, 5.5)
CAR_WIDTH_RANGE_M = (1.5, 2.5)
BUS_LENGTH_RANGE_M = (7.0, 11.5)
BUS_WIDTH_RANGE_M = (2.1, 2.5)


@pytest.fixture
def long_road(tmp_path):
    lane = build_lane([(0, 3, 0), (LANE_LENGTH_M, 3, 0)], [(0, -3, 0), (LANE_LENGTH_M, -3, 0)], 13.9)
    lane["entry_lanes"], lane["exit_lanes"] = [0], [0]
    roads = [lane] + [build_line([(-20, y, 0), (LANE_LENGTH_M + 20, y, 0)], ROAD_EDGE_BOUNDARY) for y in (-12, 12)]
    for i, road in enumerate(roads):
        road["id"] = i
    path = tmp_path / "road.bin"
    write_bin(
        dict(
            roads=roads,
            agents=[],
            traffic=[],
            objects=[],
            lane_graph=dict(n=1, lane_ids=[0], distances=[0.0]),
            scenario_id=b"road".ljust(128, b"\0"),
            dataset_name=b"test".ljust(32, b"\0"),
            log_length=0,
            log_dt=0.0,
            objects_of_interest=[],
            tracks_to_predict=[],
            has_phase_section=True,
            has_width_section=True,
            has_zone_section=False,
        ),
        path,
    )
    return path


def spawned_boxes(map_path, train_bus_ratio):
    env = Drive(
        map_dir=str(map_path),
        num_maps=1,
        num_agents=64,
        min_agents_per_env=64,
        max_agents_per_env=64,
        simulation_mode="gigaflow",
        goal_source="route",
        scenario_length=32,
        scripted_pedestrian_ratio=0.0,
        train_bus_ratio=train_bus_ratio,
        seed=42,
    )
    try:
        env.reset()
        state = env.get_global_agent_state()
        return state["length"], state["width"]
    finally:
        env.close()


def in_range(values, value_range):
    return np.all((values >= value_range[0]) & (values <= value_range[1]))


def test_spawns_are_car_sized_without_buses(long_road):
    length, width = spawned_boxes(long_road, train_bus_ratio=0.0)
    assert in_range(length, CAR_LENGTH_RANGE_M)
    assert in_range(width, CAR_WIDTH_RANGE_M)


def test_spawns_are_bus_sized_at_full_bus_ratio(long_road):
    length, width = spawned_boxes(long_road, train_bus_ratio=1.0)
    assert in_range(length, BUS_LENGTH_RANGE_M)
    assert in_range(width, BUS_WIDTH_RANGE_M)


def test_bus_ranges_must_be_ordered(long_road):
    with pytest.raises(ValueError, match="buses need"):
        Drive(
            map_dir=str(long_road),
            num_maps=1,
            num_agents=8,
            min_agents_per_env=8,
            max_agents_per_env=8,
            simulation_mode="gigaflow",
            goal_source="route",
            scenario_length=32,
            scripted_pedestrian_ratio=0.0,
            bus_width_max_m=8.0,
            seed=42,
        )
