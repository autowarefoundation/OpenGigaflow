"""Size gigaflow envs from the drivable lane length of their map."""

import os
import sys

import pytest

from data_utils.mirror_map_bin import write_bin
from opengigaflow.ocean.drive import binding
from opengigaflow.ocean.drive.drive import Drive

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "data_utils"))
from lanelet2_to_map_bin import ROAD_EDGE_BOUNDARY, build_lane, build_line  # noqa: E402

LANE_LENGTH_M = 2000.0


@pytest.fixture
def two_km_road(tmp_path):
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


def make_env(map_path, num_agents, min_density, max_density, max_agents_per_env):
    return Drive(
        map_dir=str(map_path),
        num_maps=1,
        num_agents=num_agents,
        min_agents_per_env=1,
        max_agents_per_env=max_agents_per_env,
        min_agents_per_lane_km=min_density,
        max_agents_per_lane_km=max_density,
        simulation_mode="gigaflow",
        goal_source="route",
        scenario_length=32,
        scripted_pedestrian_ratio=0.0,
        seed=42,
    )


def env_sizes(env):
    offsets = env.agent_offsets
    return [offsets[i + 1] - offsets[i] for i in range(len(offsets) - 1)]


def test_lane_km_counts_drivable_lanes_only(two_km_road):
    assert binding.map_drivable_lane_km(str(two_km_road)) == pytest.approx(LANE_LENGTH_M / 1000.0, rel=1e-3)


def test_env_size_follows_lane_density_and_the_last_env_takes_the_rest(two_km_road):
    env = make_env(two_km_road, num_agents=25, min_density=5.0, max_density=5.0, max_agents_per_env=64)
    try:
        assert env_sizes(env) == [10, 10, 5]
    finally:
        env.close()


def test_env_size_is_capped_by_max_agents_per_env(two_km_road):
    env = make_env(two_km_road, num_agents=16, min_density=50.0, max_density=50.0, max_agents_per_env=8)
    try:
        assert env_sizes(env) == [8, 8]
    finally:
        env.close()


def test_density_requires_both_bounds(two_km_road):
    with pytest.raises(ValueError, match="agents per lane km"):
        make_env(two_km_road, num_agents=16, min_density=0.0, max_density=5.0, max_agents_per_env=8)


def make_parked_env(map_path, min_density, max_density):
    return Drive(
        map_dir=str(map_path),
        num_maps=1,
        num_agents=25,
        min_agents_per_env=1,
        max_agents_per_env=64,
        min_agents_per_lane_km=5.0,
        max_agents_per_lane_km=5.0,
        simulation_mode="gigaflow",
        goal_source="route",
        scenario_length=32,
        scripted_pedestrian_ratio=0.0,
        min_stopped_vehicles_per_lane_km=min_density,
        max_stopped_vehicles_per_lane_km=max_density,
        stopped_vehicle_stop_line_clearance_m=0.0,
        stopped_vehicle_branch_clearance_m=0.0,
        stopped_vehicle_traffic_side="left",
        seed=42,
    )


def test_parked_count_follows_lane_density_per_env(two_km_road):
    env = make_parked_env(two_km_road, min_density=4.0, max_density=4.0)
    try:
        assert binding.vec_get_static_agent_count(env.c_envs) == 3 * 8
    finally:
        env.close()


def test_parked_density_is_drawn_per_env_within_its_range(two_km_road):
    env = make_parked_env(two_km_road, min_density=1.0, max_density=6.0)
    try:
        assert 3 * 2 <= binding.vec_get_static_agent_count(env.c_envs) <= 3 * 12
    finally:
        env.close()


def test_parked_density_replaces_a_fixed_parked_count(two_km_road):
    with pytest.raises(ValueError, match="replace stopped_vehicle_count"):
        Drive(
            map_dir=str(two_km_road),
            num_maps=1,
            num_agents=25,
            min_agents_per_env=1,
            max_agents_per_env=64,
            simulation_mode="gigaflow",
            goal_source="route",
            scenario_length=32,
            stopped_vehicle_count=5,
            min_stopped_vehicles_per_lane_km=1.0,
            max_stopped_vehicles_per_lane_km=1.0,
            seed=42,
        )
