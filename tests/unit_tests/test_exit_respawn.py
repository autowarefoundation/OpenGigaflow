"""Exercise individual terminal transitions through Drive.step, including an occupied entry."""

import os
import sys

import numpy as np
import pytest

from data_utils.mirror_map_bin import write_bin
from opengigaflow.ocean.drive.drive import Drive

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "data_utils"))
from lanelet2_to_map_bin import ROAD_EDGE_BOUNDARY, build_lane, build_line  # noqa: E402


def make_open_road(tmp_path, edge_x_range, capped, looped, lane_half_width_m):
    lane = build_lane(
        [(0, lane_half_width_m, 0), (80, lane_half_width_m, 0)],
        [(0, -lane_half_width_m, 0), (80, -lane_half_width_m, 0)],
        13.9,
    )
    if looped:
        lane["entry_lanes"], lane["exit_lanes"] = [0], [0]
    roads = [lane] + [build_line([(x, y, 0) for x in edge_x_range], ROAD_EDGE_BOUNDARY) for y in (-12, 12)]
    if capped:
        roads.append(build_line([(79.5, -4, 0), (79.5, 4, 0)], ROAD_EDGE_BOUNDARY))
    for i, road in enumerate(roads):
        road["id"] = i
    path = tmp_path / "open.bin"
    write_bin(
        dict(
            roads=roads,
            agents=[],
            traffic=[],
            objects=[],
            lane_graph=dict(n=1, lane_ids=[0], distances=[0.0]),
            scenario_id=b"open".ljust(128, b"\0"),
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


@pytest.fixture
def open_road(tmp_path):
    return make_open_road(tmp_path, (-20, 100), capped=False, looped=False, lane_half_width_m=3.0)


def place(env, slot, x, speed=0.0, heading=0.0, y=0.0):
    env.set_agent_states([slot], [x], [y], [0.0], [heading], [speed], [0.0], [0.0], [0.0])


def test_exit_waits_then_returns_as_an_interacting_policy_car(open_road):
    env = Drive(
        map_dir=str(open_road),
        num_maps=1,
        num_agents=2,
        min_agents_per_env=2,
        max_agents_per_env=2,
        simulation_mode="gigaflow",
        goal_source="route",
        goal_regen_mode="rolling",
        num_goals=2,
        exit_respawn=True,
        dt=0.3,
        scenario_length=32,
        scripted_pedestrian_ratio=0.0,
        resample_frequency=0,
        reward_randomization=False,
        goal_radius=2.0,
        collision_behavior="stop",
        seed=42,
    )
    try:
        env.reset(seed=42)
        actions = np.zeros_like(env.actions)
        place(env, 1, 3)  # occupies the only entry
        place(env, 0, 79)  # within goal radius, but has not crossed the gate
        assert not env.step(actions)[2].any()
        place(env, 0, 79, 8)
        _, rewards, terminal, truncated, _ = env.step(actions)
        assert terminal.tolist() == [1, 0] and not truncated.any()
        assert rewards[0] > 0 and env.masks.tolist() == [0, 1]
        assert env.get_boundary_flow() == dict(
            active=1, waiting=1, exits=1, respawns=0, wait_steps=1, goal_regen_failures=0
        )
        assert not env.step(actions)[2].any() and env.masks[0] == 0
        place(env, 1, 15)
        obs, _, terminal, _, _ = env.step(actions)
        state = env.get_global_agent_state()
        assert not terminal.any() and env.masks.tolist() == [1, 1]
        assert 0 < state["x"][0] < 8 and 14 < state["x"][1] < 16
        assert obs[:, -2].tolist() == [1, 1]  # each policy sees the other car
        assert env.get_boundary_flow() == dict(
            active=2, waiting=0, exits=1, respawns=1, wait_steps=2, goal_regen_failures=0
        )
        place(env, 0, 79, 8)  # same-step replacement when the entry is free
        _, rewards, terminal, _, _ = env.step(actions)
        assert terminal.tolist() == [1, 0] and rewards[0] > 0 and env.masks[0] == 1
        place(env, 1, env.get_global_agent_state()["x"][0])
        assert env.step(actions)[2][0] and env.masks[0] == 0  # physical collision, no exit replacement
        assert env.get_boundary_flow()["exits"] == env.get_boundary_flow()["respawns"] == 2
    finally:
        env.close()


def test_map_without_open_lane_ends_is_rejected(tmp_path):
    looped_road = make_open_road(tmp_path, (-20, 100), capped=False, looped=True, lane_half_width_m=3.0)
    with pytest.raises(RuntimeError, match="Failed to initialise"):
        Drive(
            map_dir=str(looped_road),
            num_maps=1,
            scenario_length=32,
            num_agents=1,
            min_agents_per_env=1,
            max_agents_per_env=1,
            simulation_mode="gigaflow",
            goal_source="route",
            exit_respawn=True,
        )


@pytest.mark.parametrize("x,y,heading,vx", [(80.5, 0, np.pi, -8), (79, 6, 0, 8)])
def test_wrong_way_or_beside_gate_does_not_count_as_an_exit(open_road, x, y, heading, vx):
    env = Drive(
        map_dir=str(open_road),
        num_maps=1,
        num_agents=1,
        min_agents_per_env=1,
        max_agents_per_env=1,
        simulation_mode="gigaflow",
        goal_source="route",
        exit_respawn=True,
        reward_randomization=False,
        dt=0.3,
        scenario_length=32,
        scripted_pedestrian_ratio=0.0,
        resample_frequency=0,
        seed=42,
    )
    try:
        env.reset(seed=42)
        place(env, 0, x, speed=vx, heading=heading, y=y)
        env.step(np.zeros_like(env.actions))
        assert env.get_boundary_flow()["exits"] == env.get_boundary_flow()["respawns"] == 0
    finally:
        env.close()


@pytest.mark.parametrize("y,expected_exits", [(3.0, 1), (4.0, 0)])
def test_narrow_lane_end_still_counts_a_car_beside_its_center(tmp_path, y, expected_exits):
    road = make_open_road(tmp_path, (-20, 100), capped=False, looped=False, lane_half_width_m=0.5)
    env = Drive(
        map_dir=str(road),
        num_maps=1,
        num_agents=1,
        min_agents_per_env=1,
        max_agents_per_env=1,
        simulation_mode="gigaflow",
        goal_source="route",
        exit_respawn=True,
        reward_randomization=False,
        dt=0.3,
        scenario_length=32,
        scripted_pedestrian_ratio=0.0,
        resample_frequency=0,
        seed=42,
    )
    try:
        env.reset(seed=42)
        place(env, 0, 79, speed=8, y=y)
        env.step(np.zeros_like(env.actions))
        assert env.get_boundary_flow()["exits"] == expected_exits
    finally:
        env.close()


@pytest.mark.parametrize("capped", [False, True])
def test_final_motion_at_the_spatial_grid_edge(tmp_path, capped):
    road = make_open_road(tmp_path, (0, 80), capped=capped, looped=False, lane_half_width_m=3.0)
    env = Drive(
        map_dir=str(road),
        num_maps=1,
        num_agents=1,
        min_agents_per_env=1,
        max_agents_per_env=1,
        simulation_mode="gigaflow",
        goal_source="route",
        exit_respawn=True,
        offroad_behavior="stop",
        dt=0.3,
        scenario_length=32,
        scripted_pedestrian_ratio=0.0,
        resample_frequency=0,
        seed=42,
    )
    try:
        env.reset(seed=42)
        place(env, 0, 79, speed=8)
        assert env.step(np.zeros_like(env.actions))[2][0]
        expected = int(not capped)
        assert env.get_boundary_flow()["exits"] == env.get_boundary_flow()["respawns"] == expected
        assert env.masks[0] == expected
    finally:
        env.close()


@pytest.mark.parametrize(
    ("ending", "expected_exits", "expected_respawns", "expected_slot_score"),
    [
        ("waiting_after_one", 1, 0, 0.0),
        ("waiting_after_two", 2, 1, 0.5),
        ("respawn_after_two", 2, 2, 0.5),
        ("collision_after_two", 2, 2, 0.0),
    ],
)
def test_score_follows_the_slot_across_exits(open_road, ending, expected_exits, expected_respawns, expected_slot_score):
    env = Drive(
        map_dir=str(open_road),
        num_maps=1,
        num_agents=2,
        min_agents_per_env=2,
        max_agents_per_env=2,
        simulation_mode="gigaflow",
        goal_source="route",
        goal_regen_mode="rolling",
        num_goals=2,
        exit_respawn=True,
        traffic_lights_enabled=True,
        eval_training_render=False,
        eval_mode=1,
        dt=0.3,
        scenario_length=3,
        resample_frequency=3,
        num_eval_scenarios=1,
        scripted_pedestrian_ratio=0.0,
        reward_randomization=False,
        goal_radius=2.0,
        collision_behavior="stop",
        offroad_behavior="stop",
        seed=42,
    )
    try:
        env.reset(seed=42)
        actions = np.zeros_like(env.actions)
        # At x=3 the second car blocks the only entrance. At x=30 it leaves it clear even at bus length.
        place(env, 1, 3 if ending == "waiting_after_one" else 30)
        place(env, 0, 79, speed=8)
        env.step(actions)
        if expected_exits == 2:
            place(env, 0, 79, speed=8)
            if ending == "waiting_after_two":
                place(env, 1, 3)
        env.step(actions)
        if ending == "collision_after_two":
            place(env, 0, 18)
            place(env, 1, 18)
        (row,) = env.step(actions)[-1]
        assert row["n"] == 2
        assert row["boundary_exits"] == expected_exits
        assert row["boundary_respawns"] == expected_respawns
        assert row["slot_score"] == expected_slot_score
        if ending == "waiting_after_two":
            assert row["score"] == 0.0
        if ending == "collision_after_two":
            assert row["collision_rate"] > 0
    finally:
        env.close()
