#include "include/drive_fixture.h"
#include "include/test.h"

#include <sys/wait.h>
#include <unistd.h>

// L (y=3.5) and R (y=0) run east to a stop line at x=150 (L->J, R->R1/R2); W (y=-3.5) west. Mirrored in y for
// right-hand traffic, so L and W stay the curb-side lanes.
#define LANE_L 0
#define LANE_R 1
#define LANE_W 2
#define LANE_J 3
#define LANE_R1 4
#define LANE_R2 5
#define EDGE_TOP 6
#define EDGE_BOTTOM 7
#define ROAD_COUNT 8
#define MAX_POINTS 16
#define LANE_WIDTH_TEST_M 3.5f
#define STOP_LINE_X_M 150.0f
#define LEFT_HAND_TOWN01_MAP "./opengigaflow/resources/carla_128_affine_aug/opendrive__Town01_FlipX.bin"
#define RIGHT_HAND_TOWN01_MAP "./opengigaflow/resources/carla_128_affine_aug/opendrive__Town01.bin"
#define TOWN_POLICY_AGENTS 16
#define TOWN_PEDESTRIAN_SLOTS 2
#define TOWN_PARKED_VEHICLES 5
#define TOWN_STEPS 30

typedef struct {
    RoadMapElement roads[ROAD_COUNT];
    float x[ROAD_COUNT][MAX_POINTS];
    float y[ROAD_COUNT][MAX_POINTS];
    float z[ROAD_COUNT][MAX_POINTS];
    float headings[ROAD_COUNT][MAX_POINTS];
    float widths[ROAD_COUNT][MAX_POINTS];
    float cum_lengths[ROAD_COUNT][MAX_POINTS];
    TrafficControlElement light;
} StoppedVehicleMap;

static int exits_of_l[1] = {LANE_J};
static int exits_of_r[2] = {LANE_R1, LANE_R2};
static int entries_of_j[1] = {LANE_L};
static int entries_of_r_branch[1] = {LANE_R};
static int light_lanes[1] = {LANE_J};

static void make_line(
    StoppedVehicleMap *map,
    int idx,
    int type,
    float x0,
    float y0,
    float x1,
    float y1,
    int point_count) {
    RoadMapElement *road = &map->roads[idx];
    *road = (RoadMapElement) {0};
    road->type = type;
    road->segment_size = point_count;
    road->x = map->x[idx];
    road->y = map->y[idx];
    road->z = map->z[idx];
    road->headings = map->headings[idx];
    road->widths = map->widths[idx];
    road->cum_lengths = map->cum_lengths[idx];
    float heading = atan2f(y1 - y0, x1 - x0);
    float length_m = sqrtf((x1 - x0) * (x1 - x0) + (y1 - y0) * (y1 - y0));
    for (int p = 0; p < point_count; p++) {
        float t = (float) p / (float) (point_count - 1);
        road->x[p] = x0 + t * (x1 - x0);
        road->y[p] = y0 + t * (y1 - y0);
        road->z[p] = 0.0f;
        road->headings[p] = heading;
        road->widths[p] = LANE_WIDTH_TEST_M;
        road->cum_lengths[p] = t * length_m;
    }
    road->length = length_m;
}

static float mirror_sign_of(bool left_hand_traffic) {
    return left_hand_traffic ? 1.0f : -1.0f;
}

static Drive make_map_env(StoppedVehicleMap *map, int stopped_vehicle_count, bool left_hand_traffic) {
    float y_sign = mirror_sign_of(left_hand_traffic);
    make_line(map, LANE_L, LANE_SURFACE_STREET, 0.0f, y_sign * 3.5f, STOP_LINE_X_M, y_sign * 3.5f, 16);
    make_line(map, LANE_R, LANE_SURFACE_STREET, 0.0f, 0.0f, STOP_LINE_X_M, 0.0f, 16);
    make_line(map, LANE_W, LANE_SURFACE_STREET, STOP_LINE_X_M, y_sign * -3.5f, 0.0f, y_sign * -3.5f, 16);
    make_line(map, LANE_J, LANE_SURFACE_STREET, STOP_LINE_X_M, y_sign * 3.5f, 170.0f, y_sign * 3.5f, 3);
    make_line(map, LANE_R1, LANE_SURFACE_STREET, STOP_LINE_X_M, 0.0f, 170.0f, 0.0f, 3);
    make_line(map, LANE_R2, LANE_SURFACE_STREET, STOP_LINE_X_M, 0.0f, 170.0f, y_sign * -6.0f, 3);
    make_line(map, EDGE_TOP, ROAD_EDGE_BOUNDARY, 0.0f, y_sign * 5.25f, 170.0f, y_sign * 5.25f, 2);
    make_line(map, EDGE_BOTTOM, ROAD_EDGE_BOUNDARY, 0.0f, y_sign * -5.25f, 170.0f, y_sign * -5.25f, 2);
    map->roads[LANE_L].exit_lanes = exits_of_l;
    map->roads[LANE_L].num_exits = 1;
    map->roads[LANE_R].exit_lanes = exits_of_r;
    map->roads[LANE_R].num_exits = 2;
    map->roads[LANE_J].entry_lanes = entries_of_j;
    map->roads[LANE_J].num_entries = 1;
    map->roads[LANE_R1].entry_lanes = entries_of_r_branch;
    map->roads[LANE_R1].num_entries = 1;
    map->roads[LANE_R2].entry_lanes = entries_of_r_branch;
    map->roads[LANE_R2].num_entries = 1;
    map->light = (TrafficControlElement) {0};
    map->light.type = TRAFFIC_CONTROL_TYPE_TRAFFIC_LIGHT;
    map->light.stop_line[0] = STOP_LINE_X_M;
    map->light.stop_line[1] = y_sign * -1.75f;
    map->light.stop_line[3] = STOP_LINE_X_M;
    map->light.stop_line[4] = y_sign * 5.25f;
    map->light.num_controlled_lanes = 1;
    map->light.controlled_lanes = light_lanes;

    Drive env = {0};
    env.map_name = "stopped_vehicle_test_map";
    env.road_elements = map->roads;
    env.num_road_elements = ROAD_COUNT;
    env.traffic_elements = &map->light;
    env.num_traffic_elements = 1;
    init_red_light_lateral_ranges(&env);
    env.obs_lane_stride = 1;
    env.obs_boundary_stride = 1;
    env.stopped_vehicle_count = stopped_vehicle_count;
    env.stopped_vehicle_stop_line_clearance_m = 40.0f;
    env.stopped_vehicle_branch_clearance_m = 20.0f;
    env.stopped_vehicle_edge_margin_m = 0.3f;
    env.stopped_vehicle_traffic_side = left_hand_traffic ? TRAFFIC_SIDE_LEFT : TRAFFIC_SIDE_RIGHT;
    init_grid_map(&env);
    rng_seed(&env.rng_state, 7);
    return env;
}

static void free_map_env(Drive *env) {
    free(env->stopped_vehicle_candidates);
    free_grid_map(env->grid_map);
    for (int i = 0; i < env->num_road_elements; i++) {
        free(env->road_elements[i].observation_segments);
    }
}

static void init_stopped_slots(Drive *env, Agent *agents, int count) {
    env->agents = agents;
    env->num_total_agents = count;
    env->stopped_vehicle_first_agent_idx = 0;
    for (int k = 0; k < count; k++) {
        agents[k] = (Agent) {0};
        agents[k].type = VEHICLE;
        agents[k].controller = CONTROLLER_STATIC;
        invalidate_agent(&agents[k]);
    }
}

static int test_disabled_builds_nothing_and_keeps_rng(void) {
    StoppedVehicleMap map;
    Drive env = make_map_env(&map, 0, true);
    Rng rng_before = env.rng_state;
    build_stopped_vehicle_candidates(&env);
    place_stopped_vehicles(&env);
    EXPECT_EQ_INT(env.stopped_vehicle_candidate_count, 0);
    EXPECT_TRUE(env.stopped_vehicle_candidates == NULL);
    EXPECT_TRUE(memcmp(&rng_before, &env.rng_state, sizeof(Rng)) == 0);
    free_map_env(&env);
    return 0;
}

// Only L and W are curb-side; junction lane J, the branches R1/R2 and points within 40 m of the stop line drop out.
static int check_candidates_on_curb_side_lanes_away_from_junction(bool left_hand_traffic) {
    StoppedVehicleMap map;
    Drive env = make_map_env(&map, 1, left_hand_traffic);
    build_stopped_vehicle_candidates(&env);
    EXPECT_EQ_INT(env.stopped_vehicle_candidate_count, 220);
    int lane_l_count = 0;
    for (int i = 0; i < env.stopped_vehicle_candidate_count; i++) {
        const StoppedVehicleCandidate *point = &env.stopped_vehicle_candidates[i];
        EXPECT_TRUE(point->lane_idx == LANE_L || point->lane_idx == LANE_W);
        EXPECT_TRUE(point->x < STOP_LINE_X_M - 39.9f);
        EXPECT_NEAR(point->lane_width_m, LANE_WIDTH_TEST_M, 1e-5f);
        lane_l_count += point->lane_idx == LANE_L;
    }
    EXPECT_EQ_INT(lane_l_count, 110);
    free_map_env(&env);
    return 0;
}

static int test_candidates_on_curb_side_lanes_left_hand(void) {
    return check_candidates_on_curb_side_lanes_away_from_junction(true);
}

static int test_candidates_on_curb_side_lanes_right_hand(void) {
    return check_candidates_on_curb_side_lanes_away_from_junction(false);
}

static int check_placement_shifts_curbward_without_overlap(bool left_hand_traffic) {
    StoppedVehicleMap map;
    Drive env = make_map_env(&map, 6, left_hand_traffic);
    build_stopped_vehicle_candidates(&env);
    Agent agents[6];
    init_stopped_slots(&env, agents, 6);
    place_stopped_vehicles(&env);
    for (int k = 0; k < 6; k++) {
        Agent *vehicle = &agents[k];
        EXPECT_EQ_INT(vehicle->sim_valid, 1);
        EXPECT_TRUE(vehicle->current_lane_idx == LANE_L || vehicle->current_lane_idx == LANE_W);
        EXPECT_TRUE(
            vehicle->sim_length >= STOPPED_VEHICLE_MIN_LENGTH_M && vehicle->sim_length <= STOPPED_VEHICLE_MAX_LENGTH_M);
        EXPECT_TRUE(
            vehicle->sim_width >= STOPPED_VEHICLE_MIN_WIDTH_M && vehicle->sim_width <= STOPPED_VEHICLE_MAX_WIDTH_M);
        EXPECT_NEAR(vehicle->seconds_stopped, MAX_STOPPED_SECONDS, 1e-6f);
        EXPECT_NEAR(vehicle->prev_x, vehicle->sim_x, 1e-6f);
        float curb_offset_m = 0.5f * LANE_WIDTH_TEST_M - 0.5f * vehicle->sim_width - 0.3f;
        float outward_sign = (vehicle->current_lane_idx == LANE_L ? 1.0f : -1.0f) * mirror_sign_of(left_hand_traffic);
        EXPECT_NEAR(vehicle->sim_y, outward_sign * (3.5f + curb_offset_m), 1e-4f);
        EXPECT_NEAR(vehicle->sim_heading, map.roads[vehicle->current_lane_idx].headings[0], 1e-6f);
        for (int other = 0; other < k; other++) {
            EXPECT_FALSE(check_obb_collision(&agents[other], vehicle));
        }
    }
    free_map_env(&env);
    return 0;
}

static int test_placement_shifts_curbward_left_hand(void) {
    return check_placement_shifts_curbward_without_overlap(true);
}

static int test_placement_shifts_curbward_right_hand(void) {
    return check_placement_shifts_curbward_without_overlap(false);
}

// R and W run against each other side by side, so auto reads the side of the mirrored map from them.
static int test_auto_traffic_side_follows_opposing_lanes(void) {
    for (int k = 0; k < 2; k++) {
        bool left_hand_traffic = k == 0;
        StoppedVehicleMap map;
        Drive env = make_map_env(&map, 1, left_hand_traffic);
        env.stopped_vehicle_traffic_side = TRAFFIC_SIDE_AUTO;
        build_stopped_vehicle_candidates(&env);
        EXPECT_TRUE(env.stopped_vehicle_left_hand_traffic == left_hand_traffic);
        EXPECT_EQ_INT(env.stopped_vehicle_candidate_count, 220);
        free_map_env(&env);
    }
    return 0;
}

static int test_auto_traffic_side_without_opposing_lanes_aborts(void) {
    fflush(stdout);
    pid_t pid = fork();
    if (pid == 0) {
        StoppedVehicleMap map;
        Drive env = make_map_env(&map, 1, true);
        env.stopped_vehicle_traffic_side = TRAFFIC_SIDE_AUTO;
        for (int p = 0; p < map.roads[LANE_W].segment_size; p++) {
            map.roads[LANE_W].headings[p] = 0.0f;
        }
        build_stopped_vehicle_candidates(&env);
        _exit(0);
    }
    int status = 0;
    waitpid(pid, &status, 0);
    EXPECT_TRUE(WIFEXITED(status));
    EXPECT_EQ_INT(WEXITSTATUS(status), EXIT_FAILURE);
    return 0;
}

static int test_placement_is_deterministic_per_seed(void) {
    StoppedVehicleMap map;
    Agent first[4];
    Agent second[4];
    Drive env = make_map_env(&map, 4, true);
    build_stopped_vehicle_candidates(&env);
    init_stopped_slots(&env, first, 4);
    place_stopped_vehicles(&env);
    free_map_env(&env);
    env = make_map_env(&map, 4, true);
    build_stopped_vehicle_candidates(&env);
    init_stopped_slots(&env, second, 4);
    place_stopped_vehicles(&env);
    for (int k = 0; k < 4; k++) {
        EXPECT_NEAR(first[k].sim_x, second[k].sim_x, 0.0f);
        EXPECT_NEAR(first[k].sim_y, second[k].sim_y, 0.0f);
        EXPECT_NEAR(first[k].sim_length, second[k].sim_length, 0.0f);
    }
    free_map_env(&env);
    return 0;
}

// The map file supplies lane lengths; an invalid one must abort instead of undersizing the candidate buffer.
static int test_invalid_lane_length_aborts_candidate_build(void) {
    float invalid_lengths_m[2] = {-400.0f, NAN};
    for (int k = 0; k < 2; k++) {
        fflush(stdout);
        pid_t pid = fork();
        if (pid == 0) {
            StoppedVehicleMap map;
            Drive env = make_map_env(&map, 1, true);
            map.roads[LANE_R].length = invalid_lengths_m[k];
            build_stopped_vehicle_candidates(&env);
            _exit(0);
        }
        int status = 0;
        waitpid(pid, &status, 0);
        EXPECT_TRUE(WIFEXITED(status));
        EXPECT_EQ_INT(WEXITSTATUS(status), EXIT_FAILURE);
    }
    return 0;
}

// Static slots run co-sim partners, scripted pedestrians, then parked vehicles; a parked vehicle only moves on reset.
static int check_env_keeps_parked_vehicles_behind_pedestrian_slots(const char *map_path, bool left_hand_traffic) {
    Drive env = drive_test_env_config(map_path, SIMULATION_MODE_GIGAFLOW, TOWN_POLICY_AGENTS, 0);
    env.scripted_pedestrian_slots = TOWN_PEDESTRIAN_SLOTS;
    env.stopped_vehicle_count = TOWN_PARKED_VEHICLES;
    env.stopped_vehicle_stop_line_clearance_m = 40.0f;
    env.stopped_vehicle_branch_clearance_m = 20.0f;
    env.stopped_vehicle_edge_margin_m = 0.3f;
    env.stopped_vehicle_traffic_side = TRAFFIC_SIDE_AUTO;
    env.scenario_length = 400;
    allocate(&env);
    c_reset(&env);
    EXPECT_TRUE(env.stopped_vehicle_left_hand_traffic == left_hand_traffic);
    int first_idx = TOWN_POLICY_AGENTS + TOWN_PEDESTRIAN_SLOTS;
    EXPECT_EQ_INT(env.stopped_vehicle_first_agent_idx, first_idx);
    EXPECT_EQ_INT(env.num_total_agents, first_idx + TOWN_PARKED_VEHICLES);
    EXPECT_EQ_INT(env.static_agent_count, TOWN_PEDESTRIAN_SLOTS + TOWN_PARKED_VEHICLES);
    for (int k = 0; k < TOWN_PEDESTRIAN_SLOTS; k++) {
        EXPECT_EQ_INT(env.pedestrians[k].agent_idx, TOWN_POLICY_AGENTS + k);
    }
    float placed_x[TOWN_PARKED_VEHICLES];
    float placed_y[TOWN_PARKED_VEHICLES];
    for (int k = 0; k < TOWN_PARKED_VEHICLES; k++) {
        const Agent *vehicle = &env.agents[first_idx + k];
        EXPECT_EQ_INT(env.static_agent_indices[TOWN_PEDESTRIAN_SLOTS + k], first_idx + k);
        EXPECT_EQ_INT(vehicle->sim_valid, 1);
        EXPECT_EQ_INT(vehicle->type, VEHICLE);
        EXPECT_NEAR(vehicle->seconds_stopped, MAX_STOPPED_SECONDS, 1e-6f);
        placed_x[k] = vehicle->sim_x;
        placed_y[k] = vehicle->sim_y;
    }
    for (int t = 0; t < TOWN_STEPS; t++) {
        drive_set_neutral_actions(&env);
        c_step(&env);
    }
    for (int k = 0; k < TOWN_PARKED_VEHICLES; k++) {
        EXPECT_EQ_INT(env.agents[first_idx + k].sim_valid, 1);
        EXPECT_NEAR(env.agents[first_idx + k].sim_x, placed_x[k], 0.0f);
        EXPECT_NEAR(env.agents[first_idx + k].sim_y, placed_y[k], 0.0f);
    }
    c_reset(&env);
    int moved_count = 0;
    for (int k = 0; k < TOWN_PARKED_VEHICLES; k++) {
        EXPECT_EQ_INT(env.agents[first_idx + k].sim_valid, 1);
        moved_count += env.agents[first_idx + k].sim_x != placed_x[k] || env.agents[first_idx + k].sim_y != placed_y[k];
    }
    EXPECT_TRUE(moved_count > 0);
    free_allocated(&env);
    return 0;
}

static int test_env_keeps_parked_vehicles_left_hand_town01(void) {
    return check_env_keeps_parked_vehicles_behind_pedestrian_slots(LEFT_HAND_TOWN01_MAP, true);
}

static int test_env_keeps_parked_vehicles_right_hand_town01(void) {
    return check_env_keeps_parked_vehicles_behind_pedestrian_slots(RIGHT_HAND_TOWN01_MAP, false);
}

int main(void) {
    int failures = 0;
    RUN_TEST(test_disabled_builds_nothing_and_keeps_rng);
    RUN_TEST(test_candidates_on_curb_side_lanes_left_hand);
    RUN_TEST(test_candidates_on_curb_side_lanes_right_hand);
    RUN_TEST(test_placement_shifts_curbward_left_hand);
    RUN_TEST(test_placement_shifts_curbward_right_hand);
    RUN_TEST(test_auto_traffic_side_follows_opposing_lanes);
    RUN_TEST(test_auto_traffic_side_without_opposing_lanes_aborts);
    RUN_TEST(test_placement_is_deterministic_per_seed);
    RUN_TEST(test_invalid_lane_length_aborts_candidate_build);
    RUN_TEST(test_env_keeps_parked_vehicles_left_hand_town01);
    RUN_TEST(test_env_keeps_parked_vehicles_right_hand_town01);
    return test_summary(failures);
}
