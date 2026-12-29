#include "include/drive_fixture.h"
#include "include/test.h"

#include <sys/wait.h>
#include <unistd.h>

// Eastbound lanes stop at x = 0 on the west border of an intersection area (left is +y). From the north kerb:
// oncoming lane, B, A (two lights on one stop line), a 3 m island, C, a shoulder lane without a light, south kerb
#define AREA_TEST_STATE_COUNT 16
#define AREA_TEST_MAX_POINT_COUNT 8
#define AREA_TEST_LANE_WIDTH_M 3.5f
#define AREA_TEST_SHOULDER_WIDTH_M 2.0f
#define AREA_TEST_HALF_LENGTH_M 2.0f // drive_test_agent is 4 m long: front edge = center + 2 m along its heading
#define AREA_TEST_FRONT_PAST_LINE_M 0.5f
#define AREA_TEST_LANE_REACH_M 40.0f
#define AREA_TEST_TURN_REACH_M 10.0f
#define AREA_TEST_ONCOMING_Y_M 5.25f
#define AREA_TEST_LANE_B_Y_M 1.75f
#define AREA_TEST_LANE_A_Y_M -1.75f
#define AREA_TEST_ISLAND_Y_M -5.0f
#define AREA_TEST_LANE_C_Y_M -8.25f
#define AREA_TEST_SHOULDER_Y_M -11.0f
#define AREA_TEST_NORTH_KERB_Y_M 7.35f // 0.35 m past the oncoming lane
#define AREA_TEST_SOUTH_KERB_Y_M -12.35f
#define AREA_TEST_AREA_NORTH_Y_M 7.5f
#define AREA_TEST_AREA_SOUTH_Y_M -12.5f
#define AREA_TEST_AREA_EAST_X_M 30.0f
#define AREA_TEST_CHANNEL_Y_M -10.0f // the channel scene's area ends at C's right end
#define AREA_TEST_NOSE_X_M 14.35f
#define AREA_TEST_FAR_M 100.0f
#define AREA_TEST_FAR_OUTSIDE_X_M 1e20f // finite, but no grid cell index fits an int there
#define AREA_TEST_OTHER_LEVEL_Z_M 10.0f
#define AREA_TEST_BASE_PIECE_COUNT 7
#define AREA_TEST_STRAIGHT_PIECE_COUNT 9
#define AREA_TEST_GEOMETRY_TOLERANCE_M 1e-3f
#define AREA_TEST_MAP_AGENT_COUNT 8
#define AREA_TEST_MAP_STEP_COUNT 30

enum {
    LANE_A_IN,
    LANE_A_OUT,
    LANE_A_TURN,
    LANE_B_IN,
    LANE_B_OUT,
    LANE_C_IN,
    LANE_C_OUT,
    LANE_SHOULDER,
    LANE_ONCOMING,
    KERB_NORTH,
    KERB_SOUTH,
    KERB_NOSE,
    AREA, // last, so a scene without it passes AREA as its road count
    AREA_TEST_ROAD_COUNT
};
enum {
    LIGHT_A,
    LIGHT_A_TURN,
    LIGHT_B,
    LIGHT_C,
    AREA_TEST_LIGHT_COUNT
};
// lights sharing a stop line share a red-light line
enum {
    LINE_A,
    LINE_B,
    LINE_C,
    AREA_TEST_LINE_COUNT
};

static float road_x[AREA_TEST_ROAD_COUNT][AREA_TEST_MAX_POINT_COUNT];
static float road_y[AREA_TEST_ROAD_COUNT][AREA_TEST_MAX_POINT_COUNT];
static float road_z[AREA_TEST_ROAD_COUNT][AREA_TEST_MAX_POINT_COUNT];
static float road_headings[AREA_TEST_ROAD_COUNT][AREA_TEST_MAX_POINT_COUNT];
static float road_widths[AREA_TEST_ROAD_COUNT][AREA_TEST_MAX_POINT_COUNT];
static int lane_a_in_exits[2] = {LANE_A_OUT, LANE_A_TURN};
static int lane_a_out_entries[1] = {LANE_A_IN};
static int lane_b_in_exits[1] = {LANE_B_OUT};
static int lane_b_out_entries[1] = {LANE_B_IN};
static int lane_c_in_exits[1] = {LANE_C_OUT};
static int lane_c_out_entries[1] = {LANE_C_IN};
static int light_lanes[AREA_TEST_LIGHT_COUNT][1];
static int light_states[AREA_TEST_LIGHT_COUNT][AREA_TEST_STATE_COUNT];
static RoadMapElement roads[AREA_TEST_ROAD_COUNT];
static TrafficControlElement lights[AREA_TEST_LIGHT_COUNT];
static char area_test_map_name[] = "intersection-area-line-test";

static void set_road(int road_idx, int type, int point_count, const float points_xy[][2]) {
    RoadMapElement *road = &roads[road_idx];
    *road = (RoadMapElement) {0};
    road->type = type;
    road->segment_size = point_count;
    road->x = road_x[road_idx];
    road->y = road_y[road_idx];
    road->z = road_z[road_idx];
    road->headings = road_headings[road_idx];
    road->widths = road_widths[road_idx];
    for (int p = 0; p < point_count; p++) {
        int next_idx = p + 1 < point_count ? p + 1 : p;
        int prev_idx = p + 1 < point_count ? p : p - 1;
        road->x[p] = points_xy[p][0];
        road->y[p] = points_xy[p][1];
        road->z[p] = 0.0f;
        road->headings[p]
            = atan2f(points_xy[next_idx][1] - points_xy[prev_idx][1], points_xy[next_idx][0] - points_xy[prev_idx][0]);
        road->widths[p] = AREA_TEST_LANE_WIDTH_M;
    }
}

static void set_line(int road_idx, int type, float start_x, float start_y, float end_x, float end_y) {
    float points_xy[2][2] = {{start_x, start_y}, {end_x, end_y}};
    set_road(road_idx, type, 2, points_xy);
}

static void set_area(int point_count, const float points_xy[][2]) {
    set_road(AREA, MISC_INTERSECTION_AREA, point_count, points_xy);
}

static void set_light_state(int light_idx, int state) {
    for (int t = 0; t < AREA_TEST_STATE_COUNT; t++) {
        light_states[light_idx][t] = state;
    }
}

// eastbound light, its stop line across x from right_y up to left_y
static void set_light(int light_idx, float x, float right_y, float left_y, int controlled_lane_idx) {
    TrafficControlElement *light = &lights[light_idx];
    *light = (TrafficControlElement) {0};
    light->type = TRAFFIC_CONTROL_TYPE_TRAFFIC_LIGHT;
    light->stop_line[0] = x;
    light->stop_line[1] = right_y;
    light->stop_line[3] = x;
    light->stop_line[4] = left_y;
    light->state_size = AREA_TEST_STATE_COUNT;
    light->states = light_states[light_idx];
    light_lanes[light_idx][0] = controlled_lane_idx;
    light->num_controlled_lanes = 1;
    light->controlled_lanes = light_lanes[light_idx];
    light->junction_id = -1;
    light->phase_idx = -1;
    set_light_state(light_idx, TRAFFIC_CONTROL_STATE_GREEN);
}

static void set_lane_light(int light_idx, float x, float lane_y_m, int controlled_lane_idx) {
    float half_width_m = 0.5f * AREA_TEST_LANE_WIDTH_M;
    set_light(light_idx, x, lane_y_m - half_width_m, lane_y_m + half_width_m, controlled_lane_idx);
}

static void lay_scene(void) {
    float reach_m = AREA_TEST_LANE_REACH_M;
    float area_points_xy[4][2] = {
        {0.0f, AREA_TEST_AREA_NORTH_Y_M},
        {0.0f, AREA_TEST_AREA_SOUTH_Y_M},
        {AREA_TEST_AREA_EAST_X_M, AREA_TEST_AREA_SOUTH_Y_M},
        {AREA_TEST_AREA_EAST_X_M, AREA_TEST_AREA_NORTH_Y_M},
    };
    set_line(LANE_A_IN, LANE_SURFACE_STREET, -reach_m, AREA_TEST_LANE_A_Y_M, 0.0f, AREA_TEST_LANE_A_Y_M);
    set_line(LANE_A_OUT, LANE_SURFACE_STREET, 0.0f, AREA_TEST_LANE_A_Y_M, reach_m, AREA_TEST_LANE_A_Y_M);
    set_line(
        LANE_A_TURN,
        LANE_SURFACE_STREET,
        0.0f,
        AREA_TEST_LANE_A_Y_M,
        AREA_TEST_TURN_REACH_M,
        AREA_TEST_LANE_A_Y_M + AREA_TEST_TURN_REACH_M);
    set_line(LANE_B_IN, LANE_SURFACE_STREET, -reach_m, AREA_TEST_LANE_B_Y_M, 0.0f, AREA_TEST_LANE_B_Y_M);
    set_line(LANE_B_OUT, LANE_SURFACE_STREET, 0.0f, AREA_TEST_LANE_B_Y_M, reach_m, AREA_TEST_LANE_B_Y_M);
    set_line(LANE_C_IN, LANE_SURFACE_STREET, -reach_m, AREA_TEST_LANE_C_Y_M, 0.0f, AREA_TEST_LANE_C_Y_M);
    set_line(LANE_C_OUT, LANE_SURFACE_STREET, 0.0f, AREA_TEST_LANE_C_Y_M, reach_m, AREA_TEST_LANE_C_Y_M);
    set_line(LANE_SHOULDER, LANE_SURFACE_STREET, -reach_m, AREA_TEST_SHOULDER_Y_M, reach_m, AREA_TEST_SHOULDER_Y_M);
    set_line(LANE_ONCOMING, LANE_SURFACE_STREET, reach_m, AREA_TEST_ONCOMING_Y_M, -reach_m, AREA_TEST_ONCOMING_Y_M);
    set_line(KERB_NORTH, ROAD_EDGE_BOUNDARY, -reach_m, AREA_TEST_NORTH_KERB_Y_M, reach_m, AREA_TEST_NORTH_KERB_Y_M);
    set_line(KERB_SOUTH, ROAD_EDGE_BOUNDARY, -reach_m, AREA_TEST_SOUTH_KERB_Y_M, reach_m, AREA_TEST_SOUTH_KERB_Y_M);
    set_line(KERB_NOSE, ROAD_EDGE_BOUNDARY, AREA_TEST_FAR_M, -reach_m, AREA_TEST_FAR_M, -AREA_TEST_FAR_M);
    set_area(4, area_points_xy);
    roads[LANE_SHOULDER].widths[0] = roads[LANE_SHOULDER].widths[1] = AREA_TEST_SHOULDER_WIDTH_M;
    roads[LANE_A_IN].exit_lanes = lane_a_in_exits;
    roads[LANE_A_IN].num_exits = 2;
    roads[LANE_A_OUT].entry_lanes = lane_a_out_entries;
    roads[LANE_A_OUT].num_entries = 1;
    roads[LANE_A_TURN].entry_lanes = lane_a_out_entries;
    roads[LANE_A_TURN].num_entries = 1;
    roads[LANE_B_IN].exit_lanes = lane_b_in_exits;
    roads[LANE_B_IN].num_exits = 1;
    roads[LANE_B_OUT].entry_lanes = lane_b_out_entries;
    roads[LANE_B_OUT].num_entries = 1;
    roads[LANE_C_IN].exit_lanes = lane_c_in_exits;
    roads[LANE_C_IN].num_exits = 1;
    roads[LANE_C_OUT].entry_lanes = lane_c_out_entries;
    roads[LANE_C_OUT].num_entries = 1;
    set_lane_light(LIGHT_A, 0.0f, AREA_TEST_LANE_A_Y_M, LANE_A_OUT);
    set_lane_light(LIGHT_A_TURN, 0.0f, AREA_TEST_LANE_A_Y_M, LANE_A_TURN);
    set_lane_light(LIGHT_B, 0.0f, AREA_TEST_LANE_B_Y_M, LANE_B_OUT);
    set_lane_light(LIGHT_C, 0.0f, AREA_TEST_LANE_C_Y_M, LANE_C_OUT);
}

// the area ends at C's right end and its south border runs on east, where a kerb nose meets it 14.35 m in
static void lay_channel_scene(float nose_x) {
    float area_points_xy[4][2] = {
        {0.0f, AREA_TEST_AREA_NORTH_Y_M},
        {0.0f, AREA_TEST_CHANNEL_Y_M},
        {AREA_TEST_AREA_EAST_X_M, AREA_TEST_CHANNEL_Y_M},
        {AREA_TEST_AREA_EAST_X_M, AREA_TEST_AREA_NORTH_Y_M},
    };
    lay_scene();
    set_area(4, area_points_xy);
    set_line(KERB_NOSE, ROAD_EDGE_BOUNDARY, nose_x, AREA_TEST_CHANNEL_Y_M, nose_x, -AREA_TEST_LANE_REACH_M);
}

// the first road_count roads and light_count lights of the scene
static Drive area_test_env(int road_count, int light_count) {
    Drive env = {0};
    env.map_name = area_test_map_name;
    env.road_elements = roads;
    env.num_road_elements = road_count;
    env.traffic_elements = lights;
    env.num_traffic_elements = light_count;
    env.timestep = 5;
    env.obs_lane_stride = 1;
    env.obs_boundary_stride = 1;
    env.red_light_intersection_area_lines = 1;
    init_grid_map(&env);
    init_red_light_lateral_ranges(&env);
    build_red_light_lines(&env);
    return env;
}

static void free_area_test_env(Drive *env) {
    free_red_light_lines(&env->red_light_lines);
    free_grid_map(env->grid_map);
    for (int road_idx = 0; road_idx < env->num_road_elements; road_idx++) {
        free(env->road_elements[road_idx].observation_segments);
        env->road_elements[road_idx].observation_segments = NULL;
    }
}

static bool heading_agent_flags(Drive *env, float x, float y, float heading, int lane_idx) {
    Agent agent = drive_test_agent(x, y, heading);
    agent.current_lane_idx = lane_idx;
    env->agents = &agent;
    return check_red_light_violation(env, 0);
}

// eastbound with its front edge 0.5 m past x = 0; lane_idx -1 = no lane
static bool crossing_flags(Drive *env, float y, int lane_idx) {
    float center_x = AREA_TEST_FRONT_PAST_LINE_M - AREA_TEST_HALF_LENGTH_M;
    return heading_agent_flags(env, center_x, y, 0.0f, lane_idx);
}

static int expect_piece(
    const Drive *env,
    int piece_idx,
    float mid_x,
    float mid_y,
    float half_len_m,
    float enter_heading) {
    const RedLightLinePiece *piece = &env->red_light_lines.pieces[piece_idx];
    EXPECT_NEAR(piece->frame.mid_x, mid_x, AREA_TEST_GEOMETRY_TOLERANCE_M);
    EXPECT_NEAR(piece->frame.mid_y, mid_y, AREA_TEST_GEOMETRY_TOLERANCE_M);
    EXPECT_NEAR(piece->frame.half_len, half_len_m, AREA_TEST_GEOMETRY_TOLERANCE_M);
    EXPECT_NEAR(piece->frame.along_x, cosf(enter_heading), AREA_TEST_GEOMETRY_TOLERANCE_M);
    EXPECT_NEAR(piece->frame.along_y, sinf(enter_heading), AREA_TEST_GEOMETRY_TOLERANCE_M);
    EXPECT_NEAR(compute_heading_diff(piece->enter_heading, enter_heading), 0.0f, AREA_TEST_GEOMETRY_TOLERANCE_M);
    return 0;
}

// A: its stop line, the island up to C. B: its stop line, the oncoming lane. C: its stop line, the island, the shoulder
static int expect_base_pieces(const Drive *env) {
    const RedLightLines *lines = &env->red_light_lines;
    int expected_piece_offsets[AREA_TEST_LINE_COUNT + 1] = {0, 2, 4, AREA_TEST_BASE_PIECE_COUNT};
    int expected_light_offsets[AREA_TEST_LINE_COUNT + 1] = {0, 2, 3, 4};
    EXPECT_EQ_INT(lines->line_count, AREA_TEST_LINE_COUNT);
    EXPECT_EQ_INT(lines->piece_count, AREA_TEST_BASE_PIECE_COUNT);
    for (int line_idx = 0; line_idx <= AREA_TEST_LINE_COUNT; line_idx++) {
        EXPECT_EQ_INT(lines->line_piece_offsets[line_idx], expected_piece_offsets[line_idx]);
        EXPECT_EQ_INT(lines->line_light_offsets[line_idx], expected_light_offsets[line_idx]);
    }
    EXPECT_EQ_INT(expect_piece(env, 0, 0.0f, AREA_TEST_LANE_A_Y_M, 1.75f, 0.0f), 0);
    EXPECT_EQ_INT(expect_piece(env, 1, 0.0f, AREA_TEST_ISLAND_Y_M, 1.5f, 0.0f), 0);
    EXPECT_EQ_INT(expect_piece(env, 2, 0.0f, AREA_TEST_LANE_B_Y_M, 1.75f, 0.0f), 0);
    EXPECT_EQ_INT(expect_piece(env, 3, 0.0f, AREA_TEST_ONCOMING_Y_M, 1.75f, 0.0f), 0);
    EXPECT_EQ_INT(expect_piece(env, 4, 0.0f, AREA_TEST_LANE_C_Y_M, 1.75f, 0.0f), 0);
    EXPECT_EQ_INT(expect_piece(env, 5, 0.0f, AREA_TEST_ISLAND_Y_M, 1.5f, 0.0f), 0);
    EXPECT_EQ_INT(expect_piece(env, 6, 0.0f, AREA_TEST_SHOULDER_Y_M, 1.0f, 0.0f), 0);
    return 0;
}

static int test_border_closes_the_road_between_stop_lines_and_up_to_the_kerbs(void) {
    lay_scene();
    Drive env = area_test_env(AREA_TEST_ROAD_COUNT, AREA_TEST_LIGHT_COUNT);
    EXPECT_EQ_INT(expect_base_pieces(&env), 0);
    free_area_test_env(&env);
    return 0;
}

static int test_piece_between_stop_lines_answers_to_both(void) {
    lay_scene();
    Drive env = area_test_env(AREA_TEST_ROAD_COUNT, AREA_TEST_LIGHT_COUNT);
    set_light_state(LIGHT_B, TRAFFIC_CONTROL_STATE_RED);
    EXPECT_FALSE(crossing_flags(&env, AREA_TEST_ISLAND_Y_M, -1));
    set_light_state(LIGHT_A_TURN, TRAFFIC_CONTROL_STATE_RED);
    EXPECT_TRUE(crossing_flags(&env, AREA_TEST_ISLAND_Y_M, -1));
    set_light_state(LIGHT_A_TURN, TRAFFIC_CONTROL_STATE_GREEN);
    set_light_state(LIGHT_C, TRAFFIC_CONTROL_STATE_RED);
    EXPECT_TRUE(crossing_flags(&env, AREA_TEST_ISLAND_Y_M, -1));
    free_area_test_env(&env);
    return 0;
}

static int test_piece_up_to_a_kerb_answers_to_its_stop_line(void) {
    lay_scene();
    Drive env = area_test_env(AREA_TEST_ROAD_COUNT, AREA_TEST_LIGHT_COUNT);
    set_light_state(LIGHT_A, TRAFFIC_CONTROL_STATE_RED);
    EXPECT_FALSE(crossing_flags(&env, AREA_TEST_ONCOMING_Y_M, -1));
    EXPECT_FALSE(crossing_flags(&env, AREA_TEST_SHOULDER_Y_M, -1));
    set_light_state(LIGHT_B, TRAFFIC_CONTROL_STATE_RED);
    EXPECT_TRUE(crossing_flags(&env, AREA_TEST_ONCOMING_Y_M, -1));
    EXPECT_FALSE(crossing_flags(&env, AREA_TEST_SHOULDER_Y_M, -1));
    set_light_state(LIGHT_C, TRAFFIC_CONTROL_STATE_RED);
    EXPECT_TRUE(crossing_flags(&env, AREA_TEST_SHOULDER_Y_M, -1));
    free_area_test_env(&env);
    return 0;
}

static int test_border_followed_around_a_corner_into_the_area(void) {
    lay_channel_scene(AREA_TEST_NOSE_X_M);
    Drive env = area_test_env(AREA_TEST_ROAD_COUNT, AREA_TEST_LIGHT_COUNT);
    EXPECT_EQ_INT(env.red_light_lines.piece_count, AREA_TEST_BASE_PIECE_COUNT);
    // C's right end: east along the area's south border up to the nose, entered northwards
    EXPECT_EQ_INT(expect_piece(&env, 6, 7.0f, AREA_TEST_CHANNEL_Y_M, 7.0f, (float) M_PI / 2.0f), 0);
    set_light_state(LIGHT_A, TRAFFIC_CONTROL_STATE_RED);
    EXPECT_FALSE(heading_agent_flags(&env, 7.0f, AREA_TEST_CHANNEL_Y_M, (float) M_PI / 2.0f, -1));
    set_light_state(LIGHT_C, TRAFFIC_CONTROL_STATE_RED);
    EXPECT_TRUE(heading_agent_flags(&env, 7.0f, AREA_TEST_CHANNEL_Y_M, (float) M_PI / 2.0f, -1));
    EXPECT_FALSE(heading_agent_flags(&env, 7.0f, AREA_TEST_CHANNEL_Y_M, -(float) M_PI / 2.0f, -1));
    EXPECT_FALSE(heading_agent_flags(&env, AREA_TEST_NOSE_X_M + 0.5f, AREA_TEST_CHANNEL_Y_M, (float) M_PI / 2.0f, -1));
    free_area_test_env(&env);
    return 0;
}

static int test_border_followed_around_a_corner_against_its_point_order(void) {
    // clockwise: from C's right end the border runs on against the point order, past the corner point
    float area_points_xy[4][2] = {
        {AREA_TEST_AREA_EAST_X_M, AREA_TEST_AREA_NORTH_Y_M},
        {AREA_TEST_AREA_EAST_X_M, AREA_TEST_CHANNEL_Y_M},
        {0.0f, AREA_TEST_CHANNEL_Y_M},
        {0.0f, AREA_TEST_AREA_NORTH_Y_M},
    };
    lay_channel_scene(AREA_TEST_NOSE_X_M);
    set_area(4, area_points_xy);
    Drive env = area_test_env(AREA_TEST_ROAD_COUNT, AREA_TEST_LIGHT_COUNT);
    EXPECT_EQ_INT(env.red_light_lines.piece_count, AREA_TEST_BASE_PIECE_COUNT);
    EXPECT_EQ_INT(expect_piece(&env, 6, 7.0f, AREA_TEST_CHANNEL_Y_M, 7.0f, (float) M_PI / 2.0f), 0);
    free_area_test_env(&env);
    return 0;
}

static int test_border_followed_no_further_than_the_extension(void) {
    lay_channel_scene(AREA_TEST_FAR_M);
    Drive env = area_test_env(AREA_TEST_ROAD_COUNT, AREA_TEST_LIGHT_COUNT);
    float half_reach_m = 0.5f * RED_LIGHT_LATERAL_EXTENSION_M;
    EXPECT_EQ_INT(expect_piece(&env, 6, half_reach_m, AREA_TEST_CHANNEL_Y_M, half_reach_m, (float) M_PI / 2.0f), 0);
    free_area_test_env(&env);
    return 0;
}

static int test_stop_line_off_any_area_extends_straight_to_the_kerbs(void) {
    lay_scene();
    Drive env = area_test_env(AREA, AREA_TEST_LIGHT_COUNT);
    EXPECT_EQ_INT(env.red_light_lines.line_count, AREA_TEST_LINE_COUNT);
    EXPECT_EQ_INT(env.red_light_lines.piece_count, AREA_TEST_STRAIGHT_PIECE_COUNT);
    // B's left end at y 3.5 up to the north kerb
    float left_reach_m = AREA_TEST_NORTH_KERB_Y_M - 3.5f;
    EXPECT_EQ_INT(expect_piece(&env, 4, 0.0f, 3.5f + 0.5f * left_reach_m, 0.5f * left_reach_m, 0.0f), 0);
    set_light_state(LIGHT_B, TRAFFIC_CONTROL_STATE_RED);
    // B's right extension runs over A's stop line and the island
    EXPECT_TRUE(crossing_flags(&env, AREA_TEST_ISLAND_Y_M, -1));
    EXPECT_TRUE(crossing_flags(&env, AREA_TEST_NORTH_KERB_Y_M - 0.1f, -1));
    EXPECT_FALSE(crossing_flags(&env, AREA_TEST_NORTH_KERB_Y_M + 0.1f, -1));
    EXPECT_FALSE(crossing_flags(&env, AREA_TEST_SOUTH_KERB_Y_M - 0.1f, -1));
    free_area_test_env(&env);
    return 0;
}

static int test_straight_extension_no_further_than_the_extension(void) {
    lay_scene();
    roads[KERB_NORTH].type = ROAD_LINE_SOLID_SINGLE_WHITE;
    Drive env = area_test_env(AREA, AREA_TEST_LIGHT_COUNT);
    set_light_state(LIGHT_B, TRAFFIC_CONTROL_STATE_RED);
    // 15 m past B's left end at y 3.5
    EXPECT_TRUE(crossing_flags(&env, 18.0f, -1));
    EXPECT_FALSE(crossing_flags(&env, 19.0f, -1));
    free_area_test_env(&env);
    return 0;
}

static int test_stop_line_ending_on_a_kerb_not_extended_past_it(void) {
    lay_scene();
    // B's stop line runs 0.2 m past the north kerb
    set_light(LIGHT_B, 0.0f, 0.0f, AREA_TEST_NORTH_KERB_Y_M + 0.2f, LANE_B_OUT);
    Drive env = area_test_env(AREA, AREA_TEST_LIGHT_COUNT);
    EXPECT_EQ_INT(env.red_light_lines.piece_count, AREA_TEST_STRAIGHT_PIECE_COUNT - 1);
    set_light_state(LIGHT_B, TRAFFIC_CONTROL_STATE_RED);
    EXPECT_FALSE(crossing_flags(&env, AREA_TEST_NORTH_KERB_Y_M + 1.0f, -1));
    free_area_test_env(&env);
    return 0;
}

static int test_stop_line_within_half_a_metre_of_the_border_lies_on_it(void) {
    lay_scene();
    set_lane_light(LIGHT_C, -0.4f, AREA_TEST_LANE_C_Y_M, LANE_C_OUT);
    Drive env = area_test_env(AREA_TEST_ROAD_COUNT, AREA_TEST_LIGHT_COUNT);
    EXPECT_EQ_INT(expect_piece(&env, 1, 0.0f, AREA_TEST_ISLAND_Y_M, 1.5f, 0.0f), 0);
    EXPECT_EQ_INT(expect_piece(&env, 6, 0.0f, AREA_TEST_SHOULDER_Y_M, 1.0f, 0.0f), 0);
    free_area_test_env(&env);
    // further back C extends straight, and the border past A's right end runs on to the shoulder's far edge
    set_lane_light(LIGHT_C, -0.6f, AREA_TEST_LANE_C_Y_M, LANE_C_OUT);
    env = area_test_env(AREA_TEST_ROAD_COUNT, AREA_TEST_LIGHT_COUNT);
    EXPECT_EQ_INT(expect_piece(&env, 1, 0.0f, -7.75f, 4.25f, 0.0f), 0);
    float right_reach_m = -10.0f - AREA_TEST_SOUTH_KERB_Y_M;
    EXPECT_EQ_INT(expect_piece(&env, 6, -0.6f, -10.0f - 0.5f * right_reach_m, 0.5f * right_reach_m, 0.0f), 0);
    free_area_test_env(&env);
    return 0;
}

static int test_area_on_another_level_ignored(void) {
    lay_scene();
    for (int p = 0; p < roads[AREA].segment_size; p++) {
        roads[AREA].z[p] = AREA_TEST_OTHER_LEVEL_Z_M;
    }
    Drive env = area_test_env(AREA_TEST_ROAD_COUNT, AREA_TEST_LIGHT_COUNT);
    EXPECT_EQ_INT(env.red_light_lines.piece_count, AREA_TEST_STRAIGHT_PIECE_COUNT);
    free_area_test_env(&env);
    return 0;
}

static int test_kerb_on_another_level_ignored(void) {
    lay_scene();
    roads[KERB_NORTH].z[0] = roads[KERB_NORTH].z[1] = AREA_TEST_OTHER_LEVEL_Z_M;
    Drive env = area_test_env(AREA, AREA_TEST_LIGHT_COUNT);
    set_light_state(LIGHT_B, TRAFFIC_CONTROL_STATE_RED);
    EXPECT_TRUE(crossing_flags(&env, AREA_TEST_NORTH_KERB_Y_M + 1.0f, -1));
    free_area_test_env(&env);
    return 0;
}

static int test_area_point_order_and_closing_point_do_not_matter(void) {
    // clockwise from the south-east corner, the first point repeated at the end
    float area_points_xy[5][2] = {
        {AREA_TEST_AREA_EAST_X_M, AREA_TEST_AREA_SOUTH_Y_M},
        {0.0f, AREA_TEST_AREA_SOUTH_Y_M},
        {0.0f, AREA_TEST_AREA_NORTH_Y_M},
        {AREA_TEST_AREA_EAST_X_M, AREA_TEST_AREA_NORTH_Y_M},
        {AREA_TEST_AREA_EAST_X_M, AREA_TEST_AREA_SOUTH_Y_M},
    };
    lay_scene();
    set_area(5, area_points_xy);
    Drive env = area_test_env(AREA_TEST_ROAD_COUNT, AREA_TEST_LIGHT_COUNT);
    EXPECT_EQ_INT(expect_base_pieces(&env), 0);
    free_area_test_env(&env);
    return 0;
}

static int test_lane_answers_to_any_red_light_it_follows(void) {
    lay_scene();
    Drive env = area_test_env(AREA_TEST_ROAD_COUNT, AREA_TEST_LIGHT_COUNT);
    set_light_state(LIGHT_B, TRAFFIC_CONTROL_STATE_RED);
    set_light_state(LIGHT_C, TRAFFIC_CONTROL_STATE_RED);
    EXPECT_FALSE(crossing_flags(&env, AREA_TEST_LANE_A_Y_M, LANE_A_IN));
    set_light_state(LIGHT_A_TURN, TRAFFIC_CONTROL_STATE_RED);
    EXPECT_TRUE(crossing_flags(&env, AREA_TEST_LANE_A_Y_M, LANE_A_IN));
    set_light_state(LIGHT_A_TURN, TRAFFIC_CONTROL_STATE_GREEN);
    set_light_state(LIGHT_A, TRAFFIC_CONTROL_STATE_RED);
    EXPECT_TRUE(crossing_flags(&env, AREA_TEST_LANE_A_Y_M, LANE_A_IN));
    free_area_test_env(&env);
    return 0;
}

static int test_lane_following_none_of_the_lights_not_flagged(void) {
    lay_scene();
    Drive env = area_test_env(AREA_TEST_ROAD_COUNT, AREA_TEST_LIGHT_COUNT);
    set_light_state(LIGHT_C, TRAFFIC_CONTROL_STATE_RED);
    // the shoulder lane runs across the piece past C's right end
    EXPECT_FALSE(crossing_flags(&env, AREA_TEST_SHOULDER_Y_M, LANE_SHOULDER));
    EXPECT_TRUE(crossing_flags(&env, AREA_TEST_SHOULDER_Y_M, -1));
    free_area_test_env(&env);
    return 0;
}

static int test_lane_crossing_a_straight_extension_keeps_to_its_lights(void) {
    lay_scene();
    Drive env = area_test_env(AREA, AREA_TEST_LIGHT_COUNT);
    set_light_state(LIGHT_B, TRAFFIC_CONTROL_STATE_RED);
    // B's right extension lies on A's stop line
    EXPECT_FALSE(crossing_flags(&env, AREA_TEST_LANE_A_Y_M, LANE_A_IN));
    EXPECT_TRUE(crossing_flags(&env, AREA_TEST_LANE_A_Y_M, -1));
    free_area_test_env(&env);
    return 0;
}

static int test_center_outside_its_lane_answers_to_any_red(void) {
    lay_scene();
    Drive env = area_test_env(AREA_TEST_ROAD_COUNT, AREA_TEST_LIGHT_COUNT);
    set_light_state(LIGHT_C, TRAFFIC_CONTROL_STATE_RED);
    // still assigned to A but over the island
    EXPECT_TRUE(crossing_flags(&env, AREA_TEST_ISLAND_Y_M, LANE_A_IN));
    roads[LANE_A_IN].widths[0] = roads[LANE_A_IN].widths[1] = 8.0f;
    EXPECT_FALSE(crossing_flags(&env, AREA_TEST_ISLAND_Y_M, LANE_A_IN));
    free_area_test_env(&env);
    return 0;
}

static int test_wrong_way_on_the_oncoming_lane_answers_to_any_red(void) {
    lay_scene();
    Drive env = area_test_env(AREA_TEST_ROAD_COUNT, AREA_TEST_LIGHT_COUNT);
    EXPECT_FALSE(crossing_flags(&env, AREA_TEST_ONCOMING_Y_M, LANE_ONCOMING));
    set_light_state(LIGHT_B, TRAFFIC_CONTROL_STATE_RED);
    EXPECT_TRUE(crossing_flags(&env, AREA_TEST_ONCOMING_Y_M, LANE_ONCOMING));
    free_area_test_env(&env);
    return 0;
}

static int test_car_leaving_over_a_piece_not_flagged(void) {
    lay_scene();
    Drive env = area_test_env(AREA_TEST_ROAD_COUNT, AREA_TEST_LIGHT_COUNT);
    set_light_state(LIGHT_B, TRAFFIC_CONTROL_STATE_RED);
    // westbound out of the area along the oncoming lane
    EXPECT_FALSE(heading_agent_flags(&env, 1.5f, AREA_TEST_ONCOMING_Y_M, (float) M_PI, LANE_ONCOMING));
    EXPECT_FALSE(heading_agent_flags(&env, 1.5f, AREA_TEST_ONCOMING_Y_M, (float) M_PI, -1));
    free_area_test_env(&env);
    return 0;
}

static int test_car_turned_away_from_the_light_heading_not_flagged(void) {
    lay_scene();
    // C's stop line skewed 45 degrees: crossed forwards by headings up to 90 degrees off the light's
    float mid_y = AREA_TEST_LANE_C_Y_M;
    float half_width_m = 0.5f * AREA_TEST_LANE_WIDTH_M;
    set_light(LIGHT_C, 0.0f, mid_y - half_width_m, mid_y + half_width_m, LANE_C_OUT);
    lights[LIGHT_C].stop_line[0] = -half_width_m;
    lights[LIGHT_C].stop_line[3] = half_width_m;
    set_light_state(LIGHT_C, TRAFFIC_CONTROL_STATE_RED);
    Drive env = area_test_env(AREA, AREA_TEST_LIGHT_COUNT);
    float across_heading = -(float) M_PI / 4.0f;
    float turned_heading = -100.0f * (float) M_PI / 180.0f;
    float back_m = AREA_TEST_HALF_LENGTH_M - AREA_TEST_FRONT_PAST_LINE_M;
    EXPECT_TRUE(heading_agent_flags(
        &env,
        -back_m * cosf(across_heading),
        mid_y - back_m * sinf(across_heading),
        across_heading,
        -1));
    EXPECT_FALSE(heading_agent_flags(
        &env,
        -back_m * cosf(turned_heading),
        mid_y - back_m * sinf(turned_heading),
        turned_heading,
        -1));
    free_area_test_env(&env);
    return 0;
}

static int test_two_stop_lines_crossed_at_once_judged_once(void) {
    lay_scene();
    Drive env = area_test_env(AREA_TEST_ROAD_COUNT, AREA_TEST_LIGHT_COUNT);
    set_light_state(LIGHT_B, TRAFFIC_CONTROL_STATE_RED);
    roads[LANE_A_IN].widths[0] = roads[LANE_A_IN].widths[1] = 4.0f;
    // on A's left edge, where A's stop line meets B's
    Agent agent = drive_test_agent(AREA_TEST_FRONT_PAST_LINE_M - AREA_TEST_HALF_LENGTH_M, 0.0f, 0.0f);
    agent.current_lane_idx = LANE_A_IN;
    env.agents = &agent;
    EXPECT_FALSE(check_red_light_violation(&env, 0));
    set_light_state(LIGHT_A, TRAFFIC_CONTROL_STATE_RED);
    EXPECT_TRUE(check_red_light_violation(&env, 0));
    EXPECT_FALSE(check_red_light_violation(&env, 0));
    free_area_test_env(&env);
    return 0;
}

static int test_light_without_a_state_at_the_step_not_red(void) {
    lay_scene();
    Drive env = area_test_env(AREA_TEST_ROAD_COUNT, AREA_TEST_LIGHT_COUNT);
    set_light_state(LIGHT_A, TRAFFIC_CONTROL_STATE_RED);
    env.timestep = AREA_TEST_STATE_COUNT;
    EXPECT_FALSE(crossing_flags(&env, AREA_TEST_LANE_A_Y_M, -1));
    free_area_test_env(&env);
    return 0;
}

static int test_one_violation_per_stay_on_a_line(void) {
    lay_scene();
    Drive env = area_test_env(AREA_TEST_ROAD_COUNT, AREA_TEST_LIGHT_COUNT);
    set_light_state(LIGHT_A, TRAFFIC_CONTROL_STATE_RED);
    Agent agent = drive_test_agent(AREA_TEST_FRONT_PAST_LINE_M - AREA_TEST_HALF_LENGTH_M, AREA_TEST_LANE_A_Y_M, 0.0f);
    agent.current_lane_idx = LANE_A_IN;
    env.agents = &agent;
    EXPECT_TRUE(check_red_light_violation(&env, 0));
    EXPECT_FALSE(check_red_light_violation(&env, 0));
    // sideways onto the island: still on A's line, over its piece up to C
    agent.sim_y = AREA_TEST_ISLAND_Y_M;
    EXPECT_FALSE(check_red_light_violation(&env, 0));
    EXPECT_EQ_INT(agent.red_light_latched_idx, LINE_A);
    // rear 3 m past the line: footprint off it, re-armed
    agent.sim_x = 7.0f - AREA_TEST_HALF_LENGTH_M;
    EXPECT_FALSE(check_red_light_violation(&env, 0));
    EXPECT_EQ_INT(agent.red_light_latched_idx, -1);
    agent.sim_x = AREA_TEST_FRONT_PAST_LINE_M - AREA_TEST_HALF_LENGTH_M;
    EXPECT_TRUE(check_red_light_violation(&env, 0));
    free_area_test_env(&env);
    return 0;
}

static int test_staying_on_a_line_through_a_green_not_counted_again(void) {
    lay_scene();
    Drive env = area_test_env(AREA_TEST_ROAD_COUNT, AREA_TEST_LIGHT_COUNT);
    set_light_state(LIGHT_A, TRAFFIC_CONTROL_STATE_RED);
    Agent agent = drive_test_agent(AREA_TEST_FRONT_PAST_LINE_M - AREA_TEST_HALF_LENGTH_M, AREA_TEST_LANE_A_Y_M, 0.0f);
    agent.current_lane_idx = LANE_A_IN;
    env.agents = &agent;
    EXPECT_TRUE(check_red_light_violation(&env, 0));
    set_light_state(LIGHT_A, TRAFFIC_CONTROL_STATE_GREEN);
    EXPECT_FALSE(check_red_light_violation(&env, 0));
    set_light_state(LIGHT_A, TRAFFIC_CONTROL_STATE_RED);
    EXPECT_FALSE(check_red_light_violation(&env, 0));
    EXPECT_EQ_INT(agent.red_light_latched_idx, LINE_A);
    free_area_test_env(&env);
    return 0;
}

static int test_latch_moves_to_another_red_line_without_a_second_count(void) {
    lay_scene();
    Drive env = area_test_env(AREA_TEST_ROAD_COUNT, AREA_TEST_LIGHT_COUNT);
    set_light_state(LIGHT_A, TRAFFIC_CONTROL_STATE_RED);
    set_light_state(LIGHT_B, TRAFFIC_CONTROL_STATE_RED);
    Agent agent = drive_test_agent(AREA_TEST_FRONT_PAST_LINE_M - AREA_TEST_HALF_LENGTH_M, AREA_TEST_LANE_A_Y_M, 0.0f);
    agent.current_lane_idx = -1;
    env.agents = &agent;
    EXPECT_TRUE(check_red_light_violation(&env, 0));
    EXPECT_EQ_INT(agent.red_light_latched_idx, LINE_A);
    agent.sim_y = AREA_TEST_LANE_B_Y_M;
    EXPECT_FALSE(check_red_light_violation(&env, 0));
    EXPECT_EQ_INT(agent.red_light_latched_idx, LINE_B);
    free_area_test_env(&env);
    return 0;
}

static int test_spawn_probe_counts_yellow(void) {
    lay_scene();
    Drive env = area_test_env(AREA_TEST_ROAD_COUNT, AREA_TEST_LIGHT_COUNT);
    set_light_state(LIGHT_A, TRAFFIC_CONTROL_STATE_YELLOW);
    Agent agent = drive_test_agent(AREA_TEST_FRONT_PAST_LINE_M - AREA_TEST_HALF_LENGTH_M, AREA_TEST_LANE_A_Y_M, 0.0f);
    agent.current_lane_idx = LANE_A_IN;
    env.agents = &agent;
    EXPECT_FALSE(check_red_light_violation(&env, 0));
    EXPECT_TRUE(check_red_light_footprint(&env, &agent, true));
    free_area_test_env(&env);
    return 0;
}

static int test_moved_stop_line_rebuilds_the_lines(void) {
    lay_scene();
    set_light_state(LIGHT_C, TRAFFIC_CONTROL_STATE_RED);
    Drive env = area_test_env(AREA_TEST_ROAD_COUNT, AREA_TEST_LIGHT_COUNT);
    Agent agent = drive_test_agent(AREA_TEST_FRONT_PAST_LINE_M - AREA_TEST_HALF_LENGTH_M, AREA_TEST_LANE_C_Y_M, 0.0f);
    agent.current_lane_idx = LANE_C_IN;
    env.agents = &agent;
    env.num_total_agents = 1;
    EXPECT_TRUE(check_red_light_violation(&env, 0));
    int light_idx[1] = {LIGHT_C};
    float half_width_m = 0.5f * AREA_TEST_LANE_WIDTH_M;
    float moved_line[6]
        = {2.0f, AREA_TEST_LANE_C_Y_M - half_width_m, 0.0f, 2.0f, AREA_TEST_LANE_C_Y_M + half_width_m, 0.0f};
    EXPECT_EQ_INT(c_set_traffic_light_lines(&env, 1, light_idx, moved_line), 0);
    EXPECT_EQ_INT(agent.red_light_latched_idx, -1);
    // front edge at x 0.5: short of the moved line
    EXPECT_FALSE(check_red_light_violation(&env, 0));
    agent.sim_x += 2.0f;
    EXPECT_TRUE(check_red_light_violation(&env, 0));
    free_area_test_env(&env);
    return 0;
}

static int test_empty_stop_line_update_keeps_the_latch(void) {
    lay_scene();
    set_light_state(LIGHT_A, TRAFFIC_CONTROL_STATE_RED);
    Drive env = area_test_env(AREA_TEST_ROAD_COUNT, AREA_TEST_LIGHT_COUNT);
    Agent agent = drive_test_agent(AREA_TEST_FRONT_PAST_LINE_M - AREA_TEST_HALF_LENGTH_M, AREA_TEST_LANE_A_Y_M, 0.0f);
    agent.current_lane_idx = LANE_A_IN;
    env.agents = &agent;
    env.num_total_agents = 1;
    EXPECT_TRUE(check_red_light_violation(&env, 0));
    EXPECT_EQ_INT(c_set_traffic_light_lines(&env, 0, NULL, NULL), 0);
    EXPECT_EQ_INT(agent.red_light_latched_idx, LINE_A);
    EXPECT_FALSE(check_red_light_violation(&env, 0));
    free_area_test_env(&env);
    return 0;
}

static int test_shared_stop_line_keeps_each_lane_to_its_light(void) {
    lay_scene();
    // one painted line across A and B, held by the lights of both
    float half_width_m = 0.5f * AREA_TEST_LANE_WIDTH_M;
    float right_y = AREA_TEST_LANE_A_Y_M - half_width_m;
    float left_y = AREA_TEST_LANE_B_Y_M + half_width_m;
    set_light(LIGHT_A, 0.0f, right_y, left_y, LANE_A_OUT);
    set_light(LIGHT_A_TURN, 0.0f, right_y, left_y, LANE_A_TURN);
    set_light(LIGHT_B, 0.0f, right_y, left_y, LANE_B_OUT);
    set_light_state(LIGHT_A, TRAFFIC_CONTROL_STATE_RED);
    Drive env = area_test_env(AREA_TEST_ROAD_COUNT, AREA_TEST_LIGHT_COUNT);
    EXPECT_EQ_INT(env.red_light_lines.line_count, 2);
    EXPECT_TRUE(crossing_flags(&env, AREA_TEST_LANE_A_Y_M, LANE_A_IN));
    EXPECT_FALSE(crossing_flags(&env, AREA_TEST_LANE_B_Y_M, LANE_B_IN));
    // without the setting, A's red line stops the car in B too
    env.red_light_intersection_area_lines = 0;
    EXPECT_TRUE(crossing_flags(&env, AREA_TEST_LANE_B_Y_M, LANE_B_IN));
    free_area_test_env(&env);
    return 0;
}

enum {
    BAD_LIGHT_LANE_BELOW_MAP,
    BAD_LIGHT_LANE_ABOVE_MAP,
    BAD_STOP_LINE_POINT,
    BAD_LIGHT_HEADING,
    BAD_AREA_POINT_COUNT,
    BAD_AREA_WITHOUT_LENGTH,
    BAD_INPUT_COUNT
};

static void lay_bad_scene(int bad_input) {
    lay_scene();
    if (bad_input == BAD_LIGHT_LANE_BELOW_MAP) {
        light_lanes[LIGHT_C][0] = -1;
    } else if (bad_input == BAD_LIGHT_LANE_ABOVE_MAP) {
        light_lanes[LIGHT_C][0] = AREA_TEST_ROAD_COUNT;
    } else if (bad_input == BAD_STOP_LINE_POINT) {
        lights[LIGHT_C].stop_line[5] = NAN;
    } else if (bad_input == BAD_LIGHT_HEADING) {
        lights[LIGHT_C].heading = INFINITY;
    } else if (bad_input == BAD_AREA_POINT_COUNT) {
        roads[AREA].segment_size = 2;
    } else if (bad_input == BAD_AREA_WITHOUT_LENGTH) {
        float area_points_xy[3][2] = {{0.0f, 0.0f}, {0.0f, 0.0f}, {0.0f, 0.0f}};
        set_area(3, area_points_xy);
    }
}

static int test_bad_map_input_aborts_the_build(void) {
    for (int bad_input = 0; bad_input < BAD_INPUT_COUNT; bad_input++) {
        fflush(stdout);
        pid_t pid = fork();
        if (pid == 0) {
            lay_bad_scene(bad_input);
            area_test_env(AREA_TEST_ROAD_COUNT, AREA_TEST_LIGHT_COUNT);
            _exit(0);
        }
        int status = 0;
        waitpid(pid, &status, 0);
        EXPECT_TRUE(WIFEXITED(status));
        EXPECT_EQ_INT(WEXITSTATUS(status), EXIT_FAILURE);
    }
    return 0;
}

static int test_stop_line_far_outside_the_map_extends_unhindered(void) {
    lay_scene();
    set_lane_light(LIGHT_C, AREA_TEST_FAR_OUTSIDE_X_M, AREA_TEST_LANE_C_Y_M, LANE_C_OUT);
    Drive env = area_test_env(AREA_TEST_ROAD_COUNT, AREA_TEST_LIGHT_COUNT);
    const RedLightLines *lines = &env.red_light_lines;
    EXPECT_EQ_INT(lines->line_count, AREA_TEST_LINE_COUNT);
    EXPECT_EQ_INT(lines->line_piece_offsets[LINE_C + 1] - lines->line_piece_offsets[LINE_C], 3);
    float reach_m = RED_LIGHT_LATERAL_EXTENSION_M;
    EXPECT_NEAR(lines->pieces[lines->line_piece_offsets[LINE_C] + 1].frame.half_len, 0.5f * reach_m, 1e-3f);
    free_area_test_env(&env);
    return 0;
}

static int test_map_lines_only_when_enabled(void) {
    for (int enabled = 0; enabled <= 1; enabled++) {
        Drive env = drive_test_env_config(drive_carla_map(), SIMULATION_MODE_GIGAFLOW, AREA_TEST_MAP_AGENT_COUNT, 0);
        env.red_light_intersection_area_lines = enabled;
        allocate(&env);
        c_reset(&env);
        const RedLightLines *lines = &env.red_light_lines;
        EXPECT_TRUE(enabled ? lines->line_count > 0 : lines->piece_count == 0);
        EXPECT_TRUE(lines->piece_count >= lines->line_count);
        for (int line_idx = 0; line_idx < lines->line_count; line_idx++) {
            EXPECT_TRUE(lines->line_light_offsets[line_idx + 1] > lines->line_light_offsets[line_idx]);
        }
        for (int step = 0; step < AREA_TEST_MAP_STEP_COUNT; step++) {
            drive_set_neutral_actions(&env);
            c_step(&env);
        }
        free_allocated(&env);
    }
    return 0;
}

int main(void) {
    int failures = 0;
    RUN_TEST(test_border_closes_the_road_between_stop_lines_and_up_to_the_kerbs);
    RUN_TEST(test_piece_between_stop_lines_answers_to_both);
    RUN_TEST(test_piece_up_to_a_kerb_answers_to_its_stop_line);
    RUN_TEST(test_border_followed_around_a_corner_into_the_area);
    RUN_TEST(test_border_followed_around_a_corner_against_its_point_order);
    RUN_TEST(test_border_followed_no_further_than_the_extension);
    RUN_TEST(test_stop_line_off_any_area_extends_straight_to_the_kerbs);
    RUN_TEST(test_straight_extension_no_further_than_the_extension);
    RUN_TEST(test_stop_line_ending_on_a_kerb_not_extended_past_it);
    RUN_TEST(test_stop_line_within_half_a_metre_of_the_border_lies_on_it);
    RUN_TEST(test_area_on_another_level_ignored);
    RUN_TEST(test_kerb_on_another_level_ignored);
    RUN_TEST(test_area_point_order_and_closing_point_do_not_matter);
    RUN_TEST(test_lane_answers_to_any_red_light_it_follows);
    RUN_TEST(test_lane_following_none_of_the_lights_not_flagged);
    RUN_TEST(test_lane_crossing_a_straight_extension_keeps_to_its_lights);
    RUN_TEST(test_center_outside_its_lane_answers_to_any_red);
    RUN_TEST(test_wrong_way_on_the_oncoming_lane_answers_to_any_red);
    RUN_TEST(test_car_leaving_over_a_piece_not_flagged);
    RUN_TEST(test_car_turned_away_from_the_light_heading_not_flagged);
    RUN_TEST(test_two_stop_lines_crossed_at_once_judged_once);
    RUN_TEST(test_light_without_a_state_at_the_step_not_red);
    RUN_TEST(test_one_violation_per_stay_on_a_line);
    RUN_TEST(test_staying_on_a_line_through_a_green_not_counted_again);
    RUN_TEST(test_latch_moves_to_another_red_line_without_a_second_count);
    RUN_TEST(test_spawn_probe_counts_yellow);
    RUN_TEST(test_moved_stop_line_rebuilds_the_lines);
    RUN_TEST(test_empty_stop_line_update_keeps_the_latch);
    RUN_TEST(test_shared_stop_line_keeps_each_lane_to_its_light);
    RUN_TEST(test_bad_map_input_aborts_the_build);
    RUN_TEST(test_stop_line_far_outside_the_map_extends_unhindered);
    RUN_TEST(test_map_lines_only_when_enabled);
    return test_summary(failures);
}
