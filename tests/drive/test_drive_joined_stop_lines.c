#include "include/drive_fixture.h"
#include "include/test.h"

#include <sys/wait.h>
#include <unistd.h>

// Eastbound lanes stop at x = 0 (left is +y): B touches A, C lies past a 3 m island, U has no light; oncoming left of B
#define JOINED_TEST_STATE_COUNT 16
#define JOINED_TEST_POINT_COUNT 2
#define JOINED_TEST_LANE_WIDTH_M 3.5f
#define JOINED_TEST_HALF_LENGTH_M 2.0f // drive_test_agent is 4 m long: front edge = center + 2 m at heading 0
#define JOINED_TEST_FRONT_PAST_LINE_M 0.5f
#define JOINED_TEST_LANE_REACH_M 40.0f
#define JOINED_TEST_TURN_REACH_M 10.0f
#define JOINED_TEST_ONCOMING_Y_M 5.25f
#define JOINED_TEST_LANE_B_Y_M 1.75f
#define JOINED_TEST_LANE_A_Y_M -1.75f
#define JOINED_TEST_ISLAND_Y_M -5.0f
#define JOINED_TEST_LANE_C_Y_M -8.25f
#define JOINED_TEST_LANE_U_Y_M -11.75f
#define JOINED_TEST_FAR_ROW_Y_M 8.75f // past the oncoming lane
#define JOINED_TEST_BASE_PIECE_COUNT 6
#define JOINED_TEST_MAP_AGENT_COUNT 8
#define JOINED_TEST_MAP_STEP_COUNT 30

enum {
    LANE_A_IN,
    LANE_A_OUT,
    LANE_A_TURN,
    LANE_B_IN,
    LANE_B_OUT,
    LANE_C_IN,
    LANE_C_OUT,
    LANE_U,
    LANE_ONCOMING,
    JOINED_TEST_LANE_COUNT
};
// D stands past the oncoming lane and is left out unless a test asks for every light
enum {
    LIGHT_A,
    LIGHT_A_TURN,
    LIGHT_B,
    LIGHT_C,
    LIGHT_D,
    JOINED_TEST_LIGHT_COUNT
};

static float lane_x[JOINED_TEST_LANE_COUNT][JOINED_TEST_POINT_COUNT];
static float lane_y[JOINED_TEST_LANE_COUNT][JOINED_TEST_POINT_COUNT];
static float lane_z[JOINED_TEST_LANE_COUNT][JOINED_TEST_POINT_COUNT];
static float lane_headings[JOINED_TEST_LANE_COUNT][JOINED_TEST_POINT_COUNT];
static float lane_widths[JOINED_TEST_LANE_COUNT][JOINED_TEST_POINT_COUNT];
static int lane_a_in_exits[2] = {LANE_A_OUT, LANE_A_TURN};
static int lane_a_out_entries[1] = {LANE_A_IN};
static int lane_b_in_exits[1] = {LANE_B_OUT};
static int lane_b_out_entries[1] = {LANE_B_IN};
static int lane_c_in_exits[1] = {LANE_C_OUT};
static int lane_c_out_entries[1] = {LANE_C_IN};
static int light_lanes[JOINED_TEST_LIGHT_COUNT][1];
static int light_states[JOINED_TEST_LIGHT_COUNT][JOINED_TEST_STATE_COUNT];
static RoadMapElement lanes[JOINED_TEST_LANE_COUNT];
static TrafficControlElement lights[JOINED_TEST_LIGHT_COUNT];
static char joined_test_map_name[] = "joined-stop-line-test";

static void set_lane(int lane_idx, float start_x, float start_y, float end_x, float end_y) {
    RoadMapElement *lane = &lanes[lane_idx];
    *lane = (RoadMapElement) {0};
    lane->type = LANE_SURFACE_STREET;
    lane->segment_size = JOINED_TEST_POINT_COUNT;
    lane->x = lane_x[lane_idx];
    lane->y = lane_y[lane_idx];
    lane->z = lane_z[lane_idx];
    lane->headings = lane_headings[lane_idx];
    lane->widths = lane_widths[lane_idx];
    lane_x[lane_idx][0] = start_x;
    lane_x[lane_idx][1] = end_x;
    lane_y[lane_idx][0] = start_y;
    lane_y[lane_idx][1] = end_y;
    for (int p = 0; p < JOINED_TEST_POINT_COUNT; p++) {
        lane_z[lane_idx][p] = 0.0f;
        lane_headings[lane_idx][p] = atan2f(end_y - start_y, end_x - start_x);
        lane_widths[lane_idx][p] = JOINED_TEST_LANE_WIDTH_M;
    }
}

static void set_light_state(int light_idx, int state) {
    for (int t = 0; t < JOINED_TEST_STATE_COUNT; t++) {
        light_states[light_idx][t] = state;
    }
}

// eastbound light, its stop line across x from right_y up to left_y; controlled_lane_idx -1 = none
static void set_light(int light_idx, float x, float right_y, float left_y, int controlled_lane_idx) {
    TrafficControlElement *light = &lights[light_idx];
    *light = (TrafficControlElement) {0};
    light->type = TRAFFIC_CONTROL_TYPE_TRAFFIC_LIGHT;
    light->stop_line[0] = x;
    light->stop_line[1] = right_y;
    light->stop_line[3] = x;
    light->stop_line[4] = left_y;
    light->state_size = JOINED_TEST_STATE_COUNT;
    light->states = light_states[light_idx];
    light_lanes[light_idx][0] = controlled_lane_idx;
    light->num_controlled_lanes = controlled_lane_idx == -1 ? 0 : 1;
    light->controlled_lanes = light_lanes[light_idx];
    light->junction_id = -1;
    light->phase_idx = -1;
    set_light_state(light_idx, TRAFFIC_CONTROL_STATE_GREEN);
}

static void set_lane_light(int light_idx, float lane_y_m, int controlled_lane_idx) {
    float half_width_m = 0.5f * JOINED_TEST_LANE_WIDTH_M;
    set_light(light_idx, 0.0f, lane_y_m - half_width_m, lane_y_m + half_width_m, controlled_lane_idx);
}

static void lay_scene(void) {
    float reach_m = JOINED_TEST_LANE_REACH_M;
    set_lane(LANE_A_IN, -reach_m, JOINED_TEST_LANE_A_Y_M, 0.0f, JOINED_TEST_LANE_A_Y_M);
    set_lane(LANE_A_OUT, 0.0f, JOINED_TEST_LANE_A_Y_M, reach_m, JOINED_TEST_LANE_A_Y_M);
    set_lane(
        LANE_A_TURN,
        0.0f,
        JOINED_TEST_LANE_A_Y_M,
        JOINED_TEST_TURN_REACH_M,
        JOINED_TEST_LANE_A_Y_M + JOINED_TEST_TURN_REACH_M);
    set_lane(LANE_B_IN, -reach_m, JOINED_TEST_LANE_B_Y_M, 0.0f, JOINED_TEST_LANE_B_Y_M);
    set_lane(LANE_B_OUT, 0.0f, JOINED_TEST_LANE_B_Y_M, reach_m, JOINED_TEST_LANE_B_Y_M);
    set_lane(LANE_C_IN, -reach_m, JOINED_TEST_LANE_C_Y_M, 0.0f, JOINED_TEST_LANE_C_Y_M);
    set_lane(LANE_C_OUT, 0.0f, JOINED_TEST_LANE_C_Y_M, reach_m, JOINED_TEST_LANE_C_Y_M);
    set_lane(LANE_U, -reach_m, JOINED_TEST_LANE_U_Y_M, reach_m, JOINED_TEST_LANE_U_Y_M);
    set_lane(LANE_ONCOMING, reach_m, JOINED_TEST_ONCOMING_Y_M, -reach_m, JOINED_TEST_ONCOMING_Y_M);
    lanes[LANE_A_IN].exit_lanes = lane_a_in_exits;
    lanes[LANE_A_IN].num_exits = 2;
    lanes[LANE_A_OUT].entry_lanes = lane_a_out_entries;
    lanes[LANE_A_OUT].num_entries = 1;
    lanes[LANE_A_TURN].entry_lanes = lane_a_out_entries;
    lanes[LANE_A_TURN].num_entries = 1;
    lanes[LANE_B_IN].exit_lanes = lane_b_in_exits;
    lanes[LANE_B_IN].num_exits = 1;
    lanes[LANE_B_OUT].entry_lanes = lane_b_out_entries;
    lanes[LANE_B_OUT].num_entries = 1;
    lanes[LANE_C_IN].exit_lanes = lane_c_in_exits;
    lanes[LANE_C_IN].num_exits = 1;
    lanes[LANE_C_OUT].entry_lanes = lane_c_out_entries;
    lanes[LANE_C_OUT].num_entries = 1;
    set_lane_light(LIGHT_A, JOINED_TEST_LANE_A_Y_M, LANE_A_OUT);
    set_lane_light(LIGHT_A_TURN, JOINED_TEST_LANE_A_Y_M, LANE_A_TURN);
    set_lane_light(LIGHT_B, JOINED_TEST_LANE_B_Y_M, LANE_B_OUT);
    set_lane_light(LIGHT_C, JOINED_TEST_LANE_C_Y_M, LANE_C_OUT);
    set_lane_light(LIGHT_D, JOINED_TEST_FAR_ROW_Y_M, -1);
}

// the first light_count lights of the scene
static Drive joined_test_env(int light_count) {
    Drive env = {0};
    env.map_name = joined_test_map_name;
    env.road_elements = lanes;
    env.num_road_elements = JOINED_TEST_LANE_COUNT;
    env.traffic_elements = lights;
    env.num_traffic_elements = light_count;
    env.timestep = 5;
    env.red_light_joined_stop_lines = 1;
    init_red_light_lateral_ranges(&env);
    build_joined_stop_lines(&env);
    return env;
}

// eastbound with its front edge at front_x; lane_idx -1 = no lane
static Agent eastbound_agent(float front_x, float y, int lane_idx) {
    Agent agent = drive_test_agent(front_x - JOINED_TEST_HALF_LENGTH_M, y, 0.0f);
    agent.current_lane_idx = lane_idx;
    return agent;
}

static bool crossing_flags(Drive *env, float y, int lane_idx) {
    Agent agent = eastbound_agent(JOINED_TEST_FRONT_PAST_LINE_M, y, lane_idx);
    env->agents = &agent;
    return check_red_light_violation(env, 0);
}

// joined: one line of the base pieces; apart: A's right end and C's left end extend instead, a line each
static int check_c_joins_a(bool expect_joined) {
    Drive env = joined_test_env(LIGHT_D);
    EXPECT_EQ_INT(env.joined_stop_lines.line_count, expect_joined ? 1 : 2);
    EXPECT_EQ_INT(
        env.joined_stop_lines.piece_count,
        expect_joined ? JOINED_TEST_BASE_PIECE_COUNT : JOINED_TEST_BASE_PIECE_COUNT + 1);
    free_joined_stop_lines(&env.joined_stop_lines);
    return 0;
}

static int test_one_line_from_shared_touching_and_nearby_stop_lines(void) {
    lay_scene();
    Drive env = joined_test_env(LIGHT_D);
    const JoinedStopLines *joined = &env.joined_stop_lines;
    // A with the turn light, the join A-C, B, B's left extension, C, C's right extension
    int expected_light_counts[JOINED_TEST_BASE_PIECE_COUNT] = {2, 3, 1, 1, 1, 1};
    EXPECT_EQ_INT(joined->line_count, 1);
    EXPECT_EQ_INT(joined->piece_count, JOINED_TEST_BASE_PIECE_COUNT);
    for (int piece_idx = 0; piece_idx < JOINED_TEST_BASE_PIECE_COUNT; piece_idx++) {
        EXPECT_EQ_INT(joined->pieces[piece_idx].light_count, expected_light_counts[piece_idx]);
    }
    free_joined_stop_lines(&env.joined_stop_lines);
    return 0;
}

static int test_ends_within_5_cm_touch_without_a_join(void) {
    lay_scene();
    // B's stop line starts 3 cm left of A's
    set_light(LIGHT_B, 0.0f, 0.03f, JOINED_TEST_LANE_WIDTH_M, LANE_B_OUT);
    Drive env = joined_test_env(LIGHT_D);
    EXPECT_EQ_INT(env.joined_stop_lines.piece_count, JOINED_TEST_BASE_PIECE_COUNT);
    free_joined_stop_lines(&env.joined_stop_lines);
    set_light(LIGHT_B, 0.0f, 0.1f, JOINED_TEST_LANE_WIDTH_M, LANE_B_OUT);
    env = joined_test_env(LIGHT_D);
    EXPECT_EQ_INT(env.joined_stop_lines.line_count, 1);
    EXPECT_EQ_INT(env.joined_stop_lines.piece_count, JOINED_TEST_BASE_PIECE_COUNT + 1);
    free_joined_stop_lines(&env.joined_stop_lines);
    return 0;
}

static int test_stop_line_lying_on_a_neighbour_adds_no_piece(void) {
    lay_scene();
    // the turn light's line ends on A's line and shares A's right end
    set_light(LIGHT_A_TURN, 0.0f, JOINED_TEST_LANE_A_Y_M - 1.75f, JOINED_TEST_LANE_A_Y_M + 0.25f, LANE_A_TURN);
    Drive env = joined_test_env(LIGHT_D);
    EXPECT_EQ_INT(env.joined_stop_lines.line_count, 1);
    EXPECT_EQ_INT(env.joined_stop_lines.piece_count, JOINED_TEST_BASE_PIECE_COUNT + 1);
    set_light_state(LIGHT_A_TURN, TRAFFIC_CONTROL_STATE_RED);
    EXPECT_TRUE(crossing_flags(&env, JOINED_TEST_ISLAND_Y_M, -1));
    free_joined_stop_lines(&env.joined_stop_lines);
    return 0;
}

static int test_join_over_an_island_and_across_an_oncoming_lane(void) {
    lay_scene();
    Drive env = joined_test_env(LIGHT_D);
    EXPECT_FALSE(crossing_flags(&env, JOINED_TEST_ISLAND_Y_M, -1));
    set_light_state(LIGHT_A, TRAFFIC_CONTROL_STATE_RED);
    EXPECT_TRUE(crossing_flags(&env, JOINED_TEST_ISLAND_Y_M, -1));
    free_joined_stop_lines(&env.joined_stop_lines);
    lay_scene();
    env = joined_test_env(JOINED_TEST_LIGHT_COUNT);
    EXPECT_EQ_INT(env.joined_stop_lines.line_count, 1);
    EXPECT_EQ_INT(env.joined_stop_lines.piece_count, JOINED_TEST_BASE_PIECE_COUNT + 2);
    set_light_state(LIGHT_D, TRAFFIC_CONTROL_STATE_RED);
    EXPECT_TRUE(crossing_flags(&env, JOINED_TEST_ONCOMING_Y_M, -1));
    free_joined_stop_lines(&env.joined_stop_lines);
    return 0;
}

static int test_join_only_to_a_left_end_on_the_right_within_reach_same_way_and_level(void) {
    lay_scene();
    // C's left end 2 m back, 0.5 m right of A's right end / 0.5 m left of it
    set_light(LIGHT_C, -2.0f, -7.5f, -4.0f, LANE_C_OUT);
    EXPECT_EQ_INT(check_c_joins_a(true), 0);
    set_light(LIGHT_C, -2.0f, -6.5f, -3.0f, LANE_C_OUT);
    EXPECT_EQ_INT(check_c_joins_a(false), 0);
    // gap from A's right end at y -3.5
    set_light(LIGHT_C, 0.0f, -21.9f, -18.4f, LANE_C_OUT);
    EXPECT_EQ_INT(check_c_joins_a(true), 0);
    set_light(LIGHT_C, 0.0f, -22.1f, -18.6f, LANE_C_OUT);
    EXPECT_EQ_INT(check_c_joins_a(false), 0);
    lay_scene();
    lights[LIGHT_C].heading = 0.7f;
    EXPECT_EQ_INT(check_c_joins_a(true), 0);
    lights[LIGHT_C].heading = 0.8f;
    EXPECT_EQ_INT(check_c_joins_a(false), 0);
    lay_scene();
    lights[LIGHT_C].stop_line[2] = lights[LIGHT_C].stop_line[5] = 3.5f;
    EXPECT_EQ_INT(check_c_joins_a(true), 0);
    lights[LIGHT_C].stop_line[2] = lights[LIGHT_C].stop_line[5] = 4.5f;
    EXPECT_EQ_INT(check_c_joins_a(false), 0);
    return 0;
}

static int test_nearest_ends_join_first_and_each_end_once(void) {
    lay_scene();
    // D right of C: A's right end reaches D too, but C's left end is nearer and C's right end takes D
    set_lane_light(LIGHT_D, -15.25f, -1);
    Drive env = joined_test_env(JOINED_TEST_LIGHT_COUNT);
    EXPECT_EQ_INT(env.joined_stop_lines.line_count, 1);
    EXPECT_EQ_INT(env.joined_stop_lines.piece_count, JOINED_TEST_BASE_PIECE_COUNT + 2);
    set_light_state(LIGHT_A, TRAFFIC_CONTROL_STATE_RED);
    EXPECT_FALSE(crossing_flags(&env, -12.0f, -1));
    set_light_state(LIGHT_D, TRAFFIC_CONTROL_STATE_RED);
    EXPECT_TRUE(crossing_flags(&env, -12.0f, -1));
    free_joined_stop_lines(&env.joined_stop_lines);
    return 0;
}

static int test_extensions_reach_past_free_ends_only(void) {
    lay_scene();
    Drive env = joined_test_env(LIGHT_D);
    // A's right end is joined: its red stops at the join, short of C's right extension
    set_light_state(LIGHT_A, TRAFFIC_CONTROL_STATE_RED);
    EXPECT_FALSE(crossing_flags(&env, -12.0f, -1));
    set_light_state(LIGHT_B, TRAFFIC_CONTROL_STATE_RED);
    set_light_state(LIGHT_C, TRAFFIC_CONTROL_STATE_RED);
    // 15 m past B's left end at y 3.5 and C's right end at y -10
    EXPECT_TRUE(crossing_flags(&env, 18.0f, -1));
    EXPECT_FALSE(crossing_flags(&env, 19.0f, -1));
    EXPECT_TRUE(crossing_flags(&env, -24.5f, -1));
    EXPECT_FALSE(crossing_flags(&env, -25.5f, -1));
    free_joined_stop_lines(&env.joined_stop_lines);
    return 0;
}

static int test_crossing_more_than_30_m_from_the_reference_not_judged(void) {
    lay_scene();
    set_light(LIGHT_A, 0.0f, -35.0f, 35.0f, LANE_A_OUT);
    set_light_state(LIGHT_A, TRAFFIC_CONTROL_STATE_RED);
    Drive env = joined_test_env(1);
    EXPECT_TRUE(crossing_flags(&env, 29.0f, -1));
    EXPECT_FALSE(crossing_flags(&env, 31.0f, -1));
    free_joined_stop_lines(&env.joined_stop_lines);
    // two 60 m stop lines 10 m apart: the join is judged from its own midpoint, 35 m from theirs
    lay_scene();
    set_light(LIGHT_A, 0.0f, 5.0f, 65.0f, LANE_A_OUT);
    set_light(LIGHT_A_TURN, 0.0f, -65.0f, -5.0f, LANE_A_TURN);
    set_light_state(LIGHT_A, TRAFFIC_CONTROL_STATE_RED);
    env = joined_test_env(2);
    EXPECT_TRUE(crossing_flags(&env, 0.0f, -1));
    free_joined_stop_lines(&env.joined_stop_lines);
    return 0;
}

static int test_entry_heading_checked_against_the_light(void) {
    for (int k = 0; k < 2; k++) {
        lay_scene();
        lights[LIGHT_A].heading = k == 0 ? 0.0f : 1.0f;
        set_light_state(LIGHT_A, TRAFFIC_CONTROL_STATE_RED);
        Drive env = joined_test_env(1);
        // 0.7 rad right of the line's normal: entering for a light at 0, not for one at 1 rad (>= pi/2 apart)
        Agent agent = drive_test_agent(-1.0f, JOINED_TEST_LANE_A_Y_M, -0.7f);
        agent.current_lane_idx = -1;
        env.agents = &agent;
        EXPECT_TRUE(check_red_light_violation(&env, 0) == (k == 0));
        free_joined_stop_lines(&env.joined_stop_lines);
    }
    return 0;
}

static int test_lane_answers_to_any_red_light_it_follows(void) {
    lay_scene();
    Drive env = joined_test_env(LIGHT_D);
    set_light_state(LIGHT_B, TRAFFIC_CONTROL_STATE_RED);
    set_light_state(LIGHT_C, TRAFFIC_CONTROL_STATE_RED);
    EXPECT_FALSE(crossing_flags(&env, JOINED_TEST_LANE_A_Y_M, LANE_A_IN));
    set_light_state(LIGHT_A_TURN, TRAFFIC_CONTROL_STATE_RED);
    EXPECT_TRUE(crossing_flags(&env, JOINED_TEST_LANE_A_Y_M, LANE_A_IN));
    set_light_state(LIGHT_A_TURN, TRAFFIC_CONTROL_STATE_GREEN);
    set_light_state(LIGHT_A, TRAFFIC_CONTROL_STATE_RED);
    EXPECT_TRUE(crossing_flags(&env, JOINED_TEST_LANE_A_Y_M, LANE_A_IN));
    free_joined_stop_lines(&env.joined_stop_lines);
    return 0;
}

static int test_lane_following_none_of_the_lights_not_flagged(void) {
    lay_scene();
    Drive env = joined_test_env(LIGHT_D);
    set_light_state(LIGHT_C, TRAFFIC_CONTROL_STATE_RED);
    // U runs across C's right extension
    EXPECT_FALSE(crossing_flags(&env, JOINED_TEST_LANE_U_Y_M, LANE_U));
    EXPECT_TRUE(crossing_flags(&env, JOINED_TEST_LANE_U_Y_M, -1));
    free_joined_stop_lines(&env.joined_stop_lines);
    return 0;
}

static int test_center_outside_its_lane_answers_to_any_red(void) {
    lay_scene();
    Drive env = joined_test_env(LIGHT_D);
    set_light_state(LIGHT_C, TRAFFIC_CONTROL_STATE_RED);
    // still assigned to A but over the island, on the join A-C
    EXPECT_TRUE(crossing_flags(&env, JOINED_TEST_ISLAND_Y_M, LANE_A_IN));
    lane_widths[LANE_A_IN][0] = lane_widths[LANE_A_IN][1] = 8.0f;
    EXPECT_FALSE(crossing_flags(&env, JOINED_TEST_ISLAND_Y_M, LANE_A_IN));
    free_joined_stop_lines(&env.joined_stop_lines);
    return 0;
}

static int test_wrong_way_on_the_oncoming_lane_answers_to_any_red(void) {
    lay_scene();
    Drive env = joined_test_env(LIGHT_D);
    // eastbound in the westbound lane across B's left extension
    EXPECT_FALSE(crossing_flags(&env, JOINED_TEST_ONCOMING_Y_M, LANE_ONCOMING));
    set_light_state(LIGHT_B, TRAFFIC_CONTROL_STATE_RED);
    EXPECT_TRUE(crossing_flags(&env, JOINED_TEST_ONCOMING_Y_M, LANE_ONCOMING));
    free_joined_stop_lines(&env.joined_stop_lines);
    return 0;
}

static int test_two_pieces_crossed_at_once_judged_once(void) {
    lay_scene();
    Drive env = joined_test_env(LIGHT_D);
    set_light_state(LIGHT_B, TRAFFIC_CONTROL_STATE_RED);
    lane_widths[LANE_A_IN][0] = lane_widths[LANE_A_IN][1] = 4.0f;
    // on A's left edge, where A's stop line meets B's
    Agent agent = eastbound_agent(JOINED_TEST_FRONT_PAST_LINE_M, 0.0f, LANE_A_IN);
    env.agents = &agent;
    EXPECT_FALSE(check_red_light_violation(&env, 0));
    set_light_state(LIGHT_A, TRAFFIC_CONTROL_STATE_RED);
    EXPECT_TRUE(check_red_light_violation(&env, 0));
    EXPECT_FALSE(check_red_light_violation(&env, 0));
    free_joined_stop_lines(&env.joined_stop_lines);
    return 0;
}

static int test_light_without_a_state_at_the_step_not_red(void) {
    lay_scene();
    Drive env = joined_test_env(LIGHT_D);
    set_light_state(LIGHT_A, TRAFFIC_CONTROL_STATE_RED);
    env.timestep = JOINED_TEST_STATE_COUNT;
    EXPECT_FALSE(crossing_flags(&env, JOINED_TEST_LANE_A_Y_M, -1));
    free_joined_stop_lines(&env.joined_stop_lines);
    return 0;
}

static int test_one_violation_per_stay(void) {
    lay_scene();
    Drive env = joined_test_env(LIGHT_D);
    set_light_state(LIGHT_A, TRAFFIC_CONTROL_STATE_RED);
    Agent agent = eastbound_agent(JOINED_TEST_FRONT_PAST_LINE_M, JOINED_TEST_LANE_A_Y_M, LANE_A_IN);
    env.agents = &agent;
    EXPECT_TRUE(check_red_light_violation(&env, 0));
    EXPECT_FALSE(check_red_light_violation(&env, 0));
    // rear 3 m past the line: footprint off it, re-armed
    agent.sim_x = 7.0f - JOINED_TEST_HALF_LENGTH_M;
    agent.current_lane_idx = LANE_A_OUT;
    EXPECT_FALSE(check_red_light_violation(&env, 0));
    agent.sim_x = JOINED_TEST_FRONT_PAST_LINE_M - JOINED_TEST_HALF_LENGTH_M;
    agent.current_lane_idx = LANE_A_IN;
    EXPECT_TRUE(check_red_light_violation(&env, 0));
    free_joined_stop_lines(&env.joined_stop_lines);
    return 0;
}

static int test_latch_moves_to_an_overlapping_red_line_without_a_second_count(void) {
    lay_scene();
    // a second stop line 2 m past A's across the same lane: not side by side, so a line of its own
    float half_width_m = 0.5f * JOINED_TEST_LANE_WIDTH_M;
    set_light(
        LIGHT_A_TURN,
        2.0f,
        JOINED_TEST_LANE_A_Y_M - half_width_m,
        JOINED_TEST_LANE_A_Y_M + half_width_m,
        LANE_A_TURN);
    set_light_state(LIGHT_A, TRAFFIC_CONTROL_STATE_RED);
    set_light_state(LIGHT_A_TURN, TRAFFIC_CONTROL_STATE_RED);
    Drive env = joined_test_env(2);
    EXPECT_EQ_INT(env.joined_stop_lines.line_count, 2);
    Agent agent = eastbound_agent(JOINED_TEST_FRONT_PAST_LINE_M, JOINED_TEST_LANE_A_Y_M, -1);
    env.agents = &agent;
    EXPECT_TRUE(check_red_light_violation(&env, 0));
    EXPECT_EQ_INT(agent.red_light_latched_idx, 0);
    // tail clearance point past A's line, front past the second one
    agent.sim_x = 5.5f - JOINED_TEST_HALF_LENGTH_M;
    EXPECT_FALSE(check_red_light_violation(&env, 0));
    EXPECT_EQ_INT(agent.red_light_latched_idx, 1);
    free_joined_stop_lines(&env.joined_stop_lines);
    return 0;
}

static int test_spawn_probe_counts_yellow(void) {
    lay_scene();
    Drive env = joined_test_env(LIGHT_D);
    set_light_state(LIGHT_A, TRAFFIC_CONTROL_STATE_YELLOW);
    Agent agent = eastbound_agent(JOINED_TEST_FRONT_PAST_LINE_M, JOINED_TEST_LANE_A_Y_M, LANE_A_IN);
    env.agents = &agent;
    EXPECT_FALSE(check_red_light_violation(&env, 0));
    EXPECT_TRUE(check_red_light_footprint(&env, &agent, true));
    free_joined_stop_lines(&env.joined_stop_lines);
    return 0;
}

static int test_moved_stop_line_rebuilds_the_lines(void) {
    lay_scene();
    set_light_state(LIGHT_C, TRAFFIC_CONTROL_STATE_RED);
    Drive env = joined_test_env(LIGHT_D);
    Agent agent = eastbound_agent(JOINED_TEST_FRONT_PAST_LINE_M, JOINED_TEST_LANE_C_Y_M, LANE_C_IN);
    env.agents = &agent;
    env.num_total_agents = 1;
    EXPECT_TRUE(check_red_light_violation(&env, 0));
    int light_idx[1] = {LIGHT_C};
    float half_width_m = 0.5f * JOINED_TEST_LANE_WIDTH_M;
    float moved_line[6]
        = {2.0f, JOINED_TEST_LANE_C_Y_M - half_width_m, 0.0f, 2.0f, JOINED_TEST_LANE_C_Y_M + half_width_m, 0.0f};
    EXPECT_EQ_INT(c_set_traffic_light_lines(&env, 1, light_idx, moved_line), 0);
    EXPECT_EQ_INT(agent.red_light_latched_idx, -1);
    // front edge at x 0.5: short of the moved line
    EXPECT_FALSE(check_red_light_violation(&env, 0));
    agent.sim_x += 2.0f;
    EXPECT_TRUE(check_red_light_violation(&env, 0));
    free_joined_stop_lines(&env.joined_stop_lines);
    return 0;
}

static int test_empty_stop_line_update_keeps_the_latch(void) {
    lay_scene();
    set_light_state(LIGHT_A, TRAFFIC_CONTROL_STATE_RED);
    Drive env = joined_test_env(LIGHT_D);
    Agent agent = eastbound_agent(JOINED_TEST_FRONT_PAST_LINE_M, JOINED_TEST_LANE_A_Y_M, LANE_A_IN);
    env.agents = &agent;
    env.num_total_agents = 1;
    EXPECT_TRUE(check_red_light_violation(&env, 0));
    EXPECT_EQ_INT(c_set_traffic_light_lines(&env, 0, NULL, NULL), 0);
    EXPECT_EQ_INT(agent.red_light_latched_idx, 0);
    EXPECT_FALSE(check_red_light_violation(&env, 0));
    free_joined_stop_lines(&env.joined_stop_lines);
    return 0;
}

static int test_shared_stop_line_keeps_each_lane_to_its_light(void) {
    lay_scene();
    // one painted line across A and B, held by the lights of both
    float half_width_m = 0.5f * JOINED_TEST_LANE_WIDTH_M;
    float right_y = JOINED_TEST_LANE_A_Y_M - half_width_m;
    float left_y = JOINED_TEST_LANE_B_Y_M + half_width_m;
    set_light(LIGHT_A, 0.0f, right_y, left_y, LANE_A_OUT);
    set_light(LIGHT_A_TURN, 0.0f, right_y, left_y, LANE_A_TURN);
    set_light(LIGHT_B, 0.0f, right_y, left_y, LANE_B_OUT);
    set_light_state(LIGHT_A, TRAFFIC_CONTROL_STATE_RED);
    Drive env = joined_test_env(LIGHT_D);
    EXPECT_TRUE(crossing_flags(&env, JOINED_TEST_LANE_A_Y_M, LANE_A_IN));
    EXPECT_FALSE(crossing_flags(&env, JOINED_TEST_LANE_B_Y_M, LANE_B_IN));
    free_joined_stop_lines(&env.joined_stop_lines);
    // without the setting, A's red line stops the car in B too
    env.red_light_joined_stop_lines = 0;
    EXPECT_TRUE(crossing_flags(&env, JOINED_TEST_LANE_B_Y_M, LANE_B_IN));
    return 0;
}

static int test_light_lane_outside_the_map_aborts(void) {
    int outside_lane_idx[2] = {-1, JOINED_TEST_LANE_COUNT};
    for (int k = 0; k < 2; k++) {
        fflush(stdout);
        pid_t pid = fork();
        if (pid == 0) {
            lay_scene();
            light_lanes[LIGHT_C][0] = outside_lane_idx[k];
            joined_test_env(LIGHT_D);
            _exit(0);
        }
        int status = 0;
        waitpid(pid, &status, 0);
        EXPECT_TRUE(WIFEXITED(status));
        EXPECT_EQ_INT(WEXITSTATUS(status), EXIT_FAILURE);
    }
    return 0;
}

static int test_map_lines_only_when_enabled(void) {
    for (int enabled = 0; enabled <= 1; enabled++) {
        Drive env = drive_test_env_config(drive_carla_map(), SIMULATION_MODE_GIGAFLOW, JOINED_TEST_MAP_AGENT_COUNT, 0);
        env.red_light_joined_stop_lines = enabled;
        allocate(&env);
        c_reset(&env);
        const JoinedStopLines *joined = &env.joined_stop_lines;
        EXPECT_TRUE(enabled ? joined->line_count > 0 : joined->piece_count == 0);
        for (int piece_idx = 0; piece_idx < joined->piece_count; piece_idx++) {
            EXPECT_TRUE(joined->pieces[piece_idx].light_count > 0);
        }
        for (int step = 0; step < JOINED_TEST_MAP_STEP_COUNT; step++) {
            drive_set_neutral_actions(&env);
            c_step(&env);
        }
        free_allocated(&env);
    }
    return 0;
}

int main(void) {
    int failures = 0;
    RUN_TEST(test_one_line_from_shared_touching_and_nearby_stop_lines);
    RUN_TEST(test_ends_within_5_cm_touch_without_a_join);
    RUN_TEST(test_stop_line_lying_on_a_neighbour_adds_no_piece);
    RUN_TEST(test_join_over_an_island_and_across_an_oncoming_lane);
    RUN_TEST(test_join_only_to_a_left_end_on_the_right_within_reach_same_way_and_level);
    RUN_TEST(test_nearest_ends_join_first_and_each_end_once);
    RUN_TEST(test_extensions_reach_past_free_ends_only);
    RUN_TEST(test_crossing_more_than_30_m_from_the_reference_not_judged);
    RUN_TEST(test_entry_heading_checked_against_the_light);
    RUN_TEST(test_lane_answers_to_any_red_light_it_follows);
    RUN_TEST(test_lane_following_none_of_the_lights_not_flagged);
    RUN_TEST(test_center_outside_its_lane_answers_to_any_red);
    RUN_TEST(test_wrong_way_on_the_oncoming_lane_answers_to_any_red);
    RUN_TEST(test_two_pieces_crossed_at_once_judged_once);
    RUN_TEST(test_light_without_a_state_at_the_step_not_red);
    RUN_TEST(test_one_violation_per_stay);
    RUN_TEST(test_latch_moves_to_an_overlapping_red_line_without_a_second_count);
    RUN_TEST(test_spawn_probe_counts_yellow);
    RUN_TEST(test_moved_stop_line_rebuilds_the_lines);
    RUN_TEST(test_empty_stop_line_update_keeps_the_latch);
    RUN_TEST(test_shared_stop_line_keeps_each_lane_to_its_light);
    RUN_TEST(test_light_lane_outside_the_map_aborts);
    RUN_TEST(test_map_lines_only_when_enabled);
    return test_summary(failures);
}
