#include "include/drive_fixture.h"
#include "include/test.h"

#include <sys/wait.h>
#include <unistd.h>

// Eastbound lanes, left is +y: MAIN and TURN stop at x = 0, FREE never; MAIN forks at x = 40 to NEXT and FORK
#define NEXT_TEST_POINT_COUNT 9
#define NEXT_TEST_STATE_COUNT 16
#define NEXT_TEST_LANE_WIDTH_M 3.5f
#define NEXT_TEST_HALF_LENGTH_M 2.0f // drive_test_agent is 4 m long: front edge = center + 2 m at heading 0
#define NEXT_TEST_STEP_M 1.0f
#define NEXT_TEST_MAIN_Y_M -1.75f
#define NEXT_TEST_TURN_Y_M 1.75f
#define NEXT_TEST_FREE_Y_M -5.25f
#define NEXT_TEST_ONCOMING_Y_M 5.25f
#define NEXT_TEST_FAR_SIDE_Y_M 8.75f // past the oncoming lane
#define NEXT_TEST_LOOP_Y_M 30.0f
#define NEXT_TEST_LANE_START_X_M -100.0f
#define NEXT_TEST_NEXT_LINE_X_M 60.0f
#define NEXT_TEST_FORK_LINE_Y_M 3.25f // where the fork crosses x = 60
#define NEXT_TEST_LOOP_LINE_X_M 80.0f
#define NEXT_TEST_MAP_AGENT_COUNT 16
#define NEXT_TEST_MAP_RESET_COUNT 10
#define NEXT_TEST_MAP_SPAWN_COUNT 4000
#define NEXT_TEST_MAP_STEP_COUNT 60

enum {
    LANE_MAIN_IN,
    LANE_MAIN_OUT,
    LANE_MAIN_NEXT,
    LANE_MAIN_FORK,
    LANE_TURN_IN,
    LANE_TURN_OUT,
    LANE_FREE,
    LANE_ONCOMING,
    LANE_LOOP,
    LANE_LOOP_BACK,
    LANE_LOOP_IN,
    LANE_LOOP_OUT,
    NEXT_TEST_LANE_COUNT
};
enum {
    LIGHT_MAIN,
    LIGHT_TURN,
    LIGHT_NEXT,
    LIGHT_FORK,
    LIGHT_LOOP,
    NEXT_TEST_LIGHT_COUNT
};

typedef struct {
    RoadMapElement lanes[NEXT_TEST_LANE_COUNT];
    float x[NEXT_TEST_LANE_COUNT][NEXT_TEST_POINT_COUNT];
    float y[NEXT_TEST_LANE_COUNT][NEXT_TEST_POINT_COUNT];
    float z[NEXT_TEST_LANE_COUNT][NEXT_TEST_POINT_COUNT];
    float headings[NEXT_TEST_LANE_COUNT][NEXT_TEST_POINT_COUNT];
    float widths[NEXT_TEST_LANE_COUNT][NEXT_TEST_POINT_COUNT];
    float cum_lengths[NEXT_TEST_LANE_COUNT][NEXT_TEST_POINT_COUNT];
    int exits[NEXT_TEST_LANE_COUNT][2];
    int entries[NEXT_TEST_LANE_COUNT][2];
    TrafficControlElement lights[NEXT_TEST_LIGHT_COUNT];
    int light_lanes[NEXT_TEST_LIGHT_COUNT][1];
    int light_states[NEXT_TEST_LIGHT_COUNT][NEXT_TEST_STATE_COUNT];
    Drive env;
    Agent agent;
} NextStopLineScene;

static char next_test_map_name[] = "next-stop-line-test";

static void lay_lane(NextStopLineScene *scene, int lane_idx, float x0, float y0, float x1, float y1) {
    RoadMapElement *lane = &scene->lanes[lane_idx];
    lane->type = LANE_SURFACE_STREET;
    lane->segment_size = NEXT_TEST_POINT_COUNT;
    lane->x = scene->x[lane_idx];
    lane->y = scene->y[lane_idx];
    lane->z = scene->z[lane_idx];
    lane->headings = scene->headings[lane_idx];
    lane->widths = scene->widths[lane_idx];
    lane->cum_lengths = scene->cum_lengths[lane_idx];
    lane->exit_lanes = scene->exits[lane_idx];
    lane->entry_lanes = scene->entries[lane_idx];
    lane->length = hypotf(x1 - x0, y1 - y0);
    for (int p = 0; p < NEXT_TEST_POINT_COUNT; p++) {
        float fraction = (float) p / (float) (NEXT_TEST_POINT_COUNT - 1);
        lane->x[p] = x0 + fraction * (x1 - x0);
        lane->y[p] = y0 + fraction * (y1 - y0);
        lane->headings[p] = atan2f(y1 - y0, x1 - x0);
        lane->widths[p] = NEXT_TEST_LANE_WIDTH_M;
        lane->cum_lengths[p] = fraction * lane->length;
    }
}

static void connect_lanes(NextStopLineScene *scene, int from_idx, int to_idx) {
    RoadMapElement *from = &scene->lanes[from_idx];
    RoadMapElement *to = &scene->lanes[to_idx];
    from->exit_lanes[from->num_exits++] = to_idx;
    to->entry_lanes[to->num_entries++] = from_idx;
}

static void set_light_state(NextStopLineScene *scene, int light_idx, int state) {
    for (int t = 0; t < NEXT_TEST_STATE_COUNT; t++) {
        scene->light_states[light_idx][t] = state;
    }
}

static void set_only_red(NextStopLineScene *scene, int red_light_idx) {
    for (int light_idx = 0; light_idx < NEXT_TEST_LIGHT_COUNT; light_idx++) {
        bool is_red = light_idx == red_light_idx;
        set_light_state(scene, light_idx, is_red ? TRAFFIC_CONTROL_STATE_RED : TRAFFIC_CONTROL_STATE_GREEN);
    }
}

// eastbound light, its stop line as wide as a lane
static void lay_light(NextStopLineScene *scene, int light_idx, float x, float lane_y, int controlled_lane_idx) {
    TrafficControlElement *light = &scene->lights[light_idx];
    light->type = TRAFFIC_CONTROL_TYPE_TRAFFIC_LIGHT;
    light->stop_line[0] = x;
    light->stop_line[1] = lane_y - 0.5f * NEXT_TEST_LANE_WIDTH_M;
    light->stop_line[3] = x;
    light->stop_line[4] = lane_y + 0.5f * NEXT_TEST_LANE_WIDTH_M;
    light->state_size = NEXT_TEST_STATE_COUNT;
    light->states = scene->light_states[light_idx];
    light->num_controlled_lanes = 1;
    light->controlled_lanes = scene->light_lanes[light_idx];
    light->controlled_lanes[0] = controlled_lane_idx;
    light->junction_id = -1;
    light->phase_idx = -1;
}

static NextStopLineScene *create_scene(void) {
    NextStopLineScene *scene = (NextStopLineScene *) calloc(1, sizeof(NextStopLineScene));
    float start_x = NEXT_TEST_LANE_START_X_M;
    lay_lane(scene, LANE_MAIN_IN, start_x, NEXT_TEST_MAIN_Y_M, 0.0f, NEXT_TEST_MAIN_Y_M);
    lay_lane(scene, LANE_MAIN_OUT, 0.0f, NEXT_TEST_MAIN_Y_M, 40.0f, NEXT_TEST_MAIN_Y_M);
    lay_lane(scene, LANE_MAIN_NEXT, 40.0f, NEXT_TEST_MAIN_Y_M, 120.0f, NEXT_TEST_MAIN_Y_M);
    lay_lane(scene, LANE_MAIN_FORK, 40.0f, NEXT_TEST_MAIN_Y_M, 80.0f, 8.25f);
    lay_lane(scene, LANE_TURN_IN, start_x, NEXT_TEST_TURN_Y_M, 0.0f, NEXT_TEST_TURN_Y_M);
    lay_lane(scene, LANE_TURN_OUT, 0.0f, NEXT_TEST_TURN_Y_M, 10.0f, NEXT_TEST_TURN_Y_M + 10.0f);
    lay_lane(scene, LANE_FREE, start_x, NEXT_TEST_FREE_Y_M, 120.0f, NEXT_TEST_FREE_Y_M);
    lay_lane(scene, LANE_ONCOMING, 120.0f, NEXT_TEST_ONCOMING_Y_M, start_x, NEXT_TEST_ONCOMING_Y_M);
    lay_lane(scene, LANE_LOOP, start_x, NEXT_TEST_LOOP_Y_M, 100.0f, NEXT_TEST_LOOP_Y_M);
    lay_lane(scene, LANE_LOOP_BACK, 100.0f, NEXT_TEST_LOOP_Y_M, 60.0f, 40.0f);
    lay_lane(scene, LANE_LOOP_IN, 60.0f, 40.0f, NEXT_TEST_LOOP_LINE_X_M, 40.0f);
    lay_lane(scene, LANE_LOOP_OUT, NEXT_TEST_LOOP_LINE_X_M, 40.0f, 120.0f, 40.0f);
    connect_lanes(scene, LANE_MAIN_IN, LANE_MAIN_OUT);
    connect_lanes(scene, LANE_MAIN_OUT, LANE_MAIN_NEXT);
    connect_lanes(scene, LANE_MAIN_OUT, LANE_MAIN_FORK);
    connect_lanes(scene, LANE_TURN_IN, LANE_TURN_OUT);
    connect_lanes(scene, LANE_LOOP, LANE_LOOP_BACK);
    connect_lanes(scene, LANE_LOOP_BACK, LANE_LOOP_IN);
    connect_lanes(scene, LANE_LOOP_IN, LANE_LOOP_OUT);
    lay_light(scene, LIGHT_MAIN, 0.0f, NEXT_TEST_MAIN_Y_M, LANE_MAIN_OUT);
    lay_light(scene, LIGHT_TURN, 0.0f, NEXT_TEST_TURN_Y_M, LANE_TURN_OUT);
    lay_light(scene, LIGHT_NEXT, NEXT_TEST_NEXT_LINE_X_M, NEXT_TEST_MAIN_Y_M, LANE_MAIN_NEXT);
    lay_light(scene, LIGHT_FORK, NEXT_TEST_NEXT_LINE_X_M, NEXT_TEST_FORK_LINE_Y_M, LANE_MAIN_FORK);
    lay_light(scene, LIGHT_LOOP, NEXT_TEST_LOOP_LINE_X_M, 40.0f, LANE_LOOP_OUT);
    set_only_red(scene, -1);

    Drive *env = &scene->env;
    env->map_name = next_test_map_name;
    env->road_elements = scene->lanes;
    env->num_road_elements = NEXT_TEST_LANE_COUNT;
    env->traffic_elements = scene->lights;
    env->num_traffic_elements = NEXT_TEST_LIGHT_COUNT;
    env->obs_lane_stride = 1;
    env->obs_boundary_stride = 1;
    env->timestep = 5;
    env->agents = &scene->agent;
    env->num_total_agents = 1;
    env->red_light_next_stop_line_only = 1;
    init_red_light_lateral_ranges(env);
    init_grid_map(env);
    build_lane_stop_lines(env);
    return scene;
}

static void free_scene(NextStopLineScene *scene) {
    free_lane_stop_lines(&scene->env.lane_stop_lines);
    free_grid_map(scene->env.grid_map);
    for (int lane_idx = 0; lane_idx < NEXT_TEST_LANE_COUNT; lane_idx++) {
        free(scene->lanes[lane_idx].observation_segments);
    }
    free(scene);
}

// one step to a pose with the lane choice of the simulator; true when it adds a violation
static bool step_to(NextStopLineScene *scene, float x, float y, float heading) {
    Agent *agent = &scene->agent;
    copy_pose_to_prev(agent);
    agent->sim_x = x;
    agent->sim_y = y;
    agent->sim_heading = heading;
    agent->cos_heading = cosf(heading);
    agent->sin_heading = sinf(heading);
    refresh_lane_association(&scene->env, agent);
    update_next_stop_line(&scene->env, agent);
    return check_red_light_violation(&scene->env, 0);
}

static void place_at(NextStopLineScene *scene, float x, float y, float heading) {
    scene->agent = drive_test_agent(x, y, heading);
    reset_agent_state(&scene->agent);
    step_to(scene, x, y, heading);
}

// violations of a straight drive at the heading of the way there
static int drive_to(NextStopLineScene *scene, float x, float y) {
    float start_x = scene->agent.sim_x;
    float start_y = scene->agent.sim_y;
    float distance_m = hypotf(x - start_x, y - start_y);
    int step_count = (int) ceilf(distance_m / NEXT_TEST_STEP_M);
    int violation_count = 0;
    for (int step = 1; step <= step_count; step++) {
        float fraction = (float) step / (float) step_count;
        float step_x = start_x + fraction * (x - start_x);
        float step_y = start_y + fraction * (y - start_y);
        violation_count += step_to(scene, step_x, step_y, atan2f(y - start_y, x - start_x));
    }
    return violation_count;
}

static int test_stop_lines_are_placed_on_lanes(void) {
    NextStopLineScene *scene = create_scene();
    const LaneStopLines *stop_lines = &scene->env.lane_stop_lines;
    int line_count = stop_lines->on_lane_offsets[NEXT_TEST_LANE_COUNT];
    EXPECT_EQ_INT(line_count, NEXT_TEST_LIGHT_COUNT);
    // the controlled lane starts at the stop line, so it lies on the lane before it
    const LaneStopLine *main_line = &stop_lines->lines[stop_lines->on_lane_offsets[LANE_MAIN_IN]];
    EXPECT_EQ_INT(main_line->light_idx, LIGHT_MAIN);
    EXPECT_NEAR(main_line->arc_m, 100.0f, 1e-3f);
    // a stop line in the middle of the controlled lane stays there
    const LaneStopLine *next_line = &stop_lines->lines[stop_lines->on_lane_offsets[LANE_MAIN_NEXT]];
    EXPECT_EQ_INT(next_line->light_idx, LIGHT_NEXT);
    EXPECT_EQ_INT(next_line->lane_idx, LANE_MAIN_NEXT);
    EXPECT_NEAR(next_line->arc_m, 20.0f, 1e-3f);
    // past the lanes without one, the first stop line ahead on each branch
    const int *after_main = &stop_lines->after_lane[stop_lines->after_lane_offsets[LANE_MAIN_IN]];
    EXPECT_EQ_INT(stop_lines->after_lane_offsets[LANE_MAIN_IN + 1] - stop_lines->after_lane_offsets[LANE_MAIN_IN], 2);
    EXPECT_EQ_INT(stop_lines->lines[after_main[0]].light_idx, LIGHT_NEXT);
    EXPECT_EQ_INT(stop_lines->lines[after_main[1]].light_idx, LIGHT_FORK);
    EXPECT_EQ_INT(stop_lines->after_lane_offsets[LANE_FREE + 1] - stop_lines->after_lane_offsets[LANE_FREE], 0);
    free_scene(scene);
    return 0;
}

static void move_main_line(NextStopLineScene *scene, float x) {
    lay_light(scene, LIGHT_MAIN, x, NEXT_TEST_MAIN_Y_M, LANE_MAIN_OUT);
    init_red_light_lateral_ranges(&scene->env);
    free_lane_stop_lines(&scene->env.lane_stop_lines);
    build_lane_stop_lines(&scene->env);
}

static int test_stop_line_near_a_lane_start_goes_on_the_lane_before(void) {
    NextStopLineScene *scene = create_scene();
    const LaneStopLines *stop_lines = &scene->env.lane_stop_lines;
    move_main_line(scene, 0.1f);
    EXPECT_EQ_INT(stop_lines->on_lane_offsets[LANE_MAIN_IN + 1] - stop_lines->on_lane_offsets[LANE_MAIN_IN], 1);
    EXPECT_NEAR(stop_lines->lines[stop_lines->on_lane_offsets[LANE_MAIN_IN]].arc_m, 100.0f, 1e-3f);
    move_main_line(scene, 1.0f);
    EXPECT_EQ_INT(stop_lines->on_lane_offsets[LANE_MAIN_IN + 1] - stop_lines->on_lane_offsets[LANE_MAIN_IN], 0);
    // before the controlled lane, in the middle of the lane that leads into it
    move_main_line(scene, -30.0f);
    EXPECT_NEAR(stop_lines->lines[stop_lines->on_lane_offsets[LANE_MAIN_IN]].arc_m, 70.0f, 1e-3f);
    free_scene(scene);
    return 0;
}

static int count_straight_violations(int red_light_idx, float y) {
    NextStopLineScene *scene = create_scene();
    set_only_red(scene, red_light_idx);
    place_at(scene, -30.0f, y, 0.0f);
    int violation_count = drive_to(scene, 30.0f, y);
    free_scene(scene);
    return violation_count;
}

static int test_car_in_lane_is_judged_by_its_own_light(void) {
    EXPECT_EQ_INT(count_straight_violations(LIGHT_MAIN, NEXT_TEST_MAIN_Y_M), 1);
    EXPECT_EQ_INT(count_straight_violations(LIGHT_TURN, NEXT_TEST_MAIN_Y_M), 0);
    EXPECT_EQ_INT(count_straight_violations(LIGHT_MAIN, NEXT_TEST_TURN_Y_M), 0);
    EXPECT_EQ_INT(count_straight_violations(LIGHT_TURN, NEXT_TEST_TURN_Y_M), 1);
    EXPECT_EQ_INT(count_straight_violations(LIGHT_MAIN, NEXT_TEST_FREE_Y_M), 0);
    // half over the neighbour's lane, center still in its own
    EXPECT_EQ_INT(count_straight_violations(LIGHT_TURN, NEXT_TEST_MAIN_Y_M + 1.5f), 0);
    EXPECT_EQ_INT(count_straight_violations(LIGHT_MAIN, NEXT_TEST_MAIN_Y_M + 1.5f), 1);
    return 0;
}

// leaves the main lane at 45 degrees or more, drives beside it and passes x = 0 at the given y
static int count_bypass_violations(int red_light_idx, float y) {
    NextStopLineScene *scene = create_scene();
    set_only_red(scene, red_light_idx);
    place_at(scene, -40.0f, NEXT_TEST_MAIN_Y_M, 0.0f);
    int violation_count = drive_to(scene, -30.0f, NEXT_TEST_MAIN_Y_M);
    violation_count += drive_to(scene, -29.0f, y);
    violation_count += drive_to(scene, 8.0f, y);
    free_scene(scene);
    return violation_count;
}

static int test_bypass_is_judged_by_the_light_of_the_lane_left(void) {
    EXPECT_EQ_INT(count_bypass_violations(LIGHT_MAIN, NEXT_TEST_ONCOMING_Y_M), 1);
    EXPECT_EQ_INT(count_bypass_violations(LIGHT_TURN, NEXT_TEST_ONCOMING_Y_M), 0);
    EXPECT_EQ_INT(count_bypass_violations(LIGHT_MAIN, -15.0f), 1);
    // 15 m past the end of the stop line
    EXPECT_EQ_INT(count_bypass_violations(LIGHT_MAIN, -18.0f), 1);
    EXPECT_EQ_INT(count_bypass_violations(LIGHT_MAIN, -19.0f), 0);
    return 0;
}

static int test_lane_change_hands_over_to_the_new_lane(void) {
    NextStopLineScene *scene = create_scene();
    set_only_red(scene, LIGHT_MAIN);
    place_at(scene, -40.0f, NEXT_TEST_MAIN_Y_M, 0.0f);
    EXPECT_EQ_INT(drive_to(scene, -20.0f, NEXT_TEST_TURN_Y_M), 0);
    EXPECT_EQ_INT(drive_to(scene, 6.0f, NEXT_TEST_TURN_Y_M), 0);
    set_only_red(scene, LIGHT_TURN);
    place_at(scene, -40.0f, NEXT_TEST_MAIN_Y_M, 0.0f);
    EXPECT_EQ_INT(drive_to(scene, -20.0f, NEXT_TEST_TURN_Y_M), 0);
    EXPECT_EQ_INT(drive_to(scene, 6.0f, NEXT_TEST_TURN_Y_M), 1);
    free_scene(scene);
    return 0;
}

static int test_stop_line_stays_fixed_while_on_it(void) {
    NextStopLineScene *scene = create_scene();
    place_at(scene, -10.0f, NEXT_TEST_MAIN_Y_M, 0.0f);
    EXPECT_EQ_INT(drive_to(scene, -1.0f, NEXT_TEST_MAIN_Y_M), 0);
    // on the main line the center slips into the turn lane before the light turns red
    EXPECT_FALSE(step_to(scene, -0.8f, NEXT_TEST_TURN_Y_M, 0.0f));
    EXPECT_EQ_INT(scene->agent.current_lane_idx, LANE_TURN_IN);
    set_only_red(scene, LIGHT_TURN);
    EXPECT_FALSE(step_to(scene, -0.6f, NEXT_TEST_TURN_Y_M, 0.0f));
    set_only_red(scene, LIGHT_MAIN);
    EXPECT_TRUE(step_to(scene, -0.4f, NEXT_TEST_TURN_Y_M, 0.0f));
    free_scene(scene);
    return 0;
}

static int test_one_violation_per_stay(void) {
    NextStopLineScene *scene = create_scene();
    set_only_red(scene, LIGHT_MAIN);
    place_at(scene, -10.0f, NEXT_TEST_MAIN_Y_M, 0.0f);
    EXPECT_EQ_INT(drive_to(scene, 0.0f, NEXT_TEST_MAIN_Y_M), 1);
    set_only_red(scene, -1);
    EXPECT_FALSE(step_to(scene, 0.0f, NEXT_TEST_MAIN_Y_M, 0.0f));
    set_only_red(scene, LIGHT_MAIN);
    EXPECT_FALSE(step_to(scene, 0.0f, NEXT_TEST_MAIN_Y_M, 0.0f));
    // back off the line, then onto it again
    EXPECT_FALSE(step_to(scene, -3.0f, NEXT_TEST_MAIN_Y_M, 0.0f));
    EXPECT_TRUE(step_to(scene, -1.0f, NEXT_TEST_MAIN_Y_M, 0.0f));
    // a new episode starts without any of it
    reset_agent_state(&scene->agent);
    EXPECT_EQ_INT(scene->agent.red_light_lane_idx, -1);
    EXPECT_EQ_INT(scene->agent.red_light_stop_line_idx, -1);
    EXPECT_EQ_INT(scene->agent.red_light_latched_idx, -1);
    free_scene(scene);
    return 0;
}

static int test_red_while_the_tail_clears_the_line(void) {
    NextStopLineScene *scene = create_scene();
    place_at(scene, -10.0f, NEXT_TEST_MAIN_Y_M, 0.0f);
    EXPECT_EQ_INT(drive_to(scene, 2.9f, NEXT_TEST_MAIN_Y_M), 0);
    set_only_red(scene, LIGHT_MAIN);
    // rear 0.9 m past the line: the 1 m clearance point still lies before it
    EXPECT_TRUE(step_to(scene, 2.9f, NEXT_TEST_MAIN_Y_M, 0.0f));
    set_only_red(scene, -1);
    place_at(scene, -10.0f, NEXT_TEST_MAIN_Y_M, 0.0f);
    EXPECT_EQ_INT(drive_to(scene, 3.1f, NEXT_TEST_MAIN_Y_M), 0);
    set_only_red(scene, LIGHT_MAIN);
    EXPECT_FALSE(step_to(scene, 3.1f, NEXT_TEST_MAIN_Y_M, 0.0f));
    free_scene(scene);
    return 0;
}

static int test_passed_line_hands_over_to_the_next_one_off_lane(void) {
    NextStopLineScene *scene = create_scene();
    place_at(scene, -10.0f, NEXT_TEST_MAIN_Y_M, 0.0f);
    EXPECT_EQ_INT(drive_to(scene, -9.0f, NEXT_TEST_ONCOMING_Y_M), 0);
    EXPECT_EQ_INT(drive_to(scene, 5.0f, NEXT_TEST_ONCOMING_Y_M), 0);
    EXPECT_EQ_INT(scene->agent.red_light_lane_idx, LANE_MAIN_IN);
    // back over the passed line off the lanes: it is no longer the next one
    set_only_red(scene, LIGHT_MAIN);
    EXPECT_FALSE(step_to(scene, 1.0f, NEXT_TEST_ONCOMING_Y_M, 0.0f));
    set_only_red(scene, LIGHT_FORK);
    EXPECT_EQ_INT(drive_to(scene, 66.0f, NEXT_TEST_ONCOMING_Y_M), 1);
    EXPECT_EQ_INT(scene->agent.red_light_latched_idx, -1);
    free_scene(scene);
    return 0;
}

static int test_line_backed_away_from_stays_the_next_one(void) {
    NextStopLineScene *scene = create_scene();
    place_at(scene, -10.0f, NEXT_TEST_MAIN_Y_M, 0.0f);
    EXPECT_EQ_INT(drive_to(scene, -9.0f, NEXT_TEST_ONCOMING_Y_M), 0);
    EXPECT_EQ_INT(drive_to(scene, -1.0f, NEXT_TEST_ONCOMING_Y_M), 0);
    EXPECT_FALSE(step_to(scene, -4.0f, NEXT_TEST_ONCOMING_Y_M, 0.0f));
    set_only_red(scene, LIGHT_MAIN);
    EXPECT_EQ_INT(drive_to(scene, 6.0f, NEXT_TEST_ONCOMING_Y_M), 1);
    free_scene(scene);
    return 0;
}

// off its lane before a fork, a car is judged by the nearest branch
static int test_bypass_past_a_fork_takes_the_nearest_branch(void) {
    int red_lights[2] = {LIGHT_NEXT, LIGHT_FORK};
    float bypass_y[2] = {-9.0f, NEXT_TEST_FAR_SIDE_Y_M};
    for (int red = 0; red < 2; red++) {
        for (int side = 0; side < 2; side++) {
            NextStopLineScene *scene = create_scene();
            set_only_red(scene, red_lights[red]);
            place_at(scene, 38.0f, NEXT_TEST_MAIN_Y_M, 0.0f);
            EXPECT_EQ_INT(drive_to(scene, 39.0f, bypass_y[side]), 0);
            EXPECT_EQ_INT(drive_to(scene, 64.0f, bypass_y[side]), red == side);
            free_scene(scene);
        }
    }
    return 0;
}

static int test_leaving_the_junction_the_wrong_way_no_flag(void) {
    NextStopLineScene *scene = create_scene();
    set_only_red(scene, LIGHT_MAIN);
    place_at(scene, 20.0f, NEXT_TEST_ONCOMING_Y_M, (float) M_PI);
    EXPECT_EQ_INT(drive_to(scene, -20.0f, NEXT_TEST_ONCOMING_Y_M), 0);
    place_at(scene, 20.0f, NEXT_TEST_MAIN_Y_M, (float) M_PI);
    EXPECT_EQ_INT(drive_to(scene, -20.0f, NEXT_TEST_MAIN_Y_M), 0);
    free_scene(scene);
    return 0;
}

static int test_line_past_the_next_lane_is_not_judged_from_the_lane(void) {
    NextStopLineScene *scene = create_scene();
    set_only_red(scene, LIGHT_LOOP);
    // the extension of the loop's stop line reaches the lane that leads there two exits earlier
    place_at(scene, 60.0f, NEXT_TEST_LOOP_Y_M, 0.0f);
    EXPECT_EQ_INT(drive_to(scene, 95.0f, NEXT_TEST_LOOP_Y_M), 0);
    // off the lanes the same way is a bypass
    place_at(scene, 60.0f, NEXT_TEST_LOOP_Y_M, 0.0f);
    EXPECT_EQ_INT(drive_to(scene, 60.5f, NEXT_TEST_LOOP_Y_M + 3.0f), 0);
    EXPECT_EQ_INT(drive_to(scene, 95.0f, NEXT_TEST_LOOP_Y_M + 3.0f), 1);
    free_scene(scene);
    return 0;
}

// violations past x = 0 at the given y after the car was last in a lane that leads elsewhere
static int count_violations_beside_other_lanes(int red_light_idx, int left_lane_idx, float start_x, float y) {
    NextStopLineScene *scene = create_scene();
    set_only_red(scene, red_light_idx);
    place_at(scene, start_x, scene->lanes[left_lane_idx].y[0], 0.0f);
    if (scene->agent.red_light_lane_idx != left_lane_idx) {
        free_scene(scene);
        return -1;
    }
    scene->agent.sim_y = y;
    int violation_count = drive_to(scene, 6.0f, y);
    free_scene(scene);
    return violation_count;
}

static int test_lane_left_that_leads_elsewhere_gives_way_to_the_lane_beside(void) {
    int left_lanes[2] = {LANE_FREE, LANE_LOOP}; // no stop line ahead, a stop line far from here
    float start_x[2] = {-50.0f, -5.0f};
    for (int left = 0; left < 2; left++) {
        for (int start = 0; start < 2; start++) {
            int lane_idx = left_lanes[left];
            float x = start_x[start];
            EXPECT_EQ_INT(count_violations_beside_other_lanes(LIGHT_TURN, lane_idx, x, NEXT_TEST_FAR_SIDE_Y_M), 1);
            EXPECT_EQ_INT(count_violations_beside_other_lanes(LIGHT_MAIN, lane_idx, x, NEXT_TEST_FAR_SIDE_Y_M), 0);
            EXPECT_EQ_INT(count_violations_beside_other_lanes(LIGHT_TURN, lane_idx, x, 15.0f), 1);
        }
    }
    return 0;
}

// over every lane of the scene, without the grid; RED_LIGHT_LATERAL_EXTENSION_M when none is nearer
static float distance_to_lane_beside_m(const NextStopLineScene *scene) {
    const Agent *agent = &scene->agent;
    float nearest_m = RED_LIGHT_LATERAL_EXTENSION_M;
    for (int i = 0; i < NEXT_TEST_LANE_COUNT; i++) {
        const RoadMapElement *lane = &scene->lanes[i];
        float turn_rad = fabsf(compute_heading_diff(agent->sim_heading, lane->headings[0]));
        if (lane->z[0] != agent->sim_z || turn_rad >= RED_LIGHT_SAME_DIRECTION_HEADING_RAD) {
            continue;
        }
        int end = NEXT_TEST_POINT_COUNT - 1;
        float distance_m = compute_point_to_segment_distance(
            agent->sim_x,
            agent->sim_y,
            lane->x[0],
            lane->y[0],
            lane->x[end],
            lane->y[end]);
        nearest_m = fminf(nearest_m, distance_m);
    }
    return nearest_m;
}

static int test_lane_beside_is_the_nearest_one_within_reach(void) {
    NextStopLineScene *scene = create_scene();
    for (int p = 0; p < NEXT_TEST_POINT_COUNT; p++) {
        scene->z[LANE_TURN_IN][p] = 2.0f * Z_BUFFER; // a bridge
    }
    float headings[3] = {0.0f, 0.5f, (float) M_PI};
    int beside_count = 0;
    for (int i = 0; i < 3 * 72 * 22; i++) {
        float x = NEXT_TEST_LANE_START_X_M + 1.0f + 3.03f * (float) (i / 3 % 72);
        float y = NEXT_TEST_FREE_Y_M + 1.0f + 2.02f * (float) (i / 3 / 72);
        scene->agent = drive_test_agent(x, y, headings[i % 3]);
        float expected_m = distance_to_lane_beside_m(scene);
        float arc_m = 0.0f;
        int lane_idx = find_lane_beside(&scene->env, &scene->agent, &arc_m);
        if (lane_idx == -1) {
            EXPECT_NEAR(expected_m, RED_LIGHT_LATERAL_EXTENSION_M, 1e-3f);
            continue;
        }
        const RoadMapElement *lane = &scene->lanes[lane_idx];
        float beside_x = lane->x[0] + arc_m * cosf(lane->headings[0]);
        float beside_y = lane->y[0] + arc_m * sinf(lane->headings[0]);
        EXPECT_NEAR(hypotf(x - beside_x, y - beside_y), expected_m, 1e-2f);
        beside_count++;
    }
    EXPECT_TRUE(beside_count > 1000);
    // a segment longer than the grid widens the search to the whole grid
    scene->env.lane_stop_lines.max_segment_half_length_m = 1e12f;
    scene->agent = drive_test_agent(0.0f, NEXT_TEST_MAIN_Y_M, 0.0f);
    float main_arc_m;
    EXPECT_TRUE(find_lane_beside(&scene->env, &scene->agent, &main_arc_m) != -1);
    free_scene(scene);
    return 0;
}

// one 5 m step takes the front from before the line at x = 0 to the center past it
static int count_fast_violations(int red_light_idx, int left_lane_idx, float y) {
    NextStopLineScene *scene = create_scene();
    set_only_red(scene, red_light_idx);
    place_at(scene, -12.5f, scene->lanes[left_lane_idx].y[0], 0.0f);
    int violation_count = 0;
    for (float x = -7.5f; x < 20.0f; x += 5.0f) {
        violation_count += step_to(scene, x, y, 0.0f);
    }
    free_scene(scene);
    return violation_count;
}

static int test_line_passed_within_one_step_counts(void) {
    EXPECT_EQ_INT(count_fast_violations(LIGHT_MAIN, LANE_MAIN_IN, NEXT_TEST_MAIN_Y_M), 1);
    EXPECT_EQ_INT(count_fast_violations(LIGHT_TURN, LANE_MAIN_IN, NEXT_TEST_MAIN_Y_M), 0);
    EXPECT_EQ_INT(count_fast_violations(LIGHT_MAIN, LANE_MAIN_IN, NEXT_TEST_FAR_SIDE_Y_M), 1);
    EXPECT_EQ_INT(count_fast_violations(LIGHT_TURN, LANE_MAIN_IN, NEXT_TEST_FAR_SIDE_Y_M), 0);
    // the lane left has no stop line ahead, the lane beside does
    EXPECT_EQ_INT(count_fast_violations(LIGHT_TURN, LANE_FREE, NEXT_TEST_FAR_SIDE_Y_M), 1);
    EXPECT_EQ_INT(count_fast_violations(LIGHT_MAIN, LANE_FREE, NEXT_TEST_FAR_SIDE_Y_M), 0);
    return 0;
}

static int test_lane_change_in_the_step_onto_the_line(void) {
    NextStopLineScene *scene = create_scene();
    set_only_red(scene, LIGHT_MAIN);
    place_at(scene, -2.5f, NEXT_TEST_MAIN_Y_M, 0.0f);
    EXPECT_FALSE(step_to(scene, -1.0f, NEXT_TEST_TURN_Y_M, 0.0f));
    set_only_red(scene, LIGHT_TURN);
    place_at(scene, -2.5f, NEXT_TEST_MAIN_Y_M, 0.0f);
    EXPECT_TRUE(step_to(scene, -1.0f, NEXT_TEST_TURN_Y_M, 0.0f));
    free_scene(scene);
    return 0;
}

static int test_line_beside_holds_while_turned_away_until_passed(void) {
    NextStopLineScene *scene = create_scene();
    set_only_red(scene, LIGHT_TURN);
    place_at(scene, -10.0f, NEXT_TEST_FREE_Y_M, 0.0f);
    EXPECT_FALSE(step_to(scene, -8.0f, NEXT_TEST_FAR_SIDE_Y_M, 0.0f));
    // no lane runs this way
    EXPECT_FALSE(step_to(scene, -6.0f, NEXT_TEST_FAR_SIDE_Y_M, -1.4f));
    EXPECT_FALSE(step_to(scene, -5.0f, NEXT_TEST_FAR_SIDE_Y_M, -1.4f));
    EXPECT_TRUE(step_to(scene, 0.1f, NEXT_TEST_FAR_SIDE_Y_M, -1.4f));
    EXPECT_FALSE(step_to(scene, 4.0f, NEXT_TEST_FAR_SIDE_Y_M, -1.4f));
    EXPECT_FALSE(step_to(scene, 0.1f, NEXT_TEST_FAR_SIDE_Y_M, -1.4f));
    free_scene(scene);
    return 0;
}

static int test_line_beside_is_dropped_back_in_a_lane(void) {
    NextStopLineScene *scene = create_scene();
    set_only_red(scene, LIGHT_TURN);
    place_at(scene, -14.0f, NEXT_TEST_FREE_Y_M, 0.0f);
    EXPECT_FALSE(step_to(scene, -12.0f, NEXT_TEST_FAR_SIDE_Y_M, 0.0f));
    EXPECT_FALSE(step_to(scene, -10.0f, NEXT_TEST_FREE_Y_M, 0.0f));
    EXPECT_EQ_INT(drive_to(scene, 6.0f, NEXT_TEST_FREE_Y_M), 0);
    free_scene(scene);
    return 0;
}

static int test_first_of_two_lines_on_a_lane_comes_next(void) {
    int far_lights[2] = {LIGHT_FORK, LIGHT_MAIN}; // listed after the light at x = 60 and before it
    float far_x = NEXT_TEST_NEXT_LINE_X_M + 20.0f;
    for (int i = 0; i < 2; i++) {
        NextStopLineScene *scene = create_scene();
        lay_light(scene, far_lights[i], far_x, NEXT_TEST_MAIN_Y_M, LANE_MAIN_NEXT);
        init_red_light_lateral_ranges(&scene->env);
        free_lane_stop_lines(&scene->env.lane_stop_lines);
        build_lane_stop_lines(&scene->env);
        const LaneStopLine *lines = scene->env.lane_stop_lines.lines;
        // the car is nearer to the far line
        scene->agent = drive_test_agent(far_x, NEXT_TEST_FREE_Y_M, 0.0f);
        int from_next = find_next_stop_line(&scene->env, &scene->agent, LANE_MAIN_NEXT, 0.0f);
        int from_before = find_next_stop_line(&scene->env, &scene->agent, LANE_MAIN_OUT, 0.0f);
        int from_between = find_next_stop_line(&scene->env, &scene->agent, LANE_MAIN_NEXT, 30.0f);
        EXPECT_EQ_INT(lines[from_next].light_idx, LIGHT_NEXT);
        EXPECT_EQ_INT(lines[from_before].light_idx, LIGHT_NEXT);
        EXPECT_EQ_INT(lines[from_between].light_idx, far_lights[i]);
        free_scene(scene);
    }
    return 0;
}

static int test_lights_of_two_exits_share_a_stop_line(void) {
    for (int red_light_idx = LIGHT_MAIN; red_light_idx <= LIGHT_TURN; red_light_idx++) {
        NextStopLineScene *scene = create_scene();
        connect_lanes(scene, LANE_MAIN_IN, LANE_TURN_OUT);
        lay_light(scene, LIGHT_TURN, 0.0f, NEXT_TEST_MAIN_Y_M, LANE_TURN_OUT);
        init_red_light_lateral_ranges(&scene->env);
        free_lane_stop_lines(&scene->env.lane_stop_lines);
        build_lane_stop_lines(&scene->env);
        set_light_state(scene, LIGHT_MAIN, TRAFFIC_CONTROL_STATE_OFF);
        set_light_state(scene, LIGHT_TURN, TRAFFIC_CONTROL_STATE_OFF);
        place_at(scene, -10.0f, NEXT_TEST_MAIN_Y_M, 0.0f);
        EXPECT_EQ_INT(drive_to(scene, 6.0f, NEXT_TEST_MAIN_Y_M), 0);
        set_light_state(scene, red_light_idx, TRAFFIC_CONTROL_STATE_RED);
        place_at(scene, -10.0f, NEXT_TEST_MAIN_Y_M, 0.0f);
        EXPECT_EQ_INT(drive_to(scene, 6.0f, NEXT_TEST_MAIN_Y_M), 1);
        free_scene(scene);
    }
    return 0;
}

static int test_level_and_training_margin(void) {
    NextStopLineScene *scene = create_scene();
    set_only_red(scene, LIGHT_MAIN);
    scene->env.red_light_train_front_margin_m = 0.3f;
    place_at(scene, -10.0f, NEXT_TEST_MAIN_Y_M, 0.0f);
    EXPECT_FALSE(step_to(scene, -0.4f - NEXT_TEST_HALF_LENGTH_M, NEXT_TEST_MAIN_Y_M, 0.0f));
    EXPECT_TRUE(step_to(scene, -0.2f - NEXT_TEST_HALF_LENGTH_M, NEXT_TEST_MAIN_Y_M, 0.0f));
    scene->env.eval_mode = 1;
    place_at(scene, -10.0f, NEXT_TEST_MAIN_Y_M, 0.0f);
    EXPECT_FALSE(step_to(scene, -0.2f - NEXT_TEST_HALF_LENGTH_M, NEXT_TEST_MAIN_Y_M, 0.0f));
    EXPECT_TRUE(step_to(scene, 0.1f - NEXT_TEST_HALF_LENGTH_M, NEXT_TEST_MAIN_Y_M, 0.0f));
    // a road on another level
    place_at(scene, -10.0f, NEXT_TEST_MAIN_Y_M, 0.0f);
    scene->agent.sim_z = 6.0f;
    EXPECT_EQ_INT(drive_to(scene, 6.0f, NEXT_TEST_MAIN_Y_M), 0);
    free_scene(scene);
    return 0;
}

static int test_yellow_is_no_violation(void) {
    NextStopLineScene *scene = create_scene();
    set_light_state(scene, LIGHT_MAIN, TRAFFIC_CONTROL_STATE_YELLOW);
    place_at(scene, -10.0f, NEXT_TEST_MAIN_Y_M, 0.0f);
    EXPECT_EQ_INT(drive_to(scene, 6.0f, NEXT_TEST_MAIN_Y_M), 0);
    free_scene(scene);
    return 0;
}

static int test_moved_stop_line_rebuilds_the_lines(void) {
    NextStopLineScene *scene = create_scene();
    set_only_red(scene, LIGHT_MAIN);
    place_at(scene, -10.0f, NEXT_TEST_MAIN_Y_M, 0.0f);
    EXPECT_EQ_INT(drive_to(scene, 0.0f, NEXT_TEST_MAIN_Y_M), 1);
    int light_idx = LIGHT_MAIN;
    float moved_line[6] = {5.0f, -3.5f, 0.0f, 5.0f, 0.0f, 0.0f};
    EXPECT_EQ_INT(c_set_traffic_light_lines(&scene->env, 1, &light_idx, moved_line), 0);
    EXPECT_EQ_INT(scene->agent.red_light_stop_line_idx, -1);
    EXPECT_EQ_INT(scene->agent.red_light_latched_idx, -1);
    const LaneStopLines *stop_lines = &scene->env.lane_stop_lines;
    const LaneStopLine *moved = &stop_lines->lines[stop_lines->on_lane_offsets[LANE_MAIN_OUT]];
    EXPECT_EQ_INT(moved->light_idx, LIGHT_MAIN);
    EXPECT_NEAR(moved->arc_m, 5.0f, 1e-3f);
    EXPECT_FALSE(step_to(scene, 2.9f, NEXT_TEST_MAIN_Y_M, 0.0f));
    EXPECT_TRUE(step_to(scene, 3.1f, NEXT_TEST_MAIN_Y_M, 0.0f));
    free_scene(scene);
    return 0;
}

static int test_default_keeps_the_lines_of_other_lanes(void) {
    NextStopLineScene *scene = create_scene();
    set_only_red(scene, LIGHT_TURN);
    scene->env.red_light_next_stop_line_only = 0;
    place_at(scene, -10.0f, NEXT_TEST_MAIN_Y_M, 0.0f);
    EXPECT_EQ_INT(drive_to(scene, 6.0f, NEXT_TEST_MAIN_Y_M), 1);
    free_scene(scene);
    return 0;
}

enum {
    LIGHT_LANE_OUTSIDE_MAP,
    LIGHT_LANE_CUT,
    EXIT_OUTSIDE_MAP,
    EXIT_TO_ROAD_EDGE,
    NEGATIVE_ENTRY_COUNT,
    EXIT_CUT, // valid
    BROKEN_REFERENCE_COUNT
};

static void break_reference(NextStopLineScene *scene, int broken) {
    if (broken == LIGHT_LANE_OUTSIDE_MAP || broken == LIGHT_LANE_CUT) {
        scene->lights[LIGHT_MAIN].controlled_lanes[0] = broken == LIGHT_LANE_CUT ? -1 : NEXT_TEST_LANE_COUNT;
    } else if (broken == EXIT_OUTSIDE_MAP || broken == EXIT_CUT) {
        scene->lanes[LANE_LOOP].exit_lanes[0] = broken == EXIT_CUT ? -1 : NEXT_TEST_LANE_COUNT;
    } else if (broken == EXIT_TO_ROAD_EDGE) {
        scene->lanes[LANE_LOOP_BACK].type = ROAD_EDGE_BOUNDARY;
    } else {
        scene->lanes[LANE_MAIN_OUT].num_entries = -1;
    }
}

static int build_exit_code(int broken) {
    fflush(stdout);
    pid_t child = fork();
    if (child == 0) {
        NextStopLineScene *scene = create_scene();
        break_reference(scene, broken);
        free_lane_stop_lines(&scene->env.lane_stop_lines);
        build_lane_stop_lines(&scene->env);
        _exit(EXIT_SUCCESS);
    }
    int status = 0;
    waitpid(child, &status, 0);
    return WIFEXITED(status) ? WEXITSTATUS(status) : -1;
}

static int test_broken_lane_reference_aborts(void) {
    for (int broken = 0; broken < BROKEN_REFERENCE_COUNT; broken++) {
        EXPECT_EQ_INT(build_exit_code(broken), broken == EXIT_CUT ? EXIT_SUCCESS : EXIT_FAILURE);
    }
    return 0;
}

static Drive next_stop_line_map_env(void) {
    const char *map_file = "./opengigaflow/resources/carla/opendrive__Town10HD.bin";
    Drive env = drive_test_env_config(map_file, SIMULATION_MODE_GIGAFLOW, NEXT_TEST_MAP_AGENT_COUNT, 0);
    env.traffic_light_removal = 0;
    env.red_light_next_stop_line_only = 1;
    env.red_light_train_front_margin_m = 0.3f;
    allocate(&env);
    c_reset(&env);
    return env;
}

static void turn_map_lights_red(Drive *env) {
    for (int i = 0; i < env->num_traffic_elements; i++) {
        TrafficControlElement *light = &env->traffic_elements[i];
        for (int t = 0; t < light->state_size && light->type == TRAFFIC_CONTROL_TYPE_TRAFFIC_LIGHT; t++) {
            light->states[t] = TRAFFIC_CONTROL_STATE_RED;
        }
    }
}

static int test_no_spawn_starts_on_its_red_line(void) {
    Drive env = next_stop_line_map_env();
    turn_map_lights_red(&env);
    int agent_idx = env.active_agent_indices[0];
    Agent *agent = &env.agents[agent_idx];
    int spawned_count = 0;
    for (int spawn = 0; spawn < NEXT_TEST_MAP_SPAWN_COUNT; spawn++) {
        invalidate_agent(agent);
        if (!spawn_agent(&env, agent_idx, 0)) {
            continue;
        }
        spawned_count++;
        reset_agent_state(agent);
        compute_metrics(&env, agent_idx, 0);
        EXPECT_TRUE(agent->red_light_lane_idx != -1);
        EXPECT_TRUE(agent->metrics_array[RED_LIGHT_IDX] == 0.0f);
    }
    EXPECT_TRUE(spawned_count > NEXT_TEST_MAP_SPAWN_COUNT / 2);
    free_allocated(&env);
    return 0;
}

static int test_metrics_flag_cars_driving_on_through_red(void) {
    Drive env = next_stop_line_map_env();
    int violation_count = 0;
    for (int reset = 0; reset < NEXT_TEST_MAP_RESET_COUNT; reset++) {
        env.timestep = 1;
        c_reset(&env);
        turn_map_lights_red(&env);
        for (int step = 0; step < NEXT_TEST_MAP_STEP_COUNT; step++) {
            for (int i = 0; i < env.active_agent_count; i++) {
                Agent *agent = &env.agents[env.active_agent_indices[i]];
                if (agent->removed || agent->stopped) {
                    continue;
                }
                copy_pose_to_prev(agent);
                agent->sim_x += NEXT_TEST_STEP_M * agent->cos_heading;
                agent->sim_y += NEXT_TEST_STEP_M * agent->sin_heading;
                compute_metrics(&env, env.active_agent_indices[i], i);
                violation_count += agent->metrics_array[RED_LIGHT_IDX] != 0.0f;
            }
        }
    }
    EXPECT_TRUE(violation_count > 0);
    free_allocated(&env);
    return 0;
}

int main(void) {
    int failures = 0;
    RUN_TEST(test_stop_lines_are_placed_on_lanes);
    RUN_TEST(test_stop_line_near_a_lane_start_goes_on_the_lane_before);
    RUN_TEST(test_car_in_lane_is_judged_by_its_own_light);
    RUN_TEST(test_bypass_is_judged_by_the_light_of_the_lane_left);
    RUN_TEST(test_lane_change_hands_over_to_the_new_lane);
    RUN_TEST(test_stop_line_stays_fixed_while_on_it);
    RUN_TEST(test_one_violation_per_stay);
    RUN_TEST(test_red_while_the_tail_clears_the_line);
    RUN_TEST(test_passed_line_hands_over_to_the_next_one_off_lane);
    RUN_TEST(test_line_backed_away_from_stays_the_next_one);
    RUN_TEST(test_bypass_past_a_fork_takes_the_nearest_branch);
    RUN_TEST(test_leaving_the_junction_the_wrong_way_no_flag);
    RUN_TEST(test_line_past_the_next_lane_is_not_judged_from_the_lane);
    RUN_TEST(test_lane_left_that_leads_elsewhere_gives_way_to_the_lane_beside);
    RUN_TEST(test_lane_beside_is_the_nearest_one_within_reach);
    RUN_TEST(test_line_passed_within_one_step_counts);
    RUN_TEST(test_lane_change_in_the_step_onto_the_line);
    RUN_TEST(test_line_beside_holds_while_turned_away_until_passed);
    RUN_TEST(test_line_beside_is_dropped_back_in_a_lane);
    RUN_TEST(test_first_of_two_lines_on_a_lane_comes_next);
    RUN_TEST(test_lights_of_two_exits_share_a_stop_line);
    RUN_TEST(test_level_and_training_margin);
    RUN_TEST(test_yellow_is_no_violation);
    RUN_TEST(test_moved_stop_line_rebuilds_the_lines);
    RUN_TEST(test_default_keeps_the_lines_of_other_lanes);
    RUN_TEST(test_broken_lane_reference_aborts);
    RUN_TEST(test_no_spawn_starts_on_its_red_line);
    RUN_TEST(test_metrics_flag_cars_driving_on_through_red);
    return test_summary(failures);
}
