#define OPENGIGAFLOW_OVERRIDE_TRAFFIC_LIGHT_STATES "overrides/junction_phases.h"

#include "include/drive_fixture.h"
#include "include/test.h"

// Three lights of one junction (phases 0..2) plus one standalone light; eval cycle 10/3/2 s at dt 0.1.
#define LIGHT_COUNT 4
#define JUNCTION_LIGHT_COUNT 3
#define STATE_COUNT 900
#define SLOT_STEPS 150
#define SLOT_GREEN_STEPS 100
#define SLOT_NON_RED_STEPS 130
#define JUNCTION_CYCLE_STEPS (JUNCTION_LIGHT_COUNT * SLOT_STEPS)
#define MAP_SCENARIO_LENGTH 600
#define SINGLE_PHASE_JUNCTION_ID 43

static int light_states[LIGHT_COUNT][STATE_COUNT];

static Drive drive_test_lights_env(TrafficControlElement *lights, int eval_mode) {
    Drive env = {0};
    env.eval_mode = eval_mode;
    env.dt = 0.1f;
    env.traffic_light_green_min_s = 3.0f;
    env.traffic_light_yellow_min_s = 2.0f;
    env.traffic_light_yellow_max_s = 3.0f;
    env.scenario_length = STATE_COUNT;
    env.num_traffic_elements = LIGHT_COUNT;
    env.traffic_elements = lights;
    rng_seed(&env.rng_state, 7);
    memset(light_states, 0, sizeof(light_states));
    for (int i = 0; i < LIGHT_COUNT; i++) {
        lights[i] = (TrafficControlElement) {0};
        lights[i].type = TRAFFIC_CONTROL_TYPE_TRAFFIC_LIGHT;
        lights[i].state_size = STATE_COUNT;
        lights[i].states = light_states[i];
        lights[i].junction_id = i < JUNCTION_LIGHT_COUNT ? 42 : -1;
        lights[i].phase_idx = i < JUNCTION_LIGHT_COUNT ? i : -1;
    }
    return env;
}

static int count_state(const int *states, int state) {
    int count = 0;
    for (int t = 0; t < STATE_COUNT; t++) {
        count += states[t] == state;
    }
    return count;
}

static int test_junction_lights_never_green_together(void) {
    TrafficControlElement lights[LIGHT_COUNT];
    Drive env = drive_test_lights_env(lights, 1);
    generate_traffic_light_states(&env);
    for (int t = 0; t < STATE_COUNT; t++) {
        int non_red = 0;
        for (int i = 0; i < JUNCTION_LIGHT_COUNT; i++) {
            non_red += lights[i].states[t] != TRAFFIC_CONTROL_STATE_RED;
        }
        EXPECT_TRUE(non_red <= 1);
    }
    return 0;
}

// Where phase 0 turns green fixes every step of every light: one slot per phase in phase order, green -> yellow -> red
static int test_junction_lights_share_cycle_and_take_turns(void) {
    TrafficControlElement lights[LIGHT_COUNT];
    Drive env = drive_test_lights_env(lights, 1);
    generate_traffic_light_states(&env);
    int phase_0_green_onset = -1;
    for (int t = 1; t <= JUNCTION_CYCLE_STEPS && phase_0_green_onset < 0; t++) {
        int turns_green = lights[0].states[t] == TRAFFIC_CONTROL_STATE_GREEN
            && lights[0].states[t - 1] != TRAFFIC_CONTROL_STATE_GREEN;
        phase_0_green_onset = turns_green ? t : -1;
    }
    EXPECT_TRUE(phase_0_green_onset > 0);
    for (int t = 0; t < STATE_COUNT; t++) {
        for (int i = 0; i < JUNCTION_LIGHT_COUNT; i++) {
            int steps_since_slot_start = t - phase_0_green_onset - i * SLOT_STEPS + 2 * JUNCTION_CYCLE_STEPS;
            int slot_step = steps_since_slot_start % JUNCTION_CYCLE_STEPS;
            int expected_state = TRAFFIC_CONTROL_STATE_RED;
            if (slot_step < SLOT_GREEN_STEPS) {
                expected_state = TRAFFIC_CONTROL_STATE_GREEN;
            } else if (slot_step < SLOT_NON_RED_STEPS) {
                expected_state = TRAFFIC_CONTROL_STATE_YELLOW;
            }
            EXPECT_EQ_INT(lights[i].states[t], expected_state);
        }
    }
    return 0;
}

static int test_lights_of_one_phase_show_the_same_states(void) {
    TrafficControlElement lights[LIGHT_COUNT];
    Drive env = drive_test_lights_env(lights, 1);
    lights[3].junction_id = lights[0].junction_id;
    lights[3].phase_idx = lights[0].phase_idx;
    generate_traffic_light_states(&env);
    EXPECT_EQ_INT(memcmp(lights[3].states, lights[0].states, sizeof(light_states[0])), 0);
    return 0;
}

static int test_standalone_light_keeps_single_phase_cycle(void) {
    TrafficControlElement lights[LIGHT_COUNT];
    Drive env = drive_test_lights_env(lights, 1);
    generate_traffic_light_states(&env);
    EXPECT_EQ_INT(count_state(lights[3].states, TRAFFIC_CONTROL_STATE_GREEN), 600);
    EXPECT_EQ_INT(count_state(lights[3].states, TRAFFIC_CONTROL_STATE_YELLOW), 180);
    EXPECT_EQ_INT(count_state(lights[3].states, TRAFFIC_CONTROL_STATE_RED), 120);
    for (int t = 0; t < STATE_COUNT - SLOT_STEPS; t++) {
        EXPECT_EQ_INT(lights[3].states[t + SLOT_STEPS], lights[3].states[t]);
    }
    return 0;
}

// The override repeats the duration draws of sample_traffic_light_cycle: a one-phase junction must draw the same
static int test_single_phase_junction_draws_the_built_in_cycle(void) {
    TrafficControlElement lights[LIGHT_COUNT];
    for (int case_idx = 0; case_idx < 40; case_idx++) {
        int training_mode = case_idx % 2;
        uint64_t seed = (uint64_t) (case_idx / 2);
        Drive env = drive_test_lights_env(lights, !training_mode);
        lights[3].junction_id = SINGLE_PHASE_JUNCTION_ID;
        lights[3].phase_idx = 0;
        rng_seed(&env.rng_state, seed);
        TrafficLightCycle built_in_cycle = sample_traffic_light_cycle(&env, training_mode);
        Rng built_in_rng_state = env.rng_state;
        rng_seed(&env.rng_state, seed);
        JunctionCycle junction_cycle = sample_junction_cycle(&env, SINGLE_PHASE_JUNCTION_ID, training_mode);
        TrafficLightCycle light_cycle = junction_light_cycle(&junction_cycle, lights[3].phase_idx);
        EXPECT_EQ_INT(memcmp(&env.rng_state, &built_in_rng_state, sizeof(Rng)), 0);
        EXPECT_EQ_INT(junction_cycle.phase_count, 1);
        EXPECT_EQ_INT(light_cycle.steps_green, built_in_cycle.steps_green);
        EXPECT_EQ_INT(light_cycle.steps_yellow, built_in_cycle.steps_yellow);
        EXPECT_EQ_INT(light_cycle.steps_red, built_in_cycle.steps_red);
        EXPECT_EQ_INT(light_cycle.offset, built_in_cycle.offset);
    }
    return 0;
}

static int test_training_multi_phase_junction_clears_with_fixed_all_red(void) {
    TrafficControlElement lights[LIGHT_COUNT];
    for (int seed = 0; seed < 20; seed++) {
        Drive env = drive_test_lights_env(lights, 0);
        rng_seed(&env.rng_state, (uint64_t) seed);
        JunctionCycle junction_cycle = sample_junction_cycle(&env, lights[0].junction_id, 1);
        EXPECT_EQ_INT(junction_cycle.phase_count, JUNCTION_LIGHT_COUNT);
        EXPECT_EQ_INT(junction_cycle.slot.steps_red, SLOT_STEPS - SLOT_NON_RED_STEPS);
    }
    return 0;
}

static int test_lights_follow_a_leader_without_states(void) {
    TrafficControlElement lights[LIGHT_COUNT];
    Drive env = drive_test_lights_env(lights, 1);
    lights[0].states = NULL;
    lights[0].state_size = 0;
    generate_traffic_light_states(&env);
    for (int i = 1; i < JUNCTION_LIGHT_COUNT; i++) {
        EXPECT_EQ_INT(count_state(lights[i].states, TRAFFIC_CONTROL_STATE_GREEN), 200);
        EXPECT_EQ_INT(count_state(lights[i].states, TRAFFIC_CONTROL_STATE_YELLOW), 60);
        EXPECT_EQ_INT(count_state(lights[i].states, TRAFFIC_CONTROL_STATE_RED), 640);
    }
    for (int t = 0; t < STATE_COUNT - SLOT_STEPS; t++) {
        int phase_1_green = lights[1].states[t] == TRAFFIC_CONTROL_STATE_GREEN;
        int phase_2_green_one_slot_later = lights[2].states[t + SLOT_STEPS] == TRAFFIC_CONTROL_STATE_GREEN;
        EXPECT_EQ_INT(phase_2_green_one_slot_later, phase_1_green);
    }
    return 0;
}

// As in the built-in, a standalone light without a state buffer draws nothing
static int test_standalone_light_without_states_draws_nothing(void) {
    TrafficControlElement lights[LIGHT_COUNT];
    Drive env = drive_test_lights_env(lights, 1);
    env.num_traffic_elements = JUNCTION_LIGHT_COUNT;
    generate_traffic_light_states(&env);
    Rng rng_state_without_the_light = env.rng_state;
    env = drive_test_lights_env(lights, 1);
    lights[3].states = NULL;
    lights[3].state_size = 0;
    generate_traffic_light_states(&env);
    EXPECT_EQ_INT(memcmp(&env.rng_state, &rng_state_without_the_light, sizeof(Rng)), 0);
    return 0;
}

// A light that shows red is cycling; one drawn off or always-green in training never does
static int test_training_lights_stay_exclusive_unless_removed(void) {
    TrafficControlElement lights[LIGHT_COUNT];
    int exclusive_violations = 0;
    int multi_cycling_episode_count = 0;
    for (int seed = 0; seed < 20; seed++) {
        Drive env = drive_test_lights_env(lights, 0);
        rng_seed(&env.rng_state, (uint64_t) seed);
        generate_traffic_light_states(&env);
        int is_cycling[JUNCTION_LIGHT_COUNT];
        int cycling_light_count = 0;
        for (int i = 0; i < JUNCTION_LIGHT_COUNT; i++) {
            is_cycling[i] = count_state(lights[i].states, TRAFFIC_CONTROL_STATE_RED) > 0;
            cycling_light_count += is_cycling[i];
        }
        multi_cycling_episode_count += cycling_light_count > 1;
        for (int t = 0; t < STATE_COUNT; t++) {
            int cycling_non_red = 0;
            for (int i = 0; i < JUNCTION_LIGHT_COUNT; i++) {
                cycling_non_red += is_cycling[i] && lights[i].states[t] != TRAFFIC_CONTROL_STATE_RED;
            }
            exclusive_violations += cycling_non_red > 1;
        }
    }
    EXPECT_TRUE(multi_cycling_episode_count > 0);
    EXPECT_EQ_INT(exclusive_violations, 0);
    return 0;
}

// Junction fully off while the standalone light is not: individual removal alone needs three 20% draws to line up.
static int count_junction_only_off_episodes(int seed_count) {
    TrafficControlElement lights[LIGHT_COUNT];
    int junction_only_off_count = 0;
    for (int seed = 0; seed < seed_count; seed++) {
        Drive env = drive_test_lights_env(lights, 0);
        rng_seed(&env.rng_state, (uint64_t) seed);
        generate_traffic_light_states(&env);
        int off_lights = 0;
        for (int i = 0; i < LIGHT_COUNT; i++) {
            off_lights += count_state(lights[i].states, TRAFFIC_CONTROL_STATE_OFF) == STATE_COUNT;
        }
        int standalone_off = count_state(lights[3].states, TRAFFIC_CONTROL_STATE_OFF) == STATE_COUNT;
        junction_only_off_count += off_lights == JUNCTION_LIGHT_COUNT && !standalone_off;
    }
    return junction_only_off_count;
}

// Expected rate: 0.8 (no episode disable) * ~0.206 (group removed, or all three individually) * 0.8 (standalone kept)
static int test_training_group_removal_turns_off_whole_junction(void) {
    int junction_only_off_count = count_junction_only_off_episodes(500);
    EXPECT_TRUE(junction_only_off_count >= 40);
    EXPECT_TRUE(junction_only_off_count <= 100);
    return 0;
}

static int count_steps_non_red(const TrafficControlElement *light, int step_count) {
    int non_red_steps = 0;
    for (int t = 0; t < step_count; t++) {
        non_red_steps += light->states[t] != TRAFFIC_CONTROL_STATE_RED;
    }
    return non_red_steps;
}

static int count_steps_non_red_with_other_phase(const Drive *env, const TrafficControlElement *light) {
    int conflict_steps = 0;
    for (int i = 0; i < env->num_traffic_elements; i++) {
        const TrafficControlElement *other = &env->traffic_elements[i];
        int is_light = other->type == TRAFFIC_CONTROL_TYPE_TRAFFIC_LIGHT;
        if (!is_light || other->junction_id != light->junction_id || other->phase_idx == light->phase_idx) {
            continue;
        }
        for (int t = 0; t < light->state_size; t++) {
            int light_non_red = light->states[t] != TRAFFIC_CONTROL_STATE_RED;
            conflict_steps += light_non_red && other->states[t] != TRAFFIC_CONTROL_STATE_RED;
        }
    }
    return conflict_steps;
}

static int check_map_junction_cycles(Drive *env) {
    int multi_phase_light_count = 0;
    for (int i = 0; i < env->num_traffic_elements; i++) {
        TrafficControlElement *tc = &env->traffic_elements[i];
        if (tc->type != TRAFFIC_CONTROL_TYPE_TRAFFIC_LIGHT || tc->junction_id < 0) {
            continue;
        }
        int phase_count = traffic_light_phase_count(env, tc->junction_id);
        EXPECT_TRUE(phase_count * SLOT_STEPS <= tc->state_size);
        EXPECT_EQ_INT(count_steps_non_red(tc, phase_count * SLOT_STEPS), SLOT_NON_RED_STEPS);
        EXPECT_EQ_INT(count_steps_non_red_with_other_phase(env, tc), 0);
        multi_phase_light_count += phase_count > 1;
    }
    EXPECT_TRUE(multi_phase_light_count > 0);
    return 0;
}

static int test_map_phase_section_drives_the_junction_cycles(void) {
    Drive env = drive_test_env_config(drive_carla_map(), SIMULATION_MODE_GIGAFLOW, 1, 0);
    env.eval_mode = 1;
    env.scenario_length = MAP_SCENARIO_LENGTH;
    allocate(&env);
    int failed = check_map_junction_cycles(&env);
    env.timestep = -1; // as the Python binding leaves it after creation: c_reset then draws the lights again
    c_reset(&env);
    failed += check_map_junction_cycles(&env);
    free_allocated(&env);
    return failed;
}

int main(void) {
    int failures = 0;
    RUN_TEST(test_junction_lights_never_green_together);
    RUN_TEST(test_junction_lights_share_cycle_and_take_turns);
    RUN_TEST(test_lights_of_one_phase_show_the_same_states);
    RUN_TEST(test_standalone_light_keeps_single_phase_cycle);
    RUN_TEST(test_single_phase_junction_draws_the_built_in_cycle);
    RUN_TEST(test_training_multi_phase_junction_clears_with_fixed_all_red);
    RUN_TEST(test_lights_follow_a_leader_without_states);
    RUN_TEST(test_standalone_light_without_states_draws_nothing);
    RUN_TEST(test_training_lights_stay_exclusive_unless_removed);
    RUN_TEST(test_training_group_removal_turns_off_whole_junction);
    RUN_TEST(test_map_phase_section_drives_the_junction_cycles);
    return test_summary(failures);
}
