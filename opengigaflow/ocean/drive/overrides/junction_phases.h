// Override for OPENGIGAFLOW_OVERRIDE_TRAFFIC_LIGHT_STATES: the lights of a junction share one cycle, one slot per phase

typedef struct {
    TrafficLightCycle slot; // one phase: green -> yellow -> all-red; offset counts into the whole junction cycle
    int phase_count;
} JunctionCycle;

static int traffic_light_phase_count(Drive *env, int junction_id) {
    int max_phase_idx = 0;
    for (int i = 0; i < env->num_traffic_elements; i++) {
        TrafficControlElement *tc = &env->traffic_elements[i];
        if (tc->type != TRAFFIC_CONTROL_TYPE_TRAFFIC_LIGHT || tc->junction_id != junction_id) {
            continue;
        }
        if (tc->phase_idx > max_phase_idx) {
            max_phase_idx = tc->phase_idx;
        }
    }
    return max_phase_idx + 1;
}

// Durations are drawn as in sample_traffic_light_cycle; only the offset range grows to phase_count slots
static JunctionCycle sample_junction_cycle(Drive *env, int junction_id, int training_mode) {
    JunctionCycle junction_cycle;
    junction_cycle.phase_count = 1;
    if (junction_id < 0) {
        junction_cycle.slot = sample_traffic_light_cycle(env, training_mode);
        return junction_cycle;
    }
    float dur_green, dur_yellow, dur_red;
    if (!training_mode) {
        dur_green = TL_DEFAULT_GREEN_DURATION;
        dur_yellow = TL_DEFAULT_YELLOW_DURATION;
        dur_red = TL_DEFAULT_RED_DURATION;
    } else {
        dur_green = sample_uniform(&env->rng_state, env->traffic_light_green_min_s, TL_DEFAULT_GREEN_DURATION);
        dur_yellow = sample_uniform(&env->rng_state, env->traffic_light_yellow_min_s, env->traffic_light_yellow_max_s);
        dur_red = sample_uniform(&env->rng_state, 0.15f * TL_DEFAULT_RED_DURATION, 5.0f * TL_DEFAULT_RED_DURATION);
    }
    junction_cycle.slot.steps_green = duration_to_steps(dur_green, env->dt);
    junction_cycle.slot.steps_yellow = duration_to_steps(dur_yellow, env->dt);
    junction_cycle.slot.steps_red = duration_to_steps(dur_red, env->dt);
    junction_cycle.phase_count = traffic_light_phase_count(env, junction_id);
    int slot_steps = junction_cycle.slot.steps_green + junction_cycle.slot.steps_yellow + junction_cycle.slot.steps_red;
    junction_cycle.slot.offset = rng_below(&env->rng_state, junction_cycle.phase_count * slot_steps);
    return junction_cycle;
}

// A light is green then yellow in its own slot and red until that slot comes round again
static TrafficLightCycle junction_light_cycle(const JunctionCycle *junction_cycle, int own_phase_idx) {
    const TrafficLightCycle *slot = &junction_cycle->slot;
    int slot_steps = slot->steps_green + slot->steps_yellow + slot->steps_red;
    int junction_cycle_steps = junction_cycle->phase_count * slot_steps;
    TrafficLightCycle light_cycle = *slot;
    light_cycle.steps_red = junction_cycle_steps - slot->steps_green - slot->steps_yellow;
    light_cycle.offset = (slot->offset + junction_cycle_steps - own_phase_idx * slot_steps) % junction_cycle_steps;
    return light_cycle;
}

static void generate_traffic_light_states(Drive *env) {
    int training_mode = !env->eval_mode || env->eval_training_render;
    int disable_all = training_mode && rng_uniform_f32(&env->rng_state) < TL_EPISODE_DISABLE_PROB;
    int element_capacity = env->num_traffic_elements > 0 ? env->num_traffic_elements : 1;
    JunctionCycle junction_cycles[element_capacity];
    int group_removed[element_capacity];
    sample_traffic_light_group_removal(env, group_removed, training_mode && !disable_all);
    for (int i = 0; i < env->num_traffic_elements; i++) {
        TrafficControlElement *tc = &env->traffic_elements[i];
        if (tc->type != TRAFFIC_CONTROL_TYPE_TRAFFIC_LIGHT) {
            continue;
        }
        bool has_states = tc->states != NULL && tc->state_size > 0;
        int own_phase_idx = tc->junction_id < 0 ? 0 : tc->phase_idx;
        int leader_idx = tc->junction_id < 0 ? i : traffic_light_junction_leader(env, i);
        // a junction's first light draws even without a state buffer: its later lights read that cycle
        if (!disable_all && leader_idx == i && (has_states || tc->junction_id >= 0)) {
            junction_cycles[i] = sample_junction_cycle(env, tc->junction_id, training_mode);
        }
        if (!has_states) {
            continue;
        }
        bool removed = disable_all;
        if (!disable_all) {
            removed
                = training_mode && (group_removed[i] || rng_uniform_f32(&env->rng_state) < TL_INDIVIDUAL_REMOVE_PROB);
        }
        bool always_green = training_mode && !removed && rng_uniform_f32(&env->rng_state) < TL_ALWAYS_GREEN_PROB;
        if (!removed && !always_green) {
            TrafficLightCycle light_cycle = junction_light_cycle(&junction_cycles[leader_idx], own_phase_idx);
            fill_traffic_light_states(tc, &light_cycle, tc->state_size);
            continue;
        }
        int constant_state = removed ? TRAFFIC_CONTROL_STATE_OFF : TRAFFIC_CONTROL_STATE_GREEN;
        for (int t = 0; t < tc->state_size; t++) {
            tc->states[t] = constant_state;
        }
    }
}
