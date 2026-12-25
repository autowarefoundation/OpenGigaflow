#ifndef OPENGIGAFLOW_OCEAN_DRIVE_NEXT_STOP_LINE_H
#define OPENGIGAFLOW_OCEAN_DRIVE_NEXT_STOP_LINE_H

static void scan_lane_segment_range(
    const RoadMapElement *element,
    const Agent *agent,
    int seg_first,
    int seg_last,
    int *closest_seg_idx,
    float *min_dist_sq,
    float *closest_cross);

static void *lane_stop_line_alloc(const Drive *env, size_t item_count, size_t item_size) {
    void *items = calloc(item_count + 1, item_size);
    if (items == NULL) {
        raise_error_with_message(ERROR_MEMORY_ALLOCATION, "lane stop lines for map %s", env->map_name);
    }
    return items;
}

// -1 marks an entry or exit cut from the map
static void check_lane_references(const Drive *env, const int *lanes, int lane_count, bool can_be_cut) {
    if (lane_count < 0) {
        raise_error_with_message(ERROR_INVALID_ARGUMENT, "%d lane references in map %s", lane_count, env->map_name);
    }
    for (int k = 0; k < lane_count; k++) {
        if (lanes[k] == -1 && can_be_cut) {
            continue;
        }
        if (lanes[k] < 0 || lanes[k] >= env->num_road_elements || !is_road_lane(env->road_elements[lanes[k]].type)) {
            raise_error_with_message(ERROR_INVALID_ARGUMENT, "%d is no lane of map %s", lanes[k], env->map_name);
        }
    }
}

static void check_lane_stop_line_references(const Drive *env) {
    for (int i = 0; i < env->num_traffic_elements; i++) {
        const TrafficControlElement *tc = &env->traffic_elements[i];
        check_lane_references(env, tc->controlled_lanes, tc->num_controlled_lanes, false);
    }
    for (int i = 0; i < env->num_road_elements; i++) {
        const RoadMapElement *lane = &env->road_elements[i];
        if (is_road_lane(lane->type)) {
            check_lane_references(env, lane->entry_lanes, lane->num_entries, true);
            check_lane_references(env, lane->exit_lanes, lane->num_exits, true);
        }
    }
}

static float compute_lane_arc_m(const RoadMapElement *lane, int seg_idx, float x, float y) {
    float seg_dx = lane->x[seg_idx + 1] - lane->x[seg_idx];
    float seg_dy = lane->y[seg_idx + 1] - lane->y[seg_idx];
    float seg_length_sq = seg_dx * seg_dx + seg_dy * seg_dy;
    float fraction = 0.0f;
    if (seg_length_sq > 0.0f) {
        fraction
            = clip(((x - lane->x[seg_idx]) * seg_dx + (y - lane->y[seg_idx]) * seg_dy) / seg_length_sq, 0.0f, 1.0f);
    }
    return lane->cum_lengths[seg_idx] + fraction * (lane->cum_lengths[seg_idx + 1] - lane->cum_lengths[seg_idx]);
}

// where the lane center crosses the extended stop line in its travel direction, nearest its midpoint
static bool find_stop_line_arc_on_lane(TrafficControlElement *tc, const RoadMapElement *lane, float *arc_m) {
    StopLineFrame frame;
    compute_stop_line_frame(tc, &frame);
    float mid_z = (tc->stop_line[2] + tc->stop_line[5]) * 0.5f;
    float best_lateral_m = frame.half_len + RED_LIGHT_LATERAL_EXTENSION_M;
    bool found = false;
    for (int p = 0; p + 1 < lane->segment_size; p++) {
        float lateral_m;
        if (fabsf(lane->z[p] - mid_z) > Z_BUFFER
            || !segment_crosses_stop_line_frame(
                &frame,
                lane->x[p],
                lane->y[p],
                lane->x[p + 1],
                lane->y[p + 1],
                &lateral_m)
            || fabsf(lateral_m) > best_lateral_m) {
            continue;
        }
        best_lateral_m = fabsf(lateral_m);
        float cross_x = frame.mid_x + lateral_m * frame.along_y;
        float cross_y = frame.mid_y - lateral_m * frame.along_x;
        *arc_m = compute_lane_arc_m(lane, p, cross_x, cross_y);
        found = true;
    }
    return found;
}

// A stop line at the start of a controlled lane, or before it, lies on the lanes leading into that lane
static int append_light_stop_lines(Drive *env, int light_idx, LaneStopLine *lines, int line_count) {
    TrafficControlElement *tc = &env->traffic_elements[light_idx];
    int light_first_line_idx = line_count;
    for (int k = 0; k < tc->num_controlled_lanes; k++) {
        const RoadMapElement *controlled = &env->road_elements[tc->controlled_lanes[k]];
        float arc_m;
        bool on_controlled
            = find_stop_line_arc_on_lane(tc, controlled, &arc_m) && arc_m > RED_LIGHT_LANE_START_TOLERANCE_M;
        int candidate_count = on_controlled ? 1 : controlled->num_entries;
        for (int c = 0; c < candidate_count; c++) {
            int lane_idx = on_controlled ? tc->controlled_lanes[k] : controlled->entry_lanes[c];
            if (lane_idx == -1 || env->road_elements[lane_idx].segment_size < 2) {
                continue;
            }
            const RoadMapElement *lane = &env->road_elements[lane_idx];
            if (!on_controlled && !find_stop_line_arc_on_lane(tc, lane, &arc_m)) {
                arc_m = lane->cum_lengths[lane->segment_size - 1];
            }
            bool already_listed = false;
            for (int i = light_first_line_idx; i < line_count; i++) {
                already_listed |= lines[i].lane_idx == lane_idx;
            }
            if (!already_listed) {
                lines[line_count++] = (LaneStopLine) {light_idx, lane_idx, arc_m};
            }
        }
    }
    return line_count;
}

static void build_stop_lines_on_lanes(Drive *env, LaneStopLines *stop_lines) {
    size_t max_line_count = 0;
    for (int i = 0; i < env->num_traffic_elements; i++) {
        const TrafficControlElement *tc = &env->traffic_elements[i];
        for (int k = 0; k < tc->num_controlled_lanes; k++) {
            max_line_count += 1 + (size_t) env->road_elements[tc->controlled_lanes[k]].num_entries;
        }
    }
    LaneStopLine *lines_by_light = (LaneStopLine *) lane_stop_line_alloc(env, max_line_count, sizeof(LaneStopLine));
    int line_count = 0;
    for (int i = 0; i < env->num_traffic_elements; i++) {
        StopLineFrame frame;
        if (env->traffic_elements[i].type == TRAFFIC_CONTROL_TYPE_TRAFFIC_LIGHT
            && compute_stop_line_frame(&env->traffic_elements[i], &frame)) {
            line_count = append_light_stop_lines(env, i, lines_by_light, line_count);
        }
    }
    int lane_count = env->num_road_elements;
    stop_lines->lines = (LaneStopLine *) lane_stop_line_alloc(env, line_count, sizeof(LaneStopLine));
    stop_lines->on_lane_offsets = (int *) lane_stop_line_alloc(env, lane_count, sizeof(int));
    for (int i = 0; i < line_count; i++) {
        stop_lines->on_lane_offsets[lines_by_light[i].lane_idx]++;
    }
    for (int lane_idx = 0; lane_idx < lane_count; lane_idx++) {
        stop_lines->on_lane_offsets[lane_idx + 1] += stop_lines->on_lane_offsets[lane_idx];
    }
    // filled backwards: each offset moves from the end of its lane's range to the start
    for (int i = line_count - 1; i >= 0; i--) {
        stop_lines->lines[--stop_lines->on_lane_offsets[lines_by_light[i].lane_idx]] = lines_by_light[i];
    }
    free(lines_by_light);
}

// First stop line on a lane past arc_m, -1 if none
static int find_stop_line_on_lane(const LaneStopLines *stop_lines, int lane_idx, float arc_m) {
    int first_line_idx = -1;
    for (int i = stop_lines->on_lane_offsets[lane_idx]; i < stop_lines->on_lane_offsets[lane_idx + 1]; i++) {
        if (stop_lines->lines[i].arc_m > arc_m
            && (first_line_idx == -1 || stop_lines->lines[i].arc_m < stop_lines->lines[first_line_idx].arc_m)) {
            first_line_idx = i;
        }
    }
    return first_line_idx;
}

// First stop lines met past the end of a lane, along every branch; after_lane NULL only counts them
static int append_stop_lines_after_lane(
    const Drive *env,
    const LaneStopLines *stop_lines,
    int lane_idx,
    int *reached_from_lane,
    int *lane_queue,
    int *after_lane,
    int line_count) {
    int queued_count = 1;
    lane_queue[0] = lane_idx;
    for (int q = 0; q < queued_count; q++) {
        const RoadMapElement *lane = &env->road_elements[lane_queue[q]];
        for (int e = 0; e < lane->num_exits; e++) {
            int exit_idx = lane->exit_lanes[e];
            if (exit_idx == -1 || reached_from_lane[exit_idx] == lane_idx) {
                continue;
            }
            reached_from_lane[exit_idx] = lane_idx;
            int line_idx = find_stop_line_on_lane(stop_lines, exit_idx, -1.0f);
            if (line_idx == -1) {
                lane_queue[queued_count++] = exit_idx;
                continue;
            }
            if (after_lane != NULL) {
                after_lane[line_count] = line_idx;
            }
            line_count++;
        }
    }
    return line_count;
}

static void build_stop_lines_after_lanes(const Drive *env, LaneStopLines *stop_lines) {
    int lane_count = env->num_road_elements;
    stop_lines->after_lane_offsets = (int *) lane_stop_line_alloc(env, lane_count, sizeof(int));
    int *reached_from_lane = (int *) lane_stop_line_alloc(env, lane_count, sizeof(int));
    int *lane_queue = (int *) lane_stop_line_alloc(env, lane_count, sizeof(int));
    for (int pass = 0; pass < 2; pass++) {
        memset(reached_from_lane, -1, (size_t) lane_count * sizeof(int));
        int line_count = 0;
        for (int lane_idx = 0; lane_idx < lane_count; lane_idx++) {
            stop_lines->after_lane_offsets[lane_idx] = line_count;
            if (!is_road_lane(env->road_elements[lane_idx].type)) {
                continue;
            }
            line_count = append_stop_lines_after_lane(
                env,
                stop_lines,
                lane_idx,
                reached_from_lane,
                lane_queue,
                stop_lines->after_lane,
                line_count);
        }
        stop_lines->after_lane_offsets[lane_count] = line_count;
        if (pass == 0) {
            stop_lines->after_lane = (int *) lane_stop_line_alloc(env, line_count, sizeof(int));
        }
    }
    free(reached_from_lane);
    free(lane_queue);
}

static void build_lane_stop_lines(Drive *env) {
    check_lane_stop_line_references(env);
    env->lane_stop_lines = (LaneStopLines) {0};
    for (int i = 0; i < env->num_road_elements; i++) {
        const RoadMapElement *lane = &env->road_elements[i];
        float half_length_m = is_drivable_road_lane(lane->type) ? lane->max_segment_half_length_m : 0.0f;
        env->lane_stop_lines.max_segment_half_length_m
            = fmaxf(env->lane_stop_lines.max_segment_half_length_m, half_length_m);
    }
    build_stop_lines_on_lanes(env, &env->lane_stop_lines);
    build_stop_lines_after_lanes(env, &env->lane_stop_lines);
}

static void free_lane_stop_lines(LaneStopLines *stop_lines) {
    free(stop_lines->lines);
    free(stop_lines->on_lane_offsets);
    free(stop_lines->after_lane);
    free(stop_lines->after_lane_offsets);
    *stop_lines = (LaneStopLines) {0};
}

static bool footprint_on_red_light_line(const Drive *env, const Agent *agent, int line_idx) {
    if (line_idx == -1) {
        return false;
    }
    TrafficControlElement *tc = &env->traffic_elements[env->lane_stop_lines.lines[line_idx].light_idx];
    float rear_x, rear_y, front_x, front_y;
    compute_red_light_footprint(env, agent, &rear_x, &rear_y, &front_x, &front_y);
    return fabsf(agent->sim_z - (tc->stop_line[2] + tc->stop_line[5]) * 0.5f) <= Z_BUFFER
        && fabsf(compute_heading_diff(agent->sim_heading, tc->heading)) < RED_LIGHT_ENTER_HEADING_THRESHOLD
        && segment_crosses_stop_line(tc, rear_x, rear_y, front_x, front_y);
}

// Agent center inside its current lane, driving the lane's way
static bool drives_along_current_lane(const Drive *env, const Agent *agent, float *arc_m) {
    if (agent->current_lane_idx == -1) {
        return false;
    }
    const RoadMapElement *lane = &env->road_elements[agent->current_lane_idx];
    int seg_idx;
    float dist_sq, cross;
    scan_lane_segment_range(lane, agent, 0, lane->segment_size - 2, &seg_idx, &dist_sq, &cross);
    if (dist_sq > 0.25f * lane->widths[seg_idx] * lane->widths[seg_idx]
        || fabsf(compute_heading_diff(agent->sim_heading, lane->headings[seg_idx]))
            >= RED_LIGHT_SAME_DIRECTION_HEADING_RAD) {
        return false;
    }
    *arc_m = compute_lane_arc_m(lane, seg_idx, agent->sim_x, agent->sim_y);
    return true;
}

// Nearest lane beside the agent that runs its way, -1 if none is within reach of a stop line's extension
static int find_lane_beside(Drive *env, const Agent *agent, float *arc_m) {
    const GridMap *grid = env->grid_map;
    int center_idx = get_grid_index(env, agent->sim_x, agent->sim_y);
    if (center_idx == -1) {
        return -1;
    }
    // the grid files a segment under its midpoint cell only
    float search_m = RED_LIGHT_LATERAL_EXTENSION_M + env->lane_stop_lines.max_segment_half_length_m;
    int search_cells = (int) fminf(ceilf(search_m / GRID_CELL_SIZE), (float) (grid->grid_cols + grid->grid_rows));
    int center_col = center_idx % grid->grid_cols;
    int center_row = center_idx / grid->grid_cols;
    int first_col = center_col > search_cells ? center_col - search_cells : 0;
    int first_row = center_row > search_cells ? center_row - search_cells : 0;
    int end_col = center_col + search_cells < grid->grid_cols ? center_col + search_cells + 1 : grid->grid_cols;
    int end_row = center_row + search_cells < grid->grid_rows ? center_row + search_cells + 1 : grid->grid_rows;
    int col_count = end_col - first_col;
    float best_distance_m = RED_LIGHT_LATERAL_EXTENSION_M;
    int beside_lane_idx = -1;
    for (int cell = 0; cell < col_count * (end_row - first_row); cell++) {
        int cell_idx = (first_row + cell / col_count) * grid->grid_cols + first_col + cell % col_count;
        for (int k = 0; k < grid->cell_entities_count[cell_idx]; k++) {
            GridMapEntity entity = grid->cells[cell_idx][k];
            int seg_idx = entity.geometry_idx;
            const RoadMapElement *lane = &env->road_elements[entity.entity_idx];
            if (!is_drivable_road_lane(lane->type) || fabsf(lane->z[seg_idx] - agent->sim_z) > Z_BUFFER
                || fabsf(compute_heading_diff(agent->sim_heading, lane->headings[seg_idx]))
                    >= RED_LIGHT_SAME_DIRECTION_HEADING_RAD) {
                continue;
            }
            float distance_m = compute_point_to_segment_distance(
                agent->sim_x,
                agent->sim_y,
                lane->x[seg_idx],
                lane->y[seg_idx],
                lane->x[seg_idx + 1],
                lane->y[seg_idx + 1]);
            if (distance_m < best_distance_m) {
                best_distance_m = distance_m;
                beside_lane_idx = entity.entity_idx;
                *arc_m = compute_lane_arc_m(lane, seg_idx, agent->sim_x, agent->sim_y);
            }
        }
    }
    return beside_lane_idx;
}

static float stop_line_distance_m(const Drive *env, const Agent *agent, int line_idx) {
    const float *stop_line = env->traffic_elements[env->lane_stop_lines.lines[line_idx].light_idx].stop_line;
    return compute_point_to_segment_distance(
        agent->sim_x,
        agent->sim_y,
        stop_line[0],
        stop_line[1],
        stop_line[3],
        stop_line[4]);
}

// First stop line past a position on a lane; of the ones on different branches, the nearest to the agent
static int find_next_stop_line(const Drive *env, const Agent *agent, int lane_idx, float arc_m) {
    const LaneStopLines *stop_lines = &env->lane_stop_lines;
    if (lane_idx == -1) {
        return -1;
    }
    int next_line_idx = find_stop_line_on_lane(stop_lines, lane_idx, arc_m);
    if (next_line_idx != -1) {
        return next_line_idx;
    }
    float next_distance_m = 0.0f;
    for (int i = stop_lines->after_lane_offsets[lane_idx]; i < stop_lines->after_lane_offsets[lane_idx + 1]; i++) {
        float distance_m = stop_line_distance_m(env, agent, stop_lines->after_lane[i]);
        if (next_line_idx == -1 || distance_m < next_distance_m) {
            next_line_idx = stop_lines->after_lane[i];
            next_distance_m = distance_m;
        }
    }
    return next_line_idx;
}

static bool lane_is_same_or_exit(const Drive *env, int lane_idx, int other_lane_idx) {
    const RoadMapElement *lane = &env->road_elements[lane_idx];
    bool is_same_or_exit = lane_idx == other_lane_idx;
    for (int k = 0; k < lane->num_exits; k++) {
        is_same_or_exit |= lane->exit_lanes[k] == other_lane_idx;
    }
    return is_same_or_exit;
}

static void choose_next_stop_lines(Drive *env, Agent *agent) {
    float arc_m = 0.0f;
    bool along_lane = drives_along_current_lane(env, agent, &arc_m);
    if (along_lane) {
        agent->red_light_lane_idx = agent->current_lane_idx;
        agent->red_light_lane_arc_m = arc_m;
        agent->red_light_beside_line_idx = -1;
    }
    int line_idx = find_next_stop_line(env, agent, agent->red_light_lane_idx, agent->red_light_lane_arc_m);
    // along its lane a car reaches no line farther ahead than the next lane, only that line's sideways extension
    if (along_lane && line_idx != -1
        && !lane_is_same_or_exit(env, agent->red_light_lane_idx, env->lane_stop_lines.lines[line_idx].lane_idx)) {
        line_idx = -1;
    }
    agent->red_light_ahead_line_idx = line_idx;
    // the lane a car left can be a branch it only cut across, which leads away from the road it is on
    int beside_lane_idx = along_lane ? -1 : find_lane_beside(env, agent, &arc_m);
    if (beside_lane_idx != -1) {
        agent->red_light_beside_line_idx = find_next_stop_line(env, agent, beside_lane_idx, arc_m);
    }
}

// Runs every step after the lane association; the stop line stays fixed while the footprint is on it
static void update_next_stop_line(Drive *env, Agent *agent) {
    if (footprint_on_red_light_line(env, agent, agent->red_light_stop_line_idx)) {
        return;
    }
    if (agent->red_light_stop_line_idx != -1) {
        const LaneStopLine *stop_line = &env->lane_stop_lines.lines[agent->red_light_stop_line_idx];
        StopLineFrame frame;
        compute_stop_line_frame(&env->traffic_elements[stop_line->light_idx], &frame);
        if ((agent->sim_x - frame.mid_x) * frame.along_x + (agent->sim_y - frame.mid_y) * frame.along_y >= 0.0f) {
            agent->red_light_lane_idx = stop_line->lane_idx;
            agent->red_light_lane_arc_m = stop_line->arc_m;
            agent->red_light_beside_line_idx = -1;
        }
        agent->red_light_stop_line_idx = -1;
        agent->red_light_latched_idx = -1;
    }
    int last_ahead_line_idx = agent->red_light_ahead_line_idx;
    int last_beside_line_idx = agent->red_light_beside_line_idx;
    choose_next_stop_lines(env, agent);
    // one step can take the center past a line the footprint had not touched: the choice of the last step still holds
    int line_idxs[4]
        = {agent->red_light_ahead_line_idx,
           last_ahead_line_idx,
           agent->red_light_beside_line_idx,
           last_beside_line_idx};
    for (int i = 0; i < 4 && agent->red_light_stop_line_idx == -1; i++) {
        if (footprint_on_red_light_line(env, agent, line_idxs[i])) {
            agent->red_light_stop_line_idx = line_idxs[i];
        }
    }
}

// One violation per stay on the line; lights of other exits of the lane can share the line
static bool check_next_stop_line(const Drive *env, Agent *agent) {
    if (agent->red_light_stop_line_idx == -1 || agent->red_light_latched_idx != -1) {
        return false;
    }
    const LaneStopLines *stop_lines = &env->lane_stop_lines;
    const LaneStopLine *stop_line = &stop_lines->lines[agent->red_light_stop_line_idx];
    int first_line_idx = stop_lines->on_lane_offsets[stop_line->lane_idx];
    int end_line_idx = stop_lines->on_lane_offsets[stop_line->lane_idx + 1];
    for (int i = first_line_idx; i < end_line_idx; i++) {
        const TrafficControlElement *tc = &env->traffic_elements[stop_lines->lines[i].light_idx];
        if (fabsf(stop_lines->lines[i].arc_m - stop_line->arc_m) > RED_LIGHT_SAME_LINE_TOLERANCE_M
            || env->timestep >= tc->state_size) {
            continue;
        }
        if (tc->states[env->timestep] == TRAFFIC_CONTROL_STATE_RED) {
            agent->red_light_latched_idx = stop_lines->lines[i].light_idx;
            return true;
        }
    }
    return false;
}

#endif
