#ifndef OPENGIGAFLOW_OCEAN_DRIVE_JOINED_STOP_LINES_H
#define OPENGIGAFLOW_OCEAN_DRIVE_JOINED_STOP_LINES_H

#define STOP_LINE_END_LEFT 0 // as seen from an approaching car
#define STOP_LINE_END_RIGHT 1
#define STOP_LINE_END_COUNT 2
#define STOP_LINE_END_COVERED -1 // a same-direction stop line runs on past this end
#define STOP_LINE_NONE -1
#define STOP_LINE_TOUCH_M 0.05f      // map point precision: stop line ends this close meet
#define STOP_LINE_PIECES_PER_LIGHT 3 // its stop line, and at most one join or extension at each end

#define STOP_LINE_MAX_TRAFFIC_CONTROL_COUNT 10000000 // a map with more aborts the build
#define STOP_LINE_MAX_JOIN_CANDIDATE_COUNT 10000000  // stop line pairs that could join; more abort the build

struct JoinedStopLinePiece {
    StopLineFrame frame; // a join's own; a stop line's for the line and for its extensions, which lie past half_len
    float lateral_min_m;
    float lateral_max_m;
    float mid_z;
    float enter_heading; // reference of the per-light check's 90 degree entry filter
    int line_idx;
    int light_offset;
    int light_count;
};

// one stop line spot of the map, shared by every light whose stop line ends there
typedef struct {
    StopLineFrame frame;
    float end_x[STOP_LINE_END_COUNT];
    float end_y[STOP_LINE_END_COUNT];
    float end_z[STOP_LINE_END_COUNT];
    float mid_z;
    float heading;                          // its first light's
    int end_owner_idx[STOP_LINE_END_COUNT]; // first stop line with an end on the same spot, or STOP_LINE_END_COVERED
    int joined_left_end_idx;                // stop line whose left end its right end joins, or STOP_LINE_NONE
    bool left_end_joined;
    int line_parent_idx;
    int line_idx;
} MapStopLine;

typedef struct {
    int stop_line_count;
    MapStopLine *stop_lines; // in order of their first light
    int *stop_line_of_light; // per traffic element, STOP_LINE_NONE without a judged stop line
} StopLineJoinBuild;

typedef struct {
    float length_m;
    int right_end_line_idx;
    int left_end_line_idx;
} StopLineJoinCandidate;

// a piece takes the lights of its own stop line, or of the stop lines whose right / left end it stands for
typedef struct {
    int own_line_idx;
    int right_end_owner_idx;
    int left_end_owner_idx;
} StopLinePieceOwners;

static void scan_lane_segment_range(
    const RoadMapElement *element,
    const Agent *agent,
    int seg_first,
    int seg_last,
    int *closest_seg_idx,
    float *min_dist_sq,
    float *closest_cross);

static void *joined_stop_line_alloc(const Drive *env, int item_count, size_t item_size) {
    void *items = calloc(item_count > 0 ? (size_t) item_count : 1, item_size);
    if (items == NULL) {
        raise_error_with_message(ERROR_MEMORY_ALLOCATION, "joined stop lines for map %s", env->map_name);
    }
    return items;
}

// a car judged on its lane looks the lane up among the light's controlled lanes by index
static void check_light_lanes_in_map(const Drive *env, int light_idx) {
    const TrafficControlElement *light = &env->traffic_elements[light_idx];
    for (int k = 0; k < light->num_controlled_lanes; k++) {
        int lane_idx = light->controlled_lanes[k];
        if (lane_idx < 0 || lane_idx >= env->num_road_elements) {
            raise_error_with_message(
                ERROR_INVALID_ARGUMENT,
                "traffic control %d references lane %d outside map %s",
                light_idx,
                lane_idx,
                env->map_name);
        }
    }
}

static bool read_light_stop_line(TrafficControlElement *light, MapStopLine *stop_line) {
    if (!compute_stop_line_frame(light, &stop_line->frame)) {
        return false;
    }
    const float *first_point = &light->stop_line[0];
    const float *second_point = &light->stop_line[3];
    float line_dx = second_point[0] - first_point[0];
    float line_dy = second_point[1] - first_point[1];
    bool second_point_right = line_dx * stop_line->frame.along_y - line_dy * stop_line->frame.along_x > 0.0f;
    const float *end_points[STOP_LINE_END_COUNT]
        = {second_point_right ? first_point : second_point, second_point_right ? second_point : first_point};
    for (int side = 0; side < STOP_LINE_END_COUNT; side++) {
        stop_line->end_x[side] = end_points[side][0];
        stop_line->end_y[side] = end_points[side][1];
        stop_line->end_z[side] = end_points[side][2];
    }
    stop_line->mid_z = 0.5f * (light->stop_line[2] + light->stop_line[5]);
    stop_line->heading = light->heading;
    return true;
}

static bool stop_line_ends_meet(const MapStopLine *stop_line, const MapStopLine *other, int side) {
    return hypotf(stop_line->end_x[side] - other->end_x[side], stop_line->end_y[side] - other->end_y[side])
        <= STOP_LINE_TOUCH_M;
}

// stop_line_count when no stop line has both ends where the candidate's are
static int find_stop_line_on_spot(const StopLineJoinBuild *build, const MapStopLine *candidate) {
    for (int stop_line_idx = 0; stop_line_idx < build->stop_line_count; stop_line_idx++) {
        const MapStopLine *stop_line = &build->stop_lines[stop_line_idx];
        if (stop_line_ends_meet(stop_line, candidate, STOP_LINE_END_LEFT)
            && stop_line_ends_meet(stop_line, candidate, STOP_LINE_END_RIGHT)
            && fabsf(stop_line->mid_z - candidate->mid_z) <= Z_BUFFER) {
            return stop_line_idx;
        }
    }
    return build->stop_line_count;
}

static void collect_map_stop_lines(Drive *env, StopLineJoinBuild *build) {
    for (int light_idx = 0; light_idx < env->num_traffic_elements; light_idx++) {
        TrafficControlElement *light = &env->traffic_elements[light_idx];
        MapStopLine candidate = {0};
        build->stop_line_of_light[light_idx] = STOP_LINE_NONE;
        if (light->type != TRAFFIC_CONTROL_TYPE_TRAFFIC_LIGHT) {
            continue;
        }
        check_light_lanes_in_map(env, light_idx);
        if (!read_light_stop_line(light, &candidate)) {
            continue;
        }
        int stop_line_idx = find_stop_line_on_spot(build, &candidate);
        if (stop_line_idx == build->stop_line_count) {
            candidate.joined_left_end_idx = STOP_LINE_NONE;
            candidate.line_parent_idx = stop_line_idx;
            build->stop_lines[build->stop_line_count++] = candidate;
        }
        build->stop_line_of_light[light_idx] = stop_line_idx;
    }
}

static int joined_line_root(const StopLineJoinBuild *build, int stop_line_idx) {
    for (int hop = 0; hop < build->stop_line_count; hop++) {
        int parent_idx = build->stop_lines[stop_line_idx].line_parent_idx;
        if (parent_idx == stop_line_idx) {
            break;
        }
        stop_line_idx = parent_idx;
    }
    return stop_line_idx;
}

// a joined line's root stays its first stop line
static void unite_joined_lines(StopLineJoinBuild *build, int stop_line_idx, int other_idx) {
    int root_idx = joined_line_root(build, stop_line_idx);
    int other_root_idx = joined_line_root(build, other_idx);
    int first_root_idx = root_idx < other_root_idx ? root_idx : other_root_idx;
    build->stop_lines[root_idx].line_parent_idx = first_root_idx;
    build->stop_lines[other_root_idx].line_parent_idx = first_root_idx;
}

static bool stop_lines_run_together(const MapStopLine *stop_line, const MapStopLine *other) {
    return fabsf(compute_heading_diff(stop_line->heading, other->heading)) < RED_LIGHT_SAME_DIRECTION_HEADING_RAD
        && fabsf(stop_line->mid_z - other->mid_z) <= Z_BUFFER;
}

// *reach_past_m: how far the stop line runs on past the point towards side
static bool point_lies_on_stop_line(const MapStopLine *stop_line, float x, float y, int side, float *reach_past_m) {
    float offset_x = x - stop_line->end_x[STOP_LINE_END_LEFT];
    float offset_y = y - stop_line->end_y[STOP_LINE_END_LEFT];
    float off_line_m = offset_x * stop_line->frame.along_x + offset_y * stop_line->frame.along_y;
    float along_line_m = offset_x * stop_line->frame.along_y - offset_y * stop_line->frame.along_x;
    float line_length_m = 2.0f * stop_line->frame.half_len;
    float beyond_ends_m = fmaxf(fmaxf(-along_line_m, along_line_m - line_length_m), 0.0f);
    *reach_past_m = side == STOP_LINE_END_RIGHT ? line_length_m - along_line_m : along_line_m;
    return hypotf(off_line_m, beyond_ends_m) <= STOP_LINE_TOUCH_M;
}

// an end lying on a same-direction stop line joins that line without a join piece
static bool end_covered_by_neighbours(StopLineJoinBuild *build, int stop_line_idx, int side) {
    const MapStopLine *stop_line = &build->stop_lines[stop_line_idx];
    bool covered = false;
    for (int other_idx = 0; other_idx < build->stop_line_count; other_idx++) {
        const MapStopLine *other = &build->stop_lines[other_idx];
        float reach_past_m;
        if (other_idx == stop_line_idx || !stop_lines_run_together(stop_line, other)
            || !point_lies_on_stop_line(other, stop_line->end_x[side], stop_line->end_y[side], side, &reach_past_m)) {
            continue;
        }
        unite_joined_lines(build, stop_line_idx, other_idx);
        covered = covered || reach_past_m > STOP_LINE_TOUCH_M;
    }
    return covered;
}

// ends on one spot act as one: the first stop line's end stands for them
static int find_end_owner(const StopLineJoinBuild *build, int stop_line_idx, int side) {
    const MapStopLine *stop_line = &build->stop_lines[stop_line_idx];
    for (int other_idx = 0; other_idx < stop_line_idx; other_idx++) {
        const MapStopLine *other = &build->stop_lines[other_idx];
        if (other->end_owner_idx[side] != STOP_LINE_END_COVERED && stop_lines_run_together(stop_line, other)
            && stop_line_ends_meet(stop_line, other, side)) {
            return other->end_owner_idx[side];
        }
    }
    return stop_line_idx;
}

static void settle_stop_line_ends(StopLineJoinBuild *build) {
    for (int end_idx = 0; end_idx < STOP_LINE_END_COUNT * build->stop_line_count; end_idx++) {
        int stop_line_idx = end_idx / STOP_LINE_END_COUNT;
        int side = end_idx % STOP_LINE_END_COUNT;
        bool covered = end_covered_by_neighbours(build, stop_line_idx, side);
        build->stop_lines[stop_line_idx].end_owner_idx[side]
            = covered ? STOP_LINE_END_COVERED : find_end_owner(build, stop_line_idx, side);
    }
}

// a right end and the left end of a same-direction stop line that lies to its right, within the extension's reach
static bool stop_line_ends_can_join(
    const StopLineJoinBuild *build,
    int right_end_line_idx,
    int left_end_line_idx,
    float *length_m) {
    const MapStopLine *right_end_line = &build->stop_lines[right_end_line_idx];
    const MapStopLine *left_end_line = &build->stop_lines[left_end_line_idx];
    if (right_end_line->end_owner_idx[STOP_LINE_END_RIGHT] != right_end_line_idx
        || left_end_line->end_owner_idx[STOP_LINE_END_LEFT] != left_end_line_idx
        || !stop_lines_run_together(right_end_line, left_end_line)) {
        return false;
    }
    float offset_x = left_end_line->end_x[STOP_LINE_END_LEFT] - right_end_line->end_x[STOP_LINE_END_RIGHT];
    float offset_y = left_end_line->end_y[STOP_LINE_END_LEFT] - right_end_line->end_y[STOP_LINE_END_RIGHT];
    *length_m = hypotf(offset_x, offset_y);
    return offset_x * right_end_line->frame.along_y - offset_y * right_end_line->frame.along_x > 0.0f
        && *length_m <= RED_LIGHT_LATERAL_EXTENSION_M;
}

// appended from candidate_count on; candidates NULL only counts. Returns the new count
static int scan_join_candidates_from(
    const Drive *env,
    const StopLineJoinBuild *build,
    int right_end_line_idx,
    StopLineJoinCandidate *candidates,
    int candidate_count) {
    for (int left_end_line_idx = 0; left_end_line_idx < build->stop_line_count; left_end_line_idx++) {
        float length_m;
        if (!stop_line_ends_can_join(build, right_end_line_idx, left_end_line_idx, &length_m)) {
            continue;
        }
        if (candidate_count == STOP_LINE_MAX_JOIN_CANDIDATE_COUNT) {
            raise_error_with_message(
                ERROR_INVALID_ARGUMENT,
                "map %s has more than %d stop line pairs that could join",
                env->map_name,
                STOP_LINE_MAX_JOIN_CANDIDATE_COUNT);
        }
        if (candidates != NULL) {
            candidates[candidate_count] = (StopLineJoinCandidate) {length_m, right_end_line_idx, left_end_line_idx};
        }
        candidate_count++;
    }
    return candidate_count;
}

static int scan_join_candidates(const Drive *env, const StopLineJoinBuild *build, StopLineJoinCandidate *candidates) {
    int candidate_count = 0;
    for (int right_end_line_idx = 0; right_end_line_idx < build->stop_line_count; right_end_line_idx++) {
        candidate_count = scan_join_candidates_from(env, build, right_end_line_idx, candidates, candidate_count);
    }
    return candidate_count;
}

// shortest joins first, equal ones in scan order; each end joins at most once
static void link_stop_line_ends(StopLineJoinBuild *build, StopLineJoinCandidate *candidates, int candidate_count) {
    for (int sorted_count = 1; sorted_count < candidate_count; sorted_count++) {
        StopLineJoinCandidate next = candidates[sorted_count];
        int slot_idx = sorted_count;
        for (; slot_idx > 0 && candidates[slot_idx - 1].length_m > next.length_m; slot_idx--) {
            candidates[slot_idx] = candidates[slot_idx - 1];
        }
        candidates[slot_idx] = next;
    }
    for (int candidate_idx = 0; candidate_idx < candidate_count; candidate_idx++) {
        const StopLineJoinCandidate *candidate = &candidates[candidate_idx];
        MapStopLine *right_end_line = &build->stop_lines[candidate->right_end_line_idx];
        MapStopLine *left_end_line = &build->stop_lines[candidate->left_end_line_idx];
        if (right_end_line->joined_left_end_idx != STOP_LINE_NONE || left_end_line->left_end_joined) {
            continue;
        }
        right_end_line->joined_left_end_idx = candidate->left_end_line_idx;
        left_end_line->left_end_joined = true;
        unite_joined_lines(build, candidate->right_end_line_idx, candidate->left_end_line_idx);
    }
}

// in the order of their first stop line. Returns how many there are
static int number_joined_lines(StopLineJoinBuild *build) {
    int line_count = 0;
    for (int stop_line_idx = 0; stop_line_idx < build->stop_line_count; stop_line_idx++) {
        int root_idx = joined_line_root(build, stop_line_idx);
        if (root_idx == stop_line_idx) {
            build->stop_lines[stop_line_idx].line_idx = line_count++;
            continue;
        }
        build->stop_lines[stop_line_idx].line_idx = build->stop_lines[root_idx].line_idx;
    }
    return line_count;
}

// the stop line, then a join or extension at its right end and an extension at its left end, where it owns them
static int stop_line_piece_count(const MapStopLine *stop_line, int stop_line_idx) {
    bool owns_right_end = stop_line->end_owner_idx[STOP_LINE_END_RIGHT] == stop_line_idx;
    bool extends_left_end
        = stop_line->end_owner_idx[STOP_LINE_END_LEFT] == stop_line_idx && !stop_line->left_end_joined;
    return 1 + (owns_right_end ? 1 : 0) + (extends_left_end ? 1 : 0);
}

static JoinedStopLinePiece stop_line_span_piece(
    const MapStopLine *stop_line,
    float lateral_min_m,
    float lateral_max_m) {
    JoinedStopLinePiece piece = {0};
    piece.frame = stop_line->frame;
    piece.lateral_min_m = lateral_min_m;
    piece.lateral_max_m = lateral_max_m;
    piece.mid_z = stop_line->mid_z;
    piece.enter_heading = stop_line->heading;
    piece.line_idx = stop_line->line_idx;
    return piece;
}

// its far side faces the way the joined stop lines do
static JoinedStopLinePiece stop_line_join_piece(const MapStopLine *right_end_line, const MapStopLine *left_end_line) {
    float start_x = right_end_line->end_x[STOP_LINE_END_RIGHT];
    float start_y = right_end_line->end_y[STOP_LINE_END_RIGHT];
    float join_dx = left_end_line->end_x[STOP_LINE_END_LEFT] - start_x;
    float join_dy = left_end_line->end_y[STOP_LINE_END_LEFT] - start_y;
    float join_len = sqrtf(join_dx * join_dx + join_dy * join_dy);
    JoinedStopLinePiece piece = {0};
    piece.frame.mid_x = start_x + 0.5f * join_dx;
    piece.frame.mid_y = start_y + 0.5f * join_dy;
    piece.frame.along_x = -join_dy / join_len;
    piece.frame.along_y = join_dx / join_len;
    piece.frame.half_len = 0.5f * join_len;
    piece.lateral_min_m = -piece.frame.half_len;
    piece.lateral_max_m = piece.frame.half_len;
    piece.mid_z = 0.5f * (right_end_line->end_z[STOP_LINE_END_RIGHT] + left_end_line->end_z[STOP_LINE_END_LEFT]);
    piece.enter_heading = atan2f(piece.frame.along_y, piece.frame.along_x);
    piece.line_idx = right_end_line->line_idx;
    return piece;
}

static bool piece_takes_light(const StopLineJoinBuild *build, const StopLinePieceOwners *owners, int light_idx) {
    int stop_line_idx = build->stop_line_of_light[light_idx];
    if (stop_line_idx == STOP_LINE_NONE) {
        return false;
    }
    const int *end_owner_idx = build->stop_lines[stop_line_idx].end_owner_idx;
    return stop_line_idx == owners->own_line_idx
        || (owners->right_end_owner_idx != STOP_LINE_NONE
            && end_owner_idx[STOP_LINE_END_RIGHT] == owners->right_end_owner_idx)
        || (owners->left_end_owner_idx != STOP_LINE_NONE
            && end_owner_idx[STOP_LINE_END_LEFT] == owners->left_end_owner_idx);
}

static void store_joined_stop_line_piece(
    Drive *env,
    const StopLineJoinBuild *build,
    JoinedStopLinePiece piece,
    StopLinePieceOwners owners,
    int piece_idx,
    int *light_cursor) {
    JoinedStopLines *joined = &env->joined_stop_lines;
    piece.light_offset = *light_cursor;
    for (int light_idx = 0; light_idx < env->num_traffic_elements; light_idx++) {
        if (piece_takes_light(build, &owners, light_idx)) {
            joined->piece_lights[(*light_cursor)++] = light_idx;
        }
    }
    piece.light_count = *light_cursor - piece.light_offset;
    joined->pieces[piece_idx] = piece;
}

static void store_stop_line_pieces(
    Drive *env,
    const StopLineJoinBuild *build,
    int stop_line_idx,
    int piece_idx,
    int *light_cursor) {
    const MapStopLine *stop_line = &build->stop_lines[stop_line_idx];
    float half_len_m = stop_line->frame.half_len;
    float reach_m = half_len_m + RED_LIGHT_LATERAL_EXTENSION_M;
    int joined_idx = stop_line->joined_left_end_idx;
    StopLinePieceOwners own = {stop_line_idx, STOP_LINE_NONE, STOP_LINE_NONE};
    StopLinePieceOwners right_end = {STOP_LINE_NONE, stop_line_idx, joined_idx};
    StopLinePieceOwners left_end = {STOP_LINE_NONE, STOP_LINE_NONE, stop_line_idx};
    store_joined_stop_line_piece(
        env,
        build,
        stop_line_span_piece(stop_line, -half_len_m, half_len_m),
        own,
        piece_idx++,
        light_cursor);
    if (stop_line->end_owner_idx[STOP_LINE_END_RIGHT] == stop_line_idx) {
        JoinedStopLinePiece piece = joined_idx != STOP_LINE_NONE
            ? stop_line_join_piece(stop_line, &build->stop_lines[joined_idx])
            : stop_line_span_piece(stop_line, half_len_m, reach_m);
        store_joined_stop_line_piece(env, build, piece, right_end, piece_idx++, light_cursor);
    }
    if (stop_line->end_owner_idx[STOP_LINE_END_LEFT] == stop_line_idx && !stop_line->left_end_joined) {
        store_joined_stop_line_piece(
            env,
            build,
            stop_line_span_piece(stop_line, -reach_m, -half_len_m),
            left_end,
            piece_idx,
            light_cursor);
    }
}

// each joined line's pieces in a row, the lines in order
static void store_joined_stop_lines(Drive *env, const StopLineJoinBuild *build, int line_count) {
    JoinedStopLines *joined = &env->joined_stop_lines;
    joined->line_count = line_count;
    joined->line_piece_offsets = (int *) joined_stop_line_alloc(env, line_count + 1, sizeof(int));
    for (int stop_line_idx = 0; stop_line_idx < build->stop_line_count; stop_line_idx++) {
        const MapStopLine *stop_line = &build->stop_lines[stop_line_idx];
        joined->line_piece_offsets[stop_line->line_idx + 1] += stop_line_piece_count(stop_line, stop_line_idx);
    }
    for (int line_idx = 0; line_idx < line_count; line_idx++) {
        joined->line_piece_offsets[line_idx + 1] += joined->line_piece_offsets[line_idx];
    }
    joined->piece_count = joined->line_piece_offsets[line_count];
    joined->pieces
        = (JoinedStopLinePiece *) joined_stop_line_alloc(env, joined->piece_count, sizeof(JoinedStopLinePiece));
    joined->piece_lights
        = (int *) joined_stop_line_alloc(env, STOP_LINE_PIECES_PER_LIGHT * env->num_traffic_elements, sizeof(int));
    int *line_cursor = (int *) joined_stop_line_alloc(env, line_count, sizeof(int));
    memcpy(line_cursor, joined->line_piece_offsets, (size_t) line_count * sizeof(int));
    int light_cursor = 0;
    for (int stop_line_idx = 0; stop_line_idx < build->stop_line_count; stop_line_idx++) {
        const MapStopLine *stop_line = &build->stop_lines[stop_line_idx];
        store_stop_line_pieces(env, build, stop_line_idx, line_cursor[stop_line->line_idx], &light_cursor);
        line_cursor[stop_line->line_idx] += stop_line_piece_count(stop_line, stop_line_idx);
    }
    free(line_cursor);
}

// side-by-side same-direction stop lines up to the extension's reach apart form one red-light line
static void build_joined_stop_lines(Drive *env) {
    if (env->num_traffic_elements > STOP_LINE_MAX_TRAFFIC_CONTROL_COUNT) {
        raise_error_with_message(
            ERROR_INVALID_ARGUMENT,
            "map %s has more than %d traffic controls to join stop lines",
            env->map_name,
            STOP_LINE_MAX_TRAFFIC_CONTROL_COUNT);
    }
    StopLineJoinBuild build = {0};
    build.stop_lines = (MapStopLine *) joined_stop_line_alloc(env, env->num_traffic_elements, sizeof(MapStopLine));
    build.stop_line_of_light = (int *) joined_stop_line_alloc(env, env->num_traffic_elements, sizeof(int));
    collect_map_stop_lines(env, &build);
    settle_stop_line_ends(&build);
    int candidate_count = scan_join_candidates(env, &build, NULL);
    StopLineJoinCandidate *candidates
        = (StopLineJoinCandidate *) joined_stop_line_alloc(env, candidate_count, sizeof(StopLineJoinCandidate));
    scan_join_candidates(env, &build, candidates);
    link_stop_line_ends(&build, candidates, candidate_count);
    free(candidates);
    store_joined_stop_lines(env, &build, number_joined_lines(&build));
    free(build.stop_lines);
    free(build.stop_line_of_light);
}

static void free_joined_stop_lines(JoinedStopLines *joined) {
    free(joined->line_piece_offsets);
    free(joined->pieces);
    free(joined->piece_lights);
    *joined = (JoinedStopLines) {0};
}

static bool footprint_crosses_piece(
    const JoinedStopLinePiece *piece,
    float rear_x,
    float rear_y,
    float front_x,
    float front_y) {
    float lateral_m;
    return segment_crosses_stop_line_frame(&piece->frame, rear_x, rear_y, front_x, front_y, &lateral_m)
        && lateral_m >= piece->lateral_min_m && lateral_m <= piece->lateral_max_m;
}

static bool footprint_on_joined_stop_line(
    const Drive *env,
    int line_idx,
    float rear_x,
    float rear_y,
    float front_x,
    float front_y) {
    const JoinedStopLines *joined = &env->joined_stop_lines;
    int end_piece_idx = joined->line_piece_offsets[line_idx + 1];
    for (int piece_idx = joined->line_piece_offsets[line_idx]; piece_idx < end_piece_idx; piece_idx++) {
        if (footprint_crosses_piece(&joined->pieces[piece_idx], rear_x, rear_y, front_x, front_y)) {
            return true;
        }
    }
    return false;
}

// *lane_heading_out: the lane's heading at its segment closest to the car's center
static bool agent_center_in_current_lane(const Drive *env, const Agent *agent, float *lane_heading_out) {
    if (agent->current_lane_idx == -1) {
        return false;
    }
    const RoadMapElement *lane = &env->road_elements[agent->current_lane_idx];
    int closest_seg_idx;
    float min_dist_sq;
    float closest_cross;
    scan_lane_segment_range(lane, agent, 0, lane->segment_size - 2, &closest_seg_idx, &min_dist_sq, &closest_cross);
    float half_width_m = 0.5f * lane->widths[closest_seg_idx];
    *lane_heading_out = lane->headings[closest_seg_idx];
    return min_dist_sq <= half_width_m * half_width_m;
}

// a car crossing along its lane answers only to the lights that lane follows, any other car to all of the piece's
static bool piece_light_stops_agent(
    const Drive *env,
    const Agent *agent,
    const JoinedStopLinePiece *piece,
    bool lane_leads_across_piece,
    bool include_yellow) {
    const int *light_indices = &env->joined_stop_lines.piece_lights[piece->light_offset];
    for (int k = 0; k < piece->light_count; k++) {
        const TrafficControlElement *light = &env->traffic_elements[light_indices[k]];
        if (env->timestep >= light->state_size) {
            continue;
        }
        int light_state = light->states[env->timestep];
        if (light_state != TRAFFIC_CONTROL_STATE_RED
            && !(include_yellow && light_state == TRAFFIC_CONTROL_STATE_YELLOW)) {
            continue;
        }
        if (!lane_leads_across_piece || lane_follows_light(env, light, agent->current_lane_idx)) {
            return true;
        }
    }
    return false;
}

// joined line of the first crossed piece whose lights stop the car, -1 if none
static int find_violated_joined_stop_line(
    const Drive *env,
    const Agent *agent,
    float rear_x,
    float rear_y,
    float front_x,
    float front_y,
    bool include_yellow) {
    const JoinedStopLines *joined = &env->joined_stop_lines;
    bool lane_checked = false;
    bool center_in_lane = false;
    float lane_heading = 0.0f;
    for (int piece_idx = 0; piece_idx < joined->piece_count; piece_idx++) {
        const JoinedStopLinePiece *piece = &joined->pieces[piece_idx];
        float dx = agent->sim_x - piece->frame.mid_x;
        float dy = agent->sim_y - piece->frame.mid_y;
        if (dx * dx + dy * dy > RED_LIGHT_TRIGGER_DIST_SQ || fabsf(agent->sim_z - piece->mid_z) > Z_BUFFER
            || fabsf(compute_heading_diff(agent->sim_heading, piece->enter_heading))
                >= RED_LIGHT_ENTER_HEADING_THRESHOLD
            || !footprint_crosses_piece(piece, rear_x, rear_y, front_x, front_y)) {
            continue;
        }
        if (!lane_checked) {
            center_in_lane = agent_center_in_current_lane(env, agent, &lane_heading);
            lane_checked = true;
        }
        bool lane_leads_across_piece = center_in_lane
            && cosf(lane_heading) * piece->frame.along_x + sinf(lane_heading) * piece->frame.along_y > 0.0f;
        if (piece_light_stops_agent(env, agent, piece, lane_leads_across_piece, include_yellow)) {
            return piece->line_idx;
        }
    }
    return -1;
}

#endif
