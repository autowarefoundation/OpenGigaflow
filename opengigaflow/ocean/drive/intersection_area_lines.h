#ifndef OPENGIGAFLOW_OCEAN_DRIVE_INTERSECTION_AREA_LINES_H
#define OPENGIGAFLOW_OCEAN_DRIVE_INTERSECTION_AREA_LINES_H

#define STOP_LINE_END_LEFT 0 // as seen from an approaching car
#define STOP_LINE_END_RIGHT 1
#define STOP_LINE_END_COUNT 2
#define STOP_LINE_NONE -1
#define STOP_LINE_TOUCH_M 0.05f     // map point precision: stop line ends this close meet
#define RED_LIGHT_LINE_TOUCH_M 0.5f // a stop line, road edge and area border this close lie on one another
#define AREA_BORDER_SAMPLE_SPACING_M 0.25f
#define AREA_BORDER_MIN_POINT_COUNT 3
#define XYZ_SIZE 3

#define RED_LIGHT_LINE_MAX_TRAFFIC_CONTROL_COUNT 10000000 // a map with more aborts the build
#define RED_LIGHT_LINE_MAX_PIECE_COUNT 10000000

struct RedLightLinePiece {
    StopLineFrame frame; // along points into the intersection
    float mid_z;
    float enter_heading; // a car heading 90 degrees or more off it does not enter over the piece
    int line_idx;
};

// one stop line spot of the map, shared by every light whose stop line ends there
typedef struct {
    StopLineFrame frame;
    float end_xyz[STOP_LINE_END_COUNT][XYZ_SIZE];
    float mid_z;
    float heading;   // its first light's
    int area_idx;    // first intersection area whose border carries the stop line's middle, STOP_LINE_NONE if none
    float mid_arc_m; // of that middle along the area's border
} MapStopLine;

typedef struct {
    int stop_line_count;
    MapStopLine *stop_lines; // in order of their first light
    int *stop_line_of_light; // per traffic element, STOP_LINE_NONE without a judged stop line
} RedLightLineBuild;

// a point of an intersection area's closed border: frac of the way from point seg_idx to the next one
typedef struct {
    int seg_idx;
    float frac;
} AreaBorderPosition;

static void scan_lane_segment_range(
    const RoadMapElement *element,
    const Agent *agent,
    int seg_first,
    int seg_last,
    int *closest_seg_idx,
    float *min_dist_sq,
    float *closest_cross);

static bool ray_hits_segment(
    float qx,
    float qy,
    float dir_x,
    float dir_y,
    float ax,
    float ay,
    float bx,
    float by,
    float *t_out);

static void *red_light_line_alloc(const Drive *env, int item_count, size_t item_size) {
    void *items = calloc(item_count > 0 ? (size_t) item_count : 1, item_size);
    if (items == NULL) {
        raise_error_with_message(ERROR_MEMORY_ALLOCATION, "red-light lines for map %s", env->map_name);
    }
    return items;
}

// the build takes the stop line to the grid and the light's controlled lanes to the road elements
static void check_map_light(const Drive *env, int light_idx) {
    const TrafficControlElement *light = &env->traffic_elements[light_idx];
    bool stop_line_finite = isfinite(light->heading);
    for (int k = 0; k < STOP_LINE_END_COUNT * XYZ_SIZE; k++) {
        stop_line_finite = stop_line_finite && isfinite(light->stop_line[k]);
    }
    if (!stop_line_finite) {
        raise_error_with_message(
            ERROR_INVALID_ARGUMENT,
            "traffic control %d of map %s has a non-finite stop line",
            light_idx,
            env->map_name);
    }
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
    const float *second_point = &light->stop_line[XYZ_SIZE];
    float line_dx = second_point[0] - first_point[0];
    float line_dy = second_point[1] - first_point[1];
    bool second_point_right = line_dx * stop_line->frame.along_y - line_dy * stop_line->frame.along_x > 0.0f;
    memcpy(
        stop_line->end_xyz[STOP_LINE_END_LEFT],
        second_point_right ? first_point : second_point,
        sizeof(stop_line->end_xyz[STOP_LINE_END_LEFT]));
    memcpy(
        stop_line->end_xyz[STOP_LINE_END_RIGHT],
        second_point_right ? second_point : first_point,
        sizeof(stop_line->end_xyz[STOP_LINE_END_RIGHT]));
    stop_line->mid_z = 0.5f * (first_point[2] + second_point[2]);
    stop_line->heading = light->heading;
    return true;
}

static bool stop_line_ends_meet(const MapStopLine *stop_line, const MapStopLine *other, int side) {
    return hypotf(
               stop_line->end_xyz[side][0] - other->end_xyz[side][0],
               stop_line->end_xyz[side][1] - other->end_xyz[side][1])
        <= STOP_LINE_TOUCH_M;
}

// stop_line_count when no stop line has both ends where the candidate's are
static int find_stop_line_on_spot(const RedLightLineBuild *build, const MapStopLine *candidate) {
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

static const LaneQueryEntry *road_query_entries_at(Drive *env, float x, float y, int *entry_count_out) {
    const GridMap *grid = env->grid_map;
    float cell_x = (x - grid->top_left_x) / GRID_CELL_SIZE;
    float cell_y = (y - grid->bottom_right_y) / GRID_CELL_SIZE;
    *entry_count_out = 0;
    // a point far outside the grid has no int cell for get_grid_index to compute
    bool in_grid_cols = cell_x > -1.0f && (double) cell_x < (double) grid->grid_cols;
    bool in_grid_rows = cell_y > -1.0f && (double) cell_y < (double) grid->grid_rows;
    if (!in_grid_cols || !in_grid_rows) {
        return NULL;
    }
    int cell_idx = get_grid_index(env, x, y);
    if (cell_idx == -1) {
        return NULL;
    }
    *entry_count_out = grid->lane_query_offset[cell_idx + 1] - grid->lane_query_offset[cell_idx];
    return &grid->lane_query_pool[grid->lane_query_offset[cell_idx]];
}

static bool point_near_road_edge(Drive *env, const float *point_xyz) {
    int entry_count;
    const LaneQueryEntry *entries = road_query_entries_at(env, point_xyz[0], point_xyz[1], &entry_count);
    for (int i = 0; i < entry_count; i++) {
        const RoadMapElement *edge = &env->road_elements[entries[i].entity_idx];
        int seg_idx = entries[i].seg_first;
        if (!is_road_edge(edge->type) || fabsf(edge->z[seg_idx] - point_xyz[2]) > Z_BUFFER) {
            continue;
        }
        float dist_m = compute_point_to_segment_distance(
            point_xyz[0],
            point_xyz[1],
            edge->x[seg_idx],
            edge->y[seg_idx],
            edge->x[seg_idx + 1],
            edge->y[seg_idx + 1]);
        if (dist_m <= RED_LIGHT_LINE_TOUCH_M) {
            return true;
        }
    }
    return false;
}

static bool point_on_other_stop_line(const RedLightLineBuild *build, int own_stop_line_idx, const float *point_xyz) {
    for (int stop_line_idx = 0; stop_line_idx < build->stop_line_count; stop_line_idx++) {
        const MapStopLine *stop_line = &build->stop_lines[stop_line_idx];
        float dx = point_xyz[0] - stop_line->frame.mid_x;
        float dy = point_xyz[1] - stop_line->frame.mid_y;
        float along_m = dx * stop_line->frame.along_x + dy * stop_line->frame.along_y;
        float lateral_m = dx * stop_line->frame.along_y - dy * stop_line->frame.along_x;
        if (stop_line_idx != own_stop_line_idx && fabsf(along_m) <= RED_LIGHT_LINE_TOUCH_M
            && fabsf(lateral_m) <= stop_line->frame.half_len + STOP_LINE_TOUCH_M
            && fabsf(point_xyz[2] - stop_line->mid_z) <= Z_BUFFER) {
            return true;
        }
    }
    return false;
}

static void area_border_point(const RoadMapElement *area, int seg_idx, float frac, float *point_xyz) {
    int next_idx = (seg_idx + 1) % area->segment_size;
    point_xyz[0] = area->x[seg_idx] + frac * (area->x[next_idx] - area->x[seg_idx]);
    point_xyz[1] = area->y[seg_idx] + frac * (area->y[next_idx] - area->y[seg_idx]);
    point_xyz[2] = area->z[seg_idx] + frac * (area->z[next_idx] - area->z[seg_idx]);
}

// border length from the area's first point up to the position; seg_idx = segment_size gives the whole border
static float area_border_arc_m(const RoadMapElement *area, int seg_idx, float frac) {
    float arc_m = 0.0f;
    for (int i = 0; i <= seg_idx && i < area->segment_size; i++) {
        int next_idx = (i + 1) % area->segment_size;
        float seg_len_m = compute_euclidean_distance(area->x[i], area->y[i], area->x[next_idx], area->y[next_idx]);
        arc_m += i < seg_idx ? seg_len_m : frac * seg_len_m;
    }
    return arc_m;
}

static void check_intersection_areas(const Drive *env) {
    for (int area_idx = 0; area_idx < env->num_road_elements; area_idx++) {
        const RoadMapElement *area = &env->road_elements[area_idx];
        if (area->type != MISC_INTERSECTION_AREA) {
            continue;
        }
        if (area->segment_size < AREA_BORDER_MIN_POINT_COUNT
            || !(area_border_arc_m(area, area->segment_size, 0.0f) > 0.0f)) {
            raise_error_with_message(
                ERROR_INVALID_ARGUMENT,
                "intersection area %d of map %s has fewer than %d points or a border without length",
                area_idx,
                env->map_name,
                AREA_BORDER_MIN_POINT_COUNT);
        }
    }
}

// nearest border point within RED_LIGHT_LINE_TOUCH_M of the point and level with it
static bool find_area_border_position(
    const RoadMapElement *area,
    const float *point_xyz,
    AreaBorderPosition *position) {
    float nearest_dist_m = RED_LIGHT_LINE_TOUCH_M;
    bool found = false;
    for (int seg_idx = 0; seg_idx < area->segment_size; seg_idx++) {
        int next_idx = (seg_idx + 1) % area->segment_size;
        float seg_dx = area->x[next_idx] - area->x[seg_idx];
        float seg_dy = area->y[next_idx] - area->y[seg_idx];
        float seg_len_sq = seg_dx * seg_dx + seg_dy * seg_dy;
        float to_point_x = point_xyz[0] - area->x[seg_idx];
        float to_point_y = point_xyz[1] - area->y[seg_idx];
        float frac
            = seg_len_sq > 0.0f ? clip((to_point_x * seg_dx + to_point_y * seg_dy) / seg_len_sq, 0.0f, 1.0f) : 0.0f;
        float border_xyz[XYZ_SIZE];
        area_border_point(area, seg_idx, frac, border_xyz);
        float dist_m = compute_euclidean_distance(point_xyz[0], point_xyz[1], border_xyz[0], border_xyz[1]);
        if (dist_m > nearest_dist_m || fabsf(border_xyz[2] - point_xyz[2]) > Z_BUFFER) {
            continue;
        }
        nearest_dist_m = dist_m;
        *position = (AreaBorderPosition) {seg_idx, frac};
        found = true;
    }
    return found;
}

static void find_stop_line_area(const Drive *env, MapStopLine *stop_line) {
    float mid_xyz[XYZ_SIZE] = {stop_line->frame.mid_x, stop_line->frame.mid_y, stop_line->mid_z};
    stop_line->area_idx = STOP_LINE_NONE;
    for (int area_idx = 0; area_idx < env->num_road_elements; area_idx++) {
        const RoadMapElement *area = &env->road_elements[area_idx];
        AreaBorderPosition mid_position;
        if (area->type != MISC_INTERSECTION_AREA || !find_area_border_position(area, mid_xyz, &mid_position)) {
            continue;
        }
        stop_line->area_idx = area_idx;
        stop_line->mid_arc_m = area_border_arc_m(area, mid_position.seg_idx, mid_position.frac);
        return;
    }
}

static void collect_map_stop_lines(Drive *env, RedLightLineBuild *build) {
    for (int light_idx = 0; light_idx < env->num_traffic_elements; light_idx++) {
        TrafficControlElement *light = &env->traffic_elements[light_idx];
        MapStopLine candidate = {0};
        build->stop_line_of_light[light_idx] = STOP_LINE_NONE;
        if (light->type != TRAFFIC_CONTROL_TYPE_TRAFFIC_LIGHT) {
            continue;
        }
        check_map_light(env, light_idx);
        if (!read_light_stop_line(light, &candidate)) {
            continue;
        }
        int stop_line_idx = find_stop_line_on_spot(build, &candidate);
        if (stop_line_idx == build->stop_line_count) {
            find_stop_line_area(env, &candidate);
            build->stop_lines[build->stop_line_count++] = candidate;
        }
        build->stop_line_of_light[light_idx] = stop_line_idx;
    }
}

// a car enters over the piece leftwards of from -> to, or rightwards
static RedLightLinePiece border_piece(const float *from_xyz, const float *to_xyz, bool enter_leftwards, int line_idx) {
    float piece_dx = to_xyz[0] - from_xyz[0];
    float piece_dy = to_xyz[1] - from_xyz[1];
    float piece_len_m = sqrtf(piece_dx * piece_dx + piece_dy * piece_dy);
    float left_sign = enter_leftwards ? 1.0f : -1.0f;
    RedLightLinePiece piece = {0};
    piece.frame.mid_x = from_xyz[0] + 0.5f * piece_dx;
    piece.frame.mid_y = from_xyz[1] + 0.5f * piece_dy;
    piece.frame.along_x = -left_sign * piece_dy / piece_len_m;
    piece.frame.along_y = left_sign * piece_dx / piece_len_m;
    piece.frame.half_len = 0.5f * piece_len_m;
    piece.mid_z = 0.5f * (from_xyz[2] + to_xyz[2]);
    piece.enter_heading = atan2f(piece.frame.along_y, piece.frame.along_x);
    piece.line_idx = line_idx;
    return piece;
}

// the stop line's own frame between two offsets across it, rightwards positive
static RedLightLinePiece stop_line_span_piece(
    const MapStopLine *stop_line,
    float lateral_min_m,
    float lateral_max_m,
    int line_idx) {
    float lateral_mid_m = 0.5f * (lateral_min_m + lateral_max_m);
    RedLightLinePiece piece = {0};
    piece.frame = stop_line->frame;
    piece.frame.mid_x += lateral_mid_m * stop_line->frame.along_y;
    piece.frame.mid_y -= lateral_mid_m * stop_line->frame.along_x;
    piece.frame.half_len = 0.5f * (lateral_max_m - lateral_min_m);
    piece.mid_z = stop_line->mid_z;
    piece.enter_heading = stop_line->heading;
    piece.line_idx = line_idx;
    return piece;
}

// pieces == NULL only counts
static void store_red_light_line_piece(
    const Drive *env,
    RedLightLinePiece piece,
    RedLightLinePiece *pieces,
    int *piece_count) {
    if (*piece_count >= RED_LIGHT_LINE_MAX_PIECE_COUNT) {
        raise_error_with_message(
            ERROR_INVALID_ARGUMENT,
            "map %s has more than %d red-light line pieces",
            env->map_name,
            RED_LIGHT_LINE_MAX_PIECE_COUNT);
    }
    if (pieces != NULL) {
        pieces[*piece_count] = piece;
    }
    (*piece_count)++;
}

// the border from one point towards the next ends at a road edge, another stop line or max_len_m; else it runs on
static bool area_border_leg_ends(
    Drive *env,
    const RedLightLineBuild *build,
    int stop_line_idx,
    const float *from_xyz,
    const float *to_xyz,
    float max_len_m,
    float *clear_frac_out) {
    float leg_len_m = compute_euclidean_distance(from_xyz[0], from_xyz[1], to_xyz[0], to_xyz[1]);
    float scan_len_m = fminf(leg_len_m, max_len_m);
    int step_count = (int) ceilf(scan_len_m / AREA_BORDER_SAMPLE_SPACING_M);
    for (int step_idx = 0; step_idx <= step_count; step_idx++) {
        float frac = step_count > 0 ? scan_len_m * (float) step_idx / ((float) step_count * leg_len_m) : 0.0f;
        float sample_xyz[XYZ_SIZE];
        for (int axis = 0; axis < XYZ_SIZE; axis++) {
            sample_xyz[axis] = from_xyz[axis] + frac * (to_xyz[axis] - from_xyz[axis]);
        }
        if (point_near_road_edge(env, sample_xyz) || point_on_other_stop_line(build, stop_line_idx, sample_xyz)) {
            *clear_frac_out = frac;
            return true;
        }
    }
    *clear_frac_out = leg_len_m > 0.0f ? scan_len_m / leg_len_m : 1.0f;
    return scan_len_m < leg_len_m;
}

// from the stop line's end along its area's border, away from the stop line's middle, one piece per border segment
static void store_area_border_pieces(
    Drive *env,
    const RedLightLineBuild *build,
    int stop_line_idx,
    int side,
    AreaBorderPosition start,
    RedLightLinePiece *pieces,
    int *piece_count) {
    const MapStopLine *stop_line = &build->stop_lines[stop_line_idx];
    const RoadMapElement *area = &env->road_elements[stop_line->area_idx];
    float border_len_m = area_border_arc_m(area, area->segment_size, 0.0f);
    float start_arc_m = area_border_arc_m(area, start.seg_idx, start.frac);
    bool walk_forward = fmodf(start_arc_m - stop_line->mid_arc_m + border_len_m, border_len_m) < 0.5f * border_len_m;
    int seg_idx = start.seg_idx;
    float walked_m = 0.0f;
    float from_xyz[XYZ_SIZE];
    area_border_point(area, start.seg_idx, start.frac, from_xyz);
    for (int leg_idx = 0; leg_idx < area->segment_size; leg_idx++) {
        float to_xyz[XYZ_SIZE];
        float reached_xyz[XYZ_SIZE];
        float clear_frac;
        float reach_left_m = RED_LIGHT_LATERAL_EXTENSION_M - walked_m;
        area_border_point(area, seg_idx, walk_forward ? 1.0f : 0.0f, to_xyz);
        bool ended = area_border_leg_ends(env, build, stop_line_idx, from_xyz, to_xyz, reach_left_m, &clear_frac);
        for (int axis = 0; axis < XYZ_SIZE; axis++) {
            reached_xyz[axis] = from_xyz[axis] + clear_frac * (to_xyz[axis] - from_xyz[axis]);
        }
        float piece_len_m = compute_euclidean_distance(from_xyz[0], from_xyz[1], reached_xyz[0], reached_xyz[1]);
        if (piece_len_m > 0.0f) {
            RedLightLinePiece piece = border_piece(from_xyz, reached_xyz, side == STOP_LINE_END_RIGHT, stop_line_idx);
            store_red_light_line_piece(env, piece, pieces, piece_count);
        }
        if (ended) {
            return;
        }
        walked_m += piece_len_m;
        memcpy(from_xyz, to_xyz, sizeof(from_xyz));
        int last_seg_idx = area->segment_size - 1;
        int next_seg_idx = seg_idx < last_seg_idx ? seg_idx + 1 : 0;
        int prev_seg_idx = seg_idx > 0 ? seg_idx - 1 : last_seg_idx;
        seg_idx = walk_forward ? next_seg_idx : prev_seg_idx;
    }
}

// nearest crossing of the ray with the road edges listed around its point probe_m along, reach_m if none is nearer
static float ray_reach_to_road_edge_m(
    Drive *env,
    const float *origin_xyz,
    float dir_x,
    float dir_y,
    float probe_m,
    float reach_m) {
    int entry_count;
    const LaneQueryEntry *entries
        = road_query_entries_at(env, origin_xyz[0] + probe_m * dir_x, origin_xyz[1] + probe_m * dir_y, &entry_count);
    for (int i = 0; i < entry_count; i++) {
        const RoadMapElement *edge = &env->road_elements[entries[i].entity_idx];
        int seg_idx = entries[i].seg_first;
        float hit_m;
        if (!is_road_edge(edge->type) || fabsf(edge->z[seg_idx] - origin_xyz[2]) > Z_BUFFER
            || !ray_hits_segment(
                origin_xyz[0],
                origin_xyz[1],
                dir_x,
                dir_y,
                edge->x[seg_idx],
                edge->y[seg_idx],
                edge->x[seg_idx + 1],
                edge->y[seg_idx + 1],
                &hit_m)) {
            continue;
        }
        reach_m = fminf(reach_m, hit_m);
    }
    return reach_m;
}

// length of the stop line's straight extension past one end: up to the first road edge, at most the extension
static float stop_line_end_reach_m(Drive *env, const MapStopLine *stop_line, int side) {
    float right_sign = side == STOP_LINE_END_RIGHT ? 1.0f : -1.0f;
    float dir_x = right_sign * stop_line->frame.along_y;
    float dir_y = -right_sign * stop_line->frame.along_x;
    // the ray starts inside the stop line: a road edge may cross it just before its end
    float inset_m = fminf(RED_LIGHT_LINE_TOUCH_M, stop_line->frame.half_len);
    float origin_xyz[XYZ_SIZE] = {
        stop_line->end_xyz[side][0] - inset_m * dir_x,
        stop_line->end_xyz[side][1] - inset_m * dir_y,
        stop_line->end_xyz[side][2],
    };
    float ray_len_m = RED_LIGHT_LATERAL_EXTENSION_M + inset_m;
    float reach_m = ray_len_m;
    for (float probe_m = 0.0f; probe_m <= ray_len_m; probe_m += GRID_CELL_SIZE) {
        reach_m = ray_reach_to_road_edge_m(env, origin_xyz, dir_x, dir_y, probe_m, reach_m);
    }
    return fmaxf(reach_m - inset_m, 0.0f);
}

// the stop line, then past each end the border of the area it lies on, or else its straight extension
static void store_stop_line_pieces(
    Drive *env,
    const RedLightLineBuild *build,
    int stop_line_idx,
    RedLightLinePiece *pieces,
    int *piece_count) {
    const MapStopLine *stop_line = &build->stop_lines[stop_line_idx];
    float half_len_m = stop_line->frame.half_len;
    RedLightLinePiece own_piece = stop_line_span_piece(stop_line, -half_len_m, half_len_m, stop_line_idx);
    store_red_light_line_piece(env, own_piece, pieces, piece_count);
    for (int side = 0; side < STOP_LINE_END_COUNT; side++) {
        AreaBorderPosition end_position;
        if (stop_line->area_idx != STOP_LINE_NONE
            && find_area_border_position(
                &env->road_elements[stop_line->area_idx],
                stop_line->end_xyz[side],
                &end_position)) {
            store_area_border_pieces(env, build, stop_line_idx, side, end_position, pieces, piece_count);
            continue;
        }
        float reach_m = stop_line_end_reach_m(env, stop_line, side);
        if (reach_m <= 0.0f) {
            continue;
        }
        RedLightLinePiece extension = side == STOP_LINE_END_RIGHT
            ? stop_line_span_piece(stop_line, half_len_m, half_len_m + reach_m, stop_line_idx)
            : stop_line_span_piece(stop_line, -(half_len_m + reach_m), -half_len_m, stop_line_idx);
        store_red_light_line_piece(env, extension, pieces, piece_count);
    }
}

// each line's lights in a row, the lines in order
static void store_red_light_line_lights(Drive *env, const RedLightLineBuild *build) {
    RedLightLines *lines = &env->red_light_lines;
    lines->line_light_offsets = (int *) red_light_line_alloc(env, lines->line_count + 1, sizeof(int));
    lines->line_lights = (int *) red_light_line_alloc(env, env->num_traffic_elements, sizeof(int));
    for (int light_idx = 0; light_idx < env->num_traffic_elements; light_idx++) {
        if (build->stop_line_of_light[light_idx] != STOP_LINE_NONE) {
            lines->line_light_offsets[build->stop_line_of_light[light_idx] + 1]++;
        }
    }
    for (int line_idx = 0; line_idx < lines->line_count; line_idx++) {
        lines->line_light_offsets[line_idx + 1] += lines->line_light_offsets[line_idx];
    }
    int *line_cursor = (int *) red_light_line_alloc(env, lines->line_count, sizeof(int));
    memcpy(line_cursor, lines->line_light_offsets, (size_t) lines->line_count * sizeof(int));
    for (int light_idx = 0; light_idx < env->num_traffic_elements; light_idx++) {
        int line_idx = build->stop_line_of_light[light_idx];
        if (line_idx != STOP_LINE_NONE) {
            lines->line_lights[line_cursor[line_idx]++] = light_idx;
        }
    }
    free(line_cursor);
}

// a red-light line per stop line: the stop line and its continuation past each end towards the road edges
static void build_red_light_lines(Drive *env) {
    if (env->num_traffic_elements > RED_LIGHT_LINE_MAX_TRAFFIC_CONTROL_COUNT) {
        raise_error_with_message(
            ERROR_INVALID_ARGUMENT,
            "map %s has more than %d traffic controls to build red-light lines",
            env->map_name,
            RED_LIGHT_LINE_MAX_TRAFFIC_CONTROL_COUNT);
    }
    check_intersection_areas(env);
    RedLightLineBuild build = {0};
    build.stop_lines = (MapStopLine *) red_light_line_alloc(env, env->num_traffic_elements, sizeof(MapStopLine));
    build.stop_line_of_light = (int *) red_light_line_alloc(env, env->num_traffic_elements, sizeof(int));
    collect_map_stop_lines(env, &build);
    RedLightLines *lines = &env->red_light_lines;
    lines->line_count = build.stop_line_count;
    lines->line_piece_offsets = (int *) red_light_line_alloc(env, lines->line_count + 1, sizeof(int));
    for (int line_idx = 0; line_idx < lines->line_count; line_idx++) {
        store_stop_line_pieces(env, &build, line_idx, NULL, &lines->piece_count);
        lines->line_piece_offsets[line_idx + 1] = lines->piece_count;
    }
    lines->pieces = (RedLightLinePiece *) red_light_line_alloc(env, lines->piece_count, sizeof(RedLightLinePiece));
    int stored_piece_count = 0;
    for (int line_idx = 0; line_idx < lines->line_count; line_idx++) {
        store_stop_line_pieces(env, &build, line_idx, lines->pieces, &stored_piece_count);
    }
    store_red_light_line_lights(env, &build);
    free(build.stop_lines);
    free(build.stop_line_of_light);
}

static void free_red_light_lines(RedLightLines *lines) {
    free(lines->line_piece_offsets);
    free(lines->line_light_offsets);
    free(lines->pieces);
    free(lines->line_lights);
    *lines = (RedLightLines) {0};
}

static bool footprint_crosses_piece(
    const RedLightLinePiece *piece,
    float rear_x,
    float rear_y,
    float front_x,
    float front_y) {
    float lateral_m;
    return segment_crosses_stop_line_frame(&piece->frame, rear_x, rear_y, front_x, front_y, &lateral_m)
        && fabsf(lateral_m) <= piece->frame.half_len;
}

static bool footprint_on_red_light_line(
    const Drive *env,
    int line_idx,
    float rear_x,
    float rear_y,
    float front_x,
    float front_y) {
    const RedLightLines *lines = &env->red_light_lines;
    int end_piece_idx = lines->line_piece_offsets[line_idx + 1];
    for (int piece_idx = lines->line_piece_offsets[line_idx]; piece_idx < end_piece_idx; piece_idx++) {
        if (footprint_crosses_piece(&lines->pieces[piece_idx], rear_x, rear_y, front_x, front_y)) {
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

// a car crossing along its lane answers only to the lights that lane follows, any other car to all of the line's
static bool line_light_stops_agent(
    const Drive *env,
    const Agent *agent,
    int line_idx,
    bool lane_leads_across_piece,
    bool include_yellow) {
    const RedLightLines *lines = &env->red_light_lines;
    int end_light_cursor = lines->line_light_offsets[line_idx + 1];
    for (int light_cursor = lines->line_light_offsets[line_idx]; light_cursor < end_light_cursor; light_cursor++) {
        const TrafficControlElement *light = &env->traffic_elements[lines->line_lights[light_cursor]];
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

// line of the first crossed piece whose lights stop the car, -1 if none
static int find_violated_red_light_line(
    const Drive *env,
    const Agent *agent,
    float rear_x,
    float rear_y,
    float front_x,
    float front_y,
    bool include_yellow) {
    const RedLightLines *lines = &env->red_light_lines;
    bool lane_checked = false;
    bool center_in_lane = false;
    float lane_heading = 0.0f;
    for (int piece_idx = 0; piece_idx < lines->piece_count; piece_idx++) {
        const RedLightLinePiece *piece = &lines->pieces[piece_idx];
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
        if (line_light_stops_agent(env, agent, piece->line_idx, lane_leads_across_piece, include_yellow)) {
            return piece->line_idx;
        }
    }
    return -1;
}

#endif
