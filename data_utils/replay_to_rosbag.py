"""Write rollouts of `opengigaflow eval` (.replay.zlib) as Autoware rosbags, one bag per ego vehicle.

Each bag holds what a recorded drive holds: the ego's kinematic state and steering, the tracked objects
around it, the traffic light states, its turn indicators and its Lanelet2 route. The map must have been
converted by lanelet2_to_map_bin.py, whose report maps lane indices back to lanelets.

The ego keeps its simulated box and the simulator's wheel base, with the rear axle (base_link) placed so
that both overhangs are equal. The simulator moves the box center without side slip, so base_link slips
sideways in turns; the odometry carries that lateral velocity. Each bag's project id names the ego's box,
and <output_root>/vehicles.json gives its dimensions in the vehicles json format of the H5 converter.

Run with ROS 2 Humble or Jazzy and a workspace with the Autoware message packages sourced:

    python3 data_utils/replay_to_rosbag.py --replay ep.replay.zlib --map_bin map.bin --map_report report.json \
        --map_dir <dir of lanelet2_map.osm> --output_root out --area_map_id site \
        --area_map_version_id site-v1 --project_prefix sim --split train --sim_dt_s 0.3 \
        --ego_count 8 --min_ego_duration_s 40 --min_ego_length_m 0 --perception_range_m 150 --seed 0

Bags are laid out as <output_root>/<area_map_id>/<split>/<replay stem>/<ego>/ next to
<output_root>/<area_map_id>/map/<area_map_version_id>/ (a link to --map_dir), with a log_file_info.json.
"""

import argparse
import fcntl
import json
import math
import os
import struct
import uuid
import zlib
from pathlib import Path

import numpy as np
import rosbag2_py
from autoware_perception_msgs.msg import (
    ObjectClassification,
    Shape,
    TrackedObject,
    TrackedObjects,
    TrafficLightElement,
    TrafficLightGroup,
    TrafficLightGroupArray,
)
from autoware_planning_msgs.msg import LaneletPrimitive, LaneletRoute, LaneletSegment
from autoware_vehicle_msgs.msg import SteeringReport, TurnIndicatorsReport
from nav_msgs.msg import Odometry
from rclpy.serialization import serialize_message

from mirror_map_bin import read_bin


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--replay", type=Path, required=True)
    parser.add_argument("--map_bin", type=Path, required=True)
    parser.add_argument("--map_report", type=Path, required=True)
    parser.add_argument("--map_dir", type=Path, required=True)
    parser.add_argument("--output_root", type=Path, required=True)
    parser.add_argument("--area_map_id", required=True)
    parser.add_argument("--area_map_version_id", required=True)
    parser.add_argument("--project_prefix", required=True)
    parser.add_argument("--split", required=True)
    parser.add_argument("--sim_dt_s", type=float, required=True)
    parser.add_argument("--ego_count", type=int, required=True)
    parser.add_argument("--min_ego_duration_s", type=float, required=True)
    parser.add_argument("--min_ego_length_m", type=float, required=True)
    parser.add_argument("--perception_range_m", type=float, required=True)
    parser.add_argument("--seed", type=int, required=True)
    return parser.parse_args()


TOPIC_KINEMATIC_STATE = "/localization/kinematic_state"
TOPIC_STEERING = "/vehicle/status/steering_status"
TOPIC_TURN_INDICATORS = "/vehicle/status/turn_indicators_status"
TOPIC_OBJECTS = "/perception/object_recognition/tracking/objects"
TOPIC_TRAFFIC_SIGNALS = "/perception/traffic_light_recognition/traffic_signals"
TOPIC_ROUTE = "/planning/mission_planning/route"
TOPIC_TYPES = {
    TOPIC_KINEMATIC_STATE: "nav_msgs/msg/Odometry",
    TOPIC_STEERING: "autoware_vehicle_msgs/msg/SteeringReport",
    TOPIC_TURN_INDICATORS: "autoware_vehicle_msgs/msg/TurnIndicatorsReport",
    TOPIC_OBJECTS: "autoware_perception_msgs/msg/TrackedObjects",
    TOPIC_TRAFFIC_SIGNALS: "autoware_perception_msgs/msg/TrafficLightGroupArray",
    TOPIC_ROUTE: "autoware_planning_msgs/msg/LaneletRoute",
}

# agent_f32 / agent_i32 / traffic_i16 columns of Drive.get_obs_html_frame
F_X, F_Y, F_Z, F_HEADING, F_LENGTH, F_WIDTH, F_SPEED, F_STEERING = range(8)
I_TYPE, I_VALID, I_ACTIVE, I_REMOVED, I_LANE = 1, 2, 3, 5, 6
T_STATE = 2
# metrics_f32 columns 0-3: collision, offroad, red light, stop sign; each is 1 while it lasts
INFRACTION_METRIC_COUNT = 4
VEHICLE, PEDESTRIAN, CYCLIST = 1, 2, 3
TRAFFIC_CONTROL_TYPE_TRAFFIC_LIGHT = 1
AUTOWARE_LABEL = {
    VEHICLE: ObjectClassification.CAR,
    PEDESTRIAN: ObjectClassification.PEDESTRIAN,
    CYCLIST: ObjectClassification.BICYCLE,
}
OBJECT_HEIGHT_M = {VEHICLE: 1.8, PEDESTRIAN: 1.7, CYCLIST: 1.7}
# simulator red / yellow / green; off is not published
AUTOWARE_LIGHT_COLOR = {1: TrafficLightElement.RED, 2: TrafficLightElement.AMBER, 3: TrafficLightElement.GREEN}
TURN_INDICATORS_DISABLE = 1
NO_LANE = -1

NANOSECONDS_PER_SECOND = 1_000_000_000
BAG_START_TIME_NS = 1_600_000_000 * NANOSECONDS_PER_SECOND
KINEMATIC_SUBSTEPS_PER_10HZ = 2
SAMPLE_PERIOD_10HZ_NS = NANOSECONDS_PER_SECOND // 10
# one simulator step moves an agent less than this, so a longer move is a respawn
TELEPORT_DISTANCE_M = 10.0
MAP_COORDINATE_TOLERANCE_M = 1e-3
OBJECT_ID_STRIDE = 1000
SIM_WHEELBASE_LENGTH_RATIO = 0.6
OVERHANG_LENGTH_RATIO = 0.5 * (1.0 - SIM_WHEELBASE_LENGTH_RATIO)
BASE_LINK_BEHIND_CENTER_LENGTH_RATIO = 0.5 - OVERHANG_LENGTH_RATIO
MILLIMETERS_PER_METER = 1000
# heading off its lane by more than this is wrong-way driving, which an Autoware route cannot describe
WRONG_WAY_HEADING_RAD = 0.5 * math.pi
# a shorter stay on a lane the route does not lead to is lane flicker where lanelets overlap
LANELET_FLICKER_MAX_FRAMES = 10
# a recorded drive's route runs far past where it stops, so the route must outlast the exported run
ROUTE_AHEAD_MIN_M = 300.0
# the planner's inputs carry no height: an object over or under the ego's path would look like one on it
OTHER_LEVEL_PATH_DISTANCE_M = 6.0
OTHER_LEVEL_HEIGHT_GAP_M = 3.0
OTHER_LEVEL_PATH_WINDOW_S = 8.0


def read_replay(path):
    """-> (header, chunks) of a .replay.zlib, the layout opengigaflow.viz.read_replay_zlib reads."""
    raw = zlib.decompress(path.read_bytes())
    header_len = struct.unpack("<I", raw[:4])[0]
    header = json.loads(raw[4 : 4 + header_len])
    data_start = 4 + header_len + ((-(4 + header_len)) % 4)
    chunks = {}
    for name, meta in header["chunks"].items():
        dtype = np.dtype(meta["dtype"])
        chunks[name] = np.frombuffer(
            raw, dtype=dtype, count=meta["nbytes"] // dtype.itemsize, offset=data_start + meta["offset"]
        ).reshape(meta["shape"])
    return header, chunks


def wrap_angle(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def track_segments(agent_f32, agent_i32, agent_idx):
    """[first, last] frame ranges where the agent is valid and neither teleports nor changes its box (respawn)."""
    valid = (agent_i32[:, agent_idx, I_VALID] == 1) & (agent_i32[:, agent_idx, I_REMOVED] == 0)
    moves = np.hypot(np.diff(agent_f32[:, agent_idx, F_X]), np.diff(agent_f32[:, agent_idx, F_Y]))
    box_changes = np.any(np.diff(agent_f32[:, agent_idx, F_LENGTH : F_WIDTH + 1], axis=0) != 0.0, axis=1)
    breaks = np.concatenate([[True], (moves > TELEPORT_DISTANCE_M) | box_changes | ~valid[:-1]]) | ~valid
    segments = []
    frame_count = len(valid)
    for frame in range(frame_count):
        if not valid[frame]:
            continue
        if breaks[frame]:
            segments.append([frame, frame])
        else:
            segments[-1][1] = frame
    return segments


def segment_index_at(segments, frame):
    for segment_idx, (first, last) in enumerate(segments):
        if first <= frame <= last:
            return segment_idx
    raise AssertionError(f"frame {frame} is outside every segment")


def interpolated_state(agent_f32, agent_idx, frame, ratio):
    """(x, y, z, heading, speed, steering) between frame and frame + 1 (ratio 0 is frame itself)."""
    row = agent_f32[frame, agent_idx]
    if ratio == 0.0:
        return row[F_X], row[F_Y], row[F_Z], row[F_HEADING], row[F_SPEED], row[F_STEERING]
    following = agent_f32[frame + 1, agent_idx]
    return (
        row[F_X] + ratio * (following[F_X] - row[F_X]),
        row[F_Y] + ratio * (following[F_Y] - row[F_Y]),
        row[F_Z] + ratio * (following[F_Z] - row[F_Z]),
        row[F_HEADING] + ratio * wrap_angle(following[F_HEADING] - row[F_HEADING]),
        row[F_SPEED] + ratio * (following[F_SPEED] - row[F_SPEED]),
        row[F_STEERING] + ratio * (following[F_STEERING] - row[F_STEERING]),
    )


def set_stamp(stamp, time_ns):
    stamp.sec = time_ns // NANOSECONDS_PER_SECOND
    stamp.nanosec = time_ns % NANOSECONDS_PER_SECOND


def set_pose(pose, x, y, z, yaw):
    pose.position.x = float(x)
    pose.position.y = float(y)
    pose.position.z = float(z)
    pose.orientation.z = math.sin(0.5 * yaw)
    pose.orientation.w = math.cos(0.5 * yaw)


class EgoBagWriter:
    """Messages of one ego track, from replay frames in the simulator frame to the map frame."""

    def __init__(self, args, header, chunks, report, ego_idx, first_frame, last_frame, route_lanes):
        self.args = args
        self.route_lanes = route_lanes
        self.chunks = chunks
        self.ego_idx = ego_idx
        self.first_frame = first_frame
        self.last_frame = last_frame
        self.origin = np.asarray(report["origin_local_xyz"], dtype=np.float64)
        ego_length_m = ego_box_mm(chunks["agent_f32"], ego_idx, first_frame, last_frame)[0] / MILLIMETERS_PER_METER
        self.base_link_behind_center_m = BASE_LINK_BEHIND_CENTER_LENGTH_RATIO * ego_length_m
        self.sim_dt_ns = round(args.sim_dt_s * NANOSECONDS_PER_SECOND)
        self.ego_path_xyz = chunks["agent_f32"][first_frame : last_frame + 1, ego_idx, F_X : F_Z + 1].astype(np.float64)
        self.other_level_window_frames = round(OTHER_LEVEL_PATH_WINDOW_S / args.sim_dt_s)
        detail = report["traffic_detail"]
        assert len(detail) == header["traffic_static_count"], "replay traffic elements differ from the map report"
        self.light_regulatory_ids = [
            (element_idx, entry["regulatory_id"])
            for element_idx, entry in enumerate(detail)
            if entry["type"] == TRAFFIC_CONTROL_TYPE_TRAFFIC_LIGHT
        ]
        self.lane_lanelet_ids = [relation_id for relation_id, _ in report["lane_lanelet_keys"]]
        self.segments = {
            agent_idx: track_segments(chunks["agent_f32"], chunks["agent_i32"], agent_idx)
            for agent_idx in range(chunks["agent_f32"].shape[1])
        }

    def frame_time_ns(self, frame):
        return BAG_START_TIME_NS + (frame - self.first_frame) * self.sim_dt_ns

    def to_map(self, x, y, z):
        return x + self.origin[0], y + self.origin[1], z + self.origin[2]

    def ego_base_link(self, x, y, z, heading):
        behind_m = self.base_link_behind_center_m
        return self.to_map(x - behind_m * math.cos(heading), y - behind_m * math.sin(heading), z)

    def on_other_level_of_ego_path(self, frame, x, y, z):
        path_idx = frame - self.first_frame
        nearby_path = self.ego_path_xyz[
            max(0, path_idx - self.other_level_window_frames) : path_idx + self.other_level_window_frames + 1
        ]
        close = np.hypot(nearby_path[:, 0] - x, nearby_path[:, 1] - y) < OTHER_LEVEL_PATH_DISTANCE_M
        height_gap_m = np.abs(nearby_path[close, 2] - z)
        return height_gap_m.size > 0 and bool(np.all(height_gap_m >= OTHER_LEVEL_HEIGHT_GAP_M))

    def kinematic_messages(self, frame, ratio, previous_heading, period_ns):
        x, y, z, heading, speed, steering = interpolated_state(self.chunks["agent_f32"], self.ego_idx, frame, ratio)
        time_ns = self.frame_time_ns(frame) + round(ratio * self.sim_dt_ns)
        odometry = Odometry()
        set_stamp(odometry.header.stamp, time_ns)
        odometry.header.frame_id = "map"
        odometry.child_frame_id = "base_link"
        set_pose(odometry.pose.pose, *self.ego_base_link(x, y, z, heading), heading)
        yaw_rate_rps = wrap_angle(heading - previous_heading) * NANOSECONDS_PER_SECOND / period_ns
        odometry.twist.twist.linear.x = float(speed)
        odometry.twist.twist.linear.y = -yaw_rate_rps * self.base_link_behind_center_m
        odometry.twist.twist.angular.z = yaw_rate_rps
        steering_report = SteeringReport()
        set_stamp(steering_report.stamp, time_ns)
        steering_report.steering_tire_angle = float(steering)
        return time_ns, heading, odometry, steering_report

    def objects_message(self, frame, ratio, time_ns):
        agent_f32 = self.chunks["agent_f32"]
        agent_i32 = self.chunks["agent_i32"]
        ego_x, ego_y = interpolated_state(agent_f32, self.ego_idx, frame, ratio)[:2]
        message = TrackedObjects()
        set_stamp(message.header.stamp, time_ns)
        message.header.frame_id = "map"
        for agent_idx, segments in self.segments.items():
            if agent_idx == self.ego_idx or agent_i32[frame, agent_idx, I_VALID] != 1:
                continue
            if agent_i32[frame, agent_idx, I_REMOVED] != 0:
                continue
            segment_idx = segment_index_at(segments, frame)
            # interpolate only inside one track: a respawn starts a new object
            object_ratio = ratio if frame + 1 <= segments[segment_idx][1] else 0.0
            x, y, z, heading, speed, _ = interpolated_state(agent_f32, agent_idx, frame, object_ratio)
            if math.hypot(x - ego_x, y - ego_y) > self.args.perception_range_m:
                continue
            if self.on_other_level_of_ego_path(frame, x, y, z):
                continue
            agent_type = int(agent_i32[frame, agent_idx, I_TYPE])
            tracked = TrackedObject()
            object_number = agent_idx * OBJECT_ID_STRIDE + segment_idx + 1
            tracked.object_id.uuid = list(uuid.UUID(int=object_number).bytes)
            tracked.existence_probability = 1.0
            classification = ObjectClassification()
            classification.label = AUTOWARE_LABEL[agent_type]
            classification.probability = 1.0
            tracked.classification = [classification]
            set_pose(tracked.kinematics.pose_with_covariance.pose, *self.to_map(x, y, z), heading)
            tracked.kinematics.orientation_availability = tracked.kinematics.AVAILABLE
            tracked.kinematics.twist_with_covariance.twist.linear.x = float(speed)
            tracked.shape.type = Shape.BOUNDING_BOX
            tracked.shape.dimensions.x = float(agent_f32[frame, agent_idx, F_LENGTH])
            tracked.shape.dimensions.y = float(agent_f32[frame, agent_idx, F_WIDTH])
            tracked.shape.dimensions.z = OBJECT_HEIGHT_M[agent_type]
            message.objects.append(tracked)
        return message

    def signals_message(self, frame, time_ns):
        message = TrafficLightGroupArray()
        set_stamp(message.stamp, time_ns)
        published = set()
        for element_idx, regulatory_id in self.light_regulatory_ids:
            state = int(self.chunks["traffic_i16"][frame, element_idx, T_STATE])
            if state not in AUTOWARE_LIGHT_COLOR or regulatory_id in published:
                continue
            published.add(regulatory_id)
            element = TrafficLightElement()
            element.color = AUTOWARE_LIGHT_COLOR[state]
            element.shape = TrafficLightElement.CIRCLE
            element.status = TrafficLightElement.SOLID_ON
            element.confidence = 1.0
            group = TrafficLightGroup()
            group.traffic_light_group_id = int(regulatory_id)
            group.elements = [element]
            message.traffic_light_groups.append(group)
        return message

    def route_message(self):
        lanelet_ids = [self.lane_lanelet_ids[lane_idx] for lane_idx in self.route_lanes]
        assert len(set(lanelet_ids)) == len(lanelet_ids), f"ego {self.ego_idx} route repeats a lanelet"
        message = LaneletRoute()
        set_stamp(message.header.stamp, self.frame_time_ns(self.first_frame))
        message.header.frame_id = "map"
        agent_f32 = self.chunks["agent_f32"]
        row = agent_f32[self.first_frame, self.ego_idx]
        set_pose(message.start_pose, *self.ego_base_link(row[F_X], row[F_Y], row[F_Z], row[F_HEADING]), row[F_HEADING])
        lane_offsets = np.concatenate([[0], np.cumsum(self.chunks["road_lengths"])])
        end_points = self.chunks["road_points"][
            lane_offsets[self.route_lanes[-1]] : lane_offsets[self.route_lanes[-1] + 1]
        ]
        set_pose(message.goal_pose, *self.to_map(*end_points[-1]), segment_heading_rad(end_points[-2], end_points[-1]))
        for lanelet_id in lanelet_ids:
            primitive = LaneletPrimitive()
            primitive.id = int(lanelet_id)
            primitive.primitive_type = "lane"
            segment = LaneletSegment()
            segment.preferred_primitive = primitive
            segment.primitives = [primitive]
            message.segments.append(segment)
        return message

    def write(self, bag_dir):
        writer = rosbag2_py.SequentialWriter()
        writer.open(
            rosbag2_py.StorageOptions(uri=str(bag_dir), storage_id="sqlite3"),
            rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
        )
        ros_distro = os.environ["ROS_DISTRO"]
        for topic_id, (topic, message_type) in enumerate(TOPIC_TYPES.items()):
            if ros_distro == "humble":
                metadata = rosbag2_py.TopicMetadata(name=topic, type=message_type, serialization_format="cdr")
            elif ros_distro == "jazzy":
                metadata = rosbag2_py.TopicMetadata(
                    id=topic_id, name=topic, type=message_type, serialization_format="cdr"
                )
            else:
                raise AssertionError(f"unsupported ROS_DISTRO {ros_distro}")
            writer.create_topic(metadata)
        writer.write(TOPIC_ROUTE, serialize_message(self.route_message()), self.frame_time_ns(self.first_frame))
        samples_per_step = round(self.sim_dt_ns / SAMPLE_PERIOD_10HZ_NS)
        assert samples_per_step * SAMPLE_PERIOD_10HZ_NS == self.sim_dt_ns, "sim_dt_s must be a multiple of 0.1 s"
        kinematic_period_ns = SAMPLE_PERIOD_10HZ_NS // KINEMATIC_SUBSTEPS_PER_10HZ
        previous_heading = float(self.chunks["agent_f32"][self.first_frame, self.ego_idx, F_HEADING])
        for frame in range(self.first_frame, self.last_frame + 1):
            sample_count = 1 if frame == self.last_frame else samples_per_step
            for sample in range(sample_count):
                for substep in range(KINEMATIC_SUBSTEPS_PER_10HZ):
                    ratio = (sample * KINEMATIC_SUBSTEPS_PER_10HZ + substep) / (
                        samples_per_step * KINEMATIC_SUBSTEPS_PER_10HZ
                    )
                    if frame == self.last_frame and ratio > 0.0:
                        break
                    time_ns, previous_heading, odometry, steering = self.kinematic_messages(
                        frame, ratio, previous_heading, kinematic_period_ns
                    )
                    writer.write(TOPIC_KINEMATIC_STATE, serialize_message(odometry), time_ns)
                    writer.write(TOPIC_STEERING, serialize_message(steering), time_ns)
                ratio = sample / samples_per_step
                time_ns = self.frame_time_ns(frame) + sample * SAMPLE_PERIOD_10HZ_NS
                writer.write(TOPIC_OBJECTS, serialize_message(self.objects_message(frame, ratio, time_ns)), time_ns)
                signal_frame = frame if ratio < 0.5 else frame + 1
                writer.write(
                    TOPIC_TRAFFIC_SIGNALS, serialize_message(self.signals_message(signal_frame, time_ns)), time_ns
                )
                turn = TurnIndicatorsReport()
                set_stamp(turn.stamp, time_ns)
                turn.report = TURN_INDICATORS_DISABLE
                writer.write(TOPIC_TURN_INDICATORS, serialize_message(turn), time_ns)
        del writer


def check_map_alignment(chunks, map_bin):
    """The replay's lanes must sit where the converted map put them: the export adds only the map origin."""
    lane = read_bin(map_bin)["roads"][0]
    replay_point = chunks["road_points"][0]
    assert abs(replay_point[0] - lane["x"][0]) < MAP_COORDINATE_TOLERANCE_M, f"replay is not in the frame of {map_bin}"
    assert abs(replay_point[1] - lane["y"][0]) < MAP_COORDINATE_TOLERANCE_M, f"replay is not in the frame of {map_bin}"


def lane_heading_rad(chunks, lane_offsets, lane_idx, x, y):
    """Direction of the lane polyline segment closest to (x, y)."""
    points = chunks["road_points"][lane_offsets[lane_idx] : lane_offsets[lane_idx + 1], :2]
    closest = min(int(np.argmin(np.hypot(points[:, 0] - x, points[:, 1] - y))), len(points) - 2)
    direction = points[closest + 1] - points[closest]
    return math.atan2(direction[1], direction[0])


def extend_route(route, lane_idx, lane_exits):
    """The route with the lane appended after its last lane it succeeds, cutting off any detour after that lane, or None if no route lane leads to it or the lane would close a loop."""
    if lane_idx == route[-1]:
        return route
    for route_position in range(len(route) - 1, -1, -1):
        if lane_idx not in lane_exits[route[route_position]]:
            continue
        if lane_idx in route[: route_position + 1]:
            return None
        return route[: route_position + 1] + [lane_idx]
    if lane_idx in route:
        return route[: route.index(lane_idx) + 1]
    return None


def segment_heading_rad(start, end):
    return math.atan2(end[1] - start[1], end[0] - start[0])


def extend_route_ahead(chunks, lane_exits, lane_lanelet_ids, agent_idx, last_frame, route):
    """The route continued past the run along the lanes the agent drives next, then along the straightest exits, until it reaches ROUTE_AHEAD_MIN_M beyond the run's last lane or no new lanelet follows."""
    lane_offsets = np.concatenate([[0], np.cumsum(chunks["road_lengths"])])
    route = list(route)
    used_lanelets = {lane_lanelet_ids[lane_idx] for lane_idx in route}
    lanes = chunks["agent_i32"][:, agent_idx, I_LANE]
    for frame in range(last_frame + 1, len(lanes)):
        lane_idx = int(lanes[frame])
        if lane_idx == route[-1]:
            continue
        if lane_idx not in lane_exits[route[-1]] or lane_lanelet_ids[lane_idx] in used_lanelets:
            break
        route.append(lane_idx)
        used_lanelets.add(lane_lanelet_ids[lane_idx])
    ahead_m = 0.0
    for _ in range(len(lane_exits)):
        exits = sorted(
            lane_idx for lane_idx in lane_exits[route[-1]] if lane_lanelet_ids[lane_idx] not in used_lanelets
        )
        if ahead_m >= ROUTE_AHEAD_MIN_M or not exits:
            break
        points = chunks["road_points"][:, :2]
        end_heading = segment_heading_rad(
            points[lane_offsets[route[-1] + 1] - 2], points[lane_offsets[route[-1] + 1] - 1]
        )
        turns = [
            abs(
                wrap_angle(
                    segment_heading_rad(points[lane_offsets[lane_idx]], points[lane_offsets[lane_idx] + 1])
                    - end_heading
                )
            )
            for lane_idx in exits
        ]
        route.append(exits[int(np.argmin(turns))])
        used_lanelets.add(lane_lanelet_ids[route[-1]])
        appended = points[lane_offsets[route[-1]] : lane_offsets[route[-1] + 1]]
        ahead_m += float(np.sum(np.hypot(*np.diff(appended, axis=0).T)))
    return route


def routable_runs(chunks, lane_exits, agent_idx, first, last):
    """(first, last, route lanes) of sub-ranges where the agent commits no infraction, drives along its lanes and each lane it settles on succeeds the route so far, so that its recorded future is a valid label and an Autoware route describes the run; a stay on an unconnected lane shorter than the flicker window is ignored."""
    agent_f32 = chunks["agent_f32"]
    lanes = chunks["agent_i32"][:, agent_idx, I_LANE]
    infraction = np.any(chunks["metrics_f32"][:, agent_idx, :INFRACTION_METRIC_COUNT] > 0, axis=1)
    lane_offsets = np.concatenate([[0], np.cumsum(chunks["road_lengths"])])
    runs = []
    active = None
    unconnected_since = None
    for frame in range(first, last + 1):
        lane_idx = int(lanes[frame])
        x, y, heading = agent_f32[frame, agent_idx, [F_X, F_Y, F_HEADING]]
        routable = (
            not infraction[frame]
            and lane_idx != NO_LANE
            and (
                abs(wrap_angle(heading - lane_heading_rad(chunks, lane_offsets, lane_idx, x, y)))
                <= WRONG_WAY_HEADING_RAD
            )
        )
        if not routable:
            active = None
            continue
        extended = None if active is None else extend_route(active[2], lane_idx, lane_exits)
        if extended is not None:
            active[1], active[2] = frame, extended
            unconnected_since = None
            continue
        if active is not None:
            unconnected_since = frame if unconnected_since is None else unconnected_since
            if frame - unconnected_since < LANELET_FLICKER_MAX_FRAMES:
                continue
        active = [frame, frame, [lane_idx]]
        runs.append(active)
        unconnected_since = None
    return [(run_first, run_last, route) for run_first, run_last, route in runs]


def choose_egos(chunks, segments_by_agent, lane_exits, args, rng):
    """(agent, first frame, last frame, route lanes) of up to ego_count policy-driven vehicle tracks of at least the min duration that an Autoware route can describe."""
    agent_i32 = chunks["agent_i32"]
    min_frames = math.ceil(args.min_ego_duration_s / args.sim_dt_s)
    candidates = []
    for agent_idx, segments in segments_by_agent.items():
        if agent_i32[0, agent_idx, I_TYPE] != VEHICLE or agent_i32[0, agent_idx, I_ACTIVE] != 1:
            continue
        for segment_first, segment_last in segments:
            for first, last, route_lanes in routable_runs(chunks, lane_exits, agent_idx, segment_first, segment_last):
                if (
                    last - first >= min_frames
                    and chunks["agent_f32"][first, agent_idx, F_LENGTH] >= args.min_ego_length_m
                ):
                    candidates.append((agent_idx, first, last, route_lanes))
    chosen = rng.permutation(len(candidates))[: args.ego_count]
    return [candidates[candidate_idx] for candidate_idx in sorted(chosen)]


def ego_box_mm(agent_f32, ego_idx, first_frame, last_frame):
    """(length, width) of the ego's box in millimeters; the simulator keeps it fixed along a track."""
    boxes = agent_f32[first_frame : last_frame + 1, ego_idx, F_LENGTH : F_WIDTH + 1]
    assert np.all(boxes == boxes[0]), f"agent {ego_idx} changes its box during frames {first_frame}-{last_frame}"
    return round(float(boxes[0, 0]) * MILLIMETERS_PER_METER), round(float(boxes[0, 1]) * MILLIMETERS_PER_METER)


def vehicle_entry(length_mm, width_mm):
    """Vehicles json entry of a simulated box with equal overhangs."""
    length_m = length_mm / MILLIMETERS_PER_METER
    return {
        "ego_wheel_base": SIM_WHEELBASE_LENGTH_RATIO * length_m,
        "ego_front_overhang": OVERHANG_LENGTH_RATIO * length_m,
        "ego_length": length_m,
        "ego_width": width_mm / MILLIMETERS_PER_METER,
    }


def merge_vehicles_json(path, vehicles):
    """Add entries to the vehicles json shared by the exports writing into one output root."""
    with open(path.with_suffix(".lock"), "w") as lock_file:
        fcntl.flock(lock_file, fcntl.LOCK_EX)
        merged = json.loads(path.read_text()) if path.exists() else {}
        for project_id, entry in vehicles.items():
            assert merged.setdefault(project_id, entry) == entry, f"{project_id} has two sizes"
        path.write_text(json.dumps(dict(sorted(merged.items())), indent=2))


def main():
    args = parse_args()
    assert args.ego_count > 0 and args.sim_dt_s > 0.0 and args.min_ego_duration_s > 0.0 and args.min_ego_length_m >= 0.0
    assert args.perception_range_m > 0.0
    assert (args.map_dir / "lanelet2_map.osm").is_file(), f"no lanelet2_map.osm in {args.map_dir}"
    report = json.loads(args.map_report.read_text())
    header, chunks = read_replay(args.replay)
    check_map_alignment(chunks, args.map_bin)

    area_dir = args.output_root / args.area_map_id
    map_link = area_dir / "map" / args.area_map_version_id
    map_link.parent.mkdir(parents=True, exist_ok=True)
    if not map_link.exists():
        map_link.symlink_to(args.map_dir.resolve(), target_is_directory=True)
    assert map_link.resolve() == args.map_dir.resolve(), f"{map_link} links to another map"

    replay_stem = args.replay.name.removesuffix(".replay.zlib")
    rng = np.random.default_rng(args.seed)
    agent_count = chunks["agent_f32"].shape[1]
    segments_by_agent = {
        agent_idx: track_segments(chunks["agent_f32"], chunks["agent_i32"], agent_idx)
        for agent_idx in range(agent_count)
    }
    roads = read_bin(args.map_bin)["roads"]
    assert all(road["id"] == road_idx for road_idx, road in enumerate(roads)), "map roads are not indexed by id"
    lane_exits = [set(road["exit_lanes"]) if "exit_lanes" in road else set() for road in roads]
    lane_lanelet_ids = [relation_id for relation_id, _ in report["lane_lanelet_keys"]]
    egos = [
        (
            ego_idx,
            first_frame,
            last_frame,
            extend_route_ahead(chunks, lane_exits, lane_lanelet_ids, ego_idx, last_frame, route_lanes),
        )
        for ego_idx, first_frame, last_frame, route_lanes in choose_egos(
            chunks, segments_by_agent, lane_exits, args, rng
        )
    ]
    vehicles = {}
    for ego_idx, first_frame, last_frame, route_lanes in egos:
        length_mm, width_mm = ego_box_mm(chunks["agent_f32"], ego_idx, first_frame, last_frame)
        project_id = f"{args.project_prefix}_L{length_mm}_W{width_mm}"
        vehicles[project_id] = vehicle_entry(length_mm, width_mm)
        bag_dir = area_dir / args.split / replay_stem / f"agent_{ego_idx:04d}_frame_{first_frame:05d}"
        assert not bag_dir.exists(), f"{bag_dir} exists"
        bag_dir.parent.mkdir(parents=True, exist_ok=True)
        EgoBagWriter(args, header, chunks, report, ego_idx, first_frame, last_frame, route_lanes).write(bag_dir)
        log_file_info = {
            "project_id": project_id,
            "area_map_id": args.area_map_id,
            "area_map_version_id": args.area_map_version_id,
            "source_replay": str(args.replay.resolve()),
            "ego_agent_idx": ego_idx,
            "first_frame": first_frame,
            "last_frame": last_frame,
            "sim_dt_s": args.sim_dt_s,
        }
        (bag_dir / "log_file_info.json").write_text(json.dumps(log_file_info, indent=2))
    merge_vehicles_json(args.output_root / "vehicles.json", vehicles)
    print(f"{args.replay.name}: {len(egos)} bags")


if __name__ == "__main__":
    main()
