#include "autopilot_node.h"
#include "generated_surveyed_tags.h"
#include <iostream>
#include <chrono>
#include <cmath>
#include <arpa/inet.h>
#include <unistd.h>
#include <cstring>
#include <iterator>
#include <set>

namespace {

std::vector<PathPlanner::Obstacle> collectNonTargetObstacles(GoalEstimator& estimator, uint8_t target_shape) {
    std::vector<TrackedGoal> known_goals = estimator.getAllKnownGoals();
    std::vector<PathPlanner::Obstacle> obstacles;
    obstacles.reserve(known_goals.size());
    for (const auto& g : known_goals) {
        if (g.shape_type == target_shape) continue;
        obstacles.push_back({g.pose.x, g.pose.y, g.pose.z, g.shape_type});
    }
    return obstacles;
}

// Keep APF obstacle repulsion from pushing an entrance standoff target into or past the gate plane.
void clampTargetToApproachStandoff(Pose& target,
                                   const Pose& gate_pose,
                                   double approach_dx,
                                   double approach_dy,
                                   double standoff_dist) {
    double dot_target = (target.x - gate_pose.x) * approach_dx +
                        (target.y - gate_pose.y) * approach_dy;
    if (dot_target > -standoff_dist) {
        double shift = dot_target + standoff_dist;
        target.x -= shift * approach_dx;
        target.y -= shift * approach_dy;
    }
}

void commandInPlaceSearchSweep(AutopilotNode& node,
                               const Pose& current_pose,
                               uint8_t target_shape,
                               double dt,
                               double yaw_rate_cmd,
                               FlightCommand& cmd) {
    double apf_vx = 0.0, apf_vy = 0.0, apf_off_x = 0.0, apf_off_y = 0.0;
    node.computeNonTargetRepulsion(current_pose, target_shape, 0.0, 0.0,
                                   apf_vx, apf_vy, apf_off_x, apf_off_y);

    cmd.target_x = current_pose.x + apf_off_x;
    cmd.target_y = current_pose.y + apf_off_y;
    cmd.target_z = current_pose.z;
    cmd.target_yaw = current_pose.yaw + yaw_rate_cmd * dt;
}

} // namespace

AutopilotNode::AutopilotNode()
    : fcu(14550, "127.0.0.1", 14551),
      planner([](){
          PlannerConfig cfg = {};
          cfg.max_velocity = 2.0;
          cfg.max_vertical_velocity = 1.0;
          cfg.max_acceleration = 100.0;
          cfg.position_p_gain = 1.0;
          cfg.max_yaw_rate = 1.0;
          cfg.yaw_p_gain = 1.0;
          cfg.arrival_tolerance = 0.2;
          return cfg;
      }()),
      estimator(0.5, 2.0),
      logger("127.0.0.1", 14557),
      state_machine(),
      sequencer(),
      perception(),
      safety(2.5),
      telemetry_bridge(),
      active_sequence_len(sequencer.active_sequence_len),
      goal_sequence(sequencer.goal_sequence),
      current_seq_index(sequencer.current_seq_index),
      configured_end_action(sequencer.configured_end_action),
      hover_timeout_s(sequencer.hover_timeout_s),
      use_tube_constraint(sequencer.use_tube_constraint),
      tube_rail_y(sequencer.tube_rail_y),
      tube_rail_z(sequencer.tube_rail_z),
      new_goal(sequencer.new_goal),
      goal_phase(sequencer.goal_phase),
      align_ticks(sequencer.align_ticks),
      standoff_ticks(sequencer.standoff_ticks),
      seek_ticks(sequencer.seek_ticks),
      traverse_ticks(sequencer.traverse_ticks),
      approach_dx(sequencer.approach_dx),
      approach_dy(sequencer.approach_dy),
      approach_dz(sequencer.approach_dz),
      approach_sign_(sequencer.approach_sign_),
      last_approach_dx_(sequencer.last_approach_dx_),
      last_approach_dy_(sequencer.last_approach_dy_),
      active_target_pose(sequencer.active_target_pose),
      has_active_target(sequencer.has_active_target),
      active_orthogonal_path_(sequencer.active_orthogonal_path_),
      has_orthogonal_path_(sequencer.has_orthogonal_path_),
      last_completed_goal_pose_(sequencer.last_completed_goal_pose_),
      hover_pose_(sequencer.hover_pose_),
      has_hover_pose_(sequencer.has_hover_pose_),
      tags_received_count(perception.tags_received_count),
      tags_forwarded_count(perception.tags_forwarded_count),
      surveyed_tags_verified_count_(perception.surveyed_tags_verified_count_),
      last_tag_measurement(perception.last_tag_measurement),
      last_vision_time(safety.last_vision_time)
{
    loadCompiledSurveyedTags(*this);

    telemetry_bridge.openSockets(14552, 14553, "127.0.0.1", 14554);
    ui_sock = telemetry_bridge.getUiSocket();
    vision_sock = telemetry_bridge.getVisionSocket();
    telem_sock = telemetry_bridge.getTelemSocket();
    telem_dest = telemetry_bridge.getTelemDest();

    safety.recordVisionPacket();
}

AutopilotNode::~AutopilotNode() {
    stop();
}

void AutopilotNode::start() {
    running = true;
    safety.enableFcuWatchdog(true, 1.0);
    fcu.start();
    ui_thread = std::thread(&AutopilotNode::ui_loop, this);
    vision_thread = std::thread(&AutopilotNode::vision_loop, this);
    loop_thread = std::thread(&AutopilotNode::run, this);
}

void AutopilotNode::stop() {
    running = false;
    if (loop_thread.joinable()) loop_thread.join();
    if (ui_thread.joinable()) ui_thread.join();
    if (vision_thread.joinable()) vision_thread.join();
    fcu.stop();
    telemetry_bridge.closeSockets();
    ui_sock = -1;
    vision_sock = -1;
    telem_sock = -1;
}

void AutopilotNode::handleUICommand(const UICommandPacket& pkt, const struct sockaddr_in& from, socklen_t from_len) {
    std::lock_guard<std::mutex> lock(cmd_mutex);
    uint8_t ack_result = 0;
    switch (pkt.command) {
        case UI_CMD_ARM:
            state_machine.handleArmCommand();
            is_armed = state_machine.isArmed() ? 1 : 0;
            estop_active = state_machine.isEstopActive() ? 1 : 0;
            state = state_machine.getState();
            break;
        case UI_CMD_DISARM: {
            bool in_air = (getCurrentPose().z > 0.4);
            if (in_air) {
                // Reject in-flight disarm unless land or estop
                break;
            }
            state_machine.handleDisarmCommand();
            is_armed = state_machine.isArmed() ? 1 : 0;
            estop_active = state_machine.isEstopActive() ? 1 : 0;
            state = state_machine.getState();
            if (!state_machine.isArmed()) {
                sequencer.reset();
                terminal_hover_started_.reset();
                estimator.reset();
                negative_tracker.reset();
                planner.reset();
            }
            break;
        }
        case UI_CMD_START_MISSION: {
            Pose cur_p = getCurrentPose();
            bool in_air = (cur_p.z > 0.4);
            state_machine.handleStartMissionCommand(in_air);
            state = state_machine.getState();
            if (state == FlightState::FLIGHT_STATE_ESTOP_TRIPPED) {
                ack_result = 1;
                break;
            }
            is_armed = 1;
            estop_active = 0;
            sequencer.startMission(pkt, cur_p);
            terminal_hover_started_.reset();
            negative_tracker.reset();
            planner.reset();
            break;
        }
        case UI_CMD_SET_SEQUENCE: {
            Pose cur_p = getCurrentPose();
            sequencer.updateSequence(pkt, cur_p);
            terminal_hover_started_.reset();
            negative_tracker.reset();
            if (is_armed && (state == FlightState::FLIGHT_STATE_HOVER_WAIT ||
                             state == FlightState::FLIGHT_STATE_PATH_FOLLOWING ||
                             state == FlightState::FLIGHT_STATE_GOAL_SEEK)) {
                state = (cur_p.z > 0.4) ? FlightState::FLIGHT_STATE_PATH_FOLLOWING : FlightState::FLIGHT_STATE_TAKEOFF;
                state_machine.setState(state);
            }
            planner.reset();
            break;
        }
        case UI_CMD_SET_CONSTRAINTS:
            sequencer.setConstraints(pkt.use_tube_constraint, pkt.tube_rail_y, pkt.tube_rail_z);
            break;
        case UI_CMD_PAUSE_MISSION: {
            const auto previous_state = state.load();
            state_machine.handlePauseMissionCommand();
            state = state_machine.getState();
            if (previous_state != FlightState::FLIGHT_STATE_HOVER_WAIT &&
                state == FlightState::FLIGHT_STATE_HOVER_WAIT) {
                has_hover_pose_ = false;
                terminal_hover_started_.reset();
            }
            break;
        }
        case UI_CMD_RESUME_MISSION:
            state_machine.handleResumeMissionCommand();
            state = state_machine.getState();
            if (state == FlightState::FLIGHT_STATE_PATH_FOLLOWING) {
                terminal_hover_started_.reset();
            }
            break;
        case UI_CMD_LAND_NOW:
            state_machine.handleLandCommand();
            state = state_machine.getState();
            if (state != FlightState::FLIGHT_STATE_LANDING) ack_result = 1;
            break;
        case UI_CMD_ESTOP:
            state_machine.handleEstopCommand();
            estop_active = 1;
            state = state_machine.getState();
            break;
        default:
            break;
    }

    last_acked_cmd_id = pkt.command_id;

    UIStatusPacket status = {};
    status.msg_type = MSG_TYPE_UI_STATUS;
    status.sequence_id = status_seq_id++;
    auto now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    status.timestamp_ns = now_ns;
    status.flight_state = static_cast<uint8_t>(state_machine.getState());
    status.is_armed = is_armed;
    status.estop_active = estop_active;
    status.active_sequence_len = sequencer.active_sequence_len;
    status.current_seq_index = sequencer.current_seq_index;
    status.current_target_shape = sequencer.getCurrentTargetShape();
    status.configured_end_action = sequencer.configured_end_action;
    status.battery_voltage = 12.0f;
    status.battery_remaining = 90.0f;
    status.active_error_flags = 0;
    status.last_acked_cmd_id = pkt.command_id;
    status.cmd_ack_result = ack_result;

    telemetry_bridge.sendUIStatus(from, from_len, status);
}

void AutopilotNode::ui_loop() {
    char buffer[4096];
    while (running) {
        int sock = telemetry_bridge.getUiSocket();
        if (sock < 0) {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            continue;
        }
        struct sockaddr_in from; socklen_t from_len = sizeof(from);
        int n = recvfrom(sock, buffer, sizeof(buffer), 0, (struct sockaddr *)&from, &from_len);
        if (n == sizeof(UICommandPacket)) {
            UICommandPacket* pkt = reinterpret_cast<UICommandPacket*>(buffer);
            if (pkt->msg_type == MSG_TYPE_UI_CMD) {
                handleUICommand(*pkt, from, from_len);
            }
        } else if (n < 0 && (errno != EAGAIN && errno != EWOULDBLOCK)) {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
    }
}

void AutopilotNode::handleVisionPacket(const VisionPacket& pkt, double current_time) {
    if (pkt.num_goals_reported > std::size(pkt.goals) ||
        pkt.num_tags_detected > std::size(pkt.tags)) {
        return;
    }

    std::unique_lock<std::mutex> lock(cmd_mutex);
    Pose cur = getCurrentPose();
    if (cur.z == 0.0 && cur.x == 0.0 && cur.y == 0.0) {
        cur = fcu.getTelemetry().current_pose;
    }

    // Reject vision detections captured while yaw-slewing rapidly so async frame
    // transport latency does not project stale camera observations into skewed world coords.
    // During GOAL_SEEK without an active target, allow observations at sweep speeds so
    // initial/inter-gate scans lock onto off-axis or rear gates, then settle in PATH_FOLLOWING.
    const bool allow_seek_scan =
        (state_machine.getState() == FlightState::FLIGHT_STATE_GOAL_SEEK && !has_active_target);
    if (!isAttitudeSlewing() || allow_seek_scan) {
        VisionPacket transformed_pkt = PerceptionCoordinator::transformVisionGoals(pkt, cur);

        // Preserve reliable gate yaw across transit roll/pitch (which skews 2D contour
        // left/right asymmetry) and across head-on identity alignment views of yawed gates.
        bool level_attitude = (std::abs(cur.roll) < 0.02 && std::abs(cur.pitch) < 0.03);
        for (uint8_t i = 0; i < transformed_pkt.num_goals_reported && i < 3; ++i) {
            const GoalMeasurement& raw_gm = pkt.goals[i];
            GoalMeasurement& tr_gm = transformed_pkt.goals[i];
            if (raw_gm.is_detected && raw_gm.num_hypotheses > 0 && tr_gm.is_detected && tr_gm.num_hypotheses > 0) {
                const Quatf& q_raw = raw_gm.hypotheses[0].orientation_cam;
                bool is_cam_id = (std::abs(q_raw.w - 1.0f) < 1e-4f &&
                                  std::abs(q_raw.x) < 1e-4f &&
                                  std::abs(q_raw.y) < 1e-4f &&
                                  std::abs(q_raw.z) < 1e-4f);
                TrackedGoal existing;
                bool has_existing = estimator.getLastKnownEstimate(raw_gm.shape_type, existing);
                if (!level_attitude) {
                    double keep_yaw = has_existing ? existing.pose.yaw : 0.0;
                    tr_gm.hypotheses[0].orientation_cam = Quatf{
                        static_cast<float>(std::cos(keep_yaw * 0.5)),
                        0.0f, 0.0f,
                        static_cast<float>(std::sin(keep_yaw * 0.5))};
                } else if (is_cam_id && has_existing &&
                           std::abs(existing.pose.yaw) > 0.12 &&
                           std::abs(std::cos(cur.yaw - existing.pose.yaw)) > 0.85) {
                    tr_gm.hypotheses[0].orientation_cam = Quatf{
                        static_cast<float>(std::cos(existing.pose.yaw * 0.5)),
                        0.0f, 0.0f,
                        static_cast<float>(std::sin(existing.pose.yaw * 0.5))};
                }
            }
        }

        estimator.updateEstimates(transformed_pkt, current_time);

        uint8_t target_shape = sequencer.getCurrentTargetShape();
        for (uint8_t i = 0; i < transformed_pkt.num_goals_reported && i < 3; ++i) {
            if (transformed_pkt.goals[i].shape_type == target_shape && transformed_pkt.goals[i].is_detected) {
                post_slew_settled_updates_.fetch_add(1);
                break;
            }
        }

        // Negative measurement evaluation: check if an expected target goal is absent within unobstructed frustum.
        // Skip AprilTag-only telemetry packets (num_goals_reported == 0 && num_tags_detected > 0) and idle vision
        // heartbeats (VISION_ERR_CAMERA_TIMEOUT) so non-camera/stale packets do not erase valid gate hypotheses.
        if (target_shape != SHAPE_NONE &&
            (pkt.error_state & VISION_ERR_CAMERA_TIMEOUT) == 0 &&
            (pkt.num_goals_reported > 0 || pkt.num_tags_detected == 0) &&
            (sequencer.goal_phase == 0 || state == FlightState::FLIGHT_STATE_GOAL_SEEK)) {
            TrackedGoal stale_g;
            if (estimator.getLastKnownEstimate(target_shape, stale_g)) {
                bool is_detected = false;
                for (uint8_t i = 0; i < pkt.num_goals_reported; ++i) {
                    if (pkt.goals[i].shape_type == target_shape && pkt.goals[i].is_detected) {
                        is_detected = true;
                        break;
                    }
                }
                std::vector<PathPlanner::Obstacle> obstacles = collectNonTargetObstacles(estimator, target_shape);
                Vec3f expected{static_cast<float>(stale_g.pose.x),
                               static_cast<float>(stale_g.pose.y),
                               static_cast<float>(stale_g.pose.z)};
                // Use min_range = 0.85m so close-range horizontal FOV edge clipping (<0.85m)
                // does not falsely invalidate a gate directly in front of the drone.
                bool in_frustum = negative_tracker.isPositionInFrustum(cur, expected, obstacles, 0.85);
                bool invalidated = negative_tracker.recordObservation(
                    target_shape, is_detected, in_frustum, expected, current_time);
                if (invalidated) {
                    estimator.clearGoal(target_shape);
                    has_active_target = false;
                    has_orthogonal_path_ = false;
                    if (state == FlightState::FLIGHT_STATE_PATH_FOLLOWING) {
                        state_machine.setState(FlightState::FLIGHT_STATE_GOAL_SEEK);
                        state = state_machine.getState();
                        sequencer.seek_ticks = 0;
                    }
                }
            }
        }
    }

    lock.unlock();
    safety.recordVisionPacket();
    perception.processTagForwarding(pkt, current_time, fcu);
}

void AutopilotNode::vision_loop() {
    char buffer[2048];
    while (running) {
        int sock = telemetry_bridge.getVisionSocket();
        if (sock < 0) {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            continue;
        }
        struct sockaddr_in from; socklen_t from_len = sizeof(from);
        int n = recvfrom(sock, buffer, sizeof(buffer), 0, (struct sockaddr *)&from, &from_len);
        if (n == sizeof(VisionPacket)) {
            VisionPacket* pkt = reinterpret_cast<VisionPacket*>(buffer);
            if (pkt->msg_type == MSG_TYPE_VISION) {
                double current_time = std::chrono::duration<double>(
                    std::chrono::steady_clock::now().time_since_epoch()).count();
                handleVisionPacket(*pkt, current_time);
            }
        } else if (n < 0 && (errno != EAGAIN && errno != EWOULDBLOCK)) {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
    }
}

void AutopilotNode::computeNonTargetRepulsion(
    const Pose& current_pose,
    uint8_t target_shape,
    double des_vx,
    double des_vy,
    double& out_apf_vx,
    double& out_apf_vy,
    double& out_offset_x,
    double& out_offset_y)
{
    std::vector<PathPlanner::Obstacle> obstacles = collectNonTargetObstacles(estimator, target_shape);
    planner.computeObstacleRepulsion(current_pose, obstacles, des_vx, des_vy,
                                     out_apf_vx, out_apf_vy, out_offset_x, out_offset_y);
}

void AutopilotNode::updateApproachDirection(const Pose& target_pose) {
    uint8_t target_shape = sequencer.getCurrentTargetShape();
    std::vector<PathPlanner::Obstacle> obstacles = collectNonTargetObstacles(estimator, target_shape);

    Pose ref_pose = getCurrentPose();
    double preferred_sign = 0.0;
    if (sequencer.current_seq_index > 0) {
        auto dir = planner.planApproachDirection(
            target_pose,
            sequencer.last_completed_goal_pose_,
            sequencer.last_approach_dx_,
            sequencer.last_approach_dy_,
            true);
        preferred_sign = dir.sign;
    }
    active_orthogonal_path_ = planner.generateOrthogonalPath(target_pose, ref_pose, obstacles, 0.75, preferred_sign);
    has_orthogonal_path_ = true;

    approach_dx = active_orthogonal_path_.normal_x;
    approach_dy = active_orthogonal_path_.normal_y;
    approach_dz = active_orthogonal_path_.normal_z;
    approach_sign_ = active_orthogonal_path_.traversal_sign;
}

FlightCommand AutopilotNode::tick(const Pose& current_pose, double dt) {
    std::lock_guard<std::mutex> lock(cmd_mutex);
    return tickLocked(current_pose, dt);
}

FlightCommand AutopilotNode::tickLocked(const Pose& current_pose, double dt) {
    updateTelemetry(current_pose);
    FlightCommand cmd = {};

    // Safety watchdog evaluation
    if (safety.shouldTripEstop(state, fcu.getTimeSinceLastPosition())) {
        state_machine.handleEstopCommand();
        estop_active = 1;
        state = state_machine.getState();
    }

    // Resolve terminal transitions before choosing this tick's flight command.
    if ((state == FlightState::FLIGHT_STATE_PATH_FOLLOWING ||
         state == FlightState::FLIGHT_STATE_GOAL_SEEK) && sequencer.isSequenceComplete()) {
        if (sequencer.configured_end_action == MISSION_END_LAND) {
            state_machine.handleLandCommand();
        } else {
            state_machine.handlePauseMissionCommand();
            has_hover_pose_ = false;
            terminal_hover_started_ = std::chrono::steady_clock::now();
        }
        state = state_machine.getState();
    }
    if (state == FlightState::FLIGHT_STATE_HOVER_WAIT && terminal_hover_started_ &&
        hover_timeout_s > 0.0f &&
        std::chrono::steady_clock::now() - *terminal_hover_started_ >= std::chrono::duration<double>(hover_timeout_s)) {
        state_machine.handleLandCommand();
        state = state_machine.getState();
        terminal_hover_started_.reset();
    }

    switch(state) {
        case FlightState::FLIGHT_STATE_ESTOP_TRIPPED:
            return SafetySupervisor::createEstopCommand();

        case FlightState::FLIGHT_STATE_TAKEOFF: {
            cmd.enable = true;
            Pose takeoff_target = MissionStateMachine::computeTakeoffTarget(
                current_pose, sequencer.use_tube_constraint, sequencer.tube_rail_z);
            planner.plan(current_pose, takeoff_target, dt);
            cmd.target_x = takeoff_target.x;
            cmd.target_y = takeoff_target.y;
            cmd.target_z = takeoff_target.z;
            cmd.target_yaw = takeoff_target.yaw;
            if (planner.has_arrived(current_pose, takeoff_target)) {
                state_machine.setState(FlightState::FLIGHT_STATE_PATH_FOLLOWING);
                state = state_machine.getState();
                sequencer.new_goal = true;
                sequencer.last_completed_goal_pose_ = takeoff_target;
            }
            break;
        }

        case FlightState::FLIGHT_STATE_PATH_FOLLOWING:
        case FlightState::FLIGHT_STATE_GOAL_SEEK:
            {
                uint8_t target_shape = sequencer.getCurrentTargetShape();
                double current_time = std::chrono::duration<double>(
                    std::chrono::steady_clock::now().time_since_epoch()).count();
                std::vector<TrackedGoal> ests = estimator.getCurrentEstimates(current_time);

                bool found = false;
                Pose estimated_pose = {};
                for (const auto& tg : ests) {
                    if (tg.shape_type == target_shape) {
                        estimated_pose = tg.pose;
                        found = true;
                        break;
                    }
                }

                if (found) {
                    active_target_pose = estimated_pose;
                    has_active_target = true;
                } else if (has_active_target) {
                    estimated_pose = active_target_pose;
                    found = true;
                } else {
                    TrackedGoal stale_g;
                    if (estimator.getLastKnownEstimate(target_shape, stale_g)) {
                        active_target_pose = stale_g.pose;
                        has_active_target = true;
                        estimated_pose = active_target_pose;
                        found = true;
                    }
                }

                if (found) {
                    state_machine.setState(FlightState::FLIGHT_STATE_PATH_FOLLOWING);
                    state = state_machine.getState();
                    cmd.enable = true;
                    Pose raw_target = estimated_pose;
                    if (sequencer.use_tube_constraint) {
                        raw_target.y = sequencer.tube_rail_y;
                        if (sequencer.tube_rail_z != 0.0f) raw_target.z = std::abs(sequencer.tube_rail_z);
                        raw_target.pitch = 0.0;
                        raw_target.roll = 0.0;
                    }

                    if (sequencer.new_goal || !has_orthogonal_path_) {
                        sequencer.new_goal = false;
                        sequencer.goal_phase = 0;
                        sequencer.standoff_ticks = 0;
                        sequencer.align_ticks = 0;
                        align_resets_ = 0;
                        sequencer.seek_ticks = 0;
                        sequencer.traverse_ticks = 0;
                        updateApproachDirection(raw_target);
                    } else if (sequencer.goal_phase != 2) {
                        std::vector<PathPlanner::Obstacle> obstacles = collectNonTargetObstacles(estimator, target_shape);
                        Pose ref_pose = current_pose;
                        PathPlanner::OrthogonalPath new_path = planner.generateOrthogonalPath(
                            raw_target, ref_pose, obstacles, 0.75, active_orthogonal_path_.traversal_sign);
                        // Traversal corridor stability: ensure new_path maintains the established traversal direction
                        double dot_corridor = new_path.normal_x * approach_dx +
                                              new_path.normal_y * approach_dy +
                                              new_path.normal_z * approach_dz;
                        if (dot_corridor < 0.0) {
                            std::swap(new_path.entry_point, new_path.exit_point);
                            new_path.normal_x = -new_path.normal_x;
                            new_path.normal_y = -new_path.normal_y;
                            new_path.normal_z = -new_path.normal_z;
                            new_path.traversal_sign = -new_path.traversal_sign;
                        }
                        if (sequencer.goal_phase == 1 && align_resets_ < 2) {
                            double sx = new_path.entry_point.x - active_orthogonal_path_.entry_point.x;
                            double sy = new_path.entry_point.y - active_orthogonal_path_.entry_point.y;
                            double sz = new_path.entry_point.z - active_orthogonal_path_.entry_point.z;
                            if (std::sqrt(sx * sx + sy * sy + sz * sz) > 0.08) {
                                sequencer.align_ticks = 0;
                                align_resets_++;
                            }
                        }
                        active_orthogonal_path_ = new_path;
                        approach_dx = active_orthogonal_path_.normal_x;
                        approach_dy = active_orthogonal_path_.normal_y;
                        approach_dz = active_orthogonal_path_.normal_z;
                    }

                    if (sequencer.goal_phase == 0) {
                        sequencer.standoff_ticks++;
                        PathPlanner::StandoffPlan plan_res = planner.planStandoffTarget(
                            current_pose, raw_target, approach_dx, approach_dy);
                        std::vector<PathPlanner::Obstacle> obstacles = collectNonTargetObstacles(estimator, target_shape);
                        auto transit = planner.computeSafeTransitTarget(current_pose, plan_res.target_pose, obstacles);
                        Pose adjusted_target = transit.target_pose;

                        if (!transit.is_bypass_active) {
                            clampTargetToApproachStandoff(adjusted_target, raw_target,
                                                          approach_dx, approach_dy, active_orthogonal_path_.standoff_dist);
                        }

                        planner.plan(current_pose, adjusted_target, dt, transit.apf_vx, transit.apf_vy);
                        cmd.target_x = adjusted_target.x;
                        cmd.target_y = adjusted_target.y;
                        cmd.target_z = adjusted_target.z;
                        cmd.target_yaw = adjusted_target.yaw;

                        if (planner.isStandoffReached(current_pose, active_orthogonal_path_.entry_point, adjusted_target,
                                                      approach_dx, approach_dy, plan_res.dot_fwd, sequencer.standoff_ticks)) {
                            sequencer.goal_phase = 1;
                            sequencer.align_ticks = 0;
                        }
                    } else if (sequencer.goal_phase == 1) {
                        sequencer.align_ticks++;
                        Pose adjusted_target = active_orthogonal_path_.entry_point;

                        planner.plan(current_pose, adjusted_target, dt, 0.0, 0.0);
                        cmd.target_x = adjusted_target.x;
                        cmd.target_y = adjusted_target.y;
                        cmd.target_z = adjusted_target.z;
                        cmd.target_yaw = adjusted_target.yaw;

                        TrackedGoal tracked_info{};
                        bool is_locked = estimator.getLastKnownEstimate(target_shape, tracked_info) &&
                                         tracked_info.state == TRACK_STATE_LOCKED;
                        if ((is_locked || sequencer.align_ticks >= 20) &&
                            (!isWaitingPostSlewVisionLock() || sequencer.align_ticks >= 35) &&
                            planner.isBoresightAligned(current_pose, raw_target, adjusted_target,
                                                       approach_dx, approach_dy, sequencer.align_ticks, approach_dz)) {
                            sequencer.goal_phase = 2;
                            sequencer.align_ticks = 0;
                            sequencer.traverse_ticks = 0;
                        }
                    } else {
                        sequencer.traverse_ticks++;
                        // While still ahead of the gate plane, let LOCKED vision observations refine the lateral
                        // rail center so drift/early convergence offsets do not steer into the rim.
                        double dx_gate = current_pose.x - active_orthogonal_path_.gate_center.x;
                        double dy_gate = current_pose.y - active_orthogonal_path_.gate_center.y;
                        double dot_to_gate = dx_gate * active_orthogonal_path_.normal_x +
                                             dy_gate * active_orthogonal_path_.normal_y;
                        TrackedGoal tracked_info{};
                        if (!sequencer.use_tube_constraint && dot_to_gate < -0.25 &&
                            estimator.getLastKnownEstimate(target_shape, tracked_info) &&
                            tracked_info.state == TRACK_STATE_LOCKED) {
                            double shift_x = 0.25 * (raw_target.x - active_orthogonal_path_.gate_center.x);
                            double shift_y = 0.25 * (raw_target.y - active_orthogonal_path_.gate_center.y);
                            double shift_z = 0.25 * (raw_target.z - active_orthogonal_path_.gate_center.z);
                            double smag = std::hypot(shift_x, shift_y);
                            if (smag > 0.03 && smag > 1e-6) {
                                double sc = 0.03 / smag;
                                shift_x *= sc;
                                shift_y *= sc;
                            }
                            active_orthogonal_path_.gate_center.x += shift_x;
                            active_orthogonal_path_.gate_center.y += shift_y;
                            active_orthogonal_path_.gate_center.z += shift_z;
                            active_orthogonal_path_.entry_point.x += shift_x;
                            active_orthogonal_path_.entry_point.y += shift_y;
                            active_orthogonal_path_.entry_point.z += shift_z;
                            active_orthogonal_path_.exit_point.x += shift_x;
                            active_orthogonal_path_.exit_point.y += shift_y;
                            active_orthogonal_path_.exit_point.z += shift_z;
                        }
                        Pose step_target = planner.planOrthogonalTraversalTarget(current_pose, active_orthogonal_path_, 0.35);
                        cmd.target_x = step_target.x;
                        cmd.target_y = step_target.y;
                        cmd.target_z = step_target.z;
                        cmd.target_yaw = step_target.yaw;

                        planner.plan(current_pose, active_orthogonal_path_.exit_point, dt, 0.0, 0.0);

                        if (planner.isOrthogonalTraversalCompleted(current_pose, active_orthogonal_path_, sequencer.traverse_ticks)) {
                            sequencer.advanceSequence(raw_target);
                            negative_tracker.clearInvalidation(target_shape);
                        }
                    }

                    if (sequencer.use_tube_constraint) {
                        cmd.target_y = sequencer.tube_rail_y;
                        if (sequencer.tube_rail_z != 0.0f) cmd.target_z = std::abs(sequencer.tube_rail_z);
                    }
                } else {
                    state_machine.setState(FlightState::FLIGHT_STATE_GOAL_SEEK);
                    state = state_machine.getState();
                    cmd.enable = true;
                    sequencer.seek_ticks++;

                    TrackedGoal stale_goal;
                    bool has_stale = estimator.getLastKnownEstimate(target_shape, stale_goal);

                    if (has_stale) {
                        if (sequencer.new_goal) {
                            updateApproachDirection(stale_goal.pose);
                            sequencer.new_goal = false;
                        }
                        PathPlanner::StandoffPlan seek_plan = planner.planStandoffTarget(
                            current_pose, stale_goal.pose, approach_dx, approach_dy);
                        Pose standoff_target = seek_plan.target_pose;

                        double dist_to_standoff = std::hypot(current_pose.x - standoff_target.x,
                                                             current_pose.y - standoff_target.y);
                        double dist_to_goal = std::hypot(current_pose.x - stale_goal.pose.x,
                                                         current_pose.y - stale_goal.pose.y);

                        std::vector<PathPlanner::Obstacle> seek_obstacles = collectNonTargetObstacles(estimator, target_shape);
                        bool direct_entry_clear = !planner.checkSegmentExclusionIntersection(
                            current_pose, seek_plan.entrance_standoff, seek_obstacles, 0.50);
                        if (dist_to_standoff < 0.60 || (dist_to_goal < 1.2 && seek_plan.dot_fwd <= -0.20 && direct_entry_clear)) {
                            active_target_pose = stale_goal.pose;
                            has_active_target = true;
                            state_machine.setState(FlightState::FLIGHT_STATE_PATH_FOLLOWING);
                            state = state_machine.getState();
                            sequencer.goal_phase = 0;
                            sequencer.align_ticks = 0;
                            sequencer.standoff_ticks = 0;
                            sequencer.seek_ticks = 0;
                            sequencer.traverse_ticks = 0;
                            sequencer.new_goal = false;
                            if (!has_orthogonal_path_) {
                                updateApproachDirection(stale_goal.pose);
                            }
                            Pose standoff_target_entry = planner.planStandoffTarget(
                                current_pose, stale_goal.pose, approach_dx, approach_dy).entrance_standoff;
                            cmd = planner.plan(current_pose, standoff_target_entry, dt);
                            return cmd;
                        } else {
                            std::vector<PathPlanner::Obstacle> obstacles = collectNonTargetObstacles(estimator, target_shape);
                            auto transit = planner.computeSafeTransitTarget(current_pose, standoff_target, obstacles);
                            standoff_target = transit.target_pose;

                            if (!transit.is_bypass_active) {
                                clampTargetToApproachStandoff(standoff_target, stale_goal.pose,
                                                              approach_dx, approach_dy, 0.75);
                            }

                            cmd.target_x = standoff_target.x;
                            cmd.target_y = standoff_target.y;
                            cmd.target_z = standoff_target.z;
                            cmd.target_yaw = std::atan2(stale_goal.pose.y - current_pose.y,
                                                        stale_goal.pose.x - current_pose.x);
                        }
                    } else {
                        // GOAL_SEEK: Target shape missing (never seen or invalidated by negative measurement).
                        // Missing goal is NOT in a place that has already been surveyed!
                        // 1. For initial 60 ticks (~3.0s at 20Hz), perform a full 360-degree yaw sweep
                        //    at the current vantage point to survey the local vicinity.
                        if (sequencer.seek_ticks <= 60) {
                            // Briefly glance right (-yaw) on first target so right-side gates lock immediately,
                            // then sweep left (+yaw) fast enough to cover a full 360 deg scan within 60 ticks.
                            double sweep_cmd = (sequencer.current_seq_index == 0 && sequencer.seek_ticks <= 12)
                                ? -3.40 : 4.00;
                            commandInPlaceSearchSweep(*this, current_pose, target_shape, dt, sweep_cmd, cmd);

                            if (sequencer.seek_ticks == 60) {
                                negative_tracker.markRegionSurveyed(current_pose.x, current_pose.y, current_pose.z);
                            }
                        } else {
                            // 2. Local vicinity already surveyed without finding goal!
                            // Do not fly back to the launchpad waypoint (0.5, 0.0) once already launched into the arena.
                            if ((sequencer.current_seq_index > 0 || current_pose.x > 1.0) &&
                                !negative_tracker.isRegionSurveyed(0.5, 0.0, 0.20)) {
                                negative_tracker.markRegionSurveyed(0.5, 0.0, 1.0, 0.80);
                            }
                            // Navigate to the nearest UNSURVEYED forward/arena region.
                            Pose next_wp{};
                            if (negative_tracker.getNextUnsurveyedWaypoint(current_pose, next_wp)) {
                                std::vector<PathPlanner::Obstacle> obstacles = collectNonTargetObstacles(estimator, target_shape);
                                auto transit = planner.computeSafeTransitTarget(current_pose, next_wp, obstacles);

                                double tx = transit.target_pose.x;
                                double ty = transit.target_pose.y;
                                double dx_t = tx - current_pose.x;
                                double dy_t = ty - current_pose.y;
                                double d_t = std::hypot(dx_t, dy_t);

                                double dist_to_wp = std::hypot(current_pose.x - next_wp.x, current_pose.y - next_wp.y);
                                bool wp_occupied = planner.checkSegmentExclusionIntersection(next_wp, next_wp, obstacles, 0.55);
                                if (dist_to_wp < 0.40 || (wp_occupied && dist_to_wp < 0.85)) {
                                    // Arrived near survey waypoint (or bypassing occupied waypoint): sweep yaw to scan
                                    cmd.target_x = tx;
                                    cmd.target_y = ty;
                                    cmd.target_z = transit.target_pose.z;
                                    cmd.target_yaw = current_pose.yaw + 1.00 * dt;
                                    if (sequencer.seek_ticks % 60 == 0 || (wp_occupied && sequencer.seek_ticks % 30 == 0)) {
                                        negative_tracker.markRegionSurveyed(next_wp.x, next_wp.y, next_wp.z);
                                    }
                                } else {
                                    double travel_yaw = (d_t > 1e-4) ? std::atan2(dy_t, dx_t) : current_pose.yaw;
                                    double yaw_err = std::abs(std::atan2(std::sin(travel_yaw - current_pose.yaw),
                                                                         std::cos(travel_yaw - current_pose.yaw)));
                                    cmd.target_yaw = travel_yaw;
                                    // Rotate toward travel heading before accelerating so forward FPV camera scans unseen gates first
                                    double max_step = ((yaw_err > 0.70 || isAttitudeSlewing()) && d_t > 0.35) ? 0.10 : 0.90;
                                    double step = std::min(d_t, max_step);
                                    cmd.target_x = (d_t > 1e-4) ? (current_pose.x + step * (dx_t / d_t)) : tx;
                                    cmd.target_y = (d_t > 1e-4) ? (current_pose.y + step * (dy_t / d_t)) : ty;
                                    cmd.target_z = transit.target_pose.z;
                                }
                            } else {
                                // All defined sectors surveyed: continue in-place search rotation with APF
                                commandInPlaceSearchSweep(*this, current_pose, target_shape, dt, 2.20, cmd);
                            }
                        }
                    }

                    planner.plan(current_pose, {cmd.target_x, cmd.target_y, cmd.target_z, 0, 0, cmd.target_yaw, 0, 1.0}, dt);
                    return cmd;
                }
                break;
            }

        case FlightState::FLIGHT_STATE_HOVER_WAIT: {
            cmd.enable = true;
            Pose hover_target = MissionStateMachine::computeHoverHold(current_pose, has_hover_pose_, hover_pose_);
            hover_pose_ = hover_target;
            has_hover_pose_ = true;
            cmd.target_x = hover_pose_.x;
            cmd.target_y = hover_pose_.y;
            cmd.target_z = hover_pose_.z;
            cmd.target_yaw = hover_pose_.yaw;
            planner.plan(current_pose, hover_pose_, dt);
            break;
        }

        case FlightState::FLIGHT_STATE_LANDING: {
            cmd.enable = true;
            bool touchdown = false;
            Pose land_target = MissionStateMachine::computeLandingStep(current_pose, dt, touchdown);
            cmd.target_x = land_target.x;
            cmd.target_y = land_target.y;
            cmd.target_z = land_target.z;
            cmd.target_yaw = land_target.yaw;
            planner.plan(current_pose, land_target, dt);
            if (touchdown) {
                state_machine.setState(FlightState::FLIGHT_STATE_ROTOR_STOPPED);
                state_machine.setArmed(false);
                state = state_machine.getState();
                is_armed = 0;
            }
            break;
        }

        case FlightState::FLIGHT_STATE_ARMED:
            cmd.idle = true;
            [[fallthrough]];
        case FlightState::FLIGHT_STATE_ROTOR_STOPPED:
        case FlightState::FLIGHT_STATE_STANDBY_DISARM:
        default:
            cmd.enable = false;
            cmd.estop = false;
            cmd.target_x = current_pose.x;
            cmd.target_y = current_pose.y;
            cmd.target_z = current_pose.z;
            cmd.target_yaw = current_pose.yaw;
            break;
    }

    return cmd;
}

void AutopilotNode::run() {
    auto last_time = std::chrono::steady_clock::now();
    while (running) {
        auto now = std::chrono::steady_clock::now();
        double dt = std::chrono::duration<double>(now - last_time).count();
        last_time = now;

        if (dt > 0.1) dt = 0.1;

        Telemetry telem = fcu.getTelemetry();
        FlightCommand cmd{};
        {
            std::lock_guard<std::mutex> lock(cmd_mutex);
            cmd = tickLocked(telem.current_pose, dt);
            fcu.sendFlightCommand(cmd);
        }

        // Publish TelemetryPacket
        TelemetryPacket telem_pkt = {};
        telem_pkt.msg_type = MSG_TYPE_TELEMETRY;
        telem_pkt.sequence_id = telem_seq_id++;
        auto now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
            now.time_since_epoch()).count();
        telem_pkt.timestamp_ns = now_ns;
        telem_pkt.drone_pos_ned = {(float)telem.current_pose.x, (float)telem.current_pose.y, (float)telem.current_pose.z};
        telem_pkt.target_pos_ned = {(float)cmd.target_x, (float)cmd.target_y, (float)cmd.target_z};
        telem_pkt.optical_flow_quality = 200.0f;
        telem_pkt.cpu_temperature_c = 45.0f;

        double current_time = std::chrono::duration<double>(now.time_since_epoch()).count();
        auto goals = estimator.getTelemetry(current_time);
        for (size_t i = 0; i < 3 && i < goals.size(); ++i) {
            telem_pkt.goals[i] = goals[i];
        }

        telemetry_bridge.sendTelemetry(telem_pkt);

        {
            std::lock_guard<std::mutex> lock(cmd_mutex);
            logger.log("state", static_cast<int>(state));
            logger.log("seq_idx", static_cast<int>(sequencer.current_seq_index));
            logger.log("target_shape", static_cast<int>(sequencer.getCurrentTargetShape()));
            logger.log("goal_phase", sequencer.goal_phase);
            logger.log("seek_ticks", sequencer.seek_ticks);
            logger.log("standoff_ticks", sequencer.standoff_ticks);
            logger.log("align_ticks", sequencer.align_ticks);
            logger.log("traverse_ticks", sequencer.traverse_ticks);
            logger.log("has_active_target", has_active_target ? 1 : 0);
            logger.log("approach_dx", approach_dx);
            logger.log("approach_dy", approach_dy);
        }
        logger.log("cmd_tx", cmd.target_x);
        logger.log("cmd_ty", cmd.target_y);
        logger.log("cmd_tz", cmd.target_z);
        logger.log("cmd_tyaw", cmd.target_yaw);
        logger.log("telem_x", telem.current_pose.x);
        logger.log("telem_y", telem.current_pose.y);
        logger.log("telem_z", telem.current_pose.z);
        logger.log("telem_yaw", telem.current_pose.yaw);
        logger.log("dt", dt);
        logger.flush();

        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
}
