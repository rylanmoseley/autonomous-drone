#pragma once
#include "mavlink_daemon.h"
#include "path_planner.h"
#include "goal_estimator.h"
#include "telemetry_logger_impl.h"
#include "flight_control_interface.h"
#include "ui_protocol.h"
#include "vision_packet.h"
#include "telemetry_packet.h"
#include "common_types.h"
#include "mission_state_machine.h"
#include "mission_sequencer.h"
#include "perception_coordinator.h"
#include "safety_supervisor.h"
#include "telemetry_bridge.h"
#include "negative_survey_tracker.h"
#include <thread>
#include <atomic>
#include <mutex>
#include <optional>

class AutopilotNode {
public:
    MavlinkDaemon fcu;
    PathPlanner planner;
    GoalEstimator estimator;
    UdpTelemetryLogger logger;

    MissionStateMachine state_machine;
    MissionSequencer sequencer;
    PerceptionCoordinator perception;
    SafetySupervisor safety;
    TelemetryBridge telemetry_bridge;
    NegativeSurveyTracker negative_tracker;

    // References to sequencer fields for seamless backward compatibility
    uint8_t& active_sequence_len;
    uint8_t* goal_sequence;
    uint8_t& current_seq_index;
    uint8_t& configured_end_action;
    float& hover_timeout_s;
    uint8_t& use_tube_constraint;
    float& tube_rail_y;
    float& tube_rail_z;

    bool& new_goal;
    int& goal_phase;
    int& align_ticks;
    int& standoff_ticks;
    int& seek_ticks;
    int& traverse_ticks;
    double& approach_dx;
    double& approach_dy;
    double& approach_dz;
    double& approach_sign_;
    double& last_approach_dx_;
    double& last_approach_dy_;
    double transit_yaw{0.0};
    Pose& active_target_pose;
    bool& has_active_target;
    PathPlanner::OrthogonalPath& active_orthogonal_path_;
    bool& has_orthogonal_path_;
    Pose& last_completed_goal_pose_;
    Pose& hover_pose_;
    bool& has_hover_pose_;

    // References to perception fields
    std::atomic<uint32_t>& tags_received_count;
    std::atomic<uint32_t>& tags_forwarded_count;
    std::atomic<uint32_t>& surveyed_tags_verified_count_;
    TagMeasurement& last_tag_measurement;

    // Reference to safety watchdog field
    std::chrono::steady_clock::time_point& last_vision_time;

    // Flight state & UI status
    std::atomic<FlightState> state{FlightState::FLIGHT_STATE_STANDBY_DISARM};
    std::atomic<uint8_t> is_armed{0};
    std::atomic<uint8_t> estop_active{0};
    uint32_t last_acked_cmd_id{0};
    uint32_t status_seq_id{0};
    uint32_t telem_seq_id{0};

    // Sockets & destination
    int ui_sock{-1};
    int vision_sock{-1};
    int telem_sock{-1};
    struct sockaddr_in telem_dest{};

    std::atomic<bool> running{false};
    std::thread loop_thread;
    std::thread ui_thread;
    std::thread vision_thread;

    std::mutex cmd_mutex;
    mutable std::mutex pose_mutex_;
    std::mutex state_mutex;
    std::mutex vision_mutex;

    Pose last_current_pose_{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0};
    std::chrono::steady_clock::time_point last_pose_time_{};
    std::chrono::steady_clock::time_point rate_window_time_{};
    std::chrono::steady_clock::time_point slew_settle_until_{};
    std::chrono::steady_clock::time_point post_slew_align_until_{};
    double ema_yaw_{0.0};
    double window_start_yaw_{0.0};
    bool yaw_filter_init_{false};
    double last_yaw_rate_{0.0};
    std::atomic<int> post_slew_settled_updates_{0};
    int align_resets_{0};

    // State machine API
    FlightState getState() const {
        return state_machine.getState();
    }
    void setState(FlightState s) {
        state_machine.setState(s);
        state = s;
    }

    // Safety watchdog API
    void setVisionTimeout(double timeout_s) { safety.setVisionTimeout(timeout_s); }
    double getVisionTimeout() const { return safety.getVisionTimeout(); }
    void enableFcuWatchdog(bool enable, double timeout_s = 1.0) {
        safety.enableFcuWatchdog(enable, timeout_s);
    }

    // Perception surveyed tag API
    void registerSurveyedTag(uint16_t tag_id, const Vec3f& world_pos, const Quatf& world_att, float size_m = 0.16f) {
        perception.registerSurveyedTag(tag_id, world_pos, world_att, size_m);
    }
    bool getSurveyedTag(uint16_t tag_id, SurveyedTagPose& out_tag) const {
        return perception.getSurveyedTag(tag_id, out_tag);
    }
    bool hasSurveyedTag(uint16_t tag_id) const {
        return perception.hasSurveyedTag(tag_id);
    }
    void clearSurveyedTags() {
        perception.clearSurveyedTags();
    }

    void updateTelemetry(const Pose& pose) {
        std::lock_guard<std::mutex> lock(pose_mutex_);
        auto now = std::chrono::steady_clock::now();
        if (!yaw_filter_init_) {
            ema_yaw_ = pose.yaw;
            window_start_yaw_ = pose.yaw;
            rate_window_time_ = now;
            yaw_filter_init_ = true;
        }
        if (last_pose_time_.time_since_epoch().count() > 0) {
            double dt = std::chrono::duration<double>(now - last_pose_time_).count();
            if (dt >= 0.002 && dt <= 0.20) {
                double dy_ema = std::atan2(std::sin(pose.yaw - ema_yaw_),
                                           std::cos(pose.yaw - ema_yaw_));
                ema_yaw_ = std::atan2(std::sin(ema_yaw_ + 0.22 * dy_ema),
                                      std::cos(ema_yaw_ + 0.22 * dy_ema));

                double w_dt = std::chrono::duration<double>(now - rate_window_time_).count();
                if (w_dt >= 0.10) {
                    double dyaw_win = std::atan2(std::sin(ema_yaw_ - window_start_yaw_),
                                                 std::cos(ema_yaw_ - window_start_yaw_));
                    last_yaw_rate_ = std::abs(dyaw_win) / w_dt;
                    window_start_yaw_ = ema_yaw_;
                    rate_window_time_ = now;
                    if (last_yaw_rate_ > 0.55) {
                        slew_settle_until_ = now + std::chrono::milliseconds(100);
                        post_slew_align_until_ = now + std::chrono::milliseconds(550);
                        post_slew_settled_updates_.store(0);
                    }
                }
            } else if (dt > 0.20) {
                ema_yaw_ = pose.yaw;
                window_start_yaw_ = pose.yaw;
                rate_window_time_ = now;
                last_yaw_rate_ = 0.0;
            }
        }
        last_pose_time_ = now;
        last_current_pose_ = pose;
    }

    bool isAttitudeSlewing() const {
        std::lock_guard<std::mutex> lock(pose_mutex_);
        if (last_pose_time_.time_since_epoch().count() == 0) {
            return false;
        }
        auto now = std::chrono::steady_clock::now();
        return (last_yaw_rate_ > 0.55 || now < slew_settle_until_);
    }

    bool isWaitingPostSlewVisionLock() const {
        std::lock_guard<std::mutex> lock(pose_mutex_);
        if (last_pose_time_.time_since_epoch().count() == 0) {
            return false;
        }
        auto now = std::chrono::steady_clock::now();
        if (last_yaw_rate_ > 0.55 || now < slew_settle_until_) {
            return true;
        }
        if (now < post_slew_align_until_ && post_slew_settled_updates_.load() < 3) {
            return true;
        }
        return false;
    }

    Pose getCurrentPose() const {
        std::lock_guard<std::mutex> lock(pose_mutex_);
        return last_current_pose_;
    }

    GoalEstimator& getEstimator() { return estimator; }

    // Subcomponent accessors
    MissionStateMachine& getStateMachine() { return state_machine; }
    const MissionStateMachine& getStateMachine() const { return state_machine; }
    MissionSequencer& getSequencer() { return sequencer; }
    const MissionSequencer& getSequencer() const { return sequencer; }
    PerceptionCoordinator& getPerceptionCoordinator() { return perception; }
    const PerceptionCoordinator& getPerceptionCoordinator() const { return perception; }
    SafetySupervisor& getSafetySupervisor() { return safety; }
    const SafetySupervisor& getSafetySupervisor() const { return safety; }
    TelemetryBridge& getTelemetryBridge() { return telemetry_bridge; }
    const TelemetryBridge& getTelemetryBridge() const { return telemetry_bridge; }
    NegativeSurveyTracker& getNegativeSurveyTracker() { return negative_tracker; }
    const NegativeSurveyTracker& getNegativeSurveyTracker() const { return negative_tracker; }

    AutopilotNode();
    ~AutopilotNode();

    void start();
    void stop();
    void run();
    void ui_loop();
    void vision_loop();
    void handleVisionPacket(const VisionPacket& pkt, double current_time);
    void handleUICommand(const UICommandPacket& pkt, const struct sockaddr_in& from, socklen_t from_len);
    void handleCommand(const UICommandPacket& pkt) {
        struct sockaddr_in dummy = {};
        handleUICommand(pkt, dummy, sizeof(dummy));
    }
    FlightCommand tick(const Pose& current_pose, double dt);
    void computeNonTargetRepulsion(
        const Pose& current_pose,
        uint8_t target_shape,
        double des_vx,
        double des_vy,
        double& out_apf_vx,
        double& out_apf_vy,
        double& out_offset_x,
        double& out_offset_y);
    void updateApproachDirection(const Pose& target_pose);

private:
    FlightCommand tickLocked(const Pose& current_pose, double dt);
    std::optional<std::chrono::steady_clock::time_point> terminal_hover_started_;
};
