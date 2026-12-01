#include "goal_track_filter.h"
#include <cmath>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

GoalTrackFilter::GoalTrackFilter(double alpha)
    : alpha_(alpha) {}

void GoalTrackFilter::reset() {
    outlier_jump_counts_.clear();
}

void GoalTrackFilter::clearGoal(int key) {
    outlier_jump_counts_.erase(key);
}

int GoalTrackFilter::getOutlierJumpCount(int key) const {
    auto it = outlier_jump_counts_.find(key);
    if (it != outlier_jump_counts_.end()) {
        return it->second;
    }
    return 0;
}

double GoalTrackFilter::extractYaw(const Quatf& q) {
    return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

double GoalTrackFilter::extractPitch(const Quatf& q) {
    double sinp = 2.0 * (q.w * q.y - q.z * q.x);
    if (std::abs(sinp) >= 1.0)
        return std::copysign(M_PI / 2.0, sinp);
    return std::asin(sinp);
}

double GoalTrackFilter::extractRoll(const Quatf& q) {
    return std::atan2(2.0 * (q.w * q.x + q.y * q.z), 1.0 - 2.0 * (q.x * q.x + q.y * q.y));
}

TrackedGoal GoalTrackFilter::initializeTrackedGoal(int shape_type, const PoseHypothesis& hyp, double current_time) {
    TrackedGoal tg;
    tg.shape_type = static_cast<uint8_t>(shape_type);
    tg.goal_id = shape_type;
    tg.state = TRACK_STATE_CONVERGING;
    tg.pose.x = hyp.position_cam.x;
    tg.pose.y = hyp.position_cam.y;
    tg.pose.z = hyp.position_cam.z;
    tg.pose.yaw = extractYaw(hyp.orientation_cam);
    tg.pose.pitch = extractPitch(hyp.orientation_cam);
    tg.pose.roll = extractRoll(hyp.orientation_cam);
    tg.pose.confidence = hyp.confidence;
    tg.determinate = true;
    tg.last_update_time = current_time;
    return tg;
}

bool GoalTrackFilter::updateGoalTrack(TrackedGoal& goal, const PoseHypothesis& hyp, double current_time, bool timed_out) {
    Vec3f pos = hyp.position_cam;
    double yaw = extractYaw(hyp.orientation_cam);
    double pitch = extractPitch(hyp.orientation_cam);
    double roll = extractRoll(hyp.orientation_cam);
    int key = goal.shape_type;

    if (timed_out) {
        goal.pose.x = pos.x;
        goal.pose.y = pos.y;
        goal.pose.z = pos.z;
        double dyaw = std::atan2(std::sin(yaw - goal.pose.yaw), std::cos(yaw - goal.pose.yaw));
        if (std::abs(dyaw) > M_PI / 2.0) {
            dyaw = (dyaw > 0.0) ? (dyaw - M_PI) : (dyaw + M_PI);
        }
        goal.pose.yaw = std::atan2(std::sin(goal.pose.yaw + dyaw), std::cos(goal.pose.yaw + dyaw));
        goal.pose.pitch = pitch;
        goal.pose.roll = roll;
    } else {
        // Spatial outlier rejection: if position jumps by > 0.35m from converged track, discard single-frame glitch.
        // However, if >= 3 consecutive frames consistently report the new location, the goal has legitimately moved!
        double dx = pos.x - goal.pose.x;
        double dy = pos.y - goal.pose.y;
        double dz = pos.z - goal.pose.z;
        double jump = std::sqrt(dx * dx + dy * dy + dz * dz);
        if (jump > 0.35 && goal.state == TRACK_STATE_LOCKED) {
            outlier_jump_counts_[key]++;
            if (outlier_jump_counts_[key] < 3) {
                return false;
            }
            // 3 consecutive frames confirm the goal was moved: adopt new position immediately!
            goal.pose.x = pos.x;
            goal.pose.y = pos.y;
            goal.pose.z = pos.z;
            goal.pose.yaw = yaw;
            goal.pose.pitch = pitch;
            goal.pose.roll = roll;
            outlier_jump_counts_[key] = 0;
        } else {
            outlier_jump_counts_[key] = 0;
            double eff_alpha = alpha_;
            if (goal.state == TRACK_STATE_LOCKED && hyp.confidence < 0.85f) {
                eff_alpha = alpha_ * 0.25; // Damp updates from marginal or edge-clipped contours
            }

            double step_x = eff_alpha * (pos.x - goal.pose.x);
            double step_y = eff_alpha * (pos.y - goal.pose.y);
            double step_z = eff_alpha * (pos.z - goal.pose.z);
            double step_len = std::sqrt(step_x * step_x + step_y * step_y + step_z * step_z);
            double max_step = (hyp.confidence < 0.85f) ? 0.04 : 0.12;
            if (goal.state == TRACK_STATE_LOCKED && step_len > max_step && step_len > 1e-6) {
                double scale = max_step / step_len;
                step_x *= scale;
                step_y *= scale;
                step_z *= scale;
            }

            goal.pose.x += step_x;
            goal.pose.y += step_y;
            goal.pose.z += step_z;

            double dyaw = std::atan2(std::sin(yaw - goal.pose.yaw), std::cos(yaw - goal.pose.yaw));
            if (std::abs(dyaw) > M_PI / 2.0) {
                // Project to the same normal axis (+-180 deg equivalence for planar gates)
                // during both CONVERGING and LOCKED updates so 0 and ~PI never average to +-PI/2.
                if (dyaw > 0.0) {
                    dyaw -= M_PI;
                } else {
                    dyaw += M_PI;
                }
            }
            double yaw_step = eff_alpha * dyaw;
            if (goal.state == TRACK_STATE_LOCKED && std::abs(yaw_step) > 0.15) {
                yaw_step = std::copysign(0.15, yaw_step);
            }
            goal.pose.yaw = std::atan2(std::sin(goal.pose.yaw + yaw_step),
                                       std::cos(goal.pose.yaw + yaw_step));
            goal.pose.pitch = eff_alpha * pitch + (1.0 - eff_alpha) * goal.pose.pitch;
            goal.pose.roll = eff_alpha * roll + (1.0 - eff_alpha) * goal.pose.roll;
        }
    }

    goal.pose.confidence = hyp.confidence;
    goal.last_update_time = current_time;
    goal.determinate = true;
    goal.state = TRACK_STATE_LOCKED;
    return true;
}
