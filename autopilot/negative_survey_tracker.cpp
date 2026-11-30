#include "negative_survey_tracker.h"
#include <algorithm>
#include <limits>

NegativeSurveyTracker::NegativeSurveyTracker() {
    initDefaultWaypoints();
}

void NegativeSurveyTracker::initDefaultWaypoints() {
    search_waypoints_.clear();
    // Predefined arena search waypoints covering typical indoor flight cages:
    // X in [0.5, 3.5], Y in [-1.3, 1.3], Z = 1.0m
    search_waypoints_.push_back({0.5,  0.0, 1.0, false, 0.0});
    search_waypoints_.push_back({2.0, -1.3, 1.0, false, 0.0});
    search_waypoints_.push_back({2.0,  1.3, 1.0, false, 0.0});
    search_waypoints_.push_back({2.0,  0.0, 1.0, false, 0.0});
    search_waypoints_.push_back({3.5,  0.0, 1.0, false, 0.0});
    search_waypoints_.push_back({3.5, -1.3, 1.0, false, 0.0});
    search_waypoints_.push_back({3.5,  1.3, 1.0, false, 0.0});
}

void NegativeSurveyTracker::reset() {
    std::lock_guard<std::mutex> lock(mutex_);
    negative_counts_.clear();
    invalidated_shapes_.clear();
    last_expected_positions_.clear();
    surveyed_regions_.clear();
    initDefaultWaypoints();
}

bool NegativeSurveyTracker::isPositionInFrustum(
    const Pose& drone_pose,
    const Vec3f& target_pos,
    const std::vector<PathPlanner::Obstacle>& obstacles,
    double min_range,
    double max_range,
    double h_fov_half_rad,
    double v_fov_half_rad
) const {
    double cy = std::cos(drone_pose.yaw);
    double sy = std::sin(drone_pose.yaw);

    // Camera mount: 0.18m forward, 0.04m up from drone center
    double cam_x = drone_pose.x + cy * 0.18;
    double cam_y = drone_pose.y + sy * 0.18;
    double cam_z = drone_pose.z + 0.04;

    double dx = target_pos.x - cam_x;
    double dy = target_pos.y - cam_y;
    double dz = target_pos.z - cam_z;

    double dist = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (dist < min_range || dist > max_range) {
        return false;
    }

    // Camera frame coordinates:
    // forward = +Z_cam, right = +X_cam, down = +Y_cam
    double fwd = dx * cy + dy * sy;
    double lat = -dx * sy + dy * cy;
    double down = -dz;

    if (fwd < min_range) {
        return false;
    }

    double h_angle = std::atan2(std::abs(lat), fwd);
    double v_angle = std::atan2(std::abs(down), fwd);

    if (h_angle > h_fov_half_rad || v_angle > v_fov_half_rad) {
        return false;
    }

    // Line-of-sight occlusion check
    if (dist > 1e-4) {
        double ray_x = dx / dist;
        double ray_y = dy / dist;
        double ray_z = dz / dist;

        for (const auto& obs : obstacles) {
            double ox = obs.x - cam_x;
            double oy = obs.y - cam_y;
            double oz = obs.z - cam_z;

            double obs_dist = std::sqrt(ox * ox + oy * oy + oz * oz);
            if (obs_dist < dist - 0.25) {
                double proj = ox * ray_x + oy * ray_y + oz * ray_z;
                if (proj > 0.30 && proj < dist) {
                    double perp_sq = (ox - proj * ray_x) * (ox - proj * ray_x) +
                                     (oy - proj * ray_y) * (oy - proj * ray_y) +
                                     (oz - proj * ray_z) * (oz - proj * ray_z);
                    if (perp_sq < (0.30 * 0.30)) {
                        return false; // Occluded by another gate!
                    }
                }
            }
        }
    }

    return true;
}

bool NegativeSurveyTracker::recordObservation(
    uint8_t shape_type,
    bool is_detected,
    bool is_in_frustum,
    const Vec3f& expected_pos,
    double current_time
) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (is_detected) {
        negative_counts_[shape_type] = 0;
        invalidated_shapes_[shape_type] = false;
        return false;
    }

    if (is_in_frustum) {
        negative_counts_[shape_type]++;
        last_expected_positions_[shape_type] = expected_pos;

        if (negative_counts_[shape_type] >= confirmation_threshold_) {
            invalidated_shapes_[shape_type] = true;
            SurveyRegion reg;
            reg.x = expected_pos.x;
            reg.y = expected_pos.y;
            reg.z = expected_pos.z;
            reg.radius = 0.80;
            reg.timestamp = current_time;
            reg.is_cleared_goal = true;
            reg.cleared_shape = shape_type;
            surveyed_regions_.push_back(reg);
            return true;
        }
    }

    return false;
}

bool NegativeSurveyTracker::isGoalInvalidated(uint8_t shape_type) const {
    std::lock_guard<std::mutex> lock(mutex_);
    auto it = invalidated_shapes_.find(shape_type);
    if (it != invalidated_shapes_.end()) {
        return it->second;
    }
    return false;
}

void NegativeSurveyTracker::clearInvalidation(uint8_t shape_type) {
    std::lock_guard<std::mutex> lock(mutex_);
    invalidated_shapes_[shape_type] = false;
    negative_counts_[shape_type] = 0;
}

int NegativeSurveyTracker::getNegativeCount(uint8_t shape_type) const {
    std::lock_guard<std::mutex> lock(mutex_);
    auto it = negative_counts_.find(shape_type);
    if (it != negative_counts_.end()) {
        return it->second;
    }
    return 0;
}

void NegativeSurveyTracker::markRegionSurveyed(double x, double y, double z, double radius, double current_time) {
    std::lock_guard<std::mutex> lock(mutex_);
    SurveyRegion reg;
    reg.x = x;
    reg.y = y;
    reg.z = z;
    reg.radius = radius;
    reg.timestamp = current_time;
    reg.is_cleared_goal = false;
    reg.cleared_shape = 0;
    surveyed_regions_.push_back(reg);

    // Also mark any close search waypoints as surveyed
    for (auto& wp : search_waypoints_) {
        double d = std::hypot(wp.x - x, wp.y - y);
        if (d < radius) {
            wp.is_surveyed = true;
            wp.last_survey_time = current_time;
        }
    }
}

bool NegativeSurveyTracker::isRegionSurveyed(double x, double y, double radius) const {
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto& reg : surveyed_regions_) {
        double d = std::hypot(x - reg.x, y - reg.y);
        if (d < (radius + reg.radius * 0.5)) {
            return true;
        }
    }
    return false;
}

bool NegativeSurveyTracker::getNextUnsurveyedWaypoint(const Pose& current_pose, Pose& out_waypoint) {
    std::lock_guard<std::mutex> lock(mutex_);

    double best_dist = std::numeric_limits<double>::infinity();
    int best_idx = -1;

    for (size_t i = 0; i < search_waypoints_.size(); ++i) {
        const auto& wp = search_waypoints_[i];
        if (wp.is_surveyed) {
            continue;
        }

        // Check if waypoint falls inside any surveyed empty region (e.g. cleared stale goal)
        bool in_surveyed_region = false;
        for (const auto& reg : surveyed_regions_) {
            double d = std::hypot(wp.x - reg.x, wp.y - reg.y);
            if (d < reg.radius) {
                in_surveyed_region = true;
                break;
            }
        }
        if (in_surveyed_region) {
            continue;
        }

        double d = std::hypot(wp.x - current_pose.x, wp.y - current_pose.y);
        if (d < best_dist) {
            best_dist = d;
            best_idx = static_cast<int>(i);
        }
    }

    if (best_idx >= 0) {
        const auto& best_wp = search_waypoints_[best_idx];
        out_waypoint.x = best_wp.x;
        out_waypoint.y = best_wp.y;
        out_waypoint.z = best_wp.z;
        out_waypoint.roll = 0.0;
        out_waypoint.pitch = 0.0;
        out_waypoint.yaw = 0.0;
        out_waypoint.confidence = 1.0;
        return true;
    }

    return false;
}

void NegativeSurveyTracker::markWaypointSurveyed(size_t index, double current_time) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (index < search_waypoints_.size()) {
        search_waypoints_[index].is_surveyed = true;
        search_waypoints_[index].last_survey_time = current_time;
        SurveyRegion reg;
        reg.x = search_waypoints_[index].x;
        reg.y = search_waypoints_[index].y;
        reg.z = search_waypoints_[index].z;
        reg.radius = 0.80;
        reg.timestamp = current_time;
        surveyed_regions_.push_back(reg);
    }
}

std::vector<NegativeSurveyTracker::SurveyRegion> NegativeSurveyTracker::getSurveyedRegions() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return surveyed_regions_;
}

std::vector<NegativeSurveyTracker::SearchWaypoint> NegativeSurveyTracker::getSearchWaypoints() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return search_waypoints_;
}

