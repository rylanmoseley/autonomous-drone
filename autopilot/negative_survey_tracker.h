#pragma once
#include <vector>
#include <map>
#include <cmath>
#include <mutex>
#include "flight_control_interface.h"
#include "path_planner.h"

class NegativeSurveyTracker {
public:
    struct SurveyRegion {
        double x{0.0};
        double y{0.0};
        double z{1.0};
        double radius{0.80};
        double timestamp{0.0};
        bool is_cleared_goal{false};
        uint8_t cleared_shape{0};
    };

    struct SearchWaypoint {
        double x{0.0};
        double y{0.0};
        double z{1.0};
        bool is_surveyed{false};
        double last_survey_time{0.0};
    };

    NegativeSurveyTracker();

    // Reset all survey tracking and negative measurement state
    void reset();

    // 1. Frustum & Occlusion Geometry
    // Tests whether a 3D target point is within the drone's unobstructed camera frustum
    bool isPositionInFrustum(
        const Pose& drone_pose,
        const Vec3f& target_pos,
        const std::vector<PathPlanner::Obstacle>& obstacles = {},
        double min_range = 0.50,
        double max_range = 3.50,
        double h_fov_half_rad = 0.5236, // 30 degrees (camera half-FOV 35 deg)
        double v_fov_half_rad = 0.3491  // 20 degrees (camera half-FOV 25 deg)
    ) const;

    // 2. Negative Measurement Tracking & Hypothesis Invalidation
    // Records whether a shape was detected or not when in visible frustum.
    // Returns true if negative measurements confirmed the shape is absent at its hypothesized location.
    bool recordObservation(
        uint8_t shape_type,
        bool is_detected,
        bool is_in_frustum,
        const Vec3f& expected_pos,
        double current_time
    );

    // Query if a shape's hypothesis has been invalidated by negative measurements
    bool isGoalInvalidated(uint8_t shape_type) const;
    void clearInvalidation(uint8_t shape_type);

    int getNegativeCount(uint8_t shape_type) const;
    void setConfirmationThreshold(int threshold) { confirmation_threshold_ = threshold; }
    int getConfirmationThreshold() const { return confirmation_threshold_; }

    // 3. Surveyed Space & Coverage Tracking ("Not in a place already surveyed")
    // Explicitly marks a circular region as surveyed empty
    void markRegionSurveyed(double x, double y, double z = 1.0, double radius = 0.80, double current_time = 0.0);

    // Checks whether a given position has already been surveyed
    bool isRegionSurveyed(double x, double y, double radius = 0.80) const;

    // Returns the closest unsurveyed search waypoint in the arena
    bool getNextUnsurveyedWaypoint(const Pose& current_pose, Pose& out_waypoint);

    // Marks a specific waypoint as surveyed (e.g. after dwelling/sweeping)
    void markWaypointSurveyed(size_t index, double current_time);

    std::vector<SurveyRegion> getSurveyedRegions() const;
    std::vector<SearchWaypoint> getSearchWaypoints() const;

private:
    mutable std::mutex mutex_;
    int confirmation_threshold_{10}; // 10 consecutive frames (~0.5s at 20Hz)

    std::map<uint8_t, int> negative_counts_;
    std::map<uint8_t, bool> invalidated_shapes_;
    std::map<uint8_t, Vec3f> last_expected_positions_;

    std::vector<SurveyRegion> surveyed_regions_;
    std::vector<SearchWaypoint> search_waypoints_;

    void initDefaultWaypoints();
};

