#include <gtest/gtest.h>
#include "negative_survey_tracker.h"
#include <cmath>

TEST(NegativeSurveyTrackerTest, FrustumDetectionGeometry) {
    NegativeSurveyTracker tracker;
    Pose drone{0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0}; // At (0,0,1) facing +X

    // 1. Point straight ahead at 2.0m: well within range and FOV
    Vec3f pt_ahead{2.0f, 0.0f, 1.0f};
    EXPECT_TRUE(tracker.isPositionInFrustum(drone, pt_ahead));

    // 2. Point behind drone at -1.5m: outside frustum
    Vec3f pt_behind{-1.5f, 0.0f, 1.0f};
    EXPECT_FALSE(tracker.isPositionInFrustum(drone, pt_behind));

    // 3. Point at large lateral offset (angle ~ 56 deg > 30 deg half-FOV)
    Vec3f pt_wide{2.0f, 3.0f, 1.0f};
    EXPECT_FALSE(tracker.isPositionInFrustum(drone, pt_wide));

    // 4. Point too close (< 0.50m)
    Vec3f pt_too_close{0.30f, 0.0f, 1.0f};
    EXPECT_FALSE(tracker.isPositionInFrustum(drone, pt_too_close));

    // 5. Point too far (> 3.50m)
    Vec3f pt_too_far{4.50f, 0.0f, 1.0f};
    EXPECT_FALSE(tracker.isPositionInFrustum(drone, pt_too_far));

    // 6. When drone rotates 90 deg (yaw = pi/2, facing +Y), (0, 2, 1) is in FOV, (2, 0, 1) is not
    Pose drone_facing_y{0.0, 0.0, 1.0, 0.0, 0.0, 1.5707963, 0.0, 1.0};
    Vec3f pt_y{0.0f, 2.0f, 1.0f};
    EXPECT_TRUE(tracker.isPositionInFrustum(drone_facing_y, pt_y));
    EXPECT_FALSE(tracker.isPositionInFrustum(drone_facing_y, pt_ahead));
}

TEST(NegativeSurveyTrackerTest, OcclusionByCloserGate) {
    NegativeSurveyTracker tracker;
    Pose drone{0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0}; // Facing +X

    Vec3f target_gate{3.0f, 0.0f, 1.0f};

    // Obstacle gate directly in line of sight at (1.5, 0.0, 1.0)
    std::vector<PathPlanner::Obstacle> obstacles_blocking = {
        {1.5, 0.0, 1.0, SHAPE_CIRCLE}
    };
    EXPECT_FALSE(tracker.isPositionInFrustum(drone, target_gate, obstacles_blocking));

    // Obstacle gate off to the side at (1.5, 1.2, 1.0)
    std::vector<PathPlanner::Obstacle> obstacles_clear = {
        {1.5, 1.2, 1.0, SHAPE_CIRCLE}
    };
    EXPECT_TRUE(tracker.isPositionInFrustum(drone, target_gate, obstacles_clear));
}

TEST(NegativeSurveyTrackerTest, NegativeMeasurementConfirmationAndInvalidation) {
    NegativeSurveyTracker tracker;
    tracker.setConfirmationThreshold(10);

    Vec3f expected_pos{2.0f, 0.0f, 1.0f};
    uint8_t shape = SHAPE_CIRCLE;

    // First 9 negative observations: not yet confirmed
    for (int i = 0; i < 9; ++i) {
        bool invalidated = tracker.recordObservation(shape, false, true, expected_pos, 0.05 * i);
        EXPECT_FALSE(invalidated);
        EXPECT_FALSE(tracker.isGoalInvalidated(shape));
        EXPECT_EQ(tracker.getNegativeCount(shape), i + 1);
    }

    // 10th negative observation: crosses threshold -> confirmed absent!
    bool invalidated = tracker.recordObservation(shape, false, true, expected_pos, 0.50);
    EXPECT_TRUE(invalidated);
    EXPECT_TRUE(tracker.isGoalInvalidated(shape));

    // Expected position must now be recorded in surveyed regions
    EXPECT_TRUE(tracker.isRegionSurveyed(2.0, 0.0));
    EXPECT_FALSE(tracker.isRegionSurveyed(3.5, 1.3));
}

TEST(NegativeSurveyTrackerTest, PositiveMeasurementResetsNegativeCount) {
    NegativeSurveyTracker tracker;
    tracker.setConfirmationThreshold(10);

    Vec3f expected_pos{2.0f, 0.0f, 1.0f};
    uint8_t shape = SHAPE_TRIANGLE;

    // Accumulate 8 negative observations
    for (int i = 0; i < 8; ++i) {
        tracker.recordObservation(shape, false, true, expected_pos, 0.05 * i);
    }
    EXPECT_EQ(tracker.getNegativeCount(shape), 8);

    // Goal is momentarily detected -> resets negative counter
    tracker.recordObservation(shape, true, true, expected_pos, 0.45);
    EXPECT_EQ(tracker.getNegativeCount(shape), 0);
    EXPECT_FALSE(tracker.isGoalInvalidated(shape));
}

TEST(NegativeSurveyTrackerTest, UnsurveyedWaypointSelectionAvoidsSurveyedRegions) {
    NegativeSurveyTracker tracker;
    Pose drone{0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0};

    // Stale goal at (2.0, -1.3, 1.0) is confirmed absent and marked surveyed empty
    tracker.markRegionSurveyed(2.0, -1.3, 1.0, 0.80);
    EXPECT_TRUE(tracker.isRegionSurveyed(2.0, -1.3));

    // Next unsurveyed waypoint must NOT be (2.0, -1.3)
    Pose next_wp{};
    EXPECT_TRUE(tracker.getNextUnsurveyedWaypoint(drone, next_wp));
    EXPECT_FALSE(std::hypot(next_wp.x - 2.0, next_wp.y - (-1.3)) < 0.50);

    // Mark (0.5, 0.0) as surveyed
    tracker.markRegionSurveyed(0.5, 0.0, 1.0, 0.80);

    // Drone now gets the next closest unsurveyed candidate (e.g. (2.0, 0.0) or (2.0, 1.3))
    EXPECT_TRUE(tracker.getNextUnsurveyedWaypoint(drone, next_wp));
    EXPECT_TRUE(next_wp.x > 1.0);
}

