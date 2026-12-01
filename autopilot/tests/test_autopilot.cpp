#include <gtest/gtest.h>
#include "../autopilot_node.h"
#include "generated_surveyed_tags.h"
#include <cmath>
#include <future>
#include <iterator>
#include <thread>
#include <cerrno>
#include <unistd.h>

TEST(AutopilotTest, UninitializedFlightCommand) {
    AutopilotNode node;
    
    // Initial state is STANDBY_DISARM
    EXPECT_EQ(node.getState(), FlightState::FLIGHT_STATE_STANDBY_DISARM);
    
    UICommandPacket cmd_pkt = {};
    cmd_pkt.msg_type = MSG_TYPE_UI_CMD;
    cmd_pkt.command = UI_CMD_START_MISSION;
    cmd_pkt.sequence_length = 1;
    cmd_pkt.goal_sequence[0] = SHAPE_CIRCLE;
    node.handleCommand(cmd_pkt);
    
    Pose current = {0.0, 0.0, 0.0, 0, 0, 0, 0, 1.0};
    
    // First tick executes TAKEOFF and outputs command
    FlightCommand cmd = node.tick(current, 0.05);
    EXPECT_EQ(node.getState(), FlightState::FLIGHT_STATE_TAKEOFF);
    
    // Verify target_yaw is valid (not NaN or uninitialized garbage)
    EXPECT_FALSE(std::isnan(cmd.target_yaw));
    EXPECT_TRUE(std::isfinite(cmd.target_yaw));
    // During TAKEOFF, target_yaw should equal current.yaw
    EXPECT_EQ(cmd.target_yaw, current.yaw);
}

TEST(AutopilotTest, ZGoalPropagation) {
    AutopilotNode node;
    
    UICommandPacket cmd_pkt = {};
    cmd_pkt.msg_type = MSG_TYPE_UI_CMD;
    cmd_pkt.command = UI_CMD_START_MISSION;
    cmd_pkt.sequence_length = 1;
    cmd_pkt.goal_sequence[0] = SHAPE_CIRCLE;
    node.handleCommand(cmd_pkt);
    
    Pose current = {0.0, 0.0, 0.0, 0, 0, 0, 0, 1.0};
    node.tick(current, 0.05); // In TAKEOFF
    
    // Satisfy TAKEOFF condition by reaching 1.0 Z
    current.z = 1.0;
    node.tick(current, 0.05); // TAKEOFF condition met -> transitions
    EXPECT_EQ(node.getState(), FlightState::FLIGHT_STATE_PATH_FOLLOWING);
    
    // Now in PATH_FOLLOWING / GOAL_SEEK
    // The estimator does not have SHAPE_CIRCLE yet, so drone will search for it
    FlightCommand cmd = node.tick(current, 0.05);
    EXPECT_DOUBLE_EQ(cmd.target_z, 1.0);
}

TEST(AutopilotTest, FullMissionSimulation) {
    AutopilotNode node;
    UICommandPacket cmd_pkt = {};
    cmd_pkt.msg_type = MSG_TYPE_UI_CMD;
    cmd_pkt.command = UI_CMD_START_MISSION;
    cmd_pkt.sequence_length = 3;
    cmd_pkt.goal_sequence[0] = SHAPE_CIRCLE;
    cmd_pkt.goal_sequence[1] = SHAPE_TRIANGLE;
    cmd_pkt.goal_sequence[2] = SHAPE_SQUARE;
    cmd_pkt.end_action = MISSION_END_LAND;
    node.handleCommand(cmd_pkt);
    
    Pose current = {0.0, 0.0, 0.0, 0, 0, 0, 0, 1.0};
    double dt = 0.05;
    
    float goal_y[3] = {-0.5f, 0.0f, 0.5f};
    uint8_t shapes[3] = {SHAPE_CIRCLE, SHAPE_TRIANGLE, SHAPE_SQUARE};
    
    int max_ticks = 2000;
    int ticks = 0;
    while (node.getState() != FlightState::FLIGHT_STATE_ROTOR_STOPPED && 
           node.getState() != FlightState::FLIGHT_STATE_STANDBY_DISARM && 
           ticks < max_ticks) {
        // Inject perfect vision estimates for all goals
        VisionPacket v_pkt = {};
        v_pkt.msg_type = MSG_TYPE_VISION;
        v_pkt.num_goals_reported = 3;
        for (int i = 0; i < 3; ++i) {
            v_pkt.goals[i].shape_type = shapes[i];
            v_pkt.goals[i].is_detected = 1;
            v_pkt.goals[i].num_hypotheses = 1;
            v_pkt.goals[i].hypotheses[0].position_cam = {1.0f, goal_y[i], 1.0f};
            v_pkt.goals[i].hypotheses[0].orientation_cam = {1.0f, 0.0f, 0.0f, 0.0f};
            v_pkt.goals[i].hypotheses[0].confidence = 1.0f;
        }
        double current_time = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
        node.getEstimator().updateEstimates(v_pkt, current_time);
        
        FlightCommand cmd = node.tick(current, dt);
        
        // Simple kinematic mock simulator
        if (cmd.enable) {
            current.x = cmd.target_x;
            current.y = cmd.target_y;
            current.z = cmd.target_z;
            current.yaw = cmd.target_yaw;
        }
        ticks++;
    }
    
    EXPECT_LT(ticks, max_ticks) << "Autopilot locked up! Failed to complete mission in " << max_ticks << " ticks.";
    EXPECT_TRUE(node.getState() == FlightState::FLIGHT_STATE_ROTOR_STOPPED || 
                node.getState() == FlightState::FLIGHT_STATE_STANDBY_DISARM);
    std::cout << "Mission completed in " << ticks << " ticks." << std::endl;
}

TEST(AutopilotTest, CompileTimeSurveyedTagMap) {
    // 1. Verify compile-time precomputed ROM entries
    EXPECT_EQ(COMPILED_SURVEYED_TAG_COUNT, 4u);
    EXPECT_STREQ(COMPILED_ARENA_NAME, "Competition Arena Alpha");

    // Fast O(log N) binary search lookup in ROM table
    const auto* tag1 = findCompiledSurveyedTag(1);
    ASSERT_NE(tag1, nullptr);
    EXPECT_EQ(tag1->tag_id, 1);
    EXPECT_FLOAT_EQ(tag1->world_pos.x, 1.0f);
    EXPECT_FLOAT_EQ(tag1->world_pos.y, -0.8f);
    EXPECT_FLOAT_EQ(tag1->world_pos.z, 0.4f);
    EXPECT_FLOAT_EQ(tag1->size_m, 0.16f);
    EXPECT_STREQ(tag1->label, "Infield Navigation Anchor");

    const auto* tag4 = findCompiledSurveyedTag(4);
    ASSERT_NE(tag4, nullptr);
    EXPECT_EQ(tag4->tag_id, 4);
    EXPECT_FLOAT_EQ(tag4->world_pos.x, 1.8f);
    EXPECT_FLOAT_EQ(tag4->world_pos.y, 2.2f);
    EXPECT_FLOAT_EQ(tag4->world_pos.z, 0.6f);
    // -30 deg yaw quaternion: w=0.9659, z=-0.2588
    EXPECT_NEAR(tag4->world_att.w, 0.9659f, 1e-3);
    EXPECT_NEAR(tag4->world_att.z, -0.2588f, 1e-3);

    // Non-existent tag returns nullptr
    EXPECT_EQ(findCompiledSurveyedTag(999), nullptr);
}

TEST(AutopilotTest, AutopilotNodePreloadedWithCompiledTags) {
    AutopilotNode node;

    // Node boots automatically initialized with compiled tag map from JSON
    EXPECT_TRUE(node.hasSurveyedTag(1));
    EXPECT_TRUE(node.hasSurveyedTag(2));
    EXPECT_TRUE(node.hasSurveyedTag(3));
    EXPECT_TRUE(node.hasSurveyedTag(4));
    EXPECT_FALSE(node.hasSurveyedTag(5));

    SurveyedTagPose tag1{};
    EXPECT_TRUE(node.getSurveyedTag(1, tag1));
    EXPECT_FLOAT_EQ(tag1.world_pos.x, 1.0f);
    EXPECT_FLOAT_EQ(tag1.world_pos.y, -0.8f);
    EXPECT_FLOAT_EQ(tag1.world_pos.z, 0.4f);

    // Dynamic runtime additions or overrides can still be registered
    node.registerSurveyedTag(5, {10.0f, 0.0f, 1.0f}, {1.0f, 0.0f, 0.0f, 0.0f}, 0.25f);
    EXPECT_TRUE(node.hasSurveyedTag(5));

    // Clear registry
    node.clearSurveyedTags();
    EXPECT_FALSE(node.hasSurveyedTag(1));
    EXPECT_FALSE(node.hasSurveyedTag(5));
}

TEST(AutopilotTest, RetainGoalsWhenNewDataSent) {
    AutopilotNode node;
    
    UICommandPacket cmd_pkt = {};
    cmd_pkt.msg_type = MSG_TYPE_UI_CMD;
    cmd_pkt.command = UI_CMD_START_MISSION;
    cmd_pkt.sequence_length = 3;
    cmd_pkt.goal_sequence[0] = SHAPE_CIRCLE;
    cmd_pkt.goal_sequence[1] = SHAPE_TRIANGLE;
    cmd_pkt.goal_sequence[2] = SHAPE_SQUARE;
    cmd_pkt.end_action = MISSION_END_HOVER;
    node.handleCommand(cmd_pkt);

    Pose current = {0.0, 0.0, 1.0, 0, 0, 0, 0, 1.0};
    double dt = 0.05;

    uint8_t shapes[3] = {SHAPE_CIRCLE, SHAPE_TRIANGLE, SHAPE_SQUARE};
    float goal_x[3] = {1.5f, 3.0f, 4.5f};
    float goal_y[3] = {-0.4f, 0.0f, 0.4f};
    float goal_z[3] = {1.0f, 1.2f, 1.0f};

    for (int step = 0; step < 10; ++step) {
        VisionPacket v_pkt = {};
        v_pkt.msg_type = MSG_TYPE_VISION;
        v_pkt.num_goals_reported = 3;
        for (int i = 0; i < 3; ++i) {
            v_pkt.goals[i].shape_type = shapes[i];
            v_pkt.goals[i].is_detected = 1;
            v_pkt.goals[i].num_hypotheses = 1;
            v_pkt.goals[i].hypotheses[0].position_cam = {goal_x[i], goal_y[i], goal_z[i]};
            v_pkt.goals[i].hypotheses[0].orientation_cam = {1.0f, 0.0f, 0.0f, 0.0f};
            v_pkt.goals[i].hypotheses[0].confidence = 0.95f;
        }
        double now = 100.0 + step * dt;
        node.getEstimator().updateEstimates(v_pkt, now);
        node.tick(current, dt);
    }

    // Verify all 3 goals are in memory
    TrackedGoal g_circle, g_tri, g_sq;
    EXPECT_TRUE(node.getEstimator().getLastKnownEstimate(SHAPE_CIRCLE, g_circle));
    EXPECT_TRUE(node.getEstimator().getLastKnownEstimate(SHAPE_TRIANGLE, g_tri));
    EXPECT_TRUE(node.getEstimator().getLastKnownEstimate(SHAPE_SQUARE, g_sq));

    // Upload new mission sequence: Square -> Circle
    UICommandPacket new_data_pkt = {};
    new_data_pkt.msg_type = MSG_TYPE_UI_CMD;
    new_data_pkt.command = UI_CMD_SET_SEQUENCE;
    new_data_pkt.sequence_length = 2;
    new_data_pkt.goal_sequence[0] = SHAPE_SQUARE;
    new_data_pkt.goal_sequence[1] = SHAPE_CIRCLE;
    new_data_pkt.end_action = MISSION_END_HOVER;
    node.handleCommand(new_data_pkt);

    // Goal memory must be retained
    TrackedGoal g_check;
    EXPECT_TRUE(node.getEstimator().getLastKnownEstimate(SHAPE_CIRCLE, g_check));
    EXPECT_NEAR(g_check.pose.x, 1.5, 0.1);
    EXPECT_TRUE(node.getEstimator().getLastKnownEstimate(SHAPE_SQUARE, g_check));
    EXPECT_NEAR(g_check.pose.x, 4.5, 0.1);

    // Drone targets the new sequence goal (Square)
    FlightCommand next_cmd = node.tick(current, dt);
    EXPECT_TRUE(next_cmd.enable);
    EXPECT_GT(next_cmd.target_x, 3.0);
}

// 7. Verify Selection of Closest End and Orthogonal Line Traversal
TEST(AutopilotTest, TraversalToClosestEndAndOrthogonalLineTracking) {
    AutopilotNode node;

    // Mission with 2 gates arranged in reverse spatial order (Gate 1 at X=3.0, Gate 2 at X=1.5)
    // Both gates have yaw = 0.0 (normal vector points in +X direction)
    UICommandPacket cmd_pkt = {};
    cmd_pkt.msg_type = MSG_TYPE_UI_CMD;
    cmd_pkt.command = UI_CMD_START_MISSION;
    cmd_pkt.sequence_length = 2;
    cmd_pkt.goal_sequence[0] = SHAPE_CIRCLE;
    cmd_pkt.goal_sequence[1] = SHAPE_TRIANGLE;
    cmd_pkt.end_action = MISSION_END_HOVER;
    node.handleCommand(cmd_pkt);

    // Starting pose is at X=4.0 (closer to Gate 1's back end at X=3.75 than front at X=2.25)
    Pose current = {4.0, 0.0, 1.0, 0, 0, 0, 0, 1.0};
    double dt = 0.05;

    VisionPacket v_pkt = {};
    v_pkt.msg_type = MSG_TYPE_VISION;
    v_pkt.num_goals_reported = 2;

    v_pkt.goals[0].shape_type = SHAPE_CIRCLE;
    v_pkt.goals[0].is_detected = 1;
    v_pkt.goals[0].num_hypotheses = 1;
    v_pkt.goals[0].hypotheses[0].position_cam = {3.0f, 0.0f, 1.0f};
    v_pkt.goals[0].hypotheses[0].orientation_cam = {1.0f, 0.0f, 0.0f, 0.0f}; // yaw = 0.0
    v_pkt.goals[0].hypotheses[0].confidence = 1.0f;

    v_pkt.goals[1].shape_type = SHAPE_TRIANGLE;
    v_pkt.goals[1].is_detected = 1;
    v_pkt.goals[1].num_hypotheses = 1;
    v_pkt.goals[1].hypotheses[0].position_cam = {1.5f, 0.0f, 1.0f};
    v_pkt.goals[1].hypotheses[0].orientation_cam = {1.0f, 0.0f, 0.0f, 0.0f}; // yaw = 0.0
    v_pkt.goals[1].hypotheses[0].confidence = 1.0f;

    // Takeoff to PATH_FOLLOWING
    node.getEstimator().updateEstimates(v_pkt, 1.0);
    node.tick(current, dt); // Takeoff -> PATH_FOLLOWING
    node.tick(current, dt); // Executes PATH_FOLLOWING for Gate 1

    // Gate 1 closest end is X = 3.0 + 0.75 = 3.75.
    // Orthogonal traversal line moves in -X direction (from 3.75 through 3.0 to 2.25)
    EXPECT_NEAR(node.approach_dx, -1.0, 1e-3);
    EXPECT_NEAR(node.approach_dy, 0.0, 1e-3);

    // Run kinematic mock until Gate 1 is completed and Gate 2 is targeted
    int ticks = 0;
    while (node.current_seq_index == 0 && ticks < 200) {
        node.getEstimator().updateEstimates(v_pkt, 1.0 + ticks * dt);
        FlightCommand cmd = node.tick(current, dt);
        if (cmd.enable) {
            current.x = cmd.target_x;
            current.y = cmd.target_y;
            current.z = cmd.target_z;
            current.yaw = cmd.target_yaw;
        }
        ticks++;
    }

    EXPECT_EQ(node.current_seq_index, 1u);
    EXPECT_LE(current.x, 2.35); // Exited on the -X side of Gate 1

    // Now targeting Gate 2 (Triangle at X=1.5).
    // Drone is at X <= 2.35. Gate 2 endpoints are X=0.75 and X=2.25.
    // Closest end is X=2.25, so traversal proceeds along line towards X=0.75 (-X direction)
    EXPECT_NEAR(node.approach_dx, -1.0, 1e-3);
    EXPECT_NEAR(node.approach_dy, 0.0, 1e-3);
}

TEST(AutopilotTest, NonTargetGoalRepulsionZoneDeflection) {
    AutopilotNode node;

    // Mission sequence: Target is Square (shape 3)
    UICommandPacket cmd_pkt = {};
    cmd_pkt.msg_type = MSG_TYPE_UI_CMD;
    cmd_pkt.command = UI_CMD_START_MISSION;
    cmd_pkt.sequence_length = 1;
    cmd_pkt.goal_sequence[0] = SHAPE_SQUARE;
    cmd_pkt.end_action = MISSION_END_HOVER;
    node.handleCommand(cmd_pkt);

    // Drone position at takeoff
    Pose current = {0.0, 0.0, 1.0, 0, 0, 0, 0, 1.0};
    double dt = 0.05;

    // Target goal (Square) at (3.5, 0.0, 1.0), yaw = 0
    // Non-target obstacle goal (Circle) at (1.8, 0.05, 1.0), directly in the flight corridor!
    VisionPacket v_pkt = {};
    v_pkt.msg_type = MSG_TYPE_VISION;
    v_pkt.num_goals_reported = 2;

    v_pkt.goals[0].shape_type = SHAPE_CIRCLE; // Non-target obstacle
    v_pkt.goals[0].is_detected = 1;
    v_pkt.goals[0].num_hypotheses = 1;
    v_pkt.goals[0].hypotheses[0].position_cam = {1.8f, 0.05f, 1.0f};
    v_pkt.goals[0].hypotheses[0].orientation_cam = {1.0f, 0.0f, 0.0f, 0.0f};
    v_pkt.goals[0].hypotheses[0].confidence = 0.95f;

    v_pkt.goals[1].shape_type = SHAPE_SQUARE; // Target goal
    v_pkt.goals[1].is_detected = 1;
    v_pkt.goals[1].num_hypotheses = 1;
    v_pkt.goals[1].hypotheses[0].position_cam = {3.5f, 0.0f, 1.0f};
    v_pkt.goals[1].hypotheses[0].orientation_cam = {1.0f, 0.0f, 0.0f, 0.0f};
    v_pkt.goals[1].hypotheses[0].confidence = 0.95f;

    // Update estimates so both goals are known
    node.getEstimator().updateEstimates(v_pkt, 1.0);

    // First tick takeoff -> PATH_FOLLOWING
    node.tick(current, dt);

    // Place drone near the non-target obstacle: X = 1.3, Y = 0.0
    // Desired path without repulsion would be straight along Y = 0.0, which clips Circle at (1.8, 0.05)
    current.x = 1.3;
    current.y = 0.0;
    current.z = 1.0;

    // Even if Circle is now out of camera view (simulated by is_detected = 0 for Circle)
    v_pkt.goals[0].is_detected = 0;
    node.getEstimator().updateEstimates(v_pkt, 1.1);

    // Tick the node. Repulsion from Circle must actively deflect the commanded target in -Y
    FlightCommand cmd = node.tick(current, dt);
    EXPECT_TRUE(cmd.enable);

    // Commanded target must be deflected laterally away from Circle (Y < -0.15)
    EXPECT_LT(cmd.target_y, -0.15);

    // Verify distance from commanded waypoint to the obstacle center is safely outside the physical frame
    double dist_cmd_to_obs = std::hypot(cmd.target_x - 1.8, cmd.target_y - 0.05);
    EXPECT_GE(dist_cmd_to_obs, 0.50);
}

TEST(AutopilotTest, SideBySideGoalsReverseOrientationBackwardsTraversal) {
    AutopilotNode node;

    // Mission sequence: Circle (shape 1) -> Triangle (shape 2)
    UICommandPacket cmd_pkt = {};
    cmd_pkt.msg_type = MSG_TYPE_UI_CMD;
    cmd_pkt.command = UI_CMD_START_MISSION;
    cmd_pkt.sequence_length = 2;
    cmd_pkt.goal_sequence[0] = SHAPE_CIRCLE;
    cmd_pkt.goal_sequence[1] = SHAPE_TRIANGLE;
    cmd_pkt.end_action = MISSION_END_HOVER;
    node.handleCommand(cmd_pkt);

    // Drone position at takeoff
    Pose current = {0.0, -0.6, 1.0, 0, 0, 0, 0, 1.0};
    double dt = 0.05;

    // Two gates arranged side-by-side at X=2.5:
    // Gate 1 (Circle) at (2.5, -0.6, 1.0), yaw = 0.0 (normal +X)
    // Gate 2 (Triangle) at (2.5, +0.6, 1.0), yaw = 0.0 (normal +X)
    VisionPacket v_pkt = {};
    v_pkt.msg_type = MSG_TYPE_VISION;
    v_pkt.num_goals_reported = 2;

    v_pkt.goals[0].shape_type = SHAPE_CIRCLE;
    v_pkt.goals[0].is_detected = 1;
    v_pkt.goals[0].num_hypotheses = 1;
    v_pkt.goals[0].hypotheses[0].position_cam = {2.5f, -0.6f, 1.0f};
    v_pkt.goals[0].hypotheses[0].orientation_cam = {1.0f, 0.0f, 0.0f, 0.0f}; // yaw = 0.0
    v_pkt.goals[0].hypotheses[0].confidence = 0.98f;

    v_pkt.goals[1].shape_type = SHAPE_TRIANGLE;
    v_pkt.goals[1].is_detected = 1;
    v_pkt.goals[1].num_hypotheses = 1;
    v_pkt.goals[1].hypotheses[0].position_cam = {2.5f, 0.6f, 1.0f};
    v_pkt.goals[1].hypotheses[0].orientation_cam = {1.0f, 0.0f, 0.0f, 0.0f}; // yaw = 0.0
    v_pkt.goals[1].hypotheses[0].confidence = 0.98f;

    node.getEstimator().updateEstimates(v_pkt, 1.0);

    // Tick through takeoff into PATH_FOLLOWING
    node.tick(current, dt); // Takeoff -> PATH_FOLLOWING
    node.tick(current, dt); // Executes PATH_FOLLOWING for Gate 1

    // Gate 1 should be traversed in forward orientation (+X)
    EXPECT_EQ(node.current_seq_index, 0u);
    EXPECT_NEAR(node.approach_dx, 1.0, 1e-3);
    EXPECT_NEAR(node.approach_dy, 0.0, 1e-3);

    // Run kinematic loop through Gate 1 until Gate 1 is completed
    int ticks = 0;
    while (node.current_seq_index == 0 && ticks < 200) {
        node.getEstimator().updateEstimates(v_pkt, 1.0 + ticks * dt);
        FlightCommand cmd = node.tick(current, dt);
        if (cmd.enable) {
            current.x = cmd.target_x;
            current.y = cmd.target_y;
            current.z = cmd.target_z;
            current.yaw = cmd.target_yaw;
        }
        ticks++;
    }

    // Gate 1 is completed, now targeting Gate 2!
    EXPECT_EQ(node.current_seq_index, 1u);

    // The commanded entrance standoff for Gate 2 must be on the +X side (X = 2.5 - (-1.0)*0.75 = 3.25)
    FlightCommand cmd2 = node.tick(current, dt);
    EXPECT_TRUE(cmd2.enable);

    // Drone exited Gate 1 at X >= 3.0.
    // For side-by-side Gate 2, the autopilot MUST traverse backwards (-X)!
    EXPECT_NEAR(node.approach_dx, -1.0, 1e-3);
    EXPECT_NEAR(node.approach_dy, 0.0, 1e-3);
    EXPECT_GT(cmd2.target_x, 3.0); // Standoff is behind the gate (X > 3.0)
    EXPECT_NEAR(std::abs(cmd2.target_yaw), M_PI, 0.1); // Drone points backwards (-X) toward Gate 2!

    // Run kinematic loop through Gate 2 backwards
    ticks = 0;
    while (node.current_seq_index == 1 && ticks < 200) {
        node.getEstimator().updateEstimates(v_pkt, 2.0 + ticks * dt);
        FlightCommand cmd = node.tick(current, dt);
        if (cmd.enable) {
            current.x = cmd.target_x;
            current.y = cmd.target_y;
            current.z = cmd.target_z;
            current.yaw = cmd.target_yaw;
        }
        ticks++;
    }

    // Gate 2 completed backwards! Final position exited on the -X side (X <= 2.1)
    EXPECT_EQ(node.current_seq_index, 2u);
    EXPECT_LE(current.x, 2.1);
}

// 10. Verify Side-by-Side Traversal with Yawed Gate (Triangle at +30 degrees)
TEST(AutopilotTest, SideBySideYawedGateTraversalNormalToFace) {
    AutopilotNode node;

    UICommandPacket cmd_pkt = {};
    cmd_pkt.msg_type = MSG_TYPE_UI_CMD;
    cmd_pkt.command = UI_CMD_START_MISSION;
    cmd_pkt.sequence_length = 2;
    cmd_pkt.goal_sequence[0] = SHAPE_CIRCLE;
    cmd_pkt.goal_sequence[1] = SHAPE_TRIANGLE;
    cmd_pkt.end_action = MISSION_END_HOVER;
    node.handleCommand(cmd_pkt);

    Pose current = {0.0, -0.6, 1.0, 0, 0, 0, 0, 1.0};
    double dt = 0.05;

    // Gate 1 (Circle) at (2.5, -0.6, 1.0), yaw = 0.0
    // Gate 2 (Triangle) at (2.5, +0.6, 1.0), yaw = +30 deg (0.5236 rad)
    double tri_yaw = 30.0 * M_PI / 180.0;
    VisionPacket v_pkt = {};
    v_pkt.msg_type = MSG_TYPE_VISION;
    v_pkt.num_goals_reported = 2;

    v_pkt.goals[0].shape_type = SHAPE_CIRCLE;
    v_pkt.goals[0].is_detected = 1;
    v_pkt.goals[0].num_hypotheses = 1;
    v_pkt.goals[0].hypotheses[0].position_cam = {2.5f, -0.6f, 1.0f};
    v_pkt.goals[0].hypotheses[0].orientation_cam = {1.0f, 0.0f, 0.0f, 0.0f};
    v_pkt.goals[0].hypotheses[0].confidence = 0.98f;

    v_pkt.goals[1].shape_type = SHAPE_TRIANGLE;
    v_pkt.goals[1].is_detected = 1;
    v_pkt.goals[1].num_hypotheses = 1;
    v_pkt.goals[1].hypotheses[0].position_cam = {2.5f, 0.6f, 1.0f};
    v_pkt.goals[1].hypotheses[0].orientation_cam = {
        static_cast<float>(std::cos(tri_yaw * 0.5)),
        0.0f,
        0.0f,
        static_cast<float>(std::sin(tri_yaw * 0.5))
    };
    v_pkt.goals[1].hypotheses[0].confidence = 0.98f;

    node.getEstimator().updateEstimates(v_pkt, 1.0);

    // Takeoff to PATH_FOLLOWING
    node.tick(current, dt);
    node.tick(current, dt);

    // Complete Gate 1 in forward orientation (+X)
    int ticks = 0;
    while (node.current_seq_index == 0 && ticks < 200) {
        node.getEstimator().updateEstimates(v_pkt, 1.0 + ticks * dt);
        FlightCommand cmd = node.tick(current, dt);
        if (cmd.enable) {
            current.x = cmd.target_x;
            current.y = cmd.target_y;
            current.z = cmd.target_z;
            current.yaw = cmd.target_yaw;
        }
        ticks++;
    }

    EXPECT_EQ(node.current_seq_index, 1u);

    // Gate 2 (Triangle) approach must be reverse-oriented AND strictly along the yaw-ed normal (-cos(30), -sin(30))
    FlightCommand cmd2 = node.tick(current, dt);
    EXPECT_TRUE(cmd2.enable);

    double expected_nx = -std::cos(tri_yaw); // -0.8660
    double expected_ny = -std::sin(tri_yaw); // -0.5000
    EXPECT_NEAR(node.approach_dx, expected_nx, 1e-3);
    EXPECT_NEAR(node.approach_dy, expected_ny, 1e-3);

    // Target yaw should align directly with approach vector: atan2(-0.5, -0.866) ≈ -2.618 rad (-150 deg)
    double expected_yaw = std::atan2(expected_ny, expected_nx);
    EXPECT_NEAR(cmd2.target_yaw, expected_yaw, 1e-3);

    // Standoff is located along the normal corridor behind the gate: (X > 3.0)
    EXPECT_GT(cmd2.target_x, 3.0);
    EXPECT_GT(cmd2.target_y, 0.5);

    // Traverse Gate 2 backwards along the yaw-ed face normal
    ticks = 0;
    while (node.current_seq_index == 1 && ticks < 200) {
        node.getEstimator().updateEstimates(v_pkt, 2.0 + ticks * dt);
        FlightCommand cmd = node.tick(current, dt);
        if (cmd.enable) {
            current.x = cmd.target_x;
            current.y = cmd.target_y;
            current.z = cmd.target_z;
            current.yaw = cmd.target_yaw;
        }
        ticks++;
    }

    // Successfully completed yaw-ed Gate 2!
    EXPECT_EQ(node.current_seq_index, 2u);
    EXPECT_LE(current.x, 2.2);
}

// 11. Verify Drone Does Not Stall Under Lateral Offset, Follower Jitter, and APF Deflection
TEST(AutopilotTest, NoStallUnderLateralNoiseAndStandoffOffset) {
    AutopilotNode node;

    UICommandPacket cmd_pkt = {};
    cmd_pkt.msg_type = MSG_TYPE_UI_CMD;
    cmd_pkt.command = UI_CMD_START_MISSION;
    cmd_pkt.sequence_length = 1;
    cmd_pkt.goal_sequence[0] = SHAPE_CIRCLE;
    cmd_pkt.end_action = MISSION_END_HOVER;
    node.handleCommand(cmd_pkt);

    // Starting at takeoff position
    Pose current = {0.0, 0.0, 1.0, 0, 0, 0, 0, 1.0};
    double dt = 0.05;

    VisionPacket v_pkt = {};
    v_pkt.msg_type = MSG_TYPE_VISION;
    v_pkt.num_goals_reported = 1;
    v_pkt.goals[0].shape_type = SHAPE_CIRCLE;
    v_pkt.goals[0].is_detected = 1;
    v_pkt.goals[0].num_hypotheses = 1;
    v_pkt.goals[0].hypotheses[0].position_cam = {2.0f, 0.0f, 1.0f};
    v_pkt.goals[0].hypotheses[0].orientation_cam = {1.0f, 0.0f, 0.0f, 0.0f};
    v_pkt.goals[0].hypotheses[0].confidence = 0.98f;

    node.getEstimator().updateEstimates(v_pkt, 1.0);

    // Takeoff to PATH_FOLLOWING
    node.tick(current, dt);
    node.tick(current, dt);

    EXPECT_EQ(node.current_seq_index, 0u);

    // Simulate flight with persistent lateral offset of 0.08m and yaw offset of 0.15 rad
    // In old code, lat_err > 0.065 and dyaw > 0.12 would stall indefinitely in goal_phase 1!
    int ticks = 0;
    while (node.current_seq_index == 0 && ticks < 150) {
        node.getEstimator().updateEstimates(v_pkt, 1.0 + ticks * dt);
        FlightCommand cmd = node.tick(current, dt);
        if (cmd.enable) {
            // Apply commanded position with persistent simulated tracking disturbance
            current.x = cmd.target_x;
            current.y = cmd.target_y + 0.08; // 8cm persistent lateral disturbance
            current.z = cmd.target_z;
            current.yaw = cmd.target_yaw + 0.15; // 0.15 rad (8.6 deg) persistent heading disturbance
        }
        ticks++;
    }

    // Under new progressive watchdog, the drone punches through and finishes without stalling!
    EXPECT_EQ(node.current_seq_index, 1u);
    EXPECT_LT(ticks, 120);
}

// 12. Verify Side-by-Side Traversal when Gate Measurement Inverts Yaw (Viewed From Behind)
TEST(AutopilotTest, SideBySideGateWithInvertedYawFromBehindDoesNotFlipCorridor) {
    AutopilotNode node;

    UICommandPacket cmd_pkt = {};
    cmd_pkt.msg_type = MSG_TYPE_UI_CMD;
    cmd_pkt.command = UI_CMD_START_MISSION;
    cmd_pkt.sequence_length = 2;
    cmd_pkt.goal_sequence[0] = SHAPE_CIRCLE;
    cmd_pkt.goal_sequence[1] = SHAPE_TRIANGLE;
    cmd_pkt.end_action = MISSION_END_HOVER;
    node.handleCommand(cmd_pkt);

    Pose current = {0.0, -0.6, 1.0, 0, 0, 0, 0, 1.0};
    double dt = 0.05;

    // Gate 1 (Circle) at (2.5, -0.6, 1.0)
    // Gate 2 (Triangle) at (2.5, +0.6, 1.0)
    VisionPacket v_pkt = {};
    v_pkt.msg_type = MSG_TYPE_VISION;
    v_pkt.num_goals_reported = 2;

    v_pkt.goals[0].shape_type = SHAPE_CIRCLE;
    v_pkt.goals[0].is_detected = 1;
    v_pkt.goals[0].num_hypotheses = 1;
    v_pkt.goals[0].hypotheses[0].position_cam = {2.5f, -0.6f, 1.0f};
    v_pkt.goals[0].hypotheses[0].orientation_cam = {1.0f, 0.0f, 0.0f, 0.0f}; // yaw = 0.0
    v_pkt.goals[0].hypotheses[0].confidence = 0.98f;

    v_pkt.goals[1].shape_type = SHAPE_TRIANGLE;
    v_pkt.goals[1].is_detected = 1;
    v_pkt.goals[1].num_hypotheses = 1;
    v_pkt.goals[1].hypotheses[0].position_cam = {2.5f, 0.6f, 1.0f};
    v_pkt.goals[1].hypotheses[0].orientation_cam = {1.0f, 0.0f, 0.0f, 0.0f}; // yaw = 0.0
    v_pkt.goals[1].hypotheses[0].confidence = 0.98f;

    node.getEstimator().updateEstimates(v_pkt, 1.0);

    // Takeoff to PATH_FOLLOWING
    node.tick(current, dt);
    node.tick(current, dt);

    // Complete Gate 1 in forward orientation (+X)
    int ticks = 0;
    while (node.current_seq_index == 0 && ticks < 200) {
        node.getEstimator().updateEstimates(v_pkt, 1.0 + ticks * dt);
        FlightCommand cmd = node.tick(current, dt);
        if (cmd.enable) {
            current.x = cmd.target_x;
            current.y = cmd.target_y;
            current.z = cmd.target_z;
            current.yaw = cmd.target_yaw;
        }
        ticks++;
    }

    EXPECT_EQ(node.current_seq_index, 1u);

    // Now drone is behind the gates (X > 3.0), looking backwards.
    // Invert the reported yaw for Gate 2 to pi (opposite surface normal):
    v_pkt.goals[1].hypotheses[0].orientation_cam = {0.0f, 0.0f, 0.0f, 1.0f}; // yaw = pi

    // Run ticks through Gate 2 backwards:
    ticks = 0;
    while (node.current_seq_index == 1 && ticks < 200) {
        node.getEstimator().updateEstimates(v_pkt, 2.0 + ticks * dt);
        FlightCommand cmd = node.tick(current, dt);
        // Approach corridor MUST remain negative X (-1.0) and never flip back to +X!
        EXPECT_LT(node.approach_dx, -0.5);
        if (cmd.enable) {
            current.x = cmd.target_x;
            current.y = cmd.target_y;
            current.z = cmd.target_z;
            current.yaw = cmd.target_yaw;
        }
        ticks++;
    }

    // Gate 2 must complete backwards and exit at X <= 2.1
    EXPECT_EQ(node.current_seq_index, 2u);
    EXPECT_LE(current.x, 2.1);
}

// 13. Verify UdpTelemetryLogger JSON construction and transmission
TEST(AutopilotTest, UdpTelemetryLoggerJsonSerialization) {
    int rx_sock = socket(AF_INET, SOCK_DGRAM, 0);
    struct sockaddr_in rx_addr;
    memset(&rx_addr, 0, sizeof(rx_addr));
    rx_addr.sin_family = AF_INET;
    rx_addr.sin_port = htons(24557);
    rx_addr.sin_addr.s_addr = INADDR_ANY;
    bind(rx_sock, (struct sockaddr *)&rx_addr, sizeof(rx_addr));

    struct timeval tv;
    tv.tv_sec = 0; tv.tv_usec = 100000;
    setsockopt(rx_sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    UdpTelemetryLogger logger("127.0.0.1", 24557);
    logger.log("state", 3);
    logger.log("altitude", 1.25);
    logger.log("mode", "MISSION");
    logger.flush();

    char buffer[512] = {0};
    struct sockaddr_in from;
    socklen_t from_len = sizeof(from);
    int n = recvfrom(rx_sock, buffer, sizeof(buffer) - 1, 0, (struct sockaddr *)&from, &from_len);
    EXPECT_GT(n, 0);

    if (n > 0) {
        std::string json_str(buffer, n);
        EXPECT_NE(json_str.find("\"state\":3"), std::string::npos);
        EXPECT_NE(json_str.find("\"mode\":\"MISSION\""), std::string::npos);
        EXPECT_NE(json_str.find("\"altitude\":"), std::string::npos);
    }

    close(rx_sock);
}

// 14. Verify Thread Safety of getCurrentPose() under high-frequency writes
TEST(AutopilotTest, ConcurrentPoseAccessorThreadSafety) {
    AutopilotNode node;
    std::atomic<bool> stop_flag{false};

    // Background writer thread rapidly updating telemetry
    std::thread writer([&]() {
        for (int i = 0; i < 2000 && !stop_flag.load(); ++i) {
            Pose p{};
            double val = static_cast<double>(i) * 0.1;
            p.x = val;
            p.y = -val; // Invariant: x == -y
            p.z = 1.0;
            p.confidence = 1.0;
            node.updateTelemetry(p);
            std::this_thread::yield();
        }
    });

    // Reader thread reading current pose and verifying invariant
    int reads_performed = 0;
    for (int i = 0; i < 2000; ++i) {
        Pose p = node.getCurrentPose();
        // Under torn read, x and y might come from different iterations
        if (p.confidence > 0.0) {
            EXPECT_NEAR(p.x, -p.y, 1e-4);
            reads_performed++;
        }
        std::this_thread::yield();
    }

    stop_flag.store(true);
    writer.join();
    EXPECT_GT(reads_performed, 0);
}

// 15. Verify Multi-Threaded Atomic Perception Counters
TEST(AutopilotTest, PerceptionAtomicCountersThreadSafety) {
    AutopilotNode node;
    node.perception.resetCounts();

    const int num_threads = 4;
    const int increments_per_thread = 500;
    std::vector<std::thread> threads;

    for (int t = 0; t < num_threads; ++t) {
        threads.emplace_back([&]() {
            for (int i = 0; i < increments_per_thread; ++i) {
                node.tags_received_count.fetch_add(1, std::memory_order_relaxed);
                node.tags_forwarded_count.fetch_add(1, std::memory_order_relaxed);
            }
        });
    }

    for (auto& th : threads) {
        th.join();
    }

    EXPECT_EQ(node.tags_received_count.load(), static_cast<uint32_t>(num_threads * increments_per_thread));
    EXPECT_EQ(node.tags_forwarded_count.load(), static_cast<uint32_t>(num_threads * increments_per_thread));
}

// 16. Verify Unsurveyed Tags Are Filtered and NOT Forwarded to FCU
TEST(AutopilotTest, UnsurveyedTagForwardingRejection) {
    AutopilotNode node;
    node.perception.resetCounts();

    // Verify tag 1 is registered from surveyed_tags.json
    EXPECT_TRUE(node.perception.hasSurveyedTag(1));
    // Verify tag 999 is NOT registered
    EXPECT_FALSE(node.perception.hasSurveyedTag(999));

    VisionPacket pkt{};
    pkt.msg_type = MSG_TYPE_VISION;
    pkt.num_tags_detected = 2;
    pkt.timestamp_ns = 2000000;

    // Surveyed Tag 1
    pkt.tags[0].tag_id = 1;
    pkt.tags[0].is_valid = 1;
    pkt.tags[0].camera_pos_world = {1.0f, -0.8f, 0.4f};
    pkt.tags[0].camera_att_world = {1.0f, 0.0f, 0.0f, 0.0f};
    pkt.tags[0].confidence = 0.95f;

    // Unsurveyed Tag 999
    pkt.tags[1].tag_id = 999;
    pkt.tags[1].is_valid = 1;
    pkt.tags[1].camera_pos_world = {9.9f, 9.9f, 9.9f};
    pkt.tags[1].camera_att_world = {1.0f, 0.0f, 0.0f, 0.0f};
    pkt.tags[1].confidence = 0.50f;

    node.handleVisionPacket(pkt, 1.0);

    // Both tags received
    EXPECT_EQ(node.tags_received_count.load(), 2u);
    // Only surveyed tag verified and forwarded
    EXPECT_EQ(node.surveyed_tags_verified_count_.load(), 1u);
    EXPECT_EQ(node.tags_forwarded_count.load(), 1u);
    EXPECT_EQ(node.last_tag_measurement.tag_id, 1u);
}

// 17. Verify MAVLink Protocol NED Altitude Inversion
TEST(AutopilotTest, MavlinkNedAltitudeCoordinateInversion) {
    TagMeasurement tag{};
    tag.tag_id = 1;
    tag.is_valid = 1;
    tag.camera_pos_world = {2.0f, 3.0f, 1.75f}; // Altitude +1.75m
    tag.camera_att_world = {1.0f, 0.0f, 0.0f, 0.0f};

    MavlinkVisionPositionEstimate est = tag_to_mavlink_vision_position(tag, 1000);
    EXPECT_FLOAT_EQ(est.x, 2.0f);
    EXPECT_FLOAT_EQ(est.y, 3.0f);
    // In MAVLink NED: Down is positive Z, so +1.75m altitude MUST map to -1.75m Z
    EXPECT_FLOAT_EQ(est.z, -1.75f);
}

// 18. Verify 3D Attitude Compounding in Perception Coordinator
TEST(AutopilotTest, PerceptionAttitudeCompounding) {
    PerceptionCoordinator coord;

    VisionPacket pkt{};
    pkt.msg_type = MSG_TYPE_VISION;
    pkt.num_goals_reported = 1;
    pkt.goals[0].shape_type = SHAPE_CIRCLE;
    pkt.goals[0].is_detected = 1;
    pkt.goals[0].num_hypotheses = 1;
    pkt.goals[0].hypotheses[0].position_cam = {0.0f, 0.0f, 2.0f}; // 2m in front
    // Camera reports yaw of 90 deg (pi/2)
    pkt.goals[0].hypotheses[0].orientation_cam = {
        static_cast<float>(std::cos(M_PI / 4.0)),
        0.0f,
        0.0f,
        static_cast<float>(std::sin(M_PI / 4.0))
    };

    // Drone pose: at (1, 1, 1) facing yaw = 0
    Pose cur{1.0, 1.0, 1.0, 0, 0, 0, 0, 1.0};
    VisionPacket transformed = coord.transformVisionGoals(pkt, cur);

    EXPECT_EQ(transformed.goals[0].is_detected, 1);
    // Compound orientation quaternion must remain normalized
    Quatf q = transformed.goals[0].hypotheses[0].orientation_cam;
    float norm = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    EXPECT_NEAR(norm, 1.0f, 1e-4);
}

// 18b. Verify Identity Vision Orientation Preserves Orthogonal World Prior
// When vision reports identity orientation (planar gate detection without 3D solvePnP),
// PerceptionCoordinator must NOT compound with drone heading. The gate's world orientation
// must remain orthogonal to the arena coordinates (Quatf{1, 0, 0, 0}, yaw = 0.0),
// preventing oblique approach angles.
TEST(AutopilotTest, PerceptionIdentityOrientationPreservesOrthogonalWorldPrior) {
    PerceptionCoordinator coord;

    VisionPacket pkt{};
    pkt.msg_type = MSG_TYPE_VISION;
    pkt.num_goals_reported = 1;
    pkt.goals[0].shape_type = SHAPE_CIRCLE;
    pkt.goals[0].is_detected = 1;
    pkt.goals[0].num_hypotheses = 1;
    pkt.goals[0].hypotheses[0].position_cam = {0.0f, 0.0f, 2.0f}; // 2m in front
    pkt.goals[0].hypotheses[0].orientation_cam = {1.0f, 0.0f, 0.0f, 0.0f}; // identity

    // Drone pose: rotated diagonally at yaw = -27.5 deg (-0.48 rad)
    Pose cur{0.0, 0.0, 1.0, 0, 0, -0.48, 0, 1.0};
    VisionPacket transformed = coord.transformVisionGoals(pkt, cur);

    EXPECT_EQ(transformed.goals[0].is_detected, 1);
    Quatf q = transformed.goals[0].hypotheses[0].orientation_cam;
    // Orientation must remain orthogonal (identity), NOT rotated to -27.5 deg
    EXPECT_NEAR(q.w, 1.0f, 1e-4);
    EXPECT_NEAR(q.x, 0.0f, 1e-4);
    EXPECT_NEAR(q.y, 0.0f, 1e-4);
    EXPECT_NEAR(q.z, 0.0f, 1e-4);
}

// 19. Verify Side-by-Side 3-Gate Mission (Circle -> Triangle -> Square)
// When Gate 2 times out and is re-detected from behind with inverted visual yaw,
// the corridor must NOT flip, Gate 2 must be traversed exactly once in the correct orientation,
// and Gate 3 must be entered cleanly without clipping the rim.
TEST(AutopilotTest, SideBySideTimeoutReobservationSinglePassCleanTraversal) {
    AutopilotNode node;

    UICommandPacket cmd_pkt = {};
    cmd_pkt.msg_type = MSG_TYPE_UI_CMD;
    cmd_pkt.command = UI_CMD_START_MISSION;
    cmd_pkt.sequence_length = 3;
    cmd_pkt.goal_sequence[0] = SHAPE_CIRCLE;
    cmd_pkt.goal_sequence[1] = SHAPE_TRIANGLE;
    cmd_pkt.goal_sequence[2] = SHAPE_SQUARE;
    cmd_pkt.end_action = MISSION_END_LAND;
    node.handleCommand(cmd_pkt);

    Pose current = {0.0, -1.3, 1.0, 0, 0, 0, 0, 1.0};
    double dt = 0.05;

    // All 3 gates at X=2.5, yaw = 0.0:
    // Gate 1 (Circle):   (2.5, -1.3, 1.0)
    // Gate 2 (Triangle): (2.5,  0.0, 1.0)
    // Gate 3 (Square):   (2.5,  1.3, 1.0)
    VisionPacket v_pkt = {};
    v_pkt.msg_type = MSG_TYPE_VISION;
    v_pkt.num_goals_reported = 3;

    v_pkt.goals[0].shape_type = SHAPE_CIRCLE;
    v_pkt.goals[0].is_detected = 1;
    v_pkt.goals[0].num_hypotheses = 1;
    v_pkt.goals[0].hypotheses[0].position_cam = {2.5f, -1.3f, 1.0f};
    v_pkt.goals[0].hypotheses[0].orientation_cam = {1.0f, 0.0f, 0.0f, 0.0f};
    v_pkt.goals[0].hypotheses[0].confidence = 0.98f;

    v_pkt.goals[1].shape_type = SHAPE_TRIANGLE;
    v_pkt.goals[1].is_detected = 1;
    v_pkt.goals[1].num_hypotheses = 1;
    v_pkt.goals[1].hypotheses[0].position_cam = {2.5f, 0.0f, 1.0f};
    v_pkt.goals[1].hypotheses[0].orientation_cam = {1.0f, 0.0f, 0.0f, 0.0f};
    v_pkt.goals[1].hypotheses[0].confidence = 0.98f;

    v_pkt.goals[2].shape_type = SHAPE_SQUARE;
    v_pkt.goals[2].is_detected = 1;
    v_pkt.goals[2].num_hypotheses = 1;
    v_pkt.goals[2].hypotheses[0].position_cam = {2.5f, 1.3f, 1.0f};
    v_pkt.goals[2].hypotheses[0].orientation_cam = {1.0f, 0.0f, 0.0f, 0.0f};
    v_pkt.goals[2].hypotheses[0].confidence = 0.98f;

    // Initial detection at takeoff (t = 1.0)
    node.getEstimator().updateEstimates(v_pkt, 1.0);

    // Takeoff to PATH_FOLLOWING
    node.tick(current, dt);
    node.tick(current, dt);

    // Complete Gate 1 forward (+X)
    int ticks = 0;
    while (node.current_seq_index == 0 && ticks < 200) {
        node.getEstimator().updateEstimates(v_pkt, 1.0 + ticks * dt);
        FlightCommand cmd = node.tick(current, dt);
        if (cmd.enable) {
            current.x = cmd.target_x;
            current.y = cmd.target_y;
            current.z = cmd.target_z;
            current.yaw = cmd.target_yaw;
        }
        ticks++;
    }

    EXPECT_EQ(node.current_seq_index, 1u);
    EXPECT_GT(current.x, 3.0); // Exited Gate 1 at X > 3.0

    // Advance time by 3.0s so Gate 2 estimator entry times out (t = 5.0)
    // When looking at Gate 2 from behind, vision reports opposite yaw (pi)
    VisionPacket v_behind = v_pkt;
    v_behind.goals[1].hypotheses[0].orientation_cam = {0.0f, 0.0f, 0.0f, 1.0f}; // yaw = pi

    // Run kinematic loop through Gate 2 backwards (-X traversal)
    int triangle_pass_count = 0;
    bool was_in_triangle_zone = false;
    ticks = 0;
    while (node.current_seq_index == 1 && ticks < 250) {
        node.getEstimator().updateEstimates(v_behind, 5.0 + ticks * dt);
        FlightCommand cmd = node.tick(current, dt);

        // Corridor must remain locked in -X direction
        EXPECT_LT(node.approach_dx, -0.5);

        // Check if drone passes through Gate 2 aperture (X in [2.35, 2.65] and Y in [-0.2, 0.2])
        bool in_zone = (std::abs(current.x - 2.5) < 0.15 && std::abs(current.y - 0.0) < 0.25);
        if (in_zone && !was_in_triangle_zone) {
            triangle_pass_count++;
        }
        was_in_triangle_zone = in_zone;

        if (cmd.enable) {
            current.x = cmd.target_x;
            current.y = cmd.target_y;
            current.z = cmd.target_z;
            current.yaw = cmd.target_yaw;
        }
        ticks++;
    }

    // Gate 2 completed!
    EXPECT_EQ(node.current_seq_index, 2u);
    // CRITICAL: Gate 2 must have been traversed EXACTLY ONCE, never twice!
    EXPECT_EQ(triangle_pass_count, 1);
    // Drone must have exited on the -X side (X <= 2.1)
    EXPECT_LE(current.x, 2.1);

    // Now targeting Gate 3 (Square). Approach must be from front (+X traversal, approach_dx = +1.0)
    FlightCommand cmd_sq = node.tick(current, dt);
    EXPECT_GT(node.approach_dx, 0.5); // Must enter from front (+X)!
    EXPECT_LT(cmd_sq.target_x, 2.0);   // Entrance standoff is in front (X < 2.0)

    // Complete Gate 3 forward (+X)
    ticks = 0;
    while (node.current_seq_index == 2 && ticks < 250) {
        node.getEstimator().updateEstimates(v_pkt, 10.0 + ticks * dt);
        FlightCommand cmd = node.tick(current, dt);
        if (cmd.enable) {
            current.x = cmd.target_x;
            current.y = cmd.target_y;
            current.z = cmd.target_z;
            current.yaw = cmd.target_yaw;
        }
        ticks++;
    }

    // Mission sequence fully completed!
    EXPECT_EQ(node.current_seq_index, 3u);
    EXPECT_GT(current.x, 3.0); // Exited Gate 3 on +X side
}

// 20. Verify Oblique Drone Headings with Planar Vision Packets Maintain Orthogonal Approach Corridors
// When a drone approaches gates while rotated at non-zero headings (e.g. -27.5 deg towards Gate 1,
// +120 deg turning towards Gate 2), vision delivers packets with identity orientation.
// The autopilot must route through handleVisionPacket, maintain orthogonal corridor normals (+-1, 0, 0),
// and place entrance/exit standoffs without angular skew.
TEST(AutopilotTest, ObliqueDroneHeadingWithPlanarVisionMaintainsOrthogonalCorridor) {
    AutopilotNode node;

    UICommandPacket cmd_pkt = {};
    cmd_pkt.msg_type = MSG_TYPE_UI_CMD;
    cmd_pkt.command = UI_CMD_START_MISSION;
    cmd_pkt.sequence_length = 3;
    cmd_pkt.goal_sequence[0] = SHAPE_CIRCLE;
    cmd_pkt.goal_sequence[1] = SHAPE_TRIANGLE;
    cmd_pkt.goal_sequence[2] = SHAPE_SQUARE;
    cmd_pkt.end_action = MISSION_END_LAND;
    node.handleCommand(cmd_pkt);

    // Drone begins at (0.0, 0.0, 1.0) with yaw = -0.48 rad (-27.5 deg) looking towards Gate 1 at (2.5, -1.3, 1.0)
    Pose current = {0.0, 0.0, 1.0, 0.0, 0.0, -0.48, 0.0, 1.0};
    double dt = 0.05;

    // Helper lambda to construct a VisionPacket in camera frame from world gate coordinates
    auto makeVisionPacket = [](const Pose& drone, const std::vector<std::pair<uint8_t, Pose>>& gates) {
        VisionPacket pkt = {};
        pkt.msg_type = MSG_TYPE_VISION;
        pkt.num_goals_reported = static_cast<uint8_t>(gates.size());

        double cy = std::cos(drone.yaw), sy = std::sin(drone.yaw);
        // Camera mount offset: 0.18m forward
        double cam_x = drone.x + cy * 0.18;
        double cam_y = drone.y + sy * 0.18;
        double cam_z = drone.z + 0.04;

        for (size_t i = 0; i < gates.size(); ++i) {
            pkt.goals[i].shape_type = gates[i].first;
            pkt.goals[i].is_detected = 1;
            pkt.goals[i].num_hypotheses = 1;

            double dx = gates[i].second.x - cam_x;
            double dy = gates[i].second.y - cam_y;
            double dz = gates[i].second.z - cam_z;

            // Project to camera frame (forward = +Z_cam, right = +X_cam, down = +Y_cam)
            double fwd = dx * cy + dy * sy;
            double right = dx * sy - dy * cy;
            double down = -dz;

            pkt.goals[i].hypotheses[0].position_cam = {
                static_cast<float>(right),
                static_cast<float>(down),
                static_cast<float>(fwd)
            };
            // Planar gate detection has identity orientation in camera frame
            pkt.goals[i].hypotheses[0].orientation_cam = {1.0f, 0.0f, 0.0f, 0.0f};
            pkt.goals[i].hypotheses[0].confidence = 0.98f;
        }
        return pkt;
    };

    std::vector<std::pair<uint8_t, Pose>> world_gates = {
        {SHAPE_CIRCLE,   {2.5, -1.3, 1.0, 0, 0, 0.0, 0, 1.0}},
        {SHAPE_TRIANGLE, {2.5,  0.0, 1.0, 0, 0, 0.0, 0, 1.0}},
        {SHAPE_SQUARE,   {2.5,  1.3, 1.0, 0, 0, 0.0, 0, 1.0}}
    };

    double t = 1.0;
    // Tick once to initialize node telemetry at takeoff position
    node.tick(current, dt);

    // Deliver first vision packet through handleVisionPacket
    node.handleVisionPacket(makeVisionPacket(current, world_gates), t);

    // Transition TAKEOFF -> PATH_FOLLOWING
    node.tick(current, dt);

    EXPECT_EQ(node.current_seq_index, 0u);
    // Gate 1 approach corridor MUST be strictly along +X (dx = 1.0, dy = 0.0) despite drone facing -27.5 deg
    EXPECT_NEAR(node.approach_dx, 1.0, 0.02);
    EXPECT_NEAR(node.approach_dy, 0.0, 0.02);

    // Tracked goal yaw must remain 0.0, NOT pulled to -27.5 deg
    TrackedGoal g1;
    EXPECT_TRUE(node.getEstimator().getLastKnownEstimate(SHAPE_CIRCLE, g1));
    EXPECT_NEAR(g1.pose.yaw, 0.0, 0.02);
    EXPECT_NEAR(g1.pose.x, 2.5, 0.05);
    EXPECT_NEAR(g1.pose.y, -1.3, 0.05);

    // Standoff point must be at x = 1.75, y = -1.3
    EXPECT_NEAR(node.active_orthogonal_path_.entry_point.x, 1.75, 0.05);
    EXPECT_NEAR(node.active_orthogonal_path_.entry_point.y, -1.3, 0.05);

    // Fly through Gate 1 along the orthogonal corridor
    int ticks = 0;
    while (node.current_seq_index == 0 && ticks < 200) {
        t += dt;
        node.handleVisionPacket(makeVisionPacket(current, world_gates), t);
        FlightCommand cmd = node.tick(current, dt);
        if (cmd.enable) {
            current.x = cmd.target_x;
            current.y = cmd.target_y;
            current.z = cmd.target_z;
            current.yaw = cmd.target_yaw;
        }
        ticks++;
    }

    EXPECT_EQ(node.current_seq_index, 1u);
    EXPECT_GT(current.x, 3.0); // Exited Gate 1 on +X side

    // Now turning towards Gate 2 (Triangle) from (3.25, -1.3). Drone turns towards +120 deg
    current.yaw = 2.094; // +120 deg (facing Gate 2 at (2.5, 0.0))
    node.updateTelemetry(current);
    t += dt;
    node.handleVisionPacket(makeVisionPacket(current, world_gates), t);

    FlightCommand cmd2 = node.tick(current, dt);
    EXPECT_TRUE(cmd2.enable);

    // Gate 2 approach corridor MUST be strictly along -X (dx = -1.0, dy = 0.0)
    EXPECT_NEAR(node.approach_dx, -1.0, 0.02);
    EXPECT_NEAR(node.approach_dy, 0.0, 0.02);

    // Gate 2 tracked yaw must remain 0.0 despite drone facing +120 deg
    TrackedGoal g2;
    EXPECT_TRUE(node.getEstimator().getLastKnownEstimate(SHAPE_TRIANGLE, g2));
    EXPECT_NEAR(g2.pose.yaw, 0.0, 0.02);

    // Gate 2 entrance standoff must be behind the gate at x = 3.25, y = 0.0
    EXPECT_NEAR(node.active_orthogonal_path_.entry_point.x, 3.25, 0.05);
    EXPECT_NEAR(node.active_orthogonal_path_.entry_point.y, 0.0, 0.05);

    // Fly through Gate 2 in reverse (-X)
    ticks = 0;
    while (node.current_seq_index == 1 && ticks < 250) {
        t += dt;
        node.handleVisionPacket(makeVisionPacket(current, world_gates), t);
        FlightCommand cmd = node.tick(current, dt);
        if (cmd.enable) {
            current.x = cmd.target_x;
            current.y = cmd.target_y;
            current.z = cmd.target_z;
            current.yaw = cmd.target_yaw;
        }
        ticks++;
    }

    EXPECT_EQ(node.current_seq_index, 2u);
    EXPECT_LT(current.x, 2.0); // Exited Gate 2 on -X side

    // Now targeting Gate 3 (Square). Drone is at (1.75, 0.0) facing +X
    current.yaw = 0.0;
    node.updateTelemetry(current);
    t += dt;
    node.handleVisionPacket(makeVisionPacket(current, world_gates), t);
    FlightCommand cmd3 = node.tick(current, dt);
    EXPECT_TRUE(cmd3.enable);

    // Gate 3 approach corridor MUST be along +X (dx = 1.0, dy = 0.0)
    EXPECT_NEAR(node.approach_dx, 1.0, 0.02);
    EXPECT_NEAR(node.approach_dy, 0.0, 0.02);
    EXPECT_NEAR(node.active_orthogonal_path_.entry_point.x, 1.75, 0.05);
    EXPECT_NEAR(node.active_orthogonal_path_.entry_point.y, 1.3, 0.05);

    // Fly through Gate 3 forward (+X)
    ticks = 0;
    while (node.current_seq_index == 2 && ticks < 250) {
        t += dt;
        node.handleVisionPacket(makeVisionPacket(current, world_gates), t);
        FlightCommand cmd = node.tick(current, dt);
        if (cmd.enable) {
            current.x = cmd.target_x;
            current.y = cmd.target_y;
            current.z = cmd.target_z;
            current.yaw = cmd.target_yaw;
        }
        ticks++;
    }

    EXPECT_EQ(node.current_seq_index, 3u);
    EXPECT_GT(current.x, 3.0); // Exited Gate 3 on +X side
}

// 21. Verify Negative Measurement Invalidates Stale Goal Hypotheses In Camera Frustum
TEST(AutopilotTest, NegativeMeasurementInvalidatesStaleGoalInFrustum) {
    AutopilotNode node;
    UICommandPacket cmd_pkt = {};
    cmd_pkt.msg_type = MSG_TYPE_UI_CMD;
    cmd_pkt.command = UI_CMD_START_MISSION;
    cmd_pkt.sequence_length = 1;
    cmd_pkt.goal_sequence[0] = SHAPE_CIRCLE;
    cmd_pkt.end_action = MISSION_END_LAND;
    node.handleCommand(cmd_pkt);

    Pose current = {0.0, 0.0, 1.0, 0, 0, 0, 0, 1.0};
    double dt = 0.05;
    node.tick(current, dt);

    // Initial vision packet: Circle gate reported at (2.0, 0.0, 1.0)
    VisionPacket init_pkt = {};
    init_pkt.msg_type = MSG_TYPE_VISION;
    init_pkt.num_goals_reported = 1;
    init_pkt.goals[0].shape_type = SHAPE_CIRCLE;
    init_pkt.goals[0].is_detected = 1;
    init_pkt.goals[0].num_hypotheses = 1;
    init_pkt.goals[0].hypotheses[0].position_cam = {0.0f, 0.0f, 1.82f}; // Camera is at x=0.18, gate at x=2.0
    init_pkt.goals[0].hypotheses[0].orientation_cam = {1.0f, 0.0f, 0.0f, 0.0f};
    init_pkt.goals[0].hypotheses[0].confidence = 0.95f;

    node.handleVisionPacket(init_pkt, 1.0);

    // Verify estimator has Circle in memory
    TrackedGoal tg;
    EXPECT_TRUE(node.getEstimator().getLastKnownEstimate(SHAPE_CIRCLE, tg));
    EXPECT_NEAR(tg.pose.x, 2.0, 0.10);

    // Drone moves forward to (0.5, 0.0, 1.0) looking directly at (2.0, 0.0, 1.0)
    current.x = 0.5;
    current.yaw = 0.0; // Pointed straight along +X
    node.updateTelemetry(current);

    // Send empty vision packets (gate is missing/absent from expected location)
    VisionPacket empty_pkt = {};
    empty_pkt.msg_type = MSG_TYPE_VISION;
    empty_pkt.num_goals_reported = 0;

    // Below confirmation threshold (e.g. 5 frames) -> still in memory
    for (int i = 0; i < 5; ++i) {
        node.handleVisionPacket(empty_pkt, 1.1 + i * dt);
        node.tick(current, dt);
    }
    EXPECT_TRUE(node.getEstimator().getLastKnownEstimate(SHAPE_CIRCLE, tg));

    // Exceed confirmation threshold (10+ frames of unobstructed negative observations)
    for (int i = 5; i < 15; ++i) {
        node.handleVisionPacket(empty_pkt, 1.1 + i * dt);
        node.tick(current, dt);
    }

    // CRITICAL: Negative measurement has confirmed gate is NOT there!
    // Stale estimate must be invalidated and cleared!
    EXPECT_FALSE(node.getEstimator().getLastKnownEstimate(SHAPE_CIRCLE, tg));
    EXPECT_EQ(node.getState(), FlightState::FLIGHT_STATE_GOAL_SEEK);

    // Region (2.0, 0.0) must be recorded as surveyed empty
    EXPECT_TRUE(node.getNegativeSurveyTracker().isRegionSurveyed(2.0, 0.0));
}

// 22. Verify Goal-Seek Mode Avoids Searching Surveyed Space and Explores Unsurveyed Regions
TEST(AutopilotTest, GoalSeekModeNavigatesToUnsurveyedSpaceWhenTargetMissing) {
    AutopilotNode node;
    UICommandPacket cmd_pkt = {};
    cmd_pkt.msg_type = MSG_TYPE_UI_CMD;
    cmd_pkt.command = UI_CMD_START_MISSION;
    cmd_pkt.sequence_length = 1;
    cmd_pkt.goal_sequence[0] = SHAPE_TRIANGLE;
    cmd_pkt.end_action = MISSION_END_LAND;
    node.handleCommand(cmd_pkt);

    Pose current = {0.5, 0.0, 1.0, 0, 0, 0, 0, 1.0};
    double dt = 0.05;
    node.tick(current, dt); // Takeoff -> PATH_FOLLOWING / GOAL_SEEK

    // Explicitly mark (2.0, 0.0) as already surveyed empty
    node.getNegativeSurveyTracker().markRegionSurveyed(2.0, 0.0, 1.0, 0.80);
    EXPECT_TRUE(node.getNegativeSurveyTracker().isRegionSurveyed(2.0, 0.0));

    // Initial 60 ticks in GOAL_SEEK: sweeps local vantage point (0.5, 0.0)
    for (int i = 0; i < 60; ++i) {
        FlightCommand cmd = node.tick(current, dt);
        EXPECT_TRUE(cmd.enable);
        EXPECT_NEAR(cmd.target_x, 0.5, 0.10);
    }

    // Local area (0.5, 0.0) is now also marked surveyed
    EXPECT_TRUE(node.getNegativeSurveyTracker().isRegionSurveyed(0.5, 0.0));

    // Ticks > 60: Goal-seek must now navigate to an UNSURVEYED sector,
    // avoiding the already-surveyed spot at (2.0, 0.0)!
    FlightCommand cmd_seek = node.tick(current, dt);
    EXPECT_TRUE(cmd_seek.enable);

    // Must NOT target the surveyed empty spot at (2.0, 0.0)
    bool targeted_surveyed_spot = (std::abs(cmd_seek.target_x - 2.0) < 0.20 &&
                                   std::abs(cmd_seek.target_y - 0.0) < 0.20);
    EXPECT_FALSE(targeted_surveyed_spot);

    // Target must be set to an unsurveyed flank or forward waypoint (e.g. Y != 0 or X != 2.0 with Y == 0)
    EXPECT_TRUE(std::abs(cmd_seek.target_y) > 0.5 || cmd_seek.target_x > 2.5);
}

// 23. Verify Losing Tracking Out in Arena Does Not Return to (0, 0) / Launchpad
TEST(AutopilotTest, GoalSeekOutInArenaDoesNotReturnToLaunchpad) {
    AutopilotNode node;
    UICommandPacket cmd_pkt = {};
    cmd_pkt.msg_type = MSG_TYPE_UI_CMD;
    cmd_pkt.command = UI_CMD_START_MISSION;
    cmd_pkt.sequence_length = 1;
    cmd_pkt.goal_sequence[0] = SHAPE_TRIANGLE;
    cmd_pkt.end_action = MISSION_END_LAND;
    node.handleCommand(cmd_pkt);

    // Takeoff at origin, then place drone out in the arena near x = 1.4
    Pose origin{0.0, 0.0, 1.0, 0, 0, 0, 0, 1.0};
    double dt = 0.05;
    node.tick(origin, dt);

    // 1. Heartbeats (VISION_ERR_CAMERA_TIMEOUT) and close-up misses (<0.85m) must not erase tracked gate
    Pose near_gate{1.85, 0.0, 1.0, 0, 0, 0, 0, 1.0};
    node.updateTelemetry(near_gate);
    VisionPacket gate_pkt{};
    gate_pkt.msg_type = MSG_TYPE_VISION;
    gate_pkt.num_goals_reported = 1;
    gate_pkt.goals[0].shape_type = SHAPE_TRIANGLE;
    gate_pkt.goals[0].is_detected = 1;
    gate_pkt.goals[0].num_hypotheses = 1;
    gate_pkt.goals[0].hypotheses[0].position_cam = {0.0f, 0.0f, 0.47f}; // cam@2.03 -> gate@2.50 (0.65m from drone)
    gate_pkt.goals[0].hypotheses[0].orientation_cam = {1.0f, 0.0f, 0.0f, 0.0f};
    gate_pkt.goals[0].hypotheses[0].confidence = 0.95f;
    node.handleVisionPacket(gate_pkt, 1.0);

    VisionPacket hb_pkt{};
    hb_pkt.msg_type = MSG_TYPE_VISION;
    hb_pkt.error_state = VISION_ERR_CAMERA_TIMEOUT;
    for (int i = 0; i < 15; ++i) {
        node.handleVisionPacket(hb_pkt, 1.1 + i * dt);
    }
    TrackedGoal tg;
    EXPECT_TRUE(node.getEstimator().getLastKnownEstimate(SHAPE_TRIANGLE, tg));

    // 2. When gate is genuinely cleared while out in arena (x > 1.0), GOAL_SEEK must search
    //    arena sectors rather than flying backward toward (0.5, 0.0) / launchpad.
    node.getEstimator().clearGoal(SHAPE_TRIANGLE);
    node.getNegativeSurveyTracker().markRegionSurveyed(2.0, 0.0, 1.0, 0.80);
    Pose arena_pose{1.4, 0.0, 1.0, 0, 0, 0, 0, 1.0};
    for (int i = 0; i < 65; ++i) {
        FlightCommand cmd = node.tick(arena_pose, dt);
        EXPECT_TRUE(cmd.enable);
        if (i >= 60) {
            EXPECT_GT(cmd.target_x, 1.4);
        }
    }
}

// 24. Verify GOAL_SEEK detours cleanly around known non-target gates both when transiting
//     to a distant stale goal standoff and when seeking unsurveyed sectors.
TEST(AutopilotTest, GoalSeekDetoursAroundOtherGates) {
    AutopilotNode node;
    UICommandPacket cmd_pkt = {};
    cmd_pkt.msg_type = MSG_TYPE_UI_CMD;
    cmd_pkt.command = UI_CMD_START_MISSION;
    cmd_pkt.sequence_length = 2;
    cmd_pkt.goal_sequence[0] = SHAPE_SQUARE;
    cmd_pkt.goal_sequence[1] = SHAPE_CIRCLE;
    cmd_pkt.end_action = MISSION_END_HOVER;
    node.handleCommand(cmd_pkt);

    double dt = 0.05;
    Pose cur = {0.0, -0.60, 0.95, 0, 0, 0, 0, 1.0};

    // Known Triangle at (0.80, 0.00) directly between cur and Square standoff (1.55, 0.60)
    VisionPacket v_pkt = {};
    v_pkt.msg_type = MSG_TYPE_VISION;
    v_pkt.num_goals_reported = 2;
    v_pkt.goals[0].shape_type = SHAPE_TRIANGLE;
    v_pkt.goals[0].is_detected = 1;
    v_pkt.goals[0].num_hypotheses = 1;
    v_pkt.goals[0].hypotheses[0].position_cam = {0.80f, 0.00f, 0.95f};
    v_pkt.goals[0].hypotheses[0].orientation_cam = {1.0f, 0.0f, 0.0f, 0.0f};
    v_pkt.goals[0].hypotheses[0].confidence = 0.95f;

    v_pkt.goals[1].shape_type = SHAPE_SQUARE;
    v_pkt.goals[1].is_detected = 1;
    v_pkt.goals[1].num_hypotheses = 1;
    v_pkt.goals[1].hypotheses[0].position_cam = {0.80f, 0.60f, 0.95f};
    v_pkt.goals[1].hypotheses[0].orientation_cam = {1.0f, 0.0f, 0.0f, 0.0f};
    v_pkt.goals[1].hypotheses[0].confidence = 0.95f;

    node.getEstimator().updateEstimates(v_pkt, 1.0);
    node.tick(cur, dt); // Takeoff -> PATH_FOLLOWING

    // Lose active detection of Square so Autopilot enters GOAL_SEEK stale transit toward Square
    v_pkt.goals[1].is_detected = 0;
    node.getEstimator().updateEstimates(v_pkt, 1.2);
    // Walk cur from (0.05, -0.60) -> segment to (1.55, 0.60) passes directly over Triangle (0.80, 0.00)
    cur.x = 0.05;
    cur.y = -0.60;
    for (int i = 0; i < 40; ++i) {
        FlightCommand cmd = node.tick(cur, dt);
        EXPECT_TRUE(cmd.enable);
        double dx = cmd.target_x - cur.x;
        double dy = cmd.target_y - cur.y;
        double d = std::hypot(dx, dy);
        if (d > 1e-4) {
            cur.x += std::min(d, 0.08) * (dx / d);
            cur.y += std::min(d, 0.08) * (dy / d);
        }
        // Must never enter Triangle's 0.45m frame exclusion zone while transiting
        EXPECT_GE(std::hypot(cur.x - 0.80, cur.y - 0.00), 0.45);
    }

    // Also verify missing-target GOAL_SEEK (seek_ticks > 60) avoids Triangle when flying to unsurveyed waypoints
    node.getEstimator().clearGoal(SHAPE_SQUARE);
    Pose search_start = {0.0, 0.0, 0.95, 0, 0, 0, 0, 1.0};
    for (int i = 0; i < 85; ++i) {
        FlightCommand cmd = node.tick(search_start, dt);
        double dx = cmd.target_x - search_start.x;
        double dy = cmd.target_y - search_start.y;
        double d = std::hypot(dx, dy);
        if (d > 1e-4) {
            search_start.x += std::min(d, 0.08) * (dx / d);
            search_start.y += std::min(d, 0.08) * (dy / d);
        }
        EXPECT_GE(std::hypot(search_start.x - 0.80, search_start.y - 0.00), 0.45);
    }
}


namespace {

constexpr double kControlPeriod = 0.05;
const Pose kAirbornePose{0.3, -0.2, 1.0, 0.0, 0.0, 0.25, 0.0, 1.0};

void sendOperatorCommand(AutopilotNode& node, uint8_t command) {
    UICommandPacket packet{};
    packet.msg_type = MSG_TYPE_UI_CMD;
    packet.command = command;
    node.handleCommand(packet);
}

void startAuditMission(AutopilotNode& node, uint8_t end_action,
                       uint8_t target_shape = SHAPE_NONE, float hover_timeout = 0.0f) {
    UICommandPacket packet{};
    packet.msg_type = MSG_TYPE_UI_CMD;
    packet.command = UI_CMD_START_MISSION;
    packet.end_action = end_action;
    packet.hover_timeout_s = hover_timeout;
    if (target_shape != SHAPE_NONE) {
        packet.sequence_length = 1;
        packet.goal_sequence[0] = target_shape;
    }
    node.handleCommand(packet);
    node.tick(kAirbornePose, kControlPeriod);
}

VisionPacket circleObservation() {
    VisionPacket packet{};
    packet.msg_type = MSG_TYPE_VISION;
    packet.num_goals_reported = 1;
    auto& goal = packet.goals[0];
    goal.shape_type = SHAPE_CIRCLE;
    goal.is_detected = 1;
    goal.num_hypotheses = 1;
    goal.hypotheses[0].position_cam = {0.0f, 0.0f, 1.82f};
    goal.hypotheses[0].orientation_cam = {1.0f, 0.0f, 0.0f, 0.0f};
    goal.hypotheses[0].confidence = 0.95f;
    return packet;
}

}  // namespace

TEST(AutopilotAuditRegression, MissionCompletionKeepsFlightControlEnabled) {
    for (const auto end_action : {MISSION_END_HOVER, MISSION_END_LAND}) {
        SCOPED_TRACE(static_cast<int>(end_action));
        AutopilotNode node;
        startAuditMission(node, end_action);
        ASSERT_EQ(node.getState(), FlightState::FLIGHT_STATE_PATH_FOLLOWING);

        const auto command = node.tick(kAirbornePose, kControlPeriod);

        EXPECT_EQ(node.getState(), end_action == MISSION_END_HOVER
            ? FlightState::FLIGHT_STATE_HOVER_WAIT : FlightState::FLIGHT_STATE_LANDING);
        EXPECT_TRUE(command.enable) << "A disabled command requests forced disarm";
        EXPECT_FALSE(command.estop);
        EXPECT_GT(command.target_z, 0.0);
    }
}

TEST(AutopilotAuditRegression, LandRequestCannotOverrideEmergencyStop) {
    AutopilotNode node;
    startAuditMission(node, MISSION_END_HOVER, SHAPE_CIRCLE);
    sendOperatorCommand(node, UI_CMD_ESTOP);
    ASSERT_TRUE(node.tick(kAirbornePose, kControlPeriod).estop);

    sendOperatorCommand(node, UI_CMD_LAND_NOW);
    const auto command = node.tick(kAirbornePose, kControlPeriod);

    EXPECT_EQ(node.getState(), FlightState::FLIGHT_STATE_ESTOP_TRIPPED);
    EXPECT_TRUE(command.estop);
    EXPECT_FALSE(command.enable);
}

TEST(AutopilotAuditRegression, VisionInvalidationWaitsForMissionStateLock) {
    using namespace std::chrono_literals;
    AutopilotNode node;
    startAuditMission(node, MISSION_END_HOVER, SHAPE_CIRCLE);
    node.handleVisionPacket(circleObservation(), 1.0);
    TrackedGoal goal{};
    ASSERT_TRUE(node.getEstimator().getLastKnownEstimate(SHAPE_CIRCLE, goal));

    VisionPacket empty_frame{};
    empty_frame.msg_type = MSG_TYPE_VISION;
    std::unique_lock<std::mutex> mission_lock(node.cmd_mutex);
    std::promise<void> worker_started;
    auto started = worker_started.get_future();
    auto vision = std::async(std::launch::async, [&] {
        worker_started.set_value();
        for (int frame = 0; frame < 15; ++frame) {
            node.handleVisionPacket(empty_frame, 1.1 + frame * kControlPeriod);
        }
    });
    started.wait();
    const auto result_while_locked = vision.wait_for(100ms);
    const auto state_while_locked = node.getState();
    mission_lock.unlock();
    vision.get();

    EXPECT_EQ(result_while_locked, std::future_status::timeout);
    EXPECT_EQ(state_while_locked, FlightState::FLIGHT_STATE_PATH_FOLLOWING);
    EXPECT_EQ(node.getState(), FlightState::FLIGHT_STATE_GOAL_SEEK);
}

TEST(AutopilotAuditRegression, FcuWatchdogTripsWhenPositionStopsDespiteOtherTraffic) {
    using namespace std::chrono_literals;
    AutopilotNode node;
    auto& dispatcher = node.fcu.getDispatcher();
    MavlinkLocalPositionNed position{};
    position.z = -1.0f;
    dispatcher.dispatchLocalPositionNed(position);
    node.enableFcuWatchdog(true, 0.1);
    startAuditMission(node, MISSION_END_HOVER, SHAPE_CIRCLE);
    ASSERT_EQ(node.getState(), FlightState::FLIGHT_STATE_PATH_FOLLOWING);

    std::this_thread::sleep_for(120ms);
    dispatcher.dispatchAttitude(MavlinkAttitude{});
    MavlinkHeartbeat heartbeat{};
    heartbeat.mavlink_version = 3;
    uint8_t bytes[128]{};
    const auto size = mavlink_encode_packet(
        bytes, sizeof(bytes), 1, 1, 1, MAVLINK_MSG_ID_HEARTBEAT,
        MAVLINK_CRC_EXTRA_HEARTBEAT, &heartbeat, sizeof(heartbeat));
    ASSERT_GT(size, 0u);
    ASSERT_TRUE(dispatcher.dispatchPacket(bytes, size));

    EXPECT_TRUE(node.tick(dispatcher.getTelemetry().current_pose, kControlPeriod).estop);
}

TEST(AutopilotAuditRegression, VisionGoalCountMustFitPacketCapacity) {
    AutopilotNode node;
    startAuditMission(node, MISSION_END_HOVER, SHAPE_CIRCLE);
    auto frame = circleObservation();
    frame.num_goals_reported = std::size(frame.goals) + 1;

    node.handleVisionPacket(frame, 1.0);

    TrackedGoal goal{};
    EXPECT_FALSE(node.getEstimator().getLastKnownEstimate(SHAPE_CIRCLE, goal))
        << "An invalid goal count must reject the frame before any goals are applied";
}

TEST(AutopilotAuditRegression, ArmedStateDoesNotRequestDisarm) {
    AutopilotNode node;
    struct Socket {
        int fd = socket(AF_INET, SOCK_DGRAM, 0);
        ~Socket() { if (fd >= 0) close(fd); }
    } receiver;
    ASSERT_GE(receiver.fd, 0);
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    address.sin_port = htons(node.fcu.getChannel().getRemotePort());
    ASSERT_EQ(bind(receiver.fd, reinterpret_cast<sockaddr*>(&address), sizeof(address)), 0);
    const timeval timeout{0, 100000};
    ASSERT_EQ(setsockopt(receiver.fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)), 0);
    ASSERT_TRUE(node.fcu.getChannel().openChannel());

    sendOperatorCommand(node, UI_CMD_ARM);
    ASSERT_EQ(node.getState(), FlightState::FLIGHT_STATE_ARMED);
    node.fcu.sendFlightCommand(node.tick(Pose{}, kControlPeriod));

    uint8_t bytes[256]{};
    for (;;) {
        const auto size = recv(receiver.fd, bytes, sizeof(bytes), 0);
        if (size < 0) {
            EXPECT_TRUE(errno == EAGAIN || errno == EWOULDBLOCK);
            break;
        }
        uint32_t id = 0;
        const uint8_t* payload = nullptr;
        uint8_t payload_size = 0;
        ASSERT_TRUE(MavlinkPacketCodec::verifyAndExtract(bytes, size, id, payload, payload_size));
        if (id == MAVLINK_MSG_ID_COMMAND_LONG) {
            ASSERT_GE(payload_size, sizeof(MavlinkCommandLong) - 3);
            MavlinkCommandLong command{};
            std::memcpy(&command, payload, std::min<size_t>(payload_size, sizeof(command)));
            EXPECT_FALSE(command.command == MAV_CMD_COMPONENT_ARM_DISARM && command.param1 == 0.0f)
                << "The flight controller received a disarm command after ARM";
        }
    }
}

TEST(AutopilotAuditRegression, SecondPauseHoldsTheLatestPosition) {
    AutopilotNode node;
    startAuditMission(node, MISSION_END_HOVER, SHAPE_CIRCLE);
    sendOperatorCommand(node, UI_CMD_PAUSE_MISSION);
    const auto first_hold = node.tick(kAirbornePose, kControlPeriod);
    ASSERT_DOUBLE_EQ(first_hold.target_x, kAirbornePose.x);
    sendOperatorCommand(node, UI_CMD_RESUME_MISSION);

    Pose moved = kAirbornePose;
    moved.x += 0.7;
    moved.y += 0.3;
    node.tick(moved, kControlPeriod);
    sendOperatorCommand(node, UI_CMD_PAUSE_MISSION);
    const auto second_hold = node.tick(moved, kControlPeriod);

    ASSERT_EQ(node.getState(), FlightState::FLIGHT_STATE_HOVER_WAIT);
    EXPECT_DOUBLE_EQ(second_hold.target_x, moved.x);
    EXPECT_DOUBLE_EQ(second_hold.target_y, moved.y);
}

TEST(AutopilotAuditRegression, TerminalHoverTimeoutTransitionsToLanding) {
    using namespace std::chrono_literals;
    AutopilotNode node;
    startAuditMission(node, MISSION_END_HOVER, SHAPE_NONE, 0.05f);
    node.tick(kAirbornePose, kControlPeriod);
    ASSERT_EQ(node.getState(), FlightState::FLIGHT_STATE_HOVER_WAIT);

    std::this_thread::sleep_for(60ms);
    for (int tick = 0; tick < 3; ++tick) {
        node.tick(kAirbornePose, kControlPeriod);
    }

    EXPECT_EQ(node.getState(), FlightState::FLIGHT_STATE_LANDING);
}
