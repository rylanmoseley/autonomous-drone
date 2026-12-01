#include "obstacle_avoidance_potential_field.h"
#include <cmath>
#include <algorithm>

bool ObstacleAvoidancePotentialField::checkSegmentExclusionIntersection(
    const Pose& p1,
    const Pose& p2,
    const std::vector<Obstacle>& obstacles,
    double exclusion_radius) const {

    double seg_dx = p2.x - p1.x;
    double seg_dy = p2.y - p1.y;
    double seg_dz = p2.z - p1.z;
    double seg_len_sq = seg_dx * seg_dx + seg_dy * seg_dy;

    for (const auto& obs : obstacles) {
        double d_p2 = std::hypot(p2.x - obs.x, p2.y - obs.y);
        if (p2.z <= obs.z + 0.35 && d_p2 < exclusion_radius) {
            return true;
        }

        if (seg_len_sq > 1e-4) {
            double t = ((obs.x - p1.x) * seg_dx + (obs.y - p1.y) * seg_dy) / seg_len_sq;
            if (t > 0.05 && t <= 1.0) {
                double proj_x = p1.x + t * seg_dx;
                double proj_y = p1.y + t * seg_dy;
                double proj_z = p1.z + t * seg_dz;
                if (proj_z <= obs.z + 0.35) {
                    double dist_to_seg = std::hypot(proj_x - obs.x, proj_y - obs.y);
                    if (dist_to_seg < exclusion_radius) {
                        return true;
                    }
                }
            }
        }
    }
    return false;
}

void ObstacleAvoidancePotentialField::computeObstacleRepulsion(
    const Pose& current_pose,
    const std::vector<Obstacle>& obstacles,
    double des_vx,
    double des_vy,
    double& out_apf_vx,
    double& out_apf_vy,
    double& out_offset_x,
    double& out_offset_y,
    double r_nogo,
    double r_influence) const {

    out_apf_vx = 0.0;
    out_apf_vy = 0.0;
    out_offset_x = 0.0;
    out_offset_y = 0.0;

    for (const auto& obs : obstacles) {
        if (current_pose.z > obs.z + 0.40) continue;

        double dx = current_pose.x - obs.x;
        double dy = current_pose.y - obs.y;
        double dist_2d = std::hypot(dx, dy);

        if (dist_2d >= r_influence) continue;

        if (dist_2d < 0.01) {
            dx = 1.0; dy = 0.0; dist_2d = 1.0;
        }

        double pen = (r_influence - dist_2d) / (r_influence - r_nogo);
        pen = std::max(0.0, std::min(2.5, pen));

        double ux = dx / dist_2d;
        double uy = dy / dist_2d;

        double cross = dx * des_vy - dy * des_vx;
        double side = (std::abs(cross) > 1e-3) ? ((cross >= 0.0) ? 1.0 : -1.0) : ((dy >= 0.0) ? 1.0 : -1.0);

        double vx = -side * uy;
        double vy = side * ux;

        double dir_x = ux * 0.70 + vx * 0.70;
        double dir_y = uy * 0.70 + vy * 0.70;
        double dir_norm = std::hypot(dir_x, dir_y);
        if (dir_norm > 1e-4) {
            dir_x /= dir_norm;
            dir_y /= dir_norm;
        }

        out_apf_vx += dir_x * pen * 2.5;
        out_apf_vy += dir_y * pen * 2.5;
        out_offset_x += dir_x * pen * 0.45;
        out_offset_y += dir_y * pen * 0.45;
    }

    double tot_off = std::hypot(out_offset_x, out_offset_y);
    if (tot_off > 1.2) {
        out_offset_x = (out_offset_x / tot_off) * 1.2;
        out_offset_y = (out_offset_y / tot_off) * 1.2;
    }
}

ObstacleAvoidancePotentialField::SafeTransitPlan ObstacleAvoidancePotentialField::computeSafeTransitTarget(
    const Pose& current_pose,
    const Pose& desired_target,
    const std::vector<Obstacle>& obstacles,
    double r_nogo,
    double r_influence,
    double r_bypass) const {

    SafeTransitPlan plan{};
    plan.target_pose = desired_target;

    double des_vx = desired_target.x - current_pose.x;
    double des_vy = desired_target.y - current_pose.y;
    double off_x = 0.0, off_y = 0.0;
    computeObstacleRepulsion(current_pose, obstacles, des_vx, des_vy,
                             plan.apf_vx, plan.apf_vy, off_x, off_y, r_nogo, r_influence);

    // Check if the straight segment [current_pose -> desired_target] intersects any obstacle exclusion cylinder.
    double seg_len_sq = des_vx * des_vx + des_vy * des_vy;
    const Obstacle* blocking_obs = nullptr;
    double earliest_t = 2.0;

    if (seg_len_sq > 1e-4) {
        for (const auto& obs : obstacles) {
            if (std::min(current_pose.z, desired_target.z) > obs.z + 0.40) continue;
            double t = ((obs.x - current_pose.x) * des_vx + (obs.y - current_pose.y) * des_vy) / seg_len_sq;
            double t_clamped = std::max(0.0, std::min(1.0, t));
            double px = current_pose.x + t_clamped * des_vx;
            double py = current_pose.y + t_clamped * des_vy;
            double d_seg = std::hypot(px - obs.x, py - obs.y);
            if (d_seg < r_nogo && t < earliest_t && t >= -0.05) {
                earliest_t = t;
                blocking_obs = &obs;
            }
        }
    }

    if (blocking_obs != nullptr) {
        double seg_len = std::sqrt(seg_len_sq);
        double seg_ux = des_vx / seg_len;
        double seg_uy = des_vy / seg_len;

        // Current offset direction from blocking obstacle for side-continuity preference
        double cur_dx = current_pose.x - blocking_obs->x;
        double cur_dy = current_pose.y - blocking_obs->y;
        double cur_d = std::hypot(cur_dx, cur_dy);

        static constexpr double kRelAngles[] = {
             M_PI / 3.0,  -M_PI / 3.0,
             M_PI * 0.50, -M_PI * 0.50,
             M_PI * 0.25, -M_PI * 0.25,
             M_PI * 0.75, -M_PI * 0.75,
             M_PI * 0.85, -M_PI * 0.85,
             0.0
        };
        double base_ang = std::atan2(seg_uy, seg_ux);

        auto search_bypass_candidates = [&](double min_obs_dist, double min_seg_dist) -> bool {
            bool found = false;
            double best_cost = 1e9;
            Pose best_cand = desired_target;

            // Search around the blocking obstacle first, then outer flanks of neighbor obstacles
            // so tightly spaced side-by-side gates still admit a wide cluster detour.
            std::vector<const Obstacle*> anchors;
            anchors.push_back(blocking_obs);
            for (const auto& obs : obstacles) {
                if (&obs != blocking_obs) anchors.push_back(&obs);
            }

            for (const Obstacle* anchor : anchors) {
                for (double rel : kRelAngles) {
                    double ang = base_ang + rel;
                    Pose cand = desired_target;
                    cand.x = anchor->x + r_bypass * std::cos(ang);
                    cand.y = anchor->y + r_bypass * std::sin(ang);

                    bool cand_clear = true;
                    for (const auto& obs : obstacles) {
                        if (std::min(current_pose.z, cand.z) > obs.z + 0.40) continue;
                        if (std::hypot(cand.x - obs.x, cand.y - obs.y) < min_obs_dist) {
                            cand_clear = false;
                            break;
                        }
                    }
                    if (!cand_clear) continue;

                    bool seg_clear = true;
                    double c_dx = cand.x - current_pose.x;
                    double c_dy = cand.y - current_pose.y;
                    double c_len_sq = c_dx * c_dx + c_dy * c_dy;
                    if (c_len_sq > 1e-4) {
                        for (const auto& obs : obstacles) {
                            if (std::min(current_pose.z, cand.z) > obs.z + 0.40) continue;
                            double t = ((obs.x - current_pose.x) * c_dx + (obs.y - current_pose.y) * c_dy) / c_len_sq;
                            if (t > 0.05 && t <= 1.0) {
                                double px = current_pose.x + t * c_dx;
                                double py = current_pose.y + t * c_dy;
                                if (std::hypot(px - obs.x, py - obs.y) < min_seg_dist) {
                                    seg_clear = false;
                                    break;
                                }
                            }
                        }
                    }
                    if (!seg_clear) continue;

                    double cost = std::hypot(cand.x - current_pose.x, cand.y - current_pose.y)
                                + std::hypot(desired_target.x - cand.x, desired_target.y - cand.y);
                    if (!checkSegmentExclusionIntersection(cand, desired_target, obstacles, min_seg_dist)) {
                        cost -= 0.45;
                    }
                    if (cur_d > 0.02) {
                        double perp_x = -seg_uy, perp_y = seg_ux;
                        double cand_lat = ((cand.x - blocking_obs->x) * perp_x + (cand.y - blocking_obs->y) * perp_y) / r_bypass;
                        double cur_lat = (cur_dx * perp_x + cur_dy * perp_y) / cur_d;
                        cost -= 0.20 * cand_lat * cur_lat;
                    }
                    if (!found || cost < best_cost) {
                        found = true;
                        best_cost = cost;
                        best_cand = cand;
                    }
                }
                if (found && anchor == blocking_obs) break;
            }

            if (found) {
                plan.target_pose.x = best_cand.x + 0.35 * off_x;
                plan.target_pose.y = best_cand.y + 0.35 * off_y;
                plan.is_bypass_active = true;
            }
            return found;
        };

        if (search_bypass_candidates(r_nogo, r_nogo - 0.04)) {
            return plan;
        }
        // Fallback for tightly packed multi-gate rows (<0.65m spacing): use physical rim clearance (0.44m)
        double r_phys = std::min(r_nogo, 0.44);
        if (search_bypass_candidates(r_phys, r_phys - 0.02)) {
            return plan;
        }
        // Last-resort safety hold on the current side of blocking_obs so we never fly straight through it
        if (cur_d > 0.02) {
            plan.target_pose.x = blocking_obs->x + (cur_dx / cur_d) * std::max(r_bypass, cur_d) + off_x;
            plan.target_pose.y = blocking_obs->y + (cur_dy / cur_d) * std::max(r_bypass, cur_d) + off_y;
            plan.is_bypass_active = true;
            return plan;
        }
    }

    plan.target_pose.x += off_x;
    plan.target_pose.y += off_y;
    return plan;
}
