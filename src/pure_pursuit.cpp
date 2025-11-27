#include "pure_pursuit.h"

#include <cmath>

PurePursuitController::PurePursuitController(double wheelbase, double lookahead_distance, double max_steering_rad)
    : wheelbase_(wheelbase), lookahead_(lookahead_distance), max_steer_(max_steering_rad) {}

void PurePursuitController::setLookaheadDistance(double lookahead_distance) {
    lookahead_ = lookahead_distance;
}

void PurePursuitController::setMaxSteering(double max_steering_rad) {
    max_steer_ = max_steering_rad;
}

std::optional<Waypoint> PurePursuitController::findLookaheadPoint(const Pose2D &pose,
                                                                  const std::vector<Waypoint> &path,
                                                                  std::size_t start_index) const {
    const double target_distance_sq = lookahead_ * lookahead_;
    for (std::size_t i = start_index; i < path.size(); ++i) {
        const double dx = path[i].x - pose.x;
        const double dy = path[i].y - pose.y;
        const double dist_sq = dx * dx + dy * dy;
        if (dist_sq >= target_distance_sq) {
            return path[i];
        }
    }
    return std::nullopt;
}

double PurePursuitController::computeSteering(const Pose2D &pose,
                                              const std::vector<Waypoint> &path,
                                              std::size_t start_index) const {
    if (path.empty()) {
        return 0.0;
    }

    auto lookahead_point = findLookaheadPoint(pose, path, start_index);
    if (!lookahead_point.has_value()) {
        return 0.0;
    }

    // Transform the lookahead point to the vehicle coordinate frame
    const double dx = lookahead_point->x - pose.x;
    const double dy = lookahead_point->y - pose.y;
    const double sin_yaw = std::sin(pose.yaw);
    const double cos_yaw = std::cos(pose.yaw);
    const double local_x = cos_yaw * dx + sin_yaw * dy;
    const double local_y = -sin_yaw * dx + cos_yaw * dy;

    if (local_x <= 0.0) {
        // The lookahead point is behind the vehicle; steer straight.
        return 0.0;
    }

    const double curvature = 2.0 * local_y / (lookahead_ * lookahead_);
    const double steering = std::atan(curvature * wheelbase_);

    return clamp(steering, -max_steer_, max_steer_);
}

double PurePursuitController::clamp(double value, double min_value, double max_value) {
    if (value < min_value) {
        return min_value;
    }
    if (value > max_value) {
        return max_value;
    }
    return value;
}

