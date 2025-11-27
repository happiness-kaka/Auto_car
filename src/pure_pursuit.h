#pragma once

#include <cstddef>
#include <optional>
#include <vector>

typedef struct {
    double x;
    double y;
    double yaw;  // radians
} Pose2D;

typedef struct {
    double x;
    double y;
} Waypoint;

// Implements a simple pure-pursuit path tracking controller.
class PurePursuitController {
public:
    PurePursuitController(double wheelbase, double lookahead_distance, double max_steering_rad);

    void setLookaheadDistance(double lookahead_distance);
    void setMaxSteering(double max_steering_rad);

    // Computes the steering angle that drives the vehicle toward the
    // first waypoint at least lookahead_distance away from the current pose.
    // If no such waypoint exists, zero steering is returned.
    double computeSteering(const Pose2D &pose,
                           const std::vector<Waypoint> &path,
                           std::size_t start_index = 0) const;

private:
    double wheelbase_;
    double lookahead_;
    double max_steer_;

    std::optional<Waypoint> findLookaheadPoint(const Pose2D &pose,
                                               const std::vector<Waypoint> &path,
                                               std::size_t start_index) const;

    static double clamp(double value, double min_value, double max_value);
};

