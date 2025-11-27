#pragma once

#include <Eigen/Dense>

// Represents the lateral state for a simple bicycle model.
// e_y: lateral error (m)
// e_psi: heading error (rad)
// v: forward speed (m/s)
struct LateralState {
    double e_y;
    double e_psi;
    double v;
};

// Linear quadratic regulator for lateral control of a bicycle model.
class LQRController {
public:
    LQRController(double dt, double wheelbase, double q_y, double q_psi, double r_delta);

    // Computes a steering command (rad) that minimizes the quadratic cost.
    double computeSteering(const LateralState &state) const;

private:
    double dt_;
    double wheelbase_;
    Eigen::Matrix2d Q_;
    Eigen::Matrix<double, 1, 1> R_;
    Eigen::Matrix<double, 1, 2> K_;

    Eigen::Matrix2d solveDARE(const Eigen::Matrix2d &A, const Eigen::Matrix<double, 2, 1> &B) const;
};

