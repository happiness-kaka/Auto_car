#include "lqr_controller.h"

#include <cmath>

LQRController::LQRController(double dt, double wheelbase, double q_y, double q_psi, double r_delta)
    : dt_(dt), wheelbase_(wheelbase) {
    Q_ << q_y, 0.0,
           0.0, q_psi;
    R_(0, 0) = r_delta;

    // Initialize with nominal velocity to compute an initial gain.
    LateralState nominal_state{0.0, 0.0, 5.0};
    computeSteering(nominal_state);
}

double LQRController::computeSteering(const LateralState &state) const {
    // Linearized lateral bicycle model for small angles.
    // x = [e_y, e_psi]
    Eigen::Matrix2d A;
    A << 1.0, state.v * dt_,
         0.0, 1.0;
    Eigen::Matrix<double, 2, 1> B;
    B << 0.0,
         state.v * dt_ / wheelbase_;

    // Solve discrete algebraic Riccati equation iteratively.
    Eigen::Matrix2d P = solveDARE(A, B);
    Eigen::Matrix<double, 1, 2> K = (R_ + B.transpose() * P * B).inverse() * (B.transpose() * P * A);

    // Feedback control law u = -Kx
    Eigen::Matrix<double, 2, 1> x;
    x << state.e_y, state.e_psi;
    double steering = -(K * x)(0, 0);

    // Store gain for optional inspection.
    const_cast<Eigen::Matrix<double, 1, 2> &>(K_) = K;
    return steering;
}

Eigen::Matrix2d LQRController::solveDARE(const Eigen::Matrix2d &A, const Eigen::Matrix<double, 2, 1> &B) const {
    Eigen::Matrix2d P = Q_;
    const int max_iterations = 150;
    const double tolerance = 1e-6;

    for (int i = 0; i < max_iterations; ++i) {
        Eigen::Matrix2d P_next = A.transpose() * P * A -
                                 A.transpose() * P * B * (R_ + B.transpose() * P * B).inverse() *
                                     B.transpose() * P * A +
                                 Q_;

        double diff = (P_next - P).cwiseAbs().maxCoeff();
        P = P_next;
        if (diff < tolerance) {
            break;
        }
    }

    return P;
}

