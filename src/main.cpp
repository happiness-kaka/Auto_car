#include <iostream>
#include <vector>

#include "lqr_controller.h"
#include "pure_pursuit.h"

int main() {
    // Demonstration of pure-pursuit controller.
    std::vector<Waypoint> path{{0.0, 0.0}, {5.0, 0.0}, {10.0, 2.0}, {15.0, 2.0}};
    Pose2D pose{2.0, -0.5, 0.1};
    PurePursuitController pure_pursuit(/*wheelbase*/ 2.8, /*lookahead*/ 2.5, /*max steering*/ 0.6);
    double pp_steering = pure_pursuit.computeSteering(pose, path);
    std::cout << "Pure pursuit steering (rad): " << pp_steering << std::endl;

    // Demonstration of LQR controller for lateral stabilization.
    LQRController lqr(/*dt*/ 0.05, /*wheelbase*/ 2.8, /*q_y*/ 1.0, /*q_psi*/ 2.0, /*r_delta*/ 0.5);
    LateralState state{0.5, 0.1, 8.0};
    double lqr_steering = lqr.computeSteering(state);
    std::cout << "LQR steering (rad): " << lqr_steering << std::endl;

    return 0;
}

