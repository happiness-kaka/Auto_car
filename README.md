# Auto_car

This repository contains reference C++ implementations for two common lateral controllers used in autonomous driving:

- **Pure-pursuit controller** for geometric path tracking.
- **LQR (linear quadratic regulator) controller** for lateral stabilization of a linearized bicycle model.

## Building the examples

The sample program in `src/main.cpp` demonstrates both controllers. You can build it with `g++` and the Eigen header-only library (commonly available as `libeigen3-dev` on Debian/Ubuntu):

```bash
g++ -std=c++17 -I /usr/include/eigen3 src/main.cpp src/pure_pursuit.cpp src/lqr_controller.cpp -o controllers_demo
```

Then run:

```bash
./controllers_demo
```

Adjust include paths if Eigen is installed elsewhere.

