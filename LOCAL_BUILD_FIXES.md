# Local GTSAM 4.3 build fixes

This tree is a GTSAM 4.3a1 source snapshot with two local fixes needed on
Ubuntu 20.04 / GCC 9 / Eigen 3.3.7. It is versioned separately from the
`nav_ekf_dis-main` ROS project.

## 1. gtsam/constrained/QpCost.h

The shared-pointer constructor copied the abstract base `GaussianFactor`.
Delegate through `HessianFactor(*factor)` instead:

```cpp
explicit QpCost(const GaussianFactor::shared_ptr& factor)
    : QpCost(factor ? HessianFactor(*factor)
                    : throw std::invalid_argument(
                          "QpCost: shared Gaussian factor is null.")) {}
```

## 2. gtsam/nonlinear/WnoaFactorGraph.cpp

Eigen 3.3.7 has no `Eigen::Vector<double, dim>` alias. Use:

```cpp
const Eigen::Matrix<double, dim, 1> q_psd_diag, ...
```

## Build configuration

The system TBB 4.4 lacks `oneapi/tbb/global_control.h`, so configure with:

```bash
cmake -S . -B ../gtsam-build \
  -DCMAKE_BUILD_TYPE=Release \
  -DGTSAM_WITH_TBB=OFF \
  -DGTSAM_BUILD_TESTS=OFF \
  -DGTSAM_BUILD_EXAMPLES_ALWAYS=OFF \
  -DGTSAM_BUILD_UNSTABLE=OFF
cmake --build ../gtsam-build --target gtsam -j14
```

Build output is in `/home/whysad/gtsam-build`, not in this source tree.
