#include "robot_state/data_pool.hpp"
#include "robot_state/pipeline_manager.hpp"
#include "robot_state/analyzers/slip_analyzer.hpp"

#include <Eigen/Core>
#include <cassert>
#include <cmath>
#include <iostream>

int main() {
    PipelineManager manager;
    manager.add(std::make_unique<SlipAnalyzer>());
    manager.init();

    DataPool pool;

    // 4 wheels, radius 0.1m, body moving at 1 m/s
    Eigen::VectorXd omega(4);
    omega << 10.0,  // v_wheel = 1.0 m/s → slip = 0 (no slip)
             15.0,  // v_wheel = 1.5 m/s → slip = +0.33 (driving slip)
              5.0,  // v_wheel = 0.5 m/s → slip = -0.5  (braking slip)
             10.0;  // v_wheel = 1.0 m/s → slip = 0

    pool.set<Eigen::VectorXd>("wheel_angular_velocities", omega);
    pool.set<double>("wheel_radius", 0.1);
    pool.set<double>("body_velocity", 1.0);

    manager.run(pool);

    const auto& slip = pool.get<Eigen::VectorXd>("slip_ratios");
    std::cout << "slip_ratios: " << slip.transpose() << "\n";

    assert(std::abs(slip[0]) < 1e-9);
    assert(std::abs(slip[1] - (0.5 / 1.5)) < 1e-9);
    assert(std::abs(slip[2] - (-0.5 / 1.0)) < 1e-9);
    assert(std::abs(slip[3]) < 1e-9);

    std::cout << "All assertions passed.\n";
    return 0;
}
