#include "robot_state/pipeline_manager.hpp"
#include "robot_state/analyzer_factory.hpp"
#include "robot_state/analyzers/slip_analyzer.hpp"
#include "robot_state/analyzers/command_deviation_analyzer.hpp"

#include <Eigen/Core>
#include <cassert>
#include <cmath>
#include <iostream>

// Register analyzers with the factory (done once at startup)
static AnalyzerRegistrar reg_slip("SlipAnalyzer", [](const auto& p) {
    double eps = p.count("epsilon") ? p.at("epsilon") : 1e-3;
    return std::make_unique<SlipAnalyzer>(eps);
});

static AnalyzerRegistrar reg_cmd("CommandDeviationAnalyzer", [](const auto& p) {
    double eps = p.count("epsilon") ? p.at("epsilon") : 1e-3;
    return std::make_unique<CommandDeviationAnalyzer>(eps);
});

int main(int argc, char** argv) {
    const std::string config_path = argc > 1 ? argv[1] : "test/config/pipeline.yaml";

    PipelineManager manager;
    manager.loadFromYaml(config_path);

    std::cout << "Execution order:\n";
    for (const auto* a : manager.executionOrder())
        std::cout << "  " << a->name() << "\n";

    DataPool pool;

    Eigen::VectorXd omega(2);
    omega << 12.0, 8.0;  // v_wheel: 1.2 m/s and 0.8 m/s, body at 1.0 m/s
    pool.set<Eigen::VectorXd>("wheel_angular_velocities", omega);
    pool.set<double>("wheel_radius", 0.1);
    pool.set<double>("body_velocity", 1.0);

    pool.set<double>("cmd_linear_velocity",  1.2);
    pool.set<double>("cmd_angular_velocity", 0.5);
    pool.set<double>("body_angular_velocity", 0.4);

    manager.run(pool);

    const auto& slip = pool.get<Eigen::VectorXd>("slip_ratios");
    std::cout << "slip_ratios: " << slip.transpose() << "\n";
    assert(std::abs(slip[0] - (0.2 / 1.2)) < 1e-9);
    assert(std::abs(slip[1] - (-0.2 / 1.0)) < 1e-9);

    double err_v = pool.get<double>("linear_velocity_error");
    double err_w = pool.get<double>("angular_velocity_error");
    std::cout << "linear_velocity_error:  " << err_v << "\n";
    std::cout << "angular_velocity_error: " << err_w << "\n";
    assert(std::abs(err_v - 0.2) < 1e-9);
    assert(std::abs(err_w - 0.1) < 1e-9);

    std::cout << "All assertions passed.\n";
    return 0;
}
