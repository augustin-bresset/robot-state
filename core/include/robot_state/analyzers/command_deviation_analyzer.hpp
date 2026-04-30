#pragma once

#include "robot_state/analyzer_base.hpp"
#include <cmath>

// Computes deviation between commanded and actual velocities (linear + angular).
//
// Reads from DataPool:
//   "cmd_linear_velocity"  : double  (m/s)
//   "cmd_angular_velocity" : double  (rad/s)
//   "body_velocity"        : double  (m/s, actual)
//   "body_angular_velocity": double  (rad/s, actual)
//
// Writes to DataPool:
//   "linear_velocity_error"  : double  (m/s,   cmd - actual)
//   "angular_velocity_error" : double  (rad/s, cmd - actual)
//   "linear_velocity_error_ratio"  : double  (dimensionless, 0 if cmd ~ 0)
//   "angular_velocity_error_ratio" : double  (dimensionless, 0 if cmd ~ 0)

class CommandDeviationAnalyzer : public AnalyzerBase {
public:
    explicit CommandDeviationAnalyzer(double epsilon = 1e-3) : epsilon_(epsilon) {}

    std::string name() const override { return "CommandDeviationAnalyzer"; }

    std::vector<std::string> requires() const override {
        return {"cmd_linear_velocity", "cmd_angular_velocity",
                "body_velocity",       "body_angular_velocity"};
    }

    std::vector<std::string> provides() const override {
        return {"linear_velocity_error",       "angular_velocity_error",
                "linear_velocity_error_ratio", "angular_velocity_error_ratio"};
    }

    void compute(DataPool& pool) override {
        const double cmd_v   = pool.get<double>("cmd_linear_velocity");
        const double cmd_w   = pool.get<double>("cmd_angular_velocity");
        const double act_v   = pool.get<double>("body_velocity");
        const double act_w   = pool.get<double>("body_angular_velocity");

        const double err_v = cmd_v - act_v;
        const double err_w = cmd_w - act_w;

        pool.set("linear_velocity_error",  err_v);
        pool.set("angular_velocity_error", err_w);
        pool.set("linear_velocity_error_ratio",
                 std::abs(cmd_v) > epsilon_ ? err_v / cmd_v : 0.0);
        pool.set("angular_velocity_error_ratio",
                 std::abs(cmd_w) > epsilon_ ? err_w / cmd_w : 0.0);
    }

private:
    double epsilon_;
};
