#pragma once

#include "robot_state/analyzer_base.hpp"
#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <stdexcept>

// Computes longitudinal slip ratio per wheel.
//
// slip_i = (v_wheel_i - v_body) / max(|v_wheel_i|, |v_body|, epsilon)
//
// Result in [-1, 1]:
//   0  = no slip
//  +1  = full spin (wheel much faster than body)
//  -1  = full lock (wheel much slower than body)
//
// Reads from DataPool:
//   "wheel_angular_velocities" : Eigen::VectorXd  (rad/s, one per wheel)
//   "wheel_radius"             : double            (m, same radius for all wheels)
//   "body_velocity"            : double            (m/s, signed, along heading)
//
// Writes to DataPool:
//   "slip_ratios"              : Eigen::VectorXd  (dimensionless, one per wheel)

class SlipAnalyzer : public AnalyzerBase {
public:
    explicit SlipAnalyzer(double epsilon = 1e-3) : epsilon_(epsilon) {}

    std::string name() const override { return "SlipAnalyzer"; }

    std::vector<std::string> requires() const override {
        return {"wheel_angular_velocities", "wheel_radius", "body_velocity"};
    }

    std::vector<std::string> provides() const override {
        return {"slip_ratios"};
    }

    void compute(DataPool& pool) override {
        const auto& omega = pool.get<Eigen::VectorXd>("wheel_angular_velocities");
        const double r    = pool.get<double>("wheel_radius");
        const double v_body = pool.get<double>("body_velocity");

        Eigen::VectorXd slip(omega.size());
        for (int i = 0; i < omega.size(); ++i) {
            double v_wheel = omega[i] * r;
            double denom = std::max({std::abs(v_wheel), std::abs(v_body), epsilon_});
            slip[i] = (v_wheel - v_body) / denom;
        }

        pool.set("slip_ratios", std::move(slip));
    }

private:
    double epsilon_;
};
