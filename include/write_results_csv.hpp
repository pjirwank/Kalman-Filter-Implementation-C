#pragma once

#include <Eigen/Dense>
#include <vector>

bool write_results_csv(
    const std::vector<double>& time,
    const std::vector<Eigen::Vector2d>& true_states,
    const std::vector<Eigen::Vector2d>& estimates,
    const std::vector<Eigen::Matrix2d>& covariances
);
