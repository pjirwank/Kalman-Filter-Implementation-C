#pragma once
#include <Eigen/Dense>

Eigen::Matrix<double, 2, 2> A_matrix(double dt);
Eigen::Matrix<double, 2, 1> B_matrix(double dt);

Eigen::Matrix<double, 2, 1> dynamics(Eigen::Matrix<double, 2, 1> state, double acceleration, double dt);

