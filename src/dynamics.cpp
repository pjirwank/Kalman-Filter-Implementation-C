#include "dynamics.hpp"

Eigen::Matrix<double, 2, 2> A_matrix(double dt){
    Eigen::Matrix<double, 2,2> A;
    A << 1.0, dt, 0.0, 1.0;
    return A;
}

Eigen::Matrix<double, 2, 1> B_matrix(double dt){
    Eigen::Matrix<double, 2,1> B;
    B << 0.5*std::pow(dt, 2), dt;
    return B;
}

Eigen::Matrix<double, 2, 1> dynamics(Eigen::Matrix<double, 2, 1> state, double acceleration, double dt){
    return A_matrix(dt)*state + B_matrix(dt)*acceleration;
}
