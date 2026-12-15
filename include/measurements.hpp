#pragma once
#include <Eigen/Dense>
#include <random>

class MeasurementGenerator{

    public:
        MeasurementGenerator(const Eigen::Matrix<double, 2, 1> mean, const Eigen::Matrix<double, 2, 2> meas_covariance, unsigned int seed);

        Eigen::Matrix<double, 2, 1> sample(Eigen::Matrix<double, 2, 1> true_state);

    private:
        Eigen::Matrix<double, 2, 1> meas_mean_;
        Eigen::Matrix<double, 2, 2> meas_covariance_;
        std::mt19937 meas_rnd_seed_;
        std::normal_distribution<double> standard_normal_{0.0, 1.0};
};