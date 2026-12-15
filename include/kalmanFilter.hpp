#pragma once
#include <Eigen/Dense>

class KalmanFilter{
    public:
        KalmanFilter(
            const Eigen::Matrix<double, 2, 1> initial_estimate,
            const Eigen::Matrix<double, 2, 2> initial_covariance,
            const Eigen::Matrix<double, 2, 1> meas_mean,
            const Eigen::Matrix<double, 2, 2> meas_covariance,
            const Eigen::Matrix<double, 2, 2> process_covariance
        );

        void predict(double acceleration, double dt);
        void update(const Eigen::Matrix<double, 2, 1> meas_state);
        Eigen::Matrix<double, 2, 1> estimate();
        Eigen::Matrix2d covariance() const;

    private:
        Eigen::Matrix<double, 2, 1> updated_state_;
        Eigen::Matrix<double, 2, 2> updated_state_covariance_;
        Eigen::Matrix<double, 2, 1> meas_mean_;
        Eigen::Matrix<double, 2, 2> meas_covariance_;
        Eigen::Matrix<double, 2, 2> process_covariance_;
        Eigen::Matrix<double, 2, 1> predicted_state_;
        Eigen::Matrix<double, 2, 2> predicted_state_covariance_;
};
