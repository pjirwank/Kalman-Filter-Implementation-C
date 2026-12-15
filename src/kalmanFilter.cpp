#include "kalmanFilter.hpp"
#include "dynamics.hpp"
#include "measurements.hpp"
#include <Eigen/Dense>

KalmanFilter::KalmanFilter(
        const Eigen::Matrix<double, 2, 1> initial_estimate,
        const Eigen::Matrix<double, 2, 2> initial_covariance,
        const Eigen::Matrix<double, 2, 1> meas_mean,
        const Eigen::Matrix<double, 2, 2> meas_covariance,
        const Eigen::Matrix<double, 2, 2> process_covariance
    ) : updated_state_(initial_estimate),
        updated_state_covariance_(initial_covariance),
        meas_mean_(meas_mean),
        meas_covariance_(meas_covariance),
        process_covariance_(process_covariance) {}

    void KalmanFilter::predict(double acceleration, double dt){
        predicted_state_ = dynamics(updated_state_, acceleration, dt);
        const Eigen::Matrix<double, 2, 2> A = A_matrix(dt);
        predicted_state_covariance_ = A * updated_state_covariance_ * A.transpose() + process_covariance_;
    }

    void KalmanFilter::update(const Eigen::Matrix<double, 2, 1> meas_state){
        const Eigen::Matrix<double, 2, 2> eye = Eigen::Matrix2d::Identity();
        const Eigen::Matrix<double, 2, 1> innovation_ = meas_state - meas_mean_ - eye * predicted_state_; // innovation term
        const Eigen::Matrix<double, 2, 2> innovation_covariance_ =  eye * predicted_state_covariance_ * eye.transpose() + meas_covariance_; // innovation covariance
        const Eigen::Matrix<double, 2, 2> kalman_gain_ = innovation_covariance_.llt()
            .solve(eye * predicted_state_covariance_.transpose()).transpose(); // kalman gain
        updated_state_ = predicted_state_ + kalman_gain_ * innovation_;
        const Eigen::Matrix<double, 2, 2> eye_minus_K = (eye - kalman_gain_*eye);
        updated_state_covariance_ = eye_minus_K * predicted_state_covariance_ * eye_minus_K.transpose() + kalman_gain_ * meas_covariance_ * kalman_gain_.transpose();
    }

    Eigen::Matrix<double, 2, 1> KalmanFilter::estimate(){
        return updated_state_;
    } 

    Eigen::Matrix2d KalmanFilter::covariance() const {
        return updated_state_covariance_;
    }
