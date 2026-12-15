#include "measurements.hpp"
#include <Eigen/Dense>
#include <random>

MeasurementGenerator::MeasurementGenerator(
    const Eigen::Matrix<double, 2, 1> mean,
    const Eigen::Matrix<double, 2, 2> meas_covariance,
    unsigned int seed) : 
        meas_mean_(mean),
        meas_covariance_(meas_covariance),
        meas_rnd_seed_(seed) {}

    Eigen::Matrix<double, 2, 1> MeasurementGenerator::sample(Eigen::Matrix<double, 2, 1> true_state){
        Eigen::Matrix<double, 2, 1> meas_state;

        // sample "noise1" and "noise2" from zero mean, 1 variance std normal distribution
        const double noise1 = standard_normal_(meas_rnd_seed_);
        const double noise2 = standard_normal_(meas_rnd_seed_);

        // find symmetric 2x2 matrix L_ such that L_L_^T = meas_covariance_

        
        const Eigen::LLT<Eigen::Matrix<double, 2, 2>> llt(meas_covariance_);
        const Eigen::Matrix<double, 2, 2> L_ = llt.matrixL();
        
        // noise = [noise1; noise2]
        Eigen::Matrix<double, 2, 1> noise;
        noise << noise1, noise2;

        meas_state = true_state + meas_mean_ +  L_ * noise;
        return meas_state;
    }