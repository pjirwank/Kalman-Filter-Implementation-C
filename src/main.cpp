#include "dynamics.hpp"
#include "measurements.hpp"
#include "kalmanFilter.hpp"
#include "write_results_csv.hpp"
#include <iostream>
#include <vector>
#include <Eigen/Dense>

int main(){
    const double max_time = 15.0; // max simulation time
    const double dt = 0.01; // discretization time step
    const double acceleration = 2.0; // constant acceleration

    std::vector<double> time;
    time.push_back(0.0);

    const Eigen::Matrix<double, 2, 1> init_estimate{-5.0, 4.0};

    const Eigen::Matrix<double, 2, 2> init_estimate_covariance{{1.0, 0.2}, {0.2, 2.0}};

    const Eigen::Matrix<double, 2, 1> init_true_state{10.0, -8.0};

    const Eigen::Matrix<double, 2, 1> meas_bias{0.2, 0.5};

    const Eigen::Matrix<double, 2, 2> meas_covariance{{1.5, 0.2}, {0.2, 0.8}};

    const Eigen::Matrix<double, 2, 2> process_covariance = Eigen::Matrix2d::Zero();

    MeasurementGenerator generator(meas_bias, meas_covariance, 42);
    KalmanFilter filter(init_estimate, init_estimate_covariance, meas_bias, meas_covariance, process_covariance);

    std::vector<Eigen::Matrix<double, 2, 1>> true_states_history;
    true_states_history.push_back(init_true_state);

    std::vector<Eigen::Matrix<double, 2, 1>> estimated_states_history;
    estimated_states_history.push_back(init_estimate);
    std::vector<Eigen::Matrix2d> covariance_history{filter.covariance()};

    for(int i=0;  time[i]+dt <= max_time; ++i){
        true_states_history.push_back(dynamics(true_states_history[i], acceleration, dt));
        const Eigen::Matrix<double, 2, 1> measurement = generator.sample(true_states_history[i + 1]);

        filter.predict(acceleration, dt);
        filter.update(measurement);

        const Eigen::Matrix<double, 2, 1> estimate = filter.estimate();
        estimated_states_history.push_back(estimate);
        covariance_history.push_back(filter.covariance());

        time.push_back(time[i] + dt);
    }

    if (!write_results_csv(time, true_states_history, estimated_states_history, covariance_history)) {
        std::cerr << "Could not write kalman_results.csv\n";
        return 1;
    }

    std::cout << "Estimate at the end" << estimated_states_history.back() << '\n' << "True state at the end" << true_states_history.back();
}
