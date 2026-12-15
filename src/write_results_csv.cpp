#include "write_results_csv.hpp"
#include <fstream>
#include <iomanip>

bool write_results_csv(
    const std::vector<double>& time,
    const std::vector<Eigen::Vector2d>& true_states,
    const std::vector<Eigen::Vector2d>& estimates,
    const std::vector<Eigen::Matrix2d>& covariances
) {
    std::ofstream results("kalman_results.csv");
    results << "time,true_position,true_velocity,estimated_position,estimated_velocity,"
            << "position_variance,velocity_variance,position_velocity_covariance\n";
    results << std::setprecision(17);
    for (std::size_t i = 0; i < time.size(); ++i) {
        const auto& true_state = true_states[i];
        const auto& estimate = estimates[i];
        const auto& covariance = covariances[i];
        results << time[i] << ',' << true_state(0) << ',' << true_state(1)
                << ',' << estimate(0) << ',' << estimate(1)
                << ',' << covariance(0, 0) << ',' << covariance(1, 1)
                << ',' << covariance(0, 1) << '\n';
    }
    results.close();
    return static_cast<bool>(results);
}
