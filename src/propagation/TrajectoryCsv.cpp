#include "sac/propagation/TrajectoryCsv.hpp"

#include <fstream>
#include <iomanip>
#include <limits>
#include <locale>
#include <stdexcept>

namespace sac::propagation {

// --- Trajectory CSV export -------------------------------------------------

// Exports a timestamped rigid-body trajectory to a CSV file.
void writeTrajectoryCsv(
    const std::vector<SimulationSample>& trajectory,
    const std::filesystem::path& path
) {

    std::ofstream file(path);

    // Validate file opening.
    if (!file.is_open()) {
        throw std::runtime_error(
            "writeTrajectoryCsv: Failed to open output file."
        );
    }

    // Set precision and numeric format.
    file <<
    std::setprecision(std::numeric_limits<double>::max_digits10);
    file.imbue(std::locale::classic());
    
    // Output file header.
    file << "time_s,q0,q1,q2,q3,omega_B_x,omega_B_y,omega_B_z\n";

    for (const SimulationSample& sample : trajectory) {
        file <<
        sample.time << ',' <<
        sample.state.q_BI.q0() << ',' <<
        sample.state.q_BI.q1() << ',' <<
        sample.state.q_BI.q2() << ',' <<
        sample.state.q_BI.q3() << ',' <<
        sample.state.omega_B(0) << ',' <<
        sample.state.omega_B(1) << ',' <<
        sample.state.omega_B(2) << '\n';
    }

    file.close();
    // Validate file closure.
    if(!file) {
        throw std::runtime_error(
            "writeTrajectoryCsv: Failed to write or close output file"
        );
    }
}

} // namespace sac::propagation