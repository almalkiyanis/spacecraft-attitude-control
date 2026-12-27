#pragma once

#include "sac/propagation/Simulator.hpp"

#include <filesystem>
#include <vector>

namespace sac::propagation {

// --- Trajectory CSV export -------------------------------------------------

// Exports a timestamped rigid-body trajectory to a CSV file.
void writeTrajectoryCsv(
    const std::vector<SimulationSample>& trajectory,
    const std::filesystem::path& path
);

} // namespace sac::propagation