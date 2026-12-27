#include <gtest/gtest.h>

#include "sac/propagation/TrajectoryCsv.hpp"

#include <fstream>
#include <filesystem>
#include <string>
#include <sstream>

using sac::attitude::Quaternion;
using sac::dynamics::RigidBodyState;
using sac::propagation::SimulationSample;
using sac::propagation::writeTrajectoryCsv;


TEST(TrajectoryCsv, CsvExportWritesExpectedContent) {
    const RigidBodyState state_0{
        Quaternion::Identity(),
        Eigen::Vector3d::Zero()
    };
    const RigidBodyState state_1{
        Quaternion(0.5, 0.5, 0.5, 0.5),
        Eigen::Vector3d(1.0, 2.0, 3.0)
    };

    const std::vector<SimulationSample> trajectory{
        {0.0, state_0},
        {0.5, state_1}
    };

    const std::filesystem::path path =
        std::filesystem::temp_directory_path() / "sac_test_trajectory.csv";

    writeTrajectoryCsv(trajectory, path);

    std::ifstream file(path);
    ASSERT_TRUE(file.is_open());

    const std::vector<std::string> expected{
        "time_s,q0,q1,q2,q3,omega_B_x,omega_B_y,omega_B_z",
        "0,1,0,0,0,0,0,0",
        "0.5,0.5,0.5,0.5,0.5,1,2,3"
    };

    std::string line;

    for (const std::string& expected_line : expected) {
        ASSERT_TRUE(static_cast<bool>(std::getline(file, line)));
        EXPECT_EQ(line, expected_line);
    }

    EXPECT_FALSE(static_cast<bool>(std::getline(file, line)));
    EXPECT_TRUE(file.eof());

    file.close();
    std::filesystem::remove(path);
}

TEST(TrajectoryCsv, CsvExportPreservesNumericalPrecision) {
    const RigidBodyState state{
        Quaternion::Identity(),
        Eigen::Vector3d(
            1.2345678901234567,
            -0.9876543210987654,
            0.0000000000000123
)
    };    

    const std::vector<SimulationSample> trajectory{
        {0.12345678901234567, state},
    };

    const std::filesystem::path path =
        std::filesystem::temp_directory_path() / "sac_test_trajectory.csv";

    writeTrajectoryCsv(trajectory, path);

    std::ifstream file(path);
    ASSERT_TRUE(file.is_open());

    
    const std::vector<double> expected{
        trajectory.front().time,
        1.0, 0.0, 0.0, 0.0,
        state.omega_B(0),
        state.omega_B(1),
        state.omega_B(2)
    };

    std::string line;

    ASSERT_TRUE(static_cast<bool>(std::getline(file, line))); // Header
    ASSERT_TRUE(static_cast<bool>(std::getline(file, line))); // Read data row
    
    std::istringstream row(line);
    std::string field;

    for (const double expected_value : expected) {
        ASSERT_TRUE(std::getline(row, field, ','));
        EXPECT_EQ(std::stod(field), expected_value);

    }
    EXPECT_TRUE(row.eof());
    EXPECT_FALSE(static_cast<bool>(std::getline(file, line)));
    EXPECT_TRUE(file.eof());


    file.close();
    std::filesystem::remove(path);
}

TEST(TrajectoryCsv, CsvExportFromInvalidPathThrows) {
    const RigidBodyState state_0{
        Quaternion::Identity(),
        Eigen::Vector3d::Zero()
    };
    const RigidBodyState state_1{
        Quaternion(0.5, 0.5, 0.5, 0.5),
        Eigen::Vector3d(1.0, 2.0, 3.0)
    };

    const std::vector<SimulationSample> trajectory{
        {0.0, state_0},
        {0.5, state_1}
    };

    const std::filesystem::path path =
        std::filesystem::temp_directory_path();

    EXPECT_THROW(
        writeTrajectoryCsv(trajectory, path),
        std::runtime_error
    );

}