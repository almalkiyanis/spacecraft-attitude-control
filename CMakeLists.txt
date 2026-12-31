cmake_minimum_required(VERSION 3.20)
project(sac LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(Eigen3 CONFIG REQUIRED)
find_package(GTest CONFIG REQUIRED)

# --- library: sac_attitude -------------------------------------------------

add_library(sac_attitude
    src/attitude/Rotation.cpp
    src/attitude/Quaternion.cpp
)
target_include_directories(sac_attitude PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_link_libraries(sac_attitude PUBLIC
    Eigen3::Eigen
)

# --- tests: test_rotation ---------------------------------------------------

add_executable(test_rotation
    tests/attitude/test_rotation.cpp
)
target_link_libraries(test_rotation PRIVATE
    sac_attitude
    GTest::gtest
    GTest::gtest_main
)

enable_testing()
add_test(NAME test_rotation COMMAND test_rotation)


# --- tests: test_quaternion -------------------------------------------------

add_executable(test_quaternion
    tests/attitude/test_quaternion.cpp
)
target_link_libraries(test_quaternion PRIVATE
    sac_attitude
    GTest::gtest
    GTest::gtest_main
)

add_test(NAME test_quaternion COMMAND test_quaternion)



# --- library: sac_dynamics ------------------------------------------------

add_library(sac_dynamics
    src/dynamics/RigidBody.cpp
)

target_include_directories(sac_dynamics PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(sac_dynamics PUBLIC
    Eigen3::Eigen
    sac_attitude
)


# --- tests: test_rigid_body ------------------------------------------------

add_executable(test_rigid_body
    tests/dynamics/test_rigid_body.cpp
)

target_link_libraries(test_rigid_body PRIVATE
    sac_dynamics
    GTest::gtest
    GTest::gtest_main
)

add_test(NAME test_rigid_body COMMAND test_rigid_body)

# --- library: sac_propagation ------------------------------------------------

add_library(sac_propagation
    src/propagation/Integrator.cpp
    src/propagation/Simulator.cpp
    src/propagation/TrajectoryCsv.cpp
)

target_include_directories(sac_propagation PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(sac_propagation PUBLIC
    Eigen3::Eigen
    sac_dynamics
)


# --- tests: test_integrator ------------------------------------------------

add_executable(test_integrator
    tests/propagation/test_integrator.cpp
)

target_link_libraries(test_integrator PRIVATE
    sac_propagation
    GTest::gtest
    GTest::gtest_main
)

add_test(NAME test_integrator COMMAND test_integrator)

# --- tests: test_simulator ------------------------------------------------

add_executable(test_simulator
    tests/propagation/test_simulator.cpp
)

target_link_libraries(test_simulator PRIVATE
    sac_propagation
    GTest::gtest
    GTest::gtest_main
)

add_test(NAME test_simulator COMMAND test_simulator)

# --- tests: test_trajectory_csv ------------------------------------------------

add_executable(test_trajectory_csv
    tests/propagation/test_trajectory_csv.cpp
)

target_link_libraries(test_trajectory_csv PRIVATE
    sac_propagation
    GTest::gtest
    GTest::gtest_main
)

add_test(NAME test_trajectory_csv COMMAND test_trajectory_csv)



# --- examples: torque_free_motion ------------------------------------------

add_executable(torque_free_motion
    examples/torque_free_motion.cpp
)

target_link_libraries(torque_free_motion PRIVATE
    sac_propagation    
)

# --- examples: convergence_study ------------------------------------------

add_executable(convergence_study
    examples/convergence_study.cpp
)

target_link_libraries(convergence_study PRIVATE
    sac_propagation    
)

# --- examples: angular_velocity_damping ------------------------------------------

add_executable(angular_velocity_damping
    examples/angular_velocity_damping.cpp
)

target_link_libraries(angular_velocity_damping PRIVATE
    sac_propagation    
)

# --- library: sac_environment -------------------------------------------------

add_library(sac_environment
    src/environment/CircularOrbit.cpp
    src/environment/OrbitalFrame.cpp
    src/environment/GravityGradient.cpp
    src/environment/MagneticField.cpp
    src/environment/MagneticTorque.cpp

)
target_include_directories(sac_environment PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_link_libraries(sac_environment PUBLIC
    Eigen3::Eigen
    sac_dynamics
)

# --- tests: test_circular_orbit ---------------------------------------------------

add_executable(test_circular_orbit
    tests/environment/test_circular_orbit.cpp
)
target_link_libraries(test_circular_orbit PRIVATE
    sac_environment
    GTest::gtest
    GTest::gtest_main
)


add_test(NAME test_circular_orbit COMMAND test_circular_orbit)

# --- tests: test_orbital_frame ---------------------------------------------------

add_executable(test_orbital_frame
    tests/environment/test_orbital_frame.cpp
)
target_link_libraries(test_orbital_frame PRIVATE
    sac_environment
    GTest::gtest
    GTest::gtest_main
)


add_test(NAME test_orbital_frame COMMAND test_orbital_frame)

# --- tests: test_gravity_gradient ---------------------------------------------------

add_executable(test_gravity_gradient
    tests/environment/test_gravity_gradient.cpp
)
target_link_libraries(test_gravity_gradient PRIVATE
    sac_environment
    GTest::gtest
    GTest::gtest_main
)


add_test(NAME test_gravity_gradient COMMAND test_gravity_gradient)

# --- examples: gravity_gradient_motion ------------------------------------------

add_executable(gravity_gradient_motion
    examples/gravity_gradient_motion.cpp
)

target_link_libraries(gravity_gradient_motion PRIVATE
    sac_propagation
    sac_environment    
)

# --- tests: test_gravity_gradient_integration-------------------------------------------

add_executable(test_gravity_gradient_integration
    tests/environment/test_gravity_gradient_integration.cpp
)

target_link_libraries(test_gravity_gradient_integration PRIVATE
    sac_propagation
    sac_environment
    GTest::gtest
    GTest::gtest_main
)

add_test(
    NAME test_gravity_gradient_integration
    COMMAND test_gravity_gradient_integration
)

# --- tests: test_magnetic_field ---------------------------------------------------

add_executable(test_magnetic_field
    tests/environment/test_magnetic_field.cpp
)
target_link_libraries(test_magnetic_field PRIVATE
    sac_environment
    GTest::gtest
    GTest::gtest_main
)

add_test(NAME test_magnetic_field COMMAND test_magnetic_field)

# --- tests: test_magnetic_torque ---------------------------------------------------

add_executable(test_magnetic_torque
    tests/environment/test_magnetic_torque.cpp
)
target_link_libraries(test_magnetic_torque PRIVATE
    sac_environment
    GTest::gtest
    GTest::gtest_main
)

add_test(NAME test_magnetic_torque COMMAND test_magnetic_torque)

# --- examples: environmental_perturbations ------------------------------------------

add_executable(environmental_perturbations
    examples/environmental_perturbations.cpp
)

target_link_libraries(environmental_perturbations PRIVATE
    sac_propagation
    sac_environment    
)

# --- tests: environmental_integration ------------------------------------------

add_executable(test_environmental_integration
    tests/environment/test_environmental_integration.cpp
)

target_link_libraries(test_environmental_integration PRIVATE
    sac_propagation
    sac_environment
    GTest::gtest
    GTest::gtest_main
)

add_test(
    NAME test_environmental_integration
    COMMAND test_environmental_integration
)

# --- library: sac_sensors -------------------------------------------------

add_library(sac_sensors
    src/sensors/Gyroscope.cpp
    src/sensors/Magnetometer.cpp
    src/sensors/SunSensor.cpp
    src/sensors/GaussianNoise.cpp
    src/sensors/BiasRandomWalk.cpp
    src/sensors/SensorSuite.cpp

)
target_include_directories(sac_sensors PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_link_libraries(sac_sensors PUBLIC
    Eigen3::Eigen
    sac_attitude
)

# --- tests: test_gyroscope ---------------------------------------------------

add_executable(test_gyroscope
    tests/sensors/test_gyroscope.cpp
)
target_link_libraries(test_gyroscope PRIVATE
    sac_sensors
    GTest::gtest
    GTest::gtest_main
)

add_test(
    NAME test_gyroscope COMMAND test_gyroscope
)

# --- tests: test_magnetometer ---------------------------------------------------

add_executable(test_magnetometer
    tests/sensors/test_magnetometer.cpp
)
target_link_libraries(test_magnetometer PRIVATE
    sac_sensors
    GTest::gtest
    GTest::gtest_main
)

add_test(
    NAME test_magnetometer COMMAND test_magnetometer
)

# --- tests: test_sun_sensor ---------------------------------------------------

add_executable(test_sun_sensor
    tests/sensors/test_sun_sensor.cpp
)
target_link_libraries(test_sun_sensor PRIVATE
    sac_sensors
    GTest::gtest
    GTest::gtest_main
)

add_test(
    NAME test_sun_sensor COMMAND test_sun_sensor
)

# --- tests: test_gaussian_noise ---------------------------------------------------

add_executable(test_gaussian_noise
    tests/sensors/test_gaussian_noise.cpp
)
target_link_libraries(test_gaussian_noise PRIVATE
    sac_sensors
    GTest::gtest
    GTest::gtest_main
)

add_test(
    NAME test_gaussian_noise COMMAND test_gaussian_noise
)

# --- tests: test_bias_random_walk ---------------------------------------------------

add_executable(test_bias_random_walk
    tests/sensors/test_bias_random_walk.cpp
)
target_link_libraries(test_bias_random_walk PRIVATE
    sac_sensors
    GTest::gtest
    GTest::gtest_main
)

add_test(
    NAME test_bias_random_walk COMMAND test_bias_random_walk
)

# --- tests: test_sensor_suite ---------------------------------------------------

add_executable(test_sensor_suite
    tests/sensors/test_sensor_suite.cpp
)
target_link_libraries(test_sensor_suite PRIVATE
    sac_sensors
    GTest::gtest
    GTest::gtest_main
)

add_test(
    NAME test_sensor_suite COMMAND test_sensor_suite
)

# --- examples: patata2 ------------------------------------------

add_executable(patata2
    examples/patata2.cpp
)

target_link_libraries(patata2 PRIVATE
    sac_propagation
    sac_environment
    sac_sensors
)