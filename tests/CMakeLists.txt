# Unit tests. Registered individually with ctest via gtest_discover_tests, so a
# failure names the specific test rather than reporting that "the test binary failed".

add_executable(mstt_unit_tests
    unit/test_frames.cpp
    unit/test_association.cpp
    unit/test_kalman_filter.cpp
    unit/test_association_golden_vectors.cpp
    unit/test_camera_golden_vectors.cpp
    unit/test_camera_model.cpp
    unit/test_camera_fusion.cpp
    unit/test_kalman_golden_vectors.cpp
    unit/test_logging.cpp
    unit/test_measurement_io.cpp
    unit/test_udp_receiver.cpp
    unit/test_multi_target_tracker.cpp
    unit/test_radar_measurement_model.cpp
    unit/test_run_timing.cpp
    unit/test_track_lifecycle.cpp)

target_link_libraries(mstt_unit_tests PRIVATE
    mstt::core
    mstt::logging
    mstt::sensors
    mstt::tracking
    # Tests only, to read back the JSON the engine writes (test_run_timing.cpp); the
    # engine's own libraries keep it PRIVATE.
    nlohmann_json::nlohmann_json
    GTest::gtest_main)

# tests/ is on the include path so that unit tests can include "support/CsvTable.hpp".
# Test helpers are deliberately not under include/: they are not part of the engine's
# public interface and must not be installable alongside it.
target_include_directories(mstt_unit_tests PRIVATE ${PROJECT_SOURCE_DIR}/tests)

# Golden vectors are located by absolute path at compile time rather than relative to
# the working directory, so the tests pass whether run from the build directory, the
# repository root, or by ctest.
target_compile_definitions(mstt_unit_tests PRIVATE
    MSTT_TEST_DATA_DIR="${PROJECT_SOURCE_DIR}/tests/data")

mstt_set_target_warnings(mstt_unit_tests)
mstt_enable_sanitizers(mstt_unit_tests)

include(GoogleTest)
gtest_discover_tests(mstt_unit_tests)
