# The tracking engine's libraries. One target per module, so a dependency between
# modules has to be declared rather than acquired by accident.

add_library(mstt_core
    core/Frames.cpp)
add_library(mstt::core ALIAS mstt_core)

target_include_directories(mstt_core PUBLIC ${PROJECT_SOURCE_DIR}/include)
target_link_libraries(mstt_core PUBLIC Eigen3::Eigen)

mstt_set_target_warnings(mstt_core)
mstt_enable_sanitizers(mstt_core)

add_library(mstt_tracking
    tracking/KalmanFilter.cpp
    tracking/MotionModel.cpp)
add_library(mstt::tracking ALIAS mstt_tracking)

target_include_directories(mstt_tracking PUBLIC ${PROJECT_SOURCE_DIR}/include)
target_link_libraries(mstt_tracking PUBLIC mstt::core)

mstt_set_target_warnings(mstt_tracking)
mstt_enable_sanitizers(mstt_tracking)

add_library(mstt_sensors
    sensors/RadarMeasurementModel.cpp)
add_library(mstt::sensors ALIAS mstt_sensors)

target_include_directories(mstt_sensors PUBLIC ${PROJECT_SOURCE_DIR}/include)
target_link_libraries(mstt_sensors PUBLIC mstt::core)

mstt_set_target_warnings(mstt_sensors)
mstt_enable_sanitizers(mstt_sensors)

add_library(mstt_io
    io/MeasurementReader.cpp
    io/RunSummary.cpp
    io/TrackWriter.cpp)
add_library(mstt::io ALIAS mstt_io)

target_include_directories(mstt_io PUBLIC ${PROJECT_SOURCE_DIR}/include)
# nlohmann_json is PRIVATE: the JSON library appears nowhere in mstt/io's public
# headers, so nothing downstream has to compile a 25,000-line header, and the parser
# can be replaced without touching a single consumer.
target_link_libraries(mstt_io
    PUBLIC mstt::core
    PRIVATE nlohmann_json::nlohmann_json)

mstt_set_target_warnings(mstt_io)
mstt_enable_sanitizers(mstt_io)

target_sources(mstt_tracking PRIVATE tracking/Association.cpp)
target_sources(mstt_tracking PRIVATE tracking/SingleTargetTracker.cpp)
target_link_libraries(mstt_tracking PUBLIC mstt::io mstt::sensors)
