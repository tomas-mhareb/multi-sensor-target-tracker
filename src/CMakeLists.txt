# The tracking engine's libraries. One target per module, so a dependency between
# modules has to be declared rather than acquired by accident.

add_library(mstt_core
    core/Frames.cpp)
add_library(mstt::core ALIAS mstt_core)

target_include_directories(mstt_core PUBLIC ${PROJECT_SOURCE_DIR}/include)
target_link_libraries(mstt_core PUBLIC Eigen3::Eigen)

mstt_set_target_warnings(mstt_core)
mstt_enable_sanitizers(mstt_core)

# Deliberately depends on nothing of the engine's. A logger that needed mstt::core
# could not be used by core, and the dependency would have to be inverted the first
# time something low-level wanted to say anything.
add_library(mstt_logging
    logging/Logger.cpp)
add_library(mstt::logging ALIAS mstt_logging)

target_include_directories(mstt_logging PUBLIC ${PROJECT_SOURCE_DIR}/include)
# PRIVATE for the same reason as mstt_io: the JSON library appears in no public header
# here, so the log format can change without recompiling every consumer.
target_link_libraries(mstt_logging PRIVATE nlohmann_json::nlohmann_json)

mstt_set_target_warnings(mstt_logging)
mstt_enable_sanitizers(mstt_logging)

add_library(mstt_tracking
    tracking/KalmanFilter.cpp
    tracking/MotionModel.cpp)
add_library(mstt::tracking ALIAS mstt_tracking)

target_include_directories(mstt_tracking PUBLIC ${PROJECT_SOURCE_DIR}/include)
target_link_libraries(mstt_tracking PUBLIC mstt::core)

mstt_set_target_warnings(mstt_tracking)
mstt_enable_sanitizers(mstt_tracking)

add_library(mstt_sensors
    sensors/CameraMeasurementModel.cpp
    sensors/RadarMeasurementModel.cpp)
add_library(mstt::sensors ALIAS mstt_sensors)

target_include_directories(mstt_sensors PUBLIC ${PROJECT_SOURCE_DIR}/include)
target_link_libraries(mstt_sensors PUBLIC mstt::core)

mstt_set_target_warnings(mstt_sensors)
mstt_enable_sanitizers(mstt_sensors)

add_library(mstt_io
    io/MeasurementReader.cpp
    io/RunSummary.cpp
    io/RunTiming.cpp
    io/TrackWriter.cpp
    io/UdpMeasurementReceiver.cpp)
add_library(mstt::io ALIAS mstt_io)

target_include_directories(mstt_io PUBLIC ${PROJECT_SOURCE_DIR}/include)
# nlohmann_json is PRIVATE: the JSON library appears nowhere in mstt/io's public
# headers, so nothing downstream has to compile a 25,000-line header, and the parser
# can be replaced without touching a single consumer.
target_link_libraries(mstt_io
    PUBLIC mstt::core mstt::sensors
    PRIVATE nlohmann_json::nlohmann_json)

mstt_set_target_warnings(mstt_io)
mstt_enable_sanitizers(mstt_io)

target_sources(mstt_tracking PRIVATE tracking/Association.cpp)
target_sources(mstt_tracking PRIVATE tracking/TrackLifecycle.cpp)
target_sources(mstt_tracking PRIVATE tracking/CameraUpdate.cpp)
target_sources(mstt_tracking PRIVATE tracking/MultiTargetTracker.cpp)
# io/TrackerConfigWriter.cpp builds with mstt_tracking rather than mstt_io: it
# serializes a MultiTargetTrackerConfig, so placing it in mstt_io would make io
# depend on tracking, which already depends on io.
target_sources(mstt_tracking PRIVATE io/TrackerConfigWriter.cpp)
target_link_libraries(mstt_tracking PRIVATE nlohmann_json::nlohmann_json)
target_link_libraries(mstt_tracking PUBLIC mstt::io mstt::logging mstt::sensors)
