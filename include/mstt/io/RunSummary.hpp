#pragma once

#include "mstt/core/Frames.hpp"
#include "mstt/sensors/CameraMeasurementModel.hpp"

#include <map>
#include <string>

/// Reader for a run directory's run_summary.json.
namespace mstt::io {

/// Read each sensor's world-frame position from a run summary.
///
/// Measurements are polar and relative to their own sensor, so anything placing them
/// in the world needs the sensor position. Taking it from the run's own summary rather
/// than from the scenario file is what makes a run directory self-describing: it can
/// be scored, plotted, or re-tracked without the configuration that produced it. The
/// simulator writes the field for exactly this reason (see RunSummary in
/// python/mstt/sim/generate.py).
///
/// @throws std::runtime_error if the file cannot be read or parsed, or if
///         sensor_positions is absent or malformed. Defaulting a missing position to
///         the origin would place every measurement from that sensor in the wrong part
///         of the world and hide the missing file behind a plausible-looking track.
[[nodiscard]] std::map<std::string, core::CartesianPoint>
read_sensor_positions(const std::string& path);

/// Read each camera's pose and intrinsics from a run summary (V0.9).
///
/// A camera row carries only a pixel column (ADR-022), so modelling it needs the
/// camera this returns. A summary without a `cameras` field is a run from before V0.9,
/// or one with no camera, and yields an empty map -- the field is additive.
///
/// @throws std::runtime_error if the file cannot be read or parsed, or if a camera
///         entry is missing a field or has a non-numeric one. A camera the
///         PinholeCamera constructor refuses (a non-positive focal length, say) is
///         reported the same way, naming the camera.
[[nodiscard]] std::map<std::string, sensors::PinholeCamera> read_cameras(const std::string& path);

} // namespace mstt::io
