#pragma once

#include "mstt/core/Frames.hpp"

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

} // namespace mstt::io
