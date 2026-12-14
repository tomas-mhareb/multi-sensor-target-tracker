#pragma once

// Private to mstt_io: the JSON library appears in no public header.

#include "mstt/io/Measurement.hpp"

#include <nlohmann/json.hpp>

namespace mstt::io::detail {

/// Build a Measurement from one parsed record of the schema in docs/conventions.md
/// section 6.2. Shared by the file reader and the UDP receiver, so that the two
/// transports cannot disagree about what a record means (ADR-005).
///
/// Parsed as ordered_json by the caller, because `values` must keep the order the
/// covariance rows follow; see MeasurementReader.cpp for what the default type does.
///
/// @throws std::runtime_error naming the defect, without a location: each caller
///         knows where the record came from and prefixes that.
Measurement measurement_from_json(const nlohmann::ordered_json& record);

} // namespace mstt::io::detail
