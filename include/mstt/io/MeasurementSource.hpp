#pragma once

#include "mstt/io/Measurement.hpp"

#include <optional>

namespace mstt::io {

/// Where measurements come from: the transport adapter of ADR-005.
///
/// The engine reads through this and nothing else, so a file, a socket, or a
/// hardware feed can deliver the same schema without a change downstream. Each
/// implementation decides what its transport's failures mean: a file that is out of
/// order is a defective file, and stops the run; a socket that delivers a record late
/// is a network doing what networks do, and the record is dropped.
class MeasurementSource {
public:
    MeasurementSource() = default;
    MeasurementSource(const MeasurementSource&) = delete;
    MeasurementSource& operator=(const MeasurementSource&) = delete;
    MeasurementSource(MeasurementSource&&) = delete;
    MeasurementSource& operator=(MeasurementSource&&) = delete;
    virtual ~MeasurementSource() = default;

    /// The next measurement, in non-decreasing t_s order, or std::nullopt at the end of
    /// the stream.
    [[nodiscard]] virtual std::optional<Measurement> next() = 0;

    /// Measurements returned so far.
    [[nodiscard]] virtual long long count() const noexcept = 0;
};

} // namespace mstt::io
