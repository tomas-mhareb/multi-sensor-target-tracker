#pragma once

#include "mstt/io/Measurement.hpp"
#include "mstt/io/MeasurementSource.hpp"

#include <fstream>
#include <optional>
#include <string>

/// Reader for the measurement stream defined in docs/conventions.md section 6.2.
///
/// Streaming rather than loading the file, for two reasons. A long run need not be
/// held in memory, and -- more importantly -- streaming is how a socket would deliver
/// the same records. ADR-005 made the schema the contract and the transport an
/// adapter, so the engine's reading code is written as if the next record might not
/// have arrived yet. Swapping this class for a UDP equivalent at V0.9 must not require
/// touching anything downstream.
namespace mstt::io {

class MeasurementReader final : public MeasurementSource {
public:
    /// @param path Path to a JSON Lines measurement file.
    /// @throws std::runtime_error if the file cannot be opened.
    explicit MeasurementReader(const std::string& path);

    /// Read the next measurement, or std::nullopt at end of stream.
    ///
    /// @throws std::runtime_error on malformed JSON, a missing or misshaped field, or
    ///         a timestamp earlier than the previous record's.
    ///
    /// Every one of those is a hard failure rather than a skipped line. A measurement
    /// stream is the engine's only input: a tracker that quietly discarded records it
    /// could not read would report a plausible track built from an unknown subset of
    /// the data, and nothing in the output would say so.
    ///
    /// The ordering check matters specifically because docs/conventions.md section 4
    /// names @c t_s the ordering authority. An out-of-order record would hand a
    /// negative interval to KalmanFilter::predict, and while that interval is rejected
    /// there, the error would surface far from its cause.
    [[nodiscard]] std::optional<Measurement> next() override;

    /// Number of records returned so far.
    [[nodiscard]] long long count() const noexcept override { return count_; }

private:
    std::string path_;
    std::ifstream file_;
    long long line_number_ = 0;
    long long count_ = 0;
    double previous_t_s_ = 0.0;
    bool seen_any_ = false;
};

} // namespace mstt::io
