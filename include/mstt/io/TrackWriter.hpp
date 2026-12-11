#pragma once

#include "mstt/core/Types.hpp"

#include <fstream>
#include <string>

/// Writer for the track stream defined in docs/conventions.md section 6.4.
namespace mstt::io {

/// One line of tracker output: the estimate after processing one measurement.
struct TrackRecord {
    /// "init" for the measurement that started the track, "update" thereafter. The
    /// distinction matters to anything scoring the run: an init row carries no
    /// innovation, so its NIS is not a sample of the chi-squared distribution and
    /// including it would bias the SYS-006 statistic.
    std::string kind;
    double t_s = 0.0;
    /// Assigned by the tracker. Never equal to a target_id by assumption -- see
    /// docs/conventions.md section 5.
    int track_id = 0;
    /// The measurement this estimate incorporates. Lets a run be scored without
    /// re-deriving which measurement went where.
    long long meas_id = 0;
    std::string sensor_id;
    core::StateVector state = core::StateVector::Zero();
    core::StateMatrix covariance = core::StateMatrix::Zero();
    /// nu' S^-1 nu for an update row; zero and meaningless for an init row.
    double nis = 0.0;
};

class TrackWriter {
public:
    /// Decimal places for state values. Matches truth.csv, so a position estimate and
    /// the truth it is compared against are recorded at the same resolution -- 1 um,
    /// which is eight orders of magnitude below the metre-level errors being measured.
    static constexpr int kStatePrecision = 6;

    /// Decimal places for covariance entries.
    ///
    /// Fewer than the 12 used for measurement covariances, deliberately. A measurement
    /// covariance holds a bearing variance around 3e-4 rad^2 and needs the places; a
    /// track covariance spans roughly 1e-2 to 4e2 m^2 over a run, where 9 decimals
    /// still keeps seven significant figures at the small end while 12 would record
    /// bits that differ between platforms and break the byte comparison of SYS-003.
    static constexpr int kCovariancePrecision = 9;

    /// @throws std::runtime_error if the file cannot be created.
    explicit TrackWriter(const std::string& path);

    void write(const TrackRecord& record);

    [[nodiscard]] long long count() const noexcept { return count_; }

private:
    std::ofstream file_;
    std::string path_;
    long long count_ = 0;
};

} // namespace mstt::io
