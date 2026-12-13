#pragma once

#include "mstt/tracking/MultiTargetTracker.hpp"

#include <string>

/// Writer for a run's tracker_config.json (V0.6, docs/conventions.md section 6.6).
namespace mstt::io {

/// Record the configuration a run was tracked with, beside its output.
///
/// **Why this file exists.** From V0.6 the scoring tooling needs to know the gate
/// probability, because a validation gate truncates the very NIS distribution SYS-006
/// measures: every innovation a gated tracker records is a sample from below the
/// gate's threshold, so the expected mean is not 2.0 but the truncated mean, and that
/// depends on the gate. See chi_squared_two_dof_truncated_moments in
/// python/mstt/tracking/kalman.py.
///
/// The alternative was a `--gate` flag on the evaluation script, matched by hand to
/// the one the tracker was given. That is a silent-wrong-answer waiting to happen: the
/// numbers would still be produced, and nothing would say they were computed against
/// the wrong expectation. Writing the configuration beside the output keeps a run
/// directory self-describing, for the same reason run_summary.json carries the sensor
/// positions.
///
/// The simulator's run_summary.json is deliberately not extended instead. That file
/// describes how the measurements were *generated*; this one describes how they were
/// *processed*, and one run's measurements may be tracked many times with different
/// settings.
///
/// @throws std::runtime_error if the file cannot be written.
void write_tracker_config(const std::string& path,
                          const tracking::MultiTargetTrackerConfig& config);

} // namespace mstt::io
