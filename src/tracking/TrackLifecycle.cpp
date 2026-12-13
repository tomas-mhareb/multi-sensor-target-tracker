#include "mstt/tracking/TrackLifecycle.hpp"

#include <stdexcept>
#include <string>

namespace mstt::tracking {

std::string_view to_string(TrackStatus status) {
    switch (status) {
    case TrackStatus::Tentative:
        return "tentative";
    case TrackStatus::Confirmed:
        return "confirmed";
    case TrackStatus::Deleted:
        return "deleted";
    }
    // Unreachable for any value of the enumeration; see logging::to_string for the
    // same reasoning. Returning a name keeps tracks.jsonl parseable rather than
    // writing an empty string into a documented field.
    return "unknown";
}

void TrackLifecycleConfig::validate() const {
    if (confirm_hits < 1) {
        throw std::invalid_argument("confirm_hits (M) must be at least 1, got " +
                                    std::to_string(confirm_hits));
    }
    if (confirm_window_scans < 1) {
        throw std::invalid_argument("confirm_window_scans (N) must be at least 1, got " +
                                    std::to_string(confirm_window_scans));
    }
    if (delete_misses < 1) {
        throw std::invalid_argument("delete_misses (K) must be at least 1, got " +
                                    std::to_string(delete_misses));
    }
    if (confirm_window_scans < confirm_hits) {
        // Not merely unusual: impossible. A track gets at most one hit per scan, so by
        // scan N it holds at most N hits; if N < M it is short of M and deleted. Every
        // track, every time. The run would complete and report nothing, which is the
        // failure mode a configuration check exists to prevent.
        throw std::invalid_argument(
            "confirm_window_scans (N = " + std::to_string(confirm_window_scans) +
            ") must be at least confirm_hits (M = " + std::to_string(confirm_hits) +
            "); a track cannot gather more than one detection per scan, so no track "
            "could ever confirm and the run would report nothing");
    }
}

TrackLifecycleCounters advance(TrackLifecycleCounters counters, ScanOutcome outcome) {
    ++counters.scans;
    if (outcome == ScanOutcome::Hit) {
        ++counters.hits;
        counters.consecutive_misses = 0;
    } else {
        ++counters.consecutive_misses;
    }
    return counters;
}

TrackStatus next_status(TrackStatus current, const TrackLifecycleCounters& counters,
                        const TrackLifecycleConfig& config) {
    // No guard for a Deleted input, and that absence is deliberate rather than an
    // oversight. Deletion is absorbing by construction: the only statement that moves
    // a track *out* of a status requires it to be Tentative, so a Deleted status
    // reaches the final `return current` unchanged. A guard here was written first and
    // removed when mutation testing showed that deleting it changed no observable
    // behaviour -- unreachable code that claims to enforce an invariant is worse than
    // the invariant stated plainly, because nothing can tell when it stops being true.
    if (current == TrackStatus::Tentative && counters.hits >= config.confirm_hits) {
        // Confirmation is tested before the window check below, and that ordering is
        // load-bearing: on the scan where a track reaches both M and N, testing the
        // window first would delete a track that had just earned confirmation.
        current = TrackStatus::Confirmed;
    }

    if (counters.consecutive_misses >= config.delete_misses) {
        return TrackStatus::Deleted;
    }

    if (current == TrackStatus::Tentative && counters.scans >= config.confirm_window_scans) {
        return TrackStatus::Deleted;
    }

    return current;
}

} // namespace mstt::tracking
