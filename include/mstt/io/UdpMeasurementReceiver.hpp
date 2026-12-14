#pragma once

#include "mstt/io/Measurement.hpp"
#include "mstt/io/MeasurementSource.hpp"

#include <cstdint>
#include <optional>
#include <string>

/// The UDP transport of ADR-005 (V0.9): the measurement schema, one record per
/// datagram, received on the loopback interface.
///
/// **Loopback only.** The socket binds 127.0.0.1 and nothing else, so only a process
/// on the same machine can reach it. Receiving from a network is not in V0.9's scope,
/// and a tracker that listened on every interface by default would be the wrong
/// default to ship.
///
/// **A datagram stream is not a file, and its failures are not defects.**
///
/// | Arrives          | File reader       | This receiver                      |
/// |------------------|-------------------|------------------------------------|
/// | out of order     | stops the run     | dropped, counted as late           |
/// | unparseable      | stops the run     | dropped, counted as malformed      |
/// | never            | (cannot happen)   | counted as lost, from the end marker |
///
/// ADR-005 chose UDP over TCP because a radar return delivered late is worse than one
/// never delivered: the tracker has moved past its time, and the filter cannot
/// predict backwards. The tracker already treats a missing detection as a miss, so a
/// dropped datagram becomes exactly that. Nothing is dropped silently: the counters
/// are reported by the caller, and every drop is a warning in run.log.
///
/// **End of stream** is a control datagram outside the measurement schema:
/// `{"end_of_stream": true, "records_sent": N}`. It carries the sender's count so
/// that losses can be counted. Because it can itself be lost, an idle timeout also
/// ends the stream; the counters then say the marker never came.
namespace mstt::io {

struct UdpReceiverConfig {
    /// 0 asks the operating system for a free port; port() reports the one chosen.
    std::uint16_t port = 0;
    /// End the stream after this long without a datagram, seconds. Wall-clock time,
    /// used only to decide when to stop waiting; it never reaches the log or a track.
    double idle_timeout_s = 10.0;
    /// Requested kernel receive buffer. The kernel may grant less (Linux caps it at
    /// net.core.rmem_max); receive_buffer_bytes() reports what was granted.
    int receive_buffer_bytes = 4 * 1024 * 1024;
};

struct UdpReceiverCounters {
    long long datagrams = 0;
    long long accepted = 0;
    /// Earlier than the previous accepted record: dropped.
    long long late = 0;
    /// Not JSON, or not the schema: dropped.
    long long malformed = 0;
    bool end_marker_received = false;
    /// From the end marker; -1 if it never arrived.
    long long records_sent = -1;
    bool timed_out = false;

    /// Records the sender sent that never arrived, or -1 if unknowable because the end
    /// marker never came.
    [[nodiscard]] long long lost() const noexcept {
        return records_sent < 0 ? -1 : records_sent - (accepted + late + malformed);
    }
};

class UdpMeasurementReceiver final : public MeasurementSource {
public:
    /// Bind 127.0.0.1 at config.port.
    /// @throws std::runtime_error if the socket cannot be created or bound, naming the
    ///         port and the system's reason (for instance, already in use).
    /// @throws std::invalid_argument if the idle timeout is not positive.
    explicit UdpMeasurementReceiver(const UdpReceiverConfig& config);
    UdpMeasurementReceiver(const UdpMeasurementReceiver&) = delete;
    UdpMeasurementReceiver& operator=(const UdpMeasurementReceiver&) = delete;
    UdpMeasurementReceiver(UdpMeasurementReceiver&&) = delete;
    UdpMeasurementReceiver& operator=(UdpMeasurementReceiver&&) = delete;
    ~UdpMeasurementReceiver() override;

    /// The next acceptable record; std::nullopt once the end marker arrives or the
    /// idle timeout expires, and on every call after that.
    /// @throws std::runtime_error only if the socket itself fails.
    [[nodiscard]] std::optional<Measurement> next() override;

    [[nodiscard]] long long count() const noexcept override { return counters_.accepted; }

    [[nodiscard]] const UdpReceiverCounters& counters() const noexcept { return counters_; }

    [[nodiscard]] std::uint16_t port() const noexcept { return port_; }

    /// The address the socket is bound to, as "a.b.c.d:port", read back from the
    /// socket itself rather than from the configuration: it is the evidence that the
    /// receiver listens on loopback and nowhere else.
    [[nodiscard]] const std::string& address() const noexcept { return address_; }

    [[nodiscard]] int receive_buffer_bytes() const noexcept { return receive_buffer_bytes_; }

private:
    int socket_ = -1;
    std::uint16_t port_ = 0;
    std::string address_;
    int receive_buffer_bytes_ = 0;
    double idle_timeout_s_ = 0.0;
    UdpReceiverCounters counters_;
    double previous_t_s_ = 0.0;
    bool finished_ = false;
};

} // namespace mstt::io
