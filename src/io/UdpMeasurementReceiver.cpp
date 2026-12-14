#include "mstt/io/UdpMeasurementReceiver.hpp"

#include <arpa/inet.h>
#include <array>
#include <cerrno>
#include <cmath>
#include <netinet/in.h>
#include <poll.h>
#include <stdexcept>
#include <string>
#include <sys/socket.h>
#include <system_error>
#include <unistd.h>

#include "MeasurementJson.hpp"

namespace mstt::io {
namespace {

/// Larger than any UDP payload over IPv4 (65,507 bytes), so a datagram is never
/// truncated by the read.
constexpr std::size_t kDatagramBufferBytes = 65536;

/// The system's reason for the last failure. std::strerror is not thread-safe; the
/// error category's message is.
std::string system_error(const std::string& what) {
    return what + ": " + std::generic_category().message(errno);
}

} // namespace

UdpMeasurementReceiver::UdpMeasurementReceiver(const UdpReceiverConfig& config)
    : idle_timeout_s_(config.idle_timeout_s) {
    if (!(config.idle_timeout_s > 0.0) || !std::isfinite(config.idle_timeout_s)) {
        throw std::invalid_argument("idle timeout must be a positive number of seconds");
    }
    socket_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (socket_ < 0) {
        throw std::runtime_error(system_error("cannot create a UDP socket"));
    }

    // Best effort. A burst larger than the buffer is dropped by the kernel before this
    // process sees it, and would show up only as lost records.
    int requested = config.receive_buffer_bytes;
    static_cast<void>(::setsockopt(socket_, SOL_SOCKET, SO_RCVBUF, &requested, sizeof(requested)));
    socklen_t granted_size = sizeof(receive_buffer_bytes_);
    static_cast<void>(
        ::getsockopt(socket_, SOL_SOCKET, SO_RCVBUF, &receive_buffer_bytes_, &granted_size));

    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_port = htons(config.port);
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    // NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast): the sockets API
    if (::bind(socket_, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) != 0) {
        const std::string reason =
            system_error("cannot bind 127.0.0.1:" + std::to_string(config.port));
        ::close(socket_);
        throw std::runtime_error(reason);
    }

    sockaddr_in bound{};
    socklen_t bound_size = sizeof(bound);
    // NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast): the sockets API
    if (::getsockname(socket_, reinterpret_cast<sockaddr*>(&bound), &bound_size) != 0) {
        const std::string reason = system_error("cannot read the bound port");
        ::close(socket_);
        throw std::runtime_error(reason);
    }
    port_ = ntohs(bound.sin_port);
    std::array<char, INET_ADDRSTRLEN> text{};
    if (::inet_ntop(AF_INET, &bound.sin_addr, text.data(), text.size()) == nullptr) {
        const std::string reason = system_error("cannot format the bound address");
        ::close(socket_);
        throw std::runtime_error(reason);
    }
    address_ = std::string(text.data()) + ":" + std::to_string(port_);
}

UdpMeasurementReceiver::~UdpMeasurementReceiver() {
    if (socket_ >= 0) {
        ::close(socket_);
    }
}

std::optional<Measurement> UdpMeasurementReceiver::next() {
    std::array<char, kDatagramBufferBytes> buffer{};
    const int timeout_ms = static_cast<int>(std::lround(idle_timeout_s_ * 1000.0));

    while (!finished_) {
        pollfd waiting{socket_, POLLIN, 0};
        const int ready = ::poll(&waiting, 1, timeout_ms);
        if (ready < 0) {
            if (errno == EINTR) {
                continue;
            }
            throw std::runtime_error(system_error("poll on the UDP socket failed"));
        }
        if (ready == 0) {
            counters_.timed_out = true;
            finished_ = true;
            break;
        }

        const ssize_t received = ::recv(socket_, buffer.data(), buffer.size(), 0);
        if (received < 0) {
            if (errno == EINTR) {
                continue;
            }
            throw std::runtime_error(system_error("recv on the UDP socket failed"));
        }
        const std::string text(buffer.data(), static_cast<std::size_t>(received));

        nlohmann::ordered_json record;
        try {
            record = nlohmann::ordered_json::parse(text);
        } catch (const nlohmann::json::exception&) {
            ++counters_.datagrams;
            ++counters_.malformed;
            continue;
        }

        if (record.is_object() && record.contains("end_of_stream")) {
            counters_.end_marker_received = true;
            if (record.contains("records_sent") && record.at("records_sent").is_number_integer()) {
                counters_.records_sent = record.at("records_sent").get<long long>();
            }
            // Control, not a record, so not counted among the datagrams.
            finished_ = true;
            break;
        }

        ++counters_.datagrams;
        Measurement measurement;
        try {
            measurement = detail::measurement_from_json(record);
        } catch (const std::exception&) {
            ++counters_.malformed;
            continue;
        }

        if (counters_.accepted > 0 && measurement.t_s < previous_t_s_) {
            ++counters_.late;
            continue;
        }
        previous_t_s_ = measurement.t_s;
        ++counters_.accepted;
        return measurement;
    }
    return std::nullopt;
}

} // namespace mstt::io
