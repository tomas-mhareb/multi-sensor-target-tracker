/// Tests for the UDP transport of ADR-005.
///
/// Each test sends datagrams from this process to the receiver over loopback. A UDP
/// socket buffers what arrives before anyone reads it, so the sends can all happen
/// first and no second thread is needed: the tests are deterministic.
///
/// What is pinned is the difference from the file reader. A file that is out of order
/// or unreadable is a defective file and stops the run; a datagram stream that is
/// out of order or carries junk is a network behaving like one, so the record is
/// dropped and counted, and the run goes on.

#include "mstt/io/UdpMeasurementReceiver.hpp"

#include <gtest/gtest.h>

#include <arpa/inet.h>
#include <chrono>
#include <cstdint>
#include <netinet/in.h>
#include <stdexcept>
#include <string>
#include <sys/socket.h>
#include <unistd.h>
#include <vector>

namespace {

using mstt::io::UdpMeasurementReceiver;
using mstt::io::UdpReceiverConfig;

/// A sender socket that closes itself.
class Sender {
public:
    explicit Sender(std::uint16_t port) : socket_(::socket(AF_INET, SOCK_DGRAM, 0)) {
        if (socket_ < 0) {
            throw std::runtime_error("cannot create the test's sender socket");
        }
        destination_.sin_family = AF_INET;
        destination_.sin_port = htons(port);
        destination_.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    }

    Sender(const Sender&) = delete;
    Sender& operator=(const Sender&) = delete;
    Sender(Sender&&) = delete;
    Sender& operator=(Sender&&) = delete;

    ~Sender() { ::close(socket_); }

    void send(const std::string& text) const {
        // NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast): the sockets API
        const auto* address = reinterpret_cast<const sockaddr*>(&destination_);
        const auto sent =
            ::sendto(socket_, text.data(), text.size(), 0, address, sizeof(destination_));
        if (sent != static_cast<ssize_t>(text.size())) {
            throw std::runtime_error("the test could not send a datagram");
        }
    }

private:
    int socket_;
    sockaddr_in destination_{};
};

std::string radar(long long meas_id, double t_s) {
    return R"({"meas_id": )" + std::to_string(meas_id) + R"(, "t_s": )" + std::to_string(t_s) +
           R"(, "sensor_id": "radar_0", "sensor_type": "radar", "frame": "sensor_polar",)"
           R"( "values": {"range_m": 400.0, "bearing_rad": 0.5},)"
           R"( "covariance": [[4.0, 0.0], [0.0, 0.0001]]})";
}

std::string end_marker(long long records_sent) {
    return R"({"end_of_stream": true, "records_sent": )" + std::to_string(records_sent) + "}";
}

UdpReceiverConfig short_timeout() {
    UdpReceiverConfig config;
    config.idle_timeout_s = 0.2;
    return config;
}

TEST(UdpReceiver, PortZeroIsGivenARealPort) {
    const UdpMeasurementReceiver receiver(short_timeout());
    EXPECT_NE(receiver.port(), 0);
    EXPECT_GT(receiver.receive_buffer_bytes(), 0);
}

TEST(UdpReceiver, ItListensOnLoopbackAndNowhereElse) {
    // Read back from the bound socket: a receiver bound to every interface would
    // report 0.0.0.0 here.
    const UdpMeasurementReceiver receiver(short_timeout());
    EXPECT_EQ(receiver.address(), "127.0.0.1:" + std::to_string(receiver.port()));
}

TEST(UdpReceiver, ARecordArrivesWithEveryFieldTheFileReaderWouldGiveIt) {
    UdpMeasurementReceiver receiver(short_timeout());
    const Sender sender(receiver.port());
    sender.send(radar(7, 1.5));
    sender.send(end_marker(1));

    const auto measurement = receiver.next();
    ASSERT_TRUE(measurement.has_value());
    EXPECT_EQ(measurement->meas_id, 7);
    EXPECT_DOUBLE_EQ(measurement->t_s, 1.5);
    EXPECT_EQ(measurement->sensor_id, "radar_0");
    EXPECT_EQ(measurement->sensor_type, "radar");
    EXPECT_EQ(measurement->frame, "sensor_polar");
    ASSERT_EQ(measurement->value_names.size(), 2U);
    EXPECT_EQ(measurement->value_names[0], "range_m");
    EXPECT_EQ(measurement->value_names[1], "bearing_rad");
    EXPECT_DOUBLE_EQ(measurement->values[1], 0.5);
    EXPECT_DOUBLE_EQ(measurement->covariance(0, 0), 4.0);
    EXPECT_DOUBLE_EQ(measurement->covariance(1, 1), 0.0001);

    EXPECT_FALSE(receiver.next().has_value());
    EXPECT_TRUE(receiver.counters().end_marker_received);
    EXPECT_EQ(receiver.counters().lost(), 0);
    EXPECT_EQ(receiver.count(), 1);
}

TEST(UdpReceiver, ALateRecordIsDroppedAndCountedNotFatal) {
    UdpMeasurementReceiver receiver(short_timeout());
    const Sender sender(receiver.port());
    sender.send(radar(1, 1.0));
    sender.send(radar(2, 0.9)); // the network reordered it
    sender.send(radar(3, 1.0)); // equal times are in order: one scan
    sender.send(radar(4, 1.1));
    sender.send(end_marker(4));

    std::vector<long long> ids;
    while (const auto measurement = receiver.next()) {
        ids.push_back(measurement->meas_id);
    }
    EXPECT_EQ(ids, (std::vector<long long>{1, 3, 4}));
    EXPECT_EQ(receiver.counters().late, 1);
    EXPECT_EQ(receiver.counters().datagrams, 4);
    EXPECT_EQ(receiver.counters().lost(), 0);
}

TEST(UdpReceiver, JunkAndSchemaViolationsAreDroppedAndCounted) {
    UdpMeasurementReceiver receiver(short_timeout());
    const Sender sender(receiver.port());
    sender.send("not json at all");
    sender.send(R"({"meas_id": 1, "t_s": 0.0})"); // JSON, but not a measurement
    sender.send(R"([1, 2, 3])");
    sender.send(radar(2, 0.0));
    sender.send(end_marker(4));

    const auto measurement = receiver.next();
    ASSERT_TRUE(measurement.has_value());
    EXPECT_EQ(measurement->meas_id, 2);
    EXPECT_FALSE(receiver.next().has_value());
    EXPECT_EQ(receiver.counters().malformed, 3);
    EXPECT_EQ(receiver.counters().accepted, 1);
    EXPECT_EQ(receiver.counters().lost(), 0);
}

TEST(UdpReceiver, TheEndMarkerCountsWhatNeverArrived) {
    UdpMeasurementReceiver receiver(short_timeout());
    const Sender sender(receiver.port());
    sender.send(radar(1, 0.0));
    sender.send(radar(3, 0.2)); // record 2 was "lost"
    sender.send(end_marker(3));

    while (receiver.next()) {
    }
    EXPECT_EQ(receiver.counters().records_sent, 3);
    EXPECT_EQ(receiver.counters().lost(), 1);
}

TEST(UdpReceiver, WithoutAnEndMarkerTheIdleTimeoutEndsTheStream) {
    UdpMeasurementReceiver receiver(short_timeout());
    const Sender sender(receiver.port());
    sender.send(radar(1, 0.0));

    ASSERT_TRUE(receiver.next().has_value());
    const auto start = std::chrono::steady_clock::now();
    EXPECT_FALSE(receiver.next().has_value());
    const auto waited = std::chrono::duration<double>(std::chrono::steady_clock::now() - start);

    EXPECT_GE(waited.count(), 0.15);
    EXPECT_TRUE(receiver.counters().timed_out);
    EXPECT_FALSE(receiver.counters().end_marker_received);
    EXPECT_EQ(receiver.counters().lost(), -1) << "unknowable, not zero";
}

TEST(UdpReceiver, AFinishedStreamStaysFinishedWithoutWaiting) {
    UdpMeasurementReceiver receiver(short_timeout());
    const Sender sender(receiver.port());
    sender.send(end_marker(0));
    sender.send(radar(1, 0.0)); // after the end: never read

    EXPECT_FALSE(receiver.next().has_value());
    const auto start = std::chrono::steady_clock::now();
    EXPECT_FALSE(receiver.next().has_value());
    const auto waited = std::chrono::duration<double>(std::chrono::steady_clock::now() - start);
    EXPECT_LT(waited.count(), 0.1);
    EXPECT_EQ(receiver.count(), 0);
}

TEST(UdpReceiver, ABusyPortIsRefusedNamingThePort) {
    const UdpMeasurementReceiver first(short_timeout());
    UdpReceiverConfig config = short_timeout();
    config.port = first.port();
    try {
        const UdpMeasurementReceiver second(config);
        FAIL() << "a second bind to the same port should have been refused";
    } catch (const std::runtime_error& error) {
        EXPECT_NE(std::string(error.what()).find("127.0.0.1:" + std::to_string(first.port())),
                  std::string::npos)
            << error.what();
    }
}

TEST(UdpReceiver, ANonPositiveTimeoutIsRefused) {
    UdpReceiverConfig config;
    config.idle_timeout_s = 0.0;
    EXPECT_THROW(UdpMeasurementReceiver{config}, std::invalid_argument);
    config.idle_timeout_s = -1.0;
    EXPECT_THROW(UdpMeasurementReceiver{config}, std::invalid_argument);
}

} // namespace
