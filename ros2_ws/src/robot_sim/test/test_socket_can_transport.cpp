#include "motor_sim/transport/socket_can_transport.hpp"

#include <fcntl.h>
#include <gtest/gtest.h>
#include <unistd.h>

#include <array>
#include <chrono>
#include <thread>

namespace transport = motor_sim::transport;
namespace protocol = motor_sim::protocol;

TEST(SocketCanTransport, RejectsEmptyInterfaceName) {
  EXPECT_THROW(transport::SocketCanTransport(""), std::invalid_argument);
}

TEST(SocketCanTransport, OpenRejectsUnknownInterface) {
  transport::SocketCanTransport transport("no_such_vcan_interface");
  EXPECT_THROW(transport.open(), std::runtime_error);
  // 打开失败后仍可安全关闭。
  transport.close();
}

TEST(SocketCanTransport, ClosedTransportRefusesSendAndReportsDisconnected) {
  transport::SocketCanTransport transport("lo");
  protocol::CanFrame frame;
  frame.id = 0x505U;
  frame.size = 8U;
  EXPECT_FALSE(transport.send(frame));
  transport::ReceivedFrame received;
  EXPECT_EQ(transport.receive(received),
            transport::ReceiveResult::Disconnected);
  transport.close();
  transport.close();
}

TEST(SocketCanTransport, WriteAllWaitsForPolloutOnEagainAndTimesOut) {
  int fds[2]{-1, -1};
  ASSERT_EQ(::pipe2(fds, O_NONBLOCK), 0);

  // Fill the pipe until ::write returns EAGAIN.
  std::array<char, 4096> filler{};
  while (::write(fds[1], filler.data(), filler.size()) > 0) {
  }
  ASSERT_TRUE(errno == EAGAIN || errno == EWOULDBLOCK);

  // Without a reader, write_all must time out and return false.
  const std::array<char, 16> payload{};
  EXPECT_FALSE(transport::detail::write_all(
      fds[1], payload.data(), payload.size(), std::chrono::milliseconds(10)));

  // With a reader draining after 10ms, write_all must wait for POLLOUT and succeed.
  std::thread drainer([read_fd = fds[0]] {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    std::array<char, 4096> sink{};
    while (::read(read_fd, sink.data(), sink.size()) > 0) {
    }
  });
  EXPECT_TRUE(transport::detail::write_all(
      fds[1], payload.data(), payload.size(), std::chrono::milliseconds(200)));
  drainer.join();

  ::close(fds[0]);
  ::close(fds[1]);
}
