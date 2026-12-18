#include "robot_hardware/transport/udp_backend.hpp"

#include <arpa/inet.h>
#include <gtest/gtest.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cstring>
#include <string>

TEST(UdpBackendTest, SendsTextCommandToConfiguredPeer)
{
  const int receiver = socket(AF_INET, SOCK_DGRAM, 0);
  ASSERT_GE(receiver, 0);
  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  address.sin_port = 0;
  ASSERT_EQ(bind(receiver, reinterpret_cast<const sockaddr *>(&address), sizeof(address)), 0);
  socklen_t length = sizeof(address);
  ASSERT_EQ(getsockname(receiver, reinterpret_cast<sockaddr *>(&address), &length), 0);

  robot_hardware::transport::BackendConfig config;
  config.udp_host = "127.0.0.1";
  config.udp_port = ntohs(address.sin_port);
  config.protocol = "text";
  robot_hardware::transport::UdpBackend backend(config);
  std::string error;
  ASSERT_TRUE(backend.Open(&error));

  robot_hardware::protocol::Command command;
  command.linear_x_mps = 0.2;
  command.angular_z_radps = 0.1;
  ASSERT_TRUE(backend.WriteCommand(command, &error));

  char buffer[256];
  const ssize_t received = recvfrom(receiver, buffer, sizeof(buffer), 0, nullptr, nullptr);
  ASSERT_GT(received, 0);
  const std::string payload(buffer, static_cast<std::size_t>(received));
  EXPECT_EQ(payload.rfind("CMD ", 0), 0U);
  EXPECT_NE(payload.find("0.2000"), std::string::npos);

  backend.Close();
  EXPECT_FALSE(backend.WriteCommand(command, &error));
  close(receiver);
}
