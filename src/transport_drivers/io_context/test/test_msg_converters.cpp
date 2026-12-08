// Copyright 2026 rm_vision contributors
// Licensed under the Apache-2.0 License.

#include <gtest/gtest.h>

#include <cstdint>
#include <memory>
#include <stdexcept>
#include <vector>

#include <example_interfaces/msg/u_int8_multi_array.hpp>
#include <std_msgs/msg/u_int32.hpp>
#include <udp_msgs/msg/udp_packet.hpp>

#include "msg_converters/example_interfaces.hpp"
#include "msg_converters/std_msgs.hpp"
#include "msg_converters/udp_msgs.hpp"

TEST(MsgConverters, ExampleInterfaceRoundTripPreservesPayload) {
  example_interfaces::msg::UInt8MultiArray input;
  for (std::uint8_t value = 0; value < 40; ++value) {
    input.data.push_back(value);
  }

  std::vector<std::uint8_t> buffer;
  drivers::common::from_msg(input, buffer);
  EXPECT_EQ(buffer, input.data);

  example_interfaces::msg::UInt8MultiArray output;
  drivers::common::to_msg(buffer, output);
  EXPECT_EQ(output.data, input.data);
}

TEST(MsgConverters, UdpPacketRoundTripUsesPayloadLength) {
  auto input = std::make_shared<udp_msgs::msg::UdpPacket>();
  for (std::uint8_t value = 0; value < 80; ++value) {
    input->data.push_back(value);
  }

  std::vector<std::uint8_t> buffer;
  drivers::common::from_msg(input, buffer);
  EXPECT_EQ(buffer, input->data);

  udp_msgs::msg::UdpPacket output;
  drivers::common::to_msg(buffer, output);
  EXPECT_EQ(output.data, input->data);
}

TEST(MsgConverters, ScalarConversionRejectsShortBuffer) {
  const std::vector<std::uint8_t> short_buffer{1, 2, 3};
  std_msgs::msg::UInt32 output;
  EXPECT_THROW(
    drivers::common::to_msg(short_buffer, output),
    std::invalid_argument);
}
