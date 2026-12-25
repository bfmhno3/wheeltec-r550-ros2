#include <gtest/gtest.h>

#include <limits>
#include <optional>
#include <span>
#include <stdexcept>
#include <variant>
#include <vector>

#include "r550_base/protocol.hpp"

namespace
{

using r550_base::Command;
using r550_base::CommandSource;
using r550_base::Diagnostics;
using r550_base::Frame;
using r550_base::FrameDecoder;
using r550_base::MotionState;
using r550_base::State;
using Bytes = std::vector<std::uint8_t>;

const Bytes command_vector{0x04, 0x01, 0x01, 0xc8, 0x07, 0x9c, 0xff, 0xf4, 0x01, 0x14, 0xf4, 0x00};
const Bytes zero_vector{0x03, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x03, 0x8c, 0xce, 0x00};

State state_vector()
{
  State state;
  state.sequence = 7;
  state.source = CommandSource::kUsart3;
  state.status = 0x0003;
  state.battery_mv = 12000;
  state.time_us = 1'000'000;
  state.counts = {1000, -2000, 3000};
  state.x_m = 0.5F;
  state.y_m = -0.25F;
  state.yaw_rad = 1.5F;
  state.vx_m_s = 0.2F;
  state.vy_m_s = -0.1F;
  state.wz_rad_s = 0.5F;
  state.gyro_rad_s = {0.0F, 0.0F, 0.5F};
  state.accel_m_s2 = {0.0F, 0.0F, 9.80665F};
  state.quaternion = {1.0F, 0.0F, 0.0F, 0.0F};
  return state;
}

Diagnostics diagnostics_vector()
{
  Diagnostics diagnostics;
  diagnostics.sequence = 7;
  diagnostics.motion_state = MotionState::kDriving;
  diagnostics.wheel_drive = 2;
  diagnostics.flags = 0x0F;
  diagnostics.spin_mode = 2;
  diagnostics.battery = 1;
  diagnostics.time_us = 1'000'000;
  diagnostics.duty = {8400, -4200, 100};
  diagnostics.speed_limit_mm_s = 500;
  diagnostics.target_m_s = {0.5F, -0.25F, 0.125F};
  diagnostics.measured_m_s = {0.5F, -0.5F, 0.25F};
  diagnostics.command_vx_m_s = 0.2F;
  diagnostics.command_vy_m_s = -0.1F;
  diagnostics.command_wz_rad_s = 0.5F;
  diagnostics.kp = 4000.0F;
  diagnostics.ki = 1000.0F;
  diagnostics.rc_channels_us = {1500, 1000, 2000, 1501};
  diagnostics.pad_buttons = 0xFFF7;
  diagnostics.pad_sticks = {128, 127, 0, 255};
  return diagnostics;
}

std::optional<Frame> feed(FrameDecoder & decoder, const Bytes & bytes)
{
  std::optional<Frame> result;
  for (const auto byte : bytes) {
    if (auto frame = decoder.push(byte)) {
      result = frame;
    }
  }
  return result;
}

/// The frame as a `T`; throws, failing the test, if there is none or it has another type.
template <typename T>
T expect(const std::optional<Frame> & frame)
{
  if (!frame) {
    throw std::runtime_error("no frame");
  }
  return std::get<T>(*frame);
}

/// CRC of the payload inside a wire frame, as sent.
std::uint16_t sent_crc(const Bytes & wire)
{
  Bytes payload;
  std::size_t at = 0;
  while (at + 1 < wire.size()) {
    const std::size_t code = wire[at];
    payload.insert(payload.end(), wire.begin() + long(at) + 1, wire.begin() + long(at + code));
    at += code;
    if (at + 1 < wire.size()) {
      payload.push_back(0);
    }
  }
  return static_cast<std::uint16_t>(payload[payload.size() - 2] | payload.back() << 8);
}

TEST(Protocol, EncodesTheCommandVectors)
{
  EXPECT_EQ(
    r550_base::encode(Command{.vx_m_s = 0.2, .vy_m_s = -0.1, .wz_rad_s = 0.5}), command_vector);
  EXPECT_EQ(r550_base::encode(Command{}), zero_vector);
}

TEST(Protocol, DecodesTheCommandVector)
{
  FrameDecoder decoder;
  const auto frame = feed(decoder, command_vector);
  ASSERT_TRUE(frame);
  const auto command = expect<Command>(frame);
  EXPECT_DOUBLE_EQ(command.vx_m_s, 0.2);
  EXPECT_DOUBLE_EQ(command.vy_m_s, -0.1);
  EXPECT_DOUBLE_EQ(command.wz_rad_s, 0.5);
}

TEST(Protocol, EncodesTheStateVector)
{
  const Bytes wire = r550_base::encode(state_vector());
  ASSERT_EQ(wire.size(), 96U);
  EXPECT_EQ(
    Bytes(wire.begin(), wire.begin() + 12),
    (Bytes{0x06, 0x01, 0x81, 0x07, 0x04, 0x03, 0x06, 0xe0, 0x2e, 0x40, 0x42, 0x0f}));
  EXPECT_EQ(Bytes(wire.end() - 4, wire.end()), (Bytes{0x03, 0x5f, 0x78, 0x00}));
  EXPECT_EQ(sent_crc(wire), 0x785F);
}

TEST(Protocol, EncodesTheDiagnosticsVector)
{
  const Bytes wire = r550_base::encode(diagnostics_vector());
  ASSERT_EQ(wire.size(), 86U);
  EXPECT_EQ(
    Bytes(wire.begin(), wire.begin() + 12),
    (Bytes{0x0c, 0x01, 0x82, 0x07, 0x05, 0x02, 0x0f, 0x02, 0x01, 0x40, 0x42, 0x0f}));
  EXPECT_EQ(
    Bytes(wire.end() - 8, wire.end()), (Bytes{0xff, 0x80, 0x7f, 0x04, 0xff, 0x03, 0x80, 0x00}));
  EXPECT_EQ(sent_crc(wire), 0x8003);
}

TEST(Protocol, DecodesWhatItEncodes)
{
  FrameDecoder decoder;
  const Bytes state_wire = r550_base::encode(state_vector());
  const auto state = feed(decoder, state_wire);
  ASSERT_TRUE(state);
  EXPECT_EQ(r550_base::encode(expect<State>(state)), state_wire);

  const Bytes diagnostics_wire = r550_base::encode(diagnostics_vector());
  const auto diagnostics = feed(decoder, diagnostics_wire);
  ASSERT_TRUE(diagnostics);
  EXPECT_EQ(r550_base::encode(expect<Diagnostics>(diagnostics)), diagnostics_wire);
}

TEST(Protocol, ResynchronizesAfterBadInput)
{
  FrameDecoder decoder;
  EXPECT_FALSE(feed(decoder, {0x55, 0x12, 0x00}));
  EXPECT_TRUE(feed(decoder, command_vector));
  // Truncated frame: the next delimiter ends it, the frame after that is good again.
  EXPECT_FALSE(feed(decoder, Bytes(command_vector.begin(), command_vector.begin() + 5)));
  EXPECT_FALSE(feed(decoder, command_vector));
  EXPECT_TRUE(feed(decoder, command_vector));
  // Overlong input.
  EXPECT_FALSE(feed(decoder, Bytes(200, 0x33)));
  EXPECT_FALSE(feed(decoder, command_vector));
  EXPECT_TRUE(feed(decoder, command_vector));
}

TEST(Protocol, RejectsEverySingleBitError)
{
  for (std::size_t i = 0; i + 1 < command_vector.size(); ++i) {
    for (int bit = 0; bit < 8; ++bit) {
      Bytes wire = command_vector;
      wire[i] ^= static_cast<std::uint8_t>(1 << bit);
      FrameDecoder decoder;
      EXPECT_FALSE(feed(decoder, wire)) << "byte " << i << " bit " << bit;
    }
  }
}

TEST(Protocol, ClampsAndZeroesBadCommands)
{
  FrameDecoder decoder;
  const auto clamped =
    feed(decoder, r550_base::encode(Command{.vx_m_s = 40.0, .vy_m_s = -40.0, .wz_rad_s = 0.0}));
  ASSERT_TRUE(clamped);
  EXPECT_DOUBLE_EQ(expect<Command>(clamped).vx_m_s, 32.767);
  EXPECT_DOUBLE_EQ(expect<Command>(clamped).vy_m_s, -32.768);

  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(r550_base::encode(Command{.vx_m_s = 0.2, .vy_m_s = nan, .wz_rad_s = 0.5}), zero_vector);
}

}  // namespace
