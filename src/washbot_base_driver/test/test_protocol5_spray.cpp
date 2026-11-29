#include <gtest/gtest.h>
#include "washbot_base_driver/protocol5_spray.hpp"

namespace
{
using namespace std::chrono_literals;
using namespace washbot::protocol5;
using washbot::protocol4::Frame;
using washbot::protocol4::DecodeError;
using washbot::protocol4::MessageType;

class SpraySafety : public ::testing::Test
{
protected:
  SprayConfig config{true, 10, 1000, 20, 1500, 0, 0, 3};
  SprayController controller{config};
  SprayController::TimePoint start{};
  SprayGate gate{0x3344, 7, true, true, true, true, false, 5, 2, 0};
  SprayCommand command{0, 500, 1000, 1, 1};
  void SetUp() override
  {
    controller.update_gate(gate, start);
    ASSERT_TRUE(controller.observe(100, {500, 1000, 0, 0, 0}, start));
  }
  TransactionResponse ack() const
  {
    TransactionResponse response;
    response.request_type = 0x15;
    response.request_seq = controller.sequence;
    response.context_id = gate.session;
    response.result_code = ResultCode::Accepted;
    response.detail = 0;
    return response;
  }
};

TEST(Protocol5Spray, SpecificationGoldenFrames)
{
  const std::vector<uint8_t> command_wire{
    0xAA, 0x55, 1, 0x15, 0x9A, 0x78, 8, 0, 0x44, 0x33,
    0xF4, 1, 0xE8, 3, 1, 1, 0x16, 0x12};
  EXPECT_EQ(encode_spray_command(0x789A, {0x3344, 500, 1000, 1, 1}), command_wire);
  const std::vector<uint8_t> state_wire{
    0xAA, 0x55, 1, 0x15, 0x9B, 0x78, 7, 0,
    0xF4, 1, 0xE8, 3, 1, 1, 3, 0x49, 0x2C};
  EXPECT_EQ(encode_spray_state(0x789B, {500, 1000, 1, 1, 3}), state_wire);
  const std::vector<uint8_t> ack_wire{
    0xAA, 0x55, 1, 0x7E, 1, 1, 8, 0,
    0x15, 0, 0x9A, 0x78, 0x44, 0x33, 0, 0, 0x9C, 0x86};
  Frame frame;
  ASSERT_EQ(washbot::protocol5::decode_datagram(ack_wire, frame), DecodeError::None);
  TransactionResponse response;
  ASSERT_EQ(decode_transaction_response(frame, response), PayloadDecodeError::None);
  EXPECT_EQ(response.request_type, 0x15);
  EXPECT_EQ(response.request_seq, 0x789A);
  EXPECT_EQ(response.context_id, 0x3344);
  EXPECT_EQ(response.detail, 0);
  EXPECT_EQ(response.result_code, ResultCode::Accepted);
}

TEST(Protocol5Spray, RejectMalformedWire)
{
  auto wire = encode_spray_command(0, {1, 10, 20, 0, 0});
  Frame frame;
  wire.back() ^= 1;
  EXPECT_EQ(washbot::protocol5::decode_datagram(wire, frame), DecodeError::CrcMismatch);
  wire.pop_back();
  EXPECT_EQ(washbot::protocol5::decode_datagram(wire, frame), DecodeError::LengthMismatch);
  wire = encode_spray_command(0, {1, 10, 20, 0, 0});
  wire[2] = 5;
  EXPECT_EQ(washbot::protocol5::decode_datagram(wire, frame), DecodeError::UnsupportedVersion);
  frame.type = static_cast<MessageType>(0x15);
  frame.payload = {0, 0, 10, 0, 20, 0, 0, 0};
  SprayCommand decoded;
  EXPECT_EQ(decode_spray_command(frame, decoded), SprayDecodeError::InvalidValue);
  frame.payload.pop_back();
  EXPECT_EQ(decode_spray_command(frame, decoded), SprayDecodeError::InvalidLength);
  frame.payload[4] = 2;
  SprayState state;
  EXPECT_EQ(decode_spray_state(frame, state), SprayDecodeError::InvalidValue);
}

TEST_F(SpraySafety, AckIsNotCompletionAndMustMatch)
{
  ASSERT_TRUE(controller.request(command, start));
  ASSERT_FALSE(controller.tick(start).empty());
  auto response = ack();
  ++response.context_id;
  EXPECT_FALSE(controller.response(response, true, start + 1ms));
  response = ack();
  ++response.request_seq;
  EXPECT_FALSE(controller.response(response, true, start + 1ms));
  ASSERT_TRUE(controller.observe(101, {500, 1000, 1, 1, 3}, start + 2ms));
  ASSERT_TRUE(controller.response(ack(), true, start + 3ms));
  EXPECT_FALSE(controller.task_gate(start + 3ms));
  ASSERT_TRUE(controller.observe(102, {500, 1000, 1, 1, 3}, start + 4ms));
  EXPECT_TRUE(controller.task_gate(start + 4ms));
  EXPECT_FALSE(controller.target_complete);
  EXPECT_EQ(controller.accepted_responses, 1U);
}

TEST_F(SpraySafety, StaleAckAndDuplicateCannotRefreshValidity)
{
  ASSERT_TRUE(controller.request(command, start));
  controller.tick(start);
  EXPECT_FALSE(controller.observe(100, {500, 1000, 0, 0, 0}, start + 299ms));
  EXPECT_TRUE(controller.fresh(start + 299ms));
  EXPECT_FALSE(controller.fresh(start + 300ms));
  EXPECT_FALSE(controller.response(ack(), true, start + 300ms));
  EXPECT_TRUE(controller.take_exit_request());
  EXPECT_FALSE(controller.observe(100, {500, 1000, 0, 0, 0}, start + 301ms));
  EXPECT_FALSE(controller.fresh(start + 301ms));
  EXPECT_FALSE(controller.authorized);
}

TEST_F(SpraySafety, SixIdenticalAttemptsThenTimeout)
{
  ASSERT_TRUE(controller.request(command, start));
  const auto initial = controller.tick(start);
  for (int attempt = 1; attempt < 6; ++attempt) {
    const auto now = start + attempt * 200ms;
    EXPECT_TRUE(controller.tick(now - 1ms).empty());
    ASSERT_TRUE(controller.observe(100 + attempt, {500, 1000, 0, 0, 0}, now));
    EXPECT_EQ(controller.tick(now), initial);
  }
  ASSERT_TRUE(controller.observe(106, {500, 1000, 0, 0, 0}, start + 1200ms));
  EXPECT_TRUE(controller.tick(start + 1200ms).empty());
  EXPECT_EQ(controller.attempts, 6);
  EXPECT_EQ(controller.ack_timeouts, 1U);
  EXPECT_EQ(controller.reason, "ack_timeout");
  EXPECT_TRUE(controller.take_exit_request());
}

TEST_F(SpraySafety, SupersededResponseCannotCompleteNewTarget)
{
  ASSERT_TRUE(controller.request(command, start));
  controller.tick(start);
  const auto old_ack = ack();
  command.height_mm = 501;
  ASSERT_TRUE(controller.request(command, start + 1ms));
  controller.tick(start + 1ms);
  EXPECT_FALSE(controller.response(old_ack, true, start + 2ms));
  EXPECT_TRUE(controller.pending);
  EXPECT_FALSE(controller.acknowledged);
}

TEST_F(SpraySafety, InvalidParametersRejectWholeCommand)
{
  const std::vector<SprayCommand> invalid{
    {0, 9, 1000, 0, 0}, {0, 1001, 1000, 0, 0},
    {0, 500, 19, 0, 0}, {0, 500, 1501, 0, 0},
    {0, 500, 1000, 2, 0}, {0, 500, 1000, 0, 2}};
  for (const auto &request : invalid) {
    EXPECT_FALSE(controller.request(request, start));
    EXPECT_TRUE(controller.tick(start).empty());
    EXPECT_FALSE(controller.authorized);
    EXPECT_FALSE(controller.target().has_value());
  }
  EXPECT_EQ(controller.rejected_commands, invalid.size());
  controller.update_gate(gate, start);
  EXPECT_EQ(controller.reason, "invalid_foam");
}

TEST_F(SpraySafety, IdenticalApplicationRequestDoesNotRestartTransaction)
{
  ASSERT_TRUE(controller.request(command, start));
  const auto initial = controller.tick(start);
  const auto sequence = controller.sequence;
  ASSERT_TRUE(controller.request(command, start + 1ms));
  EXPECT_EQ(controller.sequence, sequence);
  EXPECT_EQ(controller.attempts, 1);
  EXPECT_TRUE(controller.tick(start + 1ms).empty());
  EXPECT_EQ(controller.tick(start + 200ms), initial);
  ASSERT_TRUE(controller.response(ack(), true, start + 201ms));
  ASSERT_TRUE(controller.request(command, start + 202ms));
  EXPECT_TRUE(controller.acknowledged);
  EXPECT_EQ(controller.sequence, sequence);
  EXPECT_TRUE(controller.tick(start + 202ms).empty());
}

TEST_F(SpraySafety, UncalibratedAndMissingCapabilityRemainClosed)
{
  SprayController disabled;
  disabled.update_gate(gate, start);
  disabled.observe(1, {}, start);
  EXPECT_FALSE(disabled.request(command, start));
  EXPECT_TRUE(disabled.tick(start).empty());
  gate.capability = false;
  controller.update_gate(gate, start);
  EXPECT_FALSE(controller.request(command, start));
  EXPECT_EQ(controller.result, static_cast<uint8_t>(ResultCode::UnsupportedCapability));
}

TEST_F(SpraySafety, SafetyGatesRevokeAndNeverAutoResume)
{
  for (int condition = 0; condition < 9; ++condition) {
    auto blocked = gate;
    switch (condition) {
      case 0: blocked.ready = false; break;
      case 1: blocked.task_allowed = false; break;
      case 2: blocked.inhibited = true; break;
      case 3: blocked.fault = 0x0701; break;
      case 4: blocked.mode = 0; break;
      case 5: blocked.state = 4; break;
      case 6: blocked.session = 0; break;
      case 7: blocked.boot = 0; break;
      case 8: blocked.capability = false; break;
    }
    SprayController subject(config);
    subject.update_gate(gate, start);
    subject.observe(1, {}, start);
    ASSERT_TRUE(subject.request(command, start));
    subject.tick(start);
    subject.update_gate(blocked, start + 1ms);
    EXPECT_TRUE(subject.tick(start + 1ms).empty());
    EXPECT_TRUE(subject.take_exit_request());
    subject.update_gate(gate, start + 2ms);
    subject.observe(2, {}, start + 2ms);
    EXPECT_FALSE(subject.authorized);
    EXPECT_TRUE(subject.tick(start + 2ms).empty());
  }
}

TEST_F(SpraySafety, AxisChangesRequireStoppedButWaterUpdateDoesNot)
{
  ASSERT_TRUE(controller.request(command, start));
  controller.tick(start);
  ASSERT_TRUE(controller.response(ack(), true, start + 1ms));
  gate.stopped = false;
  controller.update_gate(gate, start + 2ms);
  command.water_on = 0;
  ASSERT_TRUE(controller.request(command, start + 2ms));
  command.height_mm = 501;
  EXPECT_FALSE(controller.request(command, start + 3ms));
  EXPECT_TRUE(controller.take_exit_request());
  EXPECT_TRUE(controller.tick(start + 3ms).empty());
}

TEST_F(SpraySafety, InvalidFeedbackDoesNotRefreshAndOutOfRangeIsDiagnostic)
{
  EXPECT_FALSE(controller.observe(101, {500, 1000, 2, 0, 0}, start + 299ms));
  EXPECT_FALSE(controller.fresh(start + 300ms));
  EXPECT_TRUE(controller.observe(101, {65535, 65535, 0, 0, 0xFF}, start + 301ms));
  EXPECT_EQ(controller.feedback.height_mm, 65535);
  EXPECT_EQ(controller.feedback.status, 3);
  EXPECT_EQ(controller.reserved_samples, 1U);
  EXPECT_FALSE(controller.observe(100, {}, start + 302ms));
}

TEST_F(SpraySafety, NackAndInvalidAckRequestSafeExit)
{
  ASSERT_TRUE(controller.request(command, start));
  controller.tick(start);
  auto response = ack();
  response.detail = 1;
  EXPECT_TRUE(controller.response(response, true, start + 1ms));
  EXPECT_EQ(controller.failed_responses, 1U);
  EXPECT_FALSE(controller.acknowledged);
  EXPECT_TRUE(controller.take_exit_request());
  ASSERT_TRUE(controller.request(command, start + 2ms));
  controller.tick(start + 2ms);
  response = ack();
  response.result_code = ResultCode::FaultActive;
  response.detail = 0x0701;
  EXPECT_TRUE(controller.response(response, false, start + 3ms));
  EXPECT_EQ(controller.detail, 0x0701);
  EXPECT_TRUE(controller.take_exit_request());
}
}
TEST(Protocol5Spray, CommandWire){ washbot::protocol5::SprayCommand c{0x1234,0x0102,0x0304,1,0}; auto f=washbot::protocol5::encode_spray_command(7,c); ASSERT_EQ(f.size(),18u); washbot::protocol4::Frame d; ASSERT_EQ(washbot::protocol4::decode_envelope(f.data(),f.size(),d),washbot::protocol4::DecodeError::None); washbot::protocol5::SprayCommand x; EXPECT_EQ(washbot::protocol5::decode_spray_command(d,x),washbot::protocol5::SprayDecodeError::None); EXPECT_EQ(x.height_mm,0x0102); EXPECT_EQ(x.pitch_axis_mrad,0x0304); }
TEST(Protocol5Spray, StateValidation){ washbot::protocol4::Frame f; f.type=static_cast<washbot::protocol4::MessageType>(0x15); f.payload={0,0,0,0,2,0,0}; washbot::protocol5::SprayState s; EXPECT_EQ(washbot::protocol5::decode_spray_state(f,s),washbot::protocol5::SprayDecodeError::InvalidValue); }
