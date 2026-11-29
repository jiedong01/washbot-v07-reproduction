#include <gtest/gtest.h>
#include "washbot_base_driver/protocol5_mode_state.hpp"
#include "washbot_base_driver/protocol6.hpp"
using namespace washbot;
TEST(Protocol6, Nav2RateIsConvertedToAngleAndBounded) {
 auto m=protocol6::from_twist(9,17,42,3.13,.1,.2,.12,.2,1,100);
 EXPECT_EQ(m.velocity,100);EXPECT_EQ(m.heading,3180);EXPECT_EQ(m.rate_limit,200);
 auto reverse=protocol6::from_twist(9,17,42,-3.15,-.2,-.5,.12,.2,1,100);
 EXPECT_EQ(reverse.velocity,-120);EXPECT_EQ(reverse.heading,-3200);EXPECT_EQ(reverse.rate_limit,200);
}
TEST(Protocol6, ExplicitStopWithdrawsHeadingTracking) {
 for(uint8_t mode:{0,2,3}) {
  auto m=protocol6::from_twist(9,17,42,6.3,.1,.2,.12,.2,mode,100);
  EXPECT_EQ(m.velocity,0);EXPECT_EQ(m.rate_limit,0);EXPECT_EQ(m.mode,mode);
  auto bytes=protocol6::encode(7,m);EXPECT_EQ(bytes[3],0x62);EXPECT_EQ(bytes.size(),30u);
 }
 auto z=protocol6::from_twist(9,17,42,0,0,0,.12,.2,1,100);EXPECT_EQ(z.mode,0);
}
TEST(Protocol6, ExactBytesAndCrc) {
 protocol6::Motion m;m.session=9;m.boot=17;m.epoch=42;m.velocity=-100;
 m.heading=-3142;m.rate_limit=200;m.mode=1;m.flags=7;
 auto b=protocol6::encode(0x1234,m);
 EXPECT_EQ(b[0],0xaa);EXPECT_EQ(b[1],0x55);EXPECT_EQ(b[3],0x62);
 EXPECT_EQ(b[8],9);EXPECT_EQ(b[10],17);EXPECT_EQ(b[12],42);
 EXPECT_EQ(b[16],0x9c);EXPECT_EQ(b[17],0xff);
 EXPECT_EQ(b[18],0xba);EXPECT_EQ(b[19],0xf3);EXPECT_EQ(b[20],0xff);EXPECT_EQ(b[21],0xff);
 EXPECT_EQ(protocol4::crc16_modbus(b.data(),b.size()-2),protocol4::wire::read_u16(b.data()+b.size()-2));
}
TEST(Protocol6, TrackRequiresReferenceAndSafeLimits) {
 protocol6::Motion m;m.mode=1;EXPECT_THROW(protocol6::encode(1,m),std::invalid_argument);
 m.session=1;m.boot=1;m.epoch=1;m.rate_limit=601;EXPECT_THROW(protocol6::encode(1,m),std::invalid_argument);
 EXPECT_THROW(protocol6::reference(1,1,1,0),std::invalid_argument);
}

TEST(Protocol6, NonfiniteInputQuickStopsWithoutInvalidIntegerConversion) {
 for(double bad:{NAN,INFINITY,-INFINITY}) {
  auto m=protocol6::from_twist(9,17,42,bad,.1,.2,.12,.2,1,100);
  EXPECT_EQ(m.mode,2);EXPECT_EQ(m.velocity,0);EXPECT_EQ(m.heading,0);
  EXPECT_NO_THROW(protocol6::encode(1,m));
 }
 auto m=protocol6::from_twist(9,17,42,0,.1,.2,-1,.2,1,100);
 EXPECT_EQ(m.mode,2);
}

TEST(Protocol6, ModeConfirmationSurvivesHalfWindowAndFullSequenceWrapButRejectsReplay) {
 washbot::Protocol5ModeStateConfig config;config.advance_confirmed_sequence_baseline=true;
 washbot::Protocol5ModeState state(config);auto now=std::chrono::steady_clock::now();
 state.on_transport_available(true);state.on_session(29,17,true,now);
 washbot::protocol5::SystemState system;system.boot_id=17;system.session_id_echo=29;
 system.mode=washbot::protocol5::RobotMode::AutoMapping;system.state=washbot::protocol5::TaskState::Running;
 state.on_system_state(1000,system,now);state.on_mode_request(system.mode,now);
 auto actions=state.on_tick(now);ASSERT_EQ(actions.size(),1u);actions[0].request_sequence=7;
 state.on_send_result(actions[0],true,now);ASSERT_TRUE(state.on_ack(0x14,7,29,true));
 for(uint32_t i=1;i<=70000;++i) {
  const auto seq=static_cast<uint16_t>(1000+i);
  auto observation=state.on_system_state(seq,system,now+std::chrono::milliseconds(20*i));
  ASSERT_TRUE(observation.mode_motion_authorized)<<i;
  ASSERT_TRUE(state.snapshot().mode.echo_matches)<<i;
 }
 const auto last=static_cast<uint16_t>(71000);
 EXPECT_FALSE(state.on_system_state(last,system,now).mode_motion_authorized);
 EXPECT_FALSE(state.on_system_state(static_cast<uint16_t>(last-1),system,now).mode_motion_authorized);
 EXPECT_TRUE(state.on_system_state(static_cast<uint16_t>(last+1),system,now).mode_motion_authorized);
 system.session_id_echo=30;
 EXPECT_FALSE(state.on_system_state(static_cast<uint16_t>(last+2),system,now).accepted_for_current_context);
}

TEST(Protocol6, LegacyModeConfirmationConfigurationRemainsUnchanged) {
 washbot::Protocol5ModeStateConfig config;config.advance_confirmed_sequence_baseline=false;
 washbot::Protocol5ModeState state(config);auto now=std::chrono::steady_clock::now();
 state.on_transport_available(true);state.on_session(29,17,true,now);
 washbot::protocol5::SystemState system;system.boot_id=17;system.session_id_echo=29;
 system.mode=washbot::protocol5::RobotMode::AutoNavigation;system.state=washbot::protocol5::TaskState::Running;
 state.on_system_state(1000,system,now);state.on_mode_request(system.mode,now);
 auto actions=state.on_tick(now);ASSERT_EQ(actions.size(),1u);actions[0].request_sequence=7;state.on_send_result(actions[0],true,now);
 EXPECT_TRUE(state.on_system_state(1001,system,now).mode_motion_authorized);
 EXPECT_FALSE(state.on_system_state(33769,system,now).mode_motion_authorized);
}
