#pragma once
#include <cstddef>
#include <cstdint>
#include <vector>

namespace washbot_base_driver::protocol6_rc1 {

// One UDP datagram is one frame. The batch helper is all-or-nothing and
// deliberately bounded: at most 32 complete, individually framed datagrams.
constexpr std::size_t kMaxPayloadBytes = 64;
constexpr std::size_t kMaxDatagramBytes = 74;
constexpr std::size_t kMaxBatchFrames = 32;
constexpr uint8_t kWireVersion = 0x06;
enum class Direction : uint8_t { HostToMcu = 0, McuToHost = 1 };
enum class Type : uint8_t { Spray = 0x15, Camera = 0x16, Control = 0x20,
  Response = 0x21, Event = 0x22, LinkState = 0x23, Odom = 0x24,
  Imu = 0x25, ActionState = 0x26 };
// Wire values. Raw RESPONSE result is retained even when it is not listed.
enum class ControlOperation : uint8_t { Open=1, DriveGoal=2, TurnGoal=3,
  Lease=4, Stop=5, Close=6, Heartbeat=7 };
enum class ResponseResult : uint8_t { Accepted=0, InvalidArgument=1, NotReady=2,
  Busy=3, BadContext=4, Stale=5, Blocked=6, McuFault=7, Unsupported=8,
  IdConflict=9, BufferFull=10, InternalError=11 };
enum class EventKind : uint8_t { GoalReached=1, GoalBlocked=2, GoalFailed=3,
  GoalCancelled=4, Stopped=5, StopUnconfirmed=6 };
enum class Error : uint8_t { Ok = 0, NullInput, InvalidDirection, ShortFrame,
  OversizedFrame, InvalidHeader, InvalidVersion, UnknownType, WrongDirection,
  InvalidLength, CrcMismatch, WrongType, InvalidPayload, OpaqueDevicePayload,
  TooManyFrames };

struct Frame { Type type{}; uint16_t seq{}; std::vector<uint8_t> payload{}; };
struct Control { uint64_t boot_id{}; uint32_t session_id{}, request_id{}, action_id{},
  revision{}; int32_t target{}; uint16_t valid_ms{}; uint8_t operation{}, flags{};
  uint32_t mcu_time_ref_ms{}; };
struct Response { uint64_t boot_id{}; uint32_t session_id{}, reply_id{}; uint16_t ref_seq{};
  uint8_t ref_type{}, ref_op{}, result{}, detail{}; uint16_t reserved{}; };
struct Event { uint64_t boot_id{}; uint32_t session_id{}, event_id{}, request_id{},
  action_id{}, revision{}, stamp_ms{}; uint8_t event{}, reason{}; uint16_t reserved{}; };
struct LinkState { uint64_t boot_id{}; uint32_t stamp_ms{}, session_highwater{},
  active_session{}; uint8_t state{}, flags{}, fault_class{}, reserved{}; };
struct Odom { uint64_t boot_id{}; uint32_t sample_ms{}, continuity_epoch{};
  int32_t x_mm{}, y_mm{}, yaw_mrad{}; int16_t vx_mm_s{}, wz_mrad_s{};
  uint16_t valid_flags{}, reserved{}; };
struct Imu { uint64_t boot_id{}; uint32_t state_ms{}, attitude_rx_ms{}, gyro_rx_ms{},
  accel_rx_ms{}; int32_t roll_mrad{}, pitch_mrad{}, yaw_mrad{}, gyro_x_mrad_s{},
  gyro_y_mrad_s{}, gyro_z_mrad_s{}, accel_x_mm_s2{}, accel_y_mm_s2{}, accel_z_mm_s2{};
  uint8_t flags{}, calibration{}; uint16_t reference_epoch{}; };
struct ActionState { uint64_t boot_id{}; uint32_t session_id{}, state_ms{}, progress_ms{},
  action_id{}, revision{}, goal_request_id{}; int32_t target{}, progress{};
  uint32_t odom_epoch{}; uint16_t imu_reference_epoch{}, lease_remaining_ms{};
  uint8_t operation{}, phase_flags{}; uint32_t terminal_event_id{}, stop_request_id{}; };

// Envelope only: for 0x15/0x16 payloads no business validation is implied.
// Call validate_payload / a typed unpack function before using any payload.
// All output arguments are unchanged on error. No network or device IO.
uint16_t crc16_modbus(const uint8_t *data, std::size_t size);
const char *error_string(Error error);
Error decode_envelope(const uint8_t *bytes, std::size_t size, Direction dir, Frame &out);
Error encode_envelope(const Frame &frame, Direction dir, std::vector<uint8_t> &out);
Error decode_batch(const std::vector<std::vector<uint8_t>> &datagrams, Direction dir,
                   std::vector<Frame> &out);
// Returns OpaqueDevicePayload for 0x15/0x16: device-specific codec must validate it.
Error validate_payload(const Frame &frame, Direction dir);
Error pack(const Control &value, uint16_t seq, Frame &out);
Error unpack(const Frame &frame, Control &out);
Error pack(const Response &value, uint16_t seq, Direction dir, Frame &out);
Error unpack(const Frame &frame, Direction dir, Response &out);
Error pack(const Event &value, uint16_t seq, Frame &out);
Error unpack(const Frame &frame, Event &out);
Error pack(const LinkState &value, uint16_t seq, Frame &out);
Error unpack(const Frame &frame, LinkState &out);
Error pack(const Odom &value, uint16_t seq, Frame &out);
Error unpack(const Frame &frame, Odom &out);
Error pack(const Imu &value, uint16_t seq, Frame &out);
Error unpack(const Frame &frame, Imu &out);
Error pack(const ActionState &value, uint16_t seq, Frame &out);
Error unpack(const Frame &frame, ActionState &out);
}  // namespace washbot_base_driver::protocol6_rc1
