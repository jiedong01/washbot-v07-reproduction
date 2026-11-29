#include "washbot_base_driver/protocol6_rc1.hpp"

#include <limits>
#include <stdexcept>
#include <utility>

namespace washbot_base_driver::protocol6_rc1 {
namespace {
bool valid_direction(Direction d) {
  return d == Direction::HostToMcu || d == Direction::McuToHost;
}
uint64_t get(const uint8_t *p, unsigned n) {
  uint64_t result = 0;
  for (unsigned i=0; i<n; ++i) result |= uint64_t(p[i]) << (8*i);
  return result;
}
void put(std::vector<uint8_t> &p, uint64_t v, unsigned n) {
  for (unsigned i=0; i<n; ++i) p.push_back(static_cast<uint8_t>(v >> (8*i)));
}
int32_t signed32(uint32_t v) {
  if (v <= uint32_t(std::numeric_limits<int32_t>::max())) return static_cast<int32_t>(v);
  return -1 - static_cast<int32_t>(std::numeric_limits<uint32_t>::max() - v);
}
int16_t signed16(uint16_t v) {
  if (v <= uint16_t(std::numeric_limits<int16_t>::max())) return static_cast<int16_t>(v);
  return static_cast<int16_t>(-1 - static_cast<int32_t>(std::numeric_limits<uint16_t>::max() - v));
}
Error expected_length(Type type, Direction d, std::size_t &n) {
  if (!valid_direction(d)) return Error::InvalidDirection;
  switch (type) {
    case Type::Spray: n=d==Direction::HostToMcu ? 24 : 32; return Error::Ok;
    case Type::Camera: n=d==Direction::HostToMcu ? 20 : 32; return Error::Ok;
    case Type::Response: n=24; return Error::Ok;
    case Type::Control:
      if (d!=Direction::HostToMcu) return Error::WrongDirection;
      n=36; return Error::Ok;
    case Type::Event:
    case Type::Odom:
      if (d!=Direction::McuToHost) return Error::WrongDirection;
      n=36; return Error::Ok;
    case Type::LinkState:
      if (d!=Direction::McuToHost) return Error::WrongDirection;
      n=24; return Error::Ok;
    case Type::Imu:
      if (d!=Direction::McuToHost) return Error::WrongDirection;
      n=64; return Error::Ok;
    case Type::ActionState:
      if (d!=Direction::McuToHost) return Error::WrongDirection;
      n=58; return Error::Ok;
    default: return Error::UnknownType;
  }
}
Error check_shape(const Frame &f, Direction d) {
  std::size_t n=0;
  const auto error=expected_length(f.type,d,n);
  if (error != Error::Ok) return error;
  return f.payload.size()==n ? Error::Ok : Error::InvalidLength;
}
}  // namespace

uint16_t crc16_modbus(const uint8_t *data, std::size_t size) {
  if (!data && size) throw std::invalid_argument("crc16_modbus: null data");
  uint16_t crc=0xffff;
  for (std::size_t i=0; i<size; ++i) {
    crc ^= data[i];
    for (unsigned bit=0; bit<8; ++bit) {
      crc=static_cast<uint16_t>((crc >> 1) ^ ((crc & 1u) ? 0xa001u : 0u));
    }
  }
  return crc;
}
const char *error_string(Error e) {
  switch (e) {
    case Error::Ok: return "ok";
    case Error::NullInput: return "null input";
    case Error::InvalidDirection: return "invalid direction";
    case Error::ShortFrame: return "frame shorter than header and CRC";
    case Error::OversizedFrame: return "frame exceeds 74 bytes";
    case Error::InvalidHeader: return "invalid frame header";
    case Error::InvalidVersion: return "invalid wire version";
    case Error::UnknownType: return "unknown RC1 type";
    case Error::WrongDirection: return "type not allowed in this direction";
    case Error::InvalidLength: return "invalid or inconsistent frame length";
    case Error::CrcMismatch: return "CRC mismatch";
    case Error::WrongType: return "wrong type for typed decoder";
    case Error::InvalidPayload: return "invalid payload field";
    case Error::OpaqueDevicePayload: return "device business codec required";
    case Error::TooManyFrames: return "batch exceeds 32 datagrams";
    default: return "unknown codec error";
  }
}
Error decode_envelope(const uint8_t *bytes, std::size_t size, Direction dir, Frame &out) {
  if (!valid_direction(dir)) return Error::InvalidDirection;
  if (!bytes) return Error::NullInput;
  if (size<10) return Error::ShortFrame;
  if (size>kMaxDatagramBytes) return Error::OversizedFrame;
  if (bytes[0]!=0xaa || bytes[1]!=0x55) return Error::InvalidHeader;
  if (bytes[2]!=kWireVersion) return Error::InvalidVersion;
  std::size_t expected=0;
  const auto type=static_cast<Type>(bytes[3]);
  const auto error=expected_length(type,dir,expected);
  if (error!=Error::Ok) return error;
  const auto n=static_cast<std::size_t>(get(bytes+6,2));
  if (n>kMaxPayloadBytes || n!=expected || size!=n+10) return Error::InvalidLength;
  if (get(bytes+8+n,2)!=crc16_modbus(bytes,8+n)) return Error::CrcMismatch;
  Frame copy;
  copy.type=type; copy.seq=static_cast<uint16_t>(get(bytes+4,2));
  copy.payload.assign(bytes+8,bytes+8+n);
  out=std::move(copy);
  return Error::Ok;
}
Error encode_envelope(const Frame &frame, Direction dir, std::vector<uint8_t> &out) {
  const auto error=check_shape(frame,dir);
  if (error!=Error::Ok) return error;
  std::vector<uint8_t> copy;
  copy.reserve(frame.payload.size()+10);
  copy.push_back(0xaa); copy.push_back(0x55); copy.push_back(kWireVersion);
  copy.push_back(static_cast<uint8_t>(frame.type));
  put(copy,frame.seq,2); put(copy,frame.payload.size(),2);
  copy.insert(copy.end(),frame.payload.begin(),frame.payload.end());
  put(copy,crc16_modbus(copy.data(),copy.size()),2);
  out=std::move(copy);
  return Error::Ok;
}
Error decode_batch(const std::vector<std::vector<uint8_t>> &datagrams, Direction dir,
                   std::vector<Frame> &out) {
  if (!valid_direction(dir)) return Error::InvalidDirection;
  if (datagrams.size()>kMaxBatchFrames) return Error::TooManyFrames;
  std::vector<Frame> copy; copy.reserve(datagrams.size());
  for (const auto &bytes:datagrams) {
    Frame f;
    const auto error=decode_envelope(bytes.data(),bytes.size(),dir,f);
    if (error!=Error::Ok) return error;
    copy.push_back(std::move(f));
  }
  out=std::move(copy);
  return Error::Ok;
}
Error validate_payload(const Frame &f, Direction dir) {
  const auto shape=check_shape(f,dir);
  if (shape!=Error::Ok) return shape;
  if (f.type==Type::Spray || f.type==Type::Camera) return Error::OpaqueDevicePayload;
  const uint8_t *p=f.payload.data();
  if (get(p,8)==0) return Error::InvalidPayload;
  switch (f.type) {
    case Type::Control: {
      if (get(p+8,4)==0 || get(p+12,4)==0 || p[31]!=0 || p[30]<1 || p[30]>7)
        return Error::InvalidPayload;
      const uint64_t action=get(p+16,4), revision=get(p+20,4), target=get(p+24,4);
      const uint64_t valid=get(p+28,2), time=get(p+32,4);
      if (p[30]==2 || p[30]==3) {
        if (!action || !revision || !target || !valid) return Error::InvalidPayload;
      } else if (p[30]==4) {
        if (!action || revision || target || !valid) return Error::InvalidPayload;
      } else if (action || revision || target || valid || time) return Error::InvalidPayload;
      return Error::Ok;
    }
    case Type::Response:
      if (get(p+8,4)==0 || get(p+12,4)==0 || p[21]!=0 || get(p+22,2)!=0)
        return Error::InvalidPayload;
      if (dir==Direction::HostToMcu && (p[18]!=0x22 || p[19]!=0 || p[20]!=0))
        return Error::InvalidPayload;
      return Error::Ok;
    case Type::Event:
      if (!get(p+8,4) || !get(p+12,4) || !get(p+16,4) ||
          p[32]<1 || p[32]>6 || p[33]>7 || get(p+34,2)!=0)
        return Error::InvalidPayload;
      if (p[32]<=4) {
        if (!get(p+20,4) || !get(p+24,4)) return Error::InvalidPayload;
      } else if (get(p+20,4) || get(p+24,4)) return Error::InvalidPayload;
      return Error::Ok;
    case Type::LinkState:
      return (p[20]<=3 && !(p[21]&0xe0) && p[22]<=2 && p[23]==0)
        ? Error::Ok : Error::InvalidPayload;
    case Type::Odom:
      return (get(p+32,2)<=3 && get(p+34,2)==0 &&
              (!get(p+32,2) || get(p+12,4)))
        ? Error::Ok : Error::InvalidPayload;
    case Type::Imu:
      return (!(p[60]&0x80) && p[61]<=3 && (!(p[60]&0x40) || get(p+62,2)))
        ? Error::Ok : Error::InvalidPayload;
    case Type::ActionState:
      return ((p[48]==0 || p[48]==2 || p[48]==3) &&
              !(p[49]&0x80) && (p[49]&7)<=4)
        ? Error::Ok : Error::InvalidPayload;
    default: return Error::UnknownType;
  }
}

Error pack(const Control &value, uint16_t seq, Frame &out) {
  Frame copy; copy.type=Type::Control; copy.seq=seq;
  copy.payload.reserve(36);
  put(copy.payload,static_cast<uint64_t>(value.boot_id),8);
  put(copy.payload,static_cast<uint64_t>(value.session_id),4);
  put(copy.payload,static_cast<uint64_t>(value.request_id),4);
  put(copy.payload,static_cast<uint64_t>(value.action_id),4);
  put(copy.payload,static_cast<uint64_t>(value.revision),4);
  put(copy.payload,static_cast<uint32_t>(value.target),4);
  put(copy.payload,static_cast<uint64_t>(value.valid_ms),2);
  put(copy.payload,static_cast<uint64_t>(value.operation),1);
  put(copy.payload,static_cast<uint64_t>(value.flags),1);
  put(copy.payload,static_cast<uint64_t>(value.mcu_time_ref_ms),4);
  const auto error=validate_payload(copy,Direction::HostToMcu);
  if (error!=Error::Ok) return error;
  out=std::move(copy); return Error::Ok;
}
Error unpack(const Frame &frame, Control &out) {
  if (frame.type!=Type::Control) return Error::WrongType;
  const auto error=validate_payload(frame,Direction::HostToMcu);
  if (error!=Error::Ok) return error;
  Control copy; const uint8_t *p=frame.payload.data();
  copy.boot_id=static_cast<uint64_t>(get(p+0,8));
  copy.session_id=static_cast<uint32_t>(get(p+8,4));
  copy.request_id=static_cast<uint32_t>(get(p+12,4));
  copy.action_id=static_cast<uint32_t>(get(p+16,4));
  copy.revision=static_cast<uint32_t>(get(p+20,4));
  copy.target=signed32(static_cast<uint32_t>(get(p+24,4)));
  copy.valid_ms=static_cast<uint16_t>(get(p+28,2));
  copy.operation=static_cast<uint8_t>(get(p+30,1));
  copy.flags=static_cast<uint8_t>(get(p+31,1));
  copy.mcu_time_ref_ms=static_cast<uint32_t>(get(p+32,4));
  out=copy; return Error::Ok;
}

Error pack(const Response &value, uint16_t seq, Direction dir, Frame &out) {
  Frame copy; copy.type=Type::Response; copy.seq=seq;
  copy.payload.reserve(24);
  put(copy.payload,static_cast<uint64_t>(value.boot_id),8);
  put(copy.payload,static_cast<uint64_t>(value.session_id),4);
  put(copy.payload,static_cast<uint64_t>(value.reply_id),4);
  put(copy.payload,static_cast<uint64_t>(value.ref_seq),2);
  put(copy.payload,static_cast<uint64_t>(value.ref_type),1);
  put(copy.payload,static_cast<uint64_t>(value.ref_op),1);
  put(copy.payload,static_cast<uint64_t>(value.result),1);
  put(copy.payload,static_cast<uint64_t>(value.detail),1);
  put(copy.payload,static_cast<uint64_t>(value.reserved),2);
  const auto error=validate_payload(copy,dir);
  if (error!=Error::Ok) return error;
  out=std::move(copy); return Error::Ok;
}
Error unpack(const Frame &frame, Direction dir, Response &out) {
  if (frame.type!=Type::Response) return Error::WrongType;
  const auto error=validate_payload(frame,dir);
  if (error!=Error::Ok) return error;
  Response copy; const uint8_t *p=frame.payload.data();
  copy.boot_id=static_cast<uint64_t>(get(p+0,8));
  copy.session_id=static_cast<uint32_t>(get(p+8,4));
  copy.reply_id=static_cast<uint32_t>(get(p+12,4));
  copy.ref_seq=static_cast<uint16_t>(get(p+16,2));
  copy.ref_type=static_cast<uint8_t>(get(p+18,1));
  copy.ref_op=static_cast<uint8_t>(get(p+19,1));
  copy.result=static_cast<uint8_t>(get(p+20,1));
  copy.detail=static_cast<uint8_t>(get(p+21,1));
  copy.reserved=static_cast<uint16_t>(get(p+22,2));
  out=copy; return Error::Ok;
}

Error pack(const Event &value, uint16_t seq, Frame &out) {
  Frame copy; copy.type=Type::Event; copy.seq=seq;
  copy.payload.reserve(36);
  put(copy.payload,static_cast<uint64_t>(value.boot_id),8);
  put(copy.payload,static_cast<uint64_t>(value.session_id),4);
  put(copy.payload,static_cast<uint64_t>(value.event_id),4);
  put(copy.payload,static_cast<uint64_t>(value.request_id),4);
  put(copy.payload,static_cast<uint64_t>(value.action_id),4);
  put(copy.payload,static_cast<uint64_t>(value.revision),4);
  put(copy.payload,static_cast<uint64_t>(value.stamp_ms),4);
  put(copy.payload,static_cast<uint64_t>(value.event),1);
  put(copy.payload,static_cast<uint64_t>(value.reason),1);
  put(copy.payload,static_cast<uint64_t>(value.reserved),2);
  const auto error=validate_payload(copy,Direction::McuToHost);
  if (error!=Error::Ok) return error;
  out=std::move(copy); return Error::Ok;
}
Error unpack(const Frame &frame, Event &out) {
  if (frame.type!=Type::Event) return Error::WrongType;
  const auto error=validate_payload(frame,Direction::McuToHost);
  if (error!=Error::Ok) return error;
  Event copy; const uint8_t *p=frame.payload.data();
  copy.boot_id=static_cast<uint64_t>(get(p+0,8));
  copy.session_id=static_cast<uint32_t>(get(p+8,4));
  copy.event_id=static_cast<uint32_t>(get(p+12,4));
  copy.request_id=static_cast<uint32_t>(get(p+16,4));
  copy.action_id=static_cast<uint32_t>(get(p+20,4));
  copy.revision=static_cast<uint32_t>(get(p+24,4));
  copy.stamp_ms=static_cast<uint32_t>(get(p+28,4));
  copy.event=static_cast<uint8_t>(get(p+32,1));
  copy.reason=static_cast<uint8_t>(get(p+33,1));
  copy.reserved=static_cast<uint16_t>(get(p+34,2));
  out=copy; return Error::Ok;
}

Error pack(const LinkState &value, uint16_t seq, Frame &out) {
  Frame copy; copy.type=Type::LinkState; copy.seq=seq;
  copy.payload.reserve(24);
  put(copy.payload,static_cast<uint64_t>(value.boot_id),8);
  put(copy.payload,static_cast<uint64_t>(value.stamp_ms),4);
  put(copy.payload,static_cast<uint64_t>(value.session_highwater),4);
  put(copy.payload,static_cast<uint64_t>(value.active_session),4);
  put(copy.payload,static_cast<uint64_t>(value.state),1);
  put(copy.payload,static_cast<uint64_t>(value.flags),1);
  put(copy.payload,static_cast<uint64_t>(value.fault_class),1);
  put(copy.payload,static_cast<uint64_t>(value.reserved),1);
  const auto error=validate_payload(copy,Direction::McuToHost);
  if (error!=Error::Ok) return error;
  out=std::move(copy); return Error::Ok;
}
Error unpack(const Frame &frame, LinkState &out) {
  if (frame.type!=Type::LinkState) return Error::WrongType;
  const auto error=validate_payload(frame,Direction::McuToHost);
  if (error!=Error::Ok) return error;
  LinkState copy; const uint8_t *p=frame.payload.data();
  copy.boot_id=static_cast<uint64_t>(get(p+0,8));
  copy.stamp_ms=static_cast<uint32_t>(get(p+8,4));
  copy.session_highwater=static_cast<uint32_t>(get(p+12,4));
  copy.active_session=static_cast<uint32_t>(get(p+16,4));
  copy.state=static_cast<uint8_t>(get(p+20,1));
  copy.flags=static_cast<uint8_t>(get(p+21,1));
  copy.fault_class=static_cast<uint8_t>(get(p+22,1));
  copy.reserved=static_cast<uint8_t>(get(p+23,1));
  out=copy; return Error::Ok;
}

Error pack(const Odom &value, uint16_t seq, Frame &out) {
  Frame copy; copy.type=Type::Odom; copy.seq=seq;
  copy.payload.reserve(36);
  put(copy.payload,static_cast<uint64_t>(value.boot_id),8);
  put(copy.payload,static_cast<uint64_t>(value.sample_ms),4);
  put(copy.payload,static_cast<uint64_t>(value.continuity_epoch),4);
  put(copy.payload,static_cast<uint32_t>(value.x_mm),4);
  put(copy.payload,static_cast<uint32_t>(value.y_mm),4);
  put(copy.payload,static_cast<uint32_t>(value.yaw_mrad),4);
  put(copy.payload,static_cast<uint16_t>(value.vx_mm_s),2);
  put(copy.payload,static_cast<uint16_t>(value.wz_mrad_s),2);
  put(copy.payload,static_cast<uint64_t>(value.valid_flags),2);
  put(copy.payload,static_cast<uint64_t>(value.reserved),2);
  const auto error=validate_payload(copy,Direction::McuToHost);
  if (error!=Error::Ok) return error;
  out=std::move(copy); return Error::Ok;
}
Error unpack(const Frame &frame, Odom &out) {
  if (frame.type!=Type::Odom) return Error::WrongType;
  const auto error=validate_payload(frame,Direction::McuToHost);
  if (error!=Error::Ok) return error;
  Odom copy; const uint8_t *p=frame.payload.data();
  copy.boot_id=static_cast<uint64_t>(get(p+0,8));
  copy.sample_ms=static_cast<uint32_t>(get(p+8,4));
  copy.continuity_epoch=static_cast<uint32_t>(get(p+12,4));
  copy.x_mm=signed32(static_cast<uint32_t>(get(p+16,4)));
  copy.y_mm=signed32(static_cast<uint32_t>(get(p+20,4)));
  copy.yaw_mrad=signed32(static_cast<uint32_t>(get(p+24,4)));
  copy.vx_mm_s=signed16(static_cast<uint16_t>(get(p+28,2)));
  copy.wz_mrad_s=signed16(static_cast<uint16_t>(get(p+30,2)));
  copy.valid_flags=static_cast<uint16_t>(get(p+32,2));
  copy.reserved=static_cast<uint16_t>(get(p+34,2));
  out=copy; return Error::Ok;
}

Error pack(const Imu &value, uint16_t seq, Frame &out) {
  Frame copy; copy.type=Type::Imu; copy.seq=seq;
  copy.payload.reserve(64);
  put(copy.payload,static_cast<uint64_t>(value.boot_id),8);
  put(copy.payload,static_cast<uint64_t>(value.state_ms),4);
  put(copy.payload,static_cast<uint64_t>(value.attitude_rx_ms),4);
  put(copy.payload,static_cast<uint64_t>(value.gyro_rx_ms),4);
  put(copy.payload,static_cast<uint64_t>(value.accel_rx_ms),4);
  put(copy.payload,static_cast<uint32_t>(value.roll_mrad),4);
  put(copy.payload,static_cast<uint32_t>(value.pitch_mrad),4);
  put(copy.payload,static_cast<uint32_t>(value.yaw_mrad),4);
  put(copy.payload,static_cast<uint32_t>(value.gyro_x_mrad_s),4);
  put(copy.payload,static_cast<uint32_t>(value.gyro_y_mrad_s),4);
  put(copy.payload,static_cast<uint32_t>(value.gyro_z_mrad_s),4);
  put(copy.payload,static_cast<uint32_t>(value.accel_x_mm_s2),4);
  put(copy.payload,static_cast<uint32_t>(value.accel_y_mm_s2),4);
  put(copy.payload,static_cast<uint32_t>(value.accel_z_mm_s2),4);
  put(copy.payload,static_cast<uint64_t>(value.flags),1);
  put(copy.payload,static_cast<uint64_t>(value.calibration),1);
  put(copy.payload,static_cast<uint64_t>(value.reference_epoch),2);
  const auto error=validate_payload(copy,Direction::McuToHost);
  if (error!=Error::Ok) return error;
  out=std::move(copy); return Error::Ok;
}
Error unpack(const Frame &frame, Imu &out) {
  if (frame.type!=Type::Imu) return Error::WrongType;
  const auto error=validate_payload(frame,Direction::McuToHost);
  if (error!=Error::Ok) return error;
  Imu copy; const uint8_t *p=frame.payload.data();
  copy.boot_id=static_cast<uint64_t>(get(p+0,8));
  copy.state_ms=static_cast<uint32_t>(get(p+8,4));
  copy.attitude_rx_ms=static_cast<uint32_t>(get(p+12,4));
  copy.gyro_rx_ms=static_cast<uint32_t>(get(p+16,4));
  copy.accel_rx_ms=static_cast<uint32_t>(get(p+20,4));
  copy.roll_mrad=signed32(static_cast<uint32_t>(get(p+24,4)));
  copy.pitch_mrad=signed32(static_cast<uint32_t>(get(p+28,4)));
  copy.yaw_mrad=signed32(static_cast<uint32_t>(get(p+32,4)));
  copy.gyro_x_mrad_s=signed32(static_cast<uint32_t>(get(p+36,4)));
  copy.gyro_y_mrad_s=signed32(static_cast<uint32_t>(get(p+40,4)));
  copy.gyro_z_mrad_s=signed32(static_cast<uint32_t>(get(p+44,4)));
  copy.accel_x_mm_s2=signed32(static_cast<uint32_t>(get(p+48,4)));
  copy.accel_y_mm_s2=signed32(static_cast<uint32_t>(get(p+52,4)));
  copy.accel_z_mm_s2=signed32(static_cast<uint32_t>(get(p+56,4)));
  copy.flags=static_cast<uint8_t>(get(p+60,1));
  copy.calibration=static_cast<uint8_t>(get(p+61,1));
  copy.reference_epoch=static_cast<uint16_t>(get(p+62,2));
  out=copy; return Error::Ok;
}

Error pack(const ActionState &value, uint16_t seq, Frame &out) {
  Frame copy; copy.type=Type::ActionState; copy.seq=seq;
  copy.payload.reserve(58);
  put(copy.payload,static_cast<uint64_t>(value.boot_id),8);
  put(copy.payload,static_cast<uint64_t>(value.session_id),4);
  put(copy.payload,static_cast<uint64_t>(value.state_ms),4);
  put(copy.payload,static_cast<uint64_t>(value.progress_ms),4);
  put(copy.payload,static_cast<uint64_t>(value.action_id),4);
  put(copy.payload,static_cast<uint64_t>(value.revision),4);
  put(copy.payload,static_cast<uint64_t>(value.goal_request_id),4);
  put(copy.payload,static_cast<uint32_t>(value.target),4);
  put(copy.payload,static_cast<uint32_t>(value.progress),4);
  put(copy.payload,static_cast<uint64_t>(value.odom_epoch),4);
  put(copy.payload,static_cast<uint64_t>(value.imu_reference_epoch),2);
  put(copy.payload,static_cast<uint64_t>(value.lease_remaining_ms),2);
  put(copy.payload,static_cast<uint64_t>(value.operation),1);
  put(copy.payload,static_cast<uint64_t>(value.phase_flags),1);
  put(copy.payload,static_cast<uint64_t>(value.terminal_event_id),4);
  put(copy.payload,static_cast<uint64_t>(value.stop_request_id),4);
  const auto error=validate_payload(copy,Direction::McuToHost);
  if (error!=Error::Ok) return error;
  out=std::move(copy); return Error::Ok;
}
Error unpack(const Frame &frame, ActionState &out) {
  if (frame.type!=Type::ActionState) return Error::WrongType;
  const auto error=validate_payload(frame,Direction::McuToHost);
  if (error!=Error::Ok) return error;
  ActionState copy; const uint8_t *p=frame.payload.data();
  copy.boot_id=static_cast<uint64_t>(get(p+0,8));
  copy.session_id=static_cast<uint32_t>(get(p+8,4));
  copy.state_ms=static_cast<uint32_t>(get(p+12,4));
  copy.progress_ms=static_cast<uint32_t>(get(p+16,4));
  copy.action_id=static_cast<uint32_t>(get(p+20,4));
  copy.revision=static_cast<uint32_t>(get(p+24,4));
  copy.goal_request_id=static_cast<uint32_t>(get(p+28,4));
  copy.target=signed32(static_cast<uint32_t>(get(p+32,4)));
  copy.progress=signed32(static_cast<uint32_t>(get(p+36,4)));
  copy.odom_epoch=static_cast<uint32_t>(get(p+40,4));
  copy.imu_reference_epoch=static_cast<uint16_t>(get(p+44,2));
  copy.lease_remaining_ms=static_cast<uint16_t>(get(p+46,2));
  copy.operation=static_cast<uint8_t>(get(p+48,1));
  copy.phase_flags=static_cast<uint8_t>(get(p+49,1));
  copy.terminal_event_id=static_cast<uint32_t>(get(p+50,4));
  copy.stop_request_id=static_cast<uint32_t>(get(p+54,4));
  out=copy; return Error::Ok;
}
}  // namespace washbot_base_driver::protocol6_rc1
