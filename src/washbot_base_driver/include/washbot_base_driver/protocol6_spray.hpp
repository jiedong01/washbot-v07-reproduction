#pragma once
#include "washbot_base_driver/protocol6_rc1.hpp"
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace washbot_base_driver::protocol6_spray {
namespace wire = washbot_base_driver::protocol6_rc1;
constexpr uint8_t kHeight=1, kPitch=2, kWater=4, kFoam=8;
struct Context { uint64_t boot_id{}; uint32_t session_id{}, request_id{}; };
// Business body only: exactly one mask bit; unselected values and reserved zero.
struct CommandBody {
  uint8_t mask{}, water{}, foam{}, reserved{};
  uint16_t height_mm{};
  int16_t pitch_mrad{};
};
// Public fields retain raw wire values and can be modified by callers. Check
// structurally_valid() before interpreting even availability. This checks wire
// structure only: it does not establish source, boot/session association,
// freshness, execution, or physical completion. The optional accessors return
// nullopt when any field breaks wire structure or their own validity bit is off.
struct State {
  uint64_t boot_id{};
  uint32_t stamp_ms{}, session_id{}, request_id{};
  uint16_t height_mm_raw{};
  int16_t pitch_mrad_raw{};
  uint8_t water_raw{}, foam_raw{}, available_mask{}, valid_mask{}, reached_mask{},
          fault{}, axis_motion{}, reserved{};
  bool structurally_valid() const;
  // false also means the structure is invalid; it does not establish that
  // hardware is absent. Check structurally_valid() first.
  bool available(uint8_t bit) const;
  std::optional<uint16_t> height_mm() const;
  std::optional<int16_t> pitch_mrad() const;
  // These are commanded GPIO outputs, not valve movement or fluid flow.
  std::optional<bool> water_output() const;
  std::optional<bool> foam_output() const;
  std::optional<bool> height_reached() const;
  std::optional<bool> pitch_reached() const;
  // 1=moving, 2=stopped; nullopt=unknown or invalid. Stopped is not reached.
  std::optional<uint8_t> height_motion() const;
  std::optional<uint8_t> pitch_motion() const;
};
// No mechanical-range promises: MCU admission and hardware configuration decide.
wire::Error encode_body(const CommandBody &, std::array<uint8_t,8> &);
wire::Error decode_body(const std::array<uint8_t,8> &, CommandBody &);
wire::Error pack_command(const Context &, const CommandBody &, uint16_t seq, wire::Frame &);
wire::Error unpack_command(const wire::Frame &, Context &, CommandBody &);
wire::Error encode_command(const Context &, const CommandBody &, uint16_t seq,
                           std::vector<uint8_t> &);
// Structural parsing only, no trust, freshness, ordering, or request completion.
// The owner must first verify source endpoint and then enforce current boot,
// session, sequence/freshness and the common response/request association.
wire::Error unpack_state(const wire::Frame &, State &);
wire::Error decode_state(const uint8_t *, std::size_t, State &, uint16_t &seq);
// Structural validity and exact nonzero ID equality only; no source, freshness,
// per-axis execution, or arrival proof.
bool matches_context(const State &, const Context &);
}  // namespace washbot_base_driver::protocol6_spray
