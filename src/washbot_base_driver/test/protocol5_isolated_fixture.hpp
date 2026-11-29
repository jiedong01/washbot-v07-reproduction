#pragma once

// This file is compiled only into the non-installed isolated test executable.
// The production driver has no switch that enables these synthetic constants.
#include <algorithm>
#include <arpa/inet.h>
#include <cstdlib>
#include <fstream>
#include <iterator>
#include <string>

namespace washbot::protocol5::isolated_test
{
inline bool loopback_v4(const std::string &address)
{
  in_addr value{};
  return inet_pton(AF_INET, address.c_str(), &value) == 1 &&
         (ntohl(value.s_addr) >> 24U) == 127U;
}

inline std::string environment(const char *name)
{
  const char *value = std::getenv(name);
  return value == nullptr ? std::string{} : std::string(value);
}

inline bool isolated_dds_profile()
{
  const auto path = environment("FASTRTPS_DEFAULT_PROFILES_FILE");
  std::ifstream file(path, std::ios::binary);
  if (!file) {return false;}
  const std::string actual((std::istreambuf_iterator<char>(file)),
                            std::istreambuf_iterator<char>());
  const std::string expected = R"XML(<?xml version="1.0" encoding="UTF-8"?>
<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
  <transport_descriptors>
    <transport_descriptor>
      <transport_id>V2LoopbackOnly</transport_id>
      <type>UDPv4</type>
      <interfaceWhiteList><address>127.0.0.1</address></interfaceWhiteList>
    </transport_descriptor>
  </transport_descriptors>
  <participant profile_name="V2IsolatedComponents" is_default_profile="true">
    <rtps>
      <useBuiltinTransports>false</useBuiltinTransports>
      <userTransports><transport_id>V2LoopbackOnly</transport_id></userTransports>
    </rtps>
  </participant>
</profiles>
)XML";
  return actual == expected;
}

inline bool isolated_dds_environment()
{
  const auto domain = environment("ROS_DOMAIN_ID");
  if (domain.size() != 3 || !std::all_of(domain.begin(), domain.end(),
      [](unsigned char c) {return c >= '0' && c <= '9';})) {return false;}
  const int domain_id = std::stoi(domain);
  return domain_id >= 160 && domain_id <= 189 &&
         environment("ROS_LOCALHOST_ONLY") == "1" &&
         environment("RMW_IMPLEMENTATION") == "rmw_fastrtps_cpp" &&
         isolated_dds_profile();
}

inline bool allowed(const std::string &name_space, const std::string &transport,
                    const std::string &local, int local_port,
                    const std::string &remote, int remote_port,
                    bool verify_ip, bool verify_port)
{
  return isolated_dds_environment() && name_space.rfind("/washbot_debug_test/", 0) == 0 &&
         transport == "udp" && loopback_v4(local) && loopback_v4(remote) &&
         local_port > 0 && local_port <= 65535 && remote_port > 0 && remote_port <= 65535 &&
         verify_ip && verify_port;
}
}  // namespace washbot::protocol5::isolated_test
