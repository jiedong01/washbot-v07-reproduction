# WashBot UDP Discovery Protocol v1

## Purpose

UDP discovery is a read-only LAN service-discovery path. It finds the
WashBot API endpoint; it does not report RobotState and cannot carry commands.

## Transport

- responder bind: `0.0.0.0:37020/udp`
- client destination: `255.255.255.255:37020`
- one request produces a unicast response to the datagram source
- the app uses `remoteInfo.address` as the candidate IP

Request:

```json
{"magic":"WASHBOT_DISCOVER","version":1}
```

Response:

```json
{
  "magic": "WASHBOT_DISCOVERY",
  "version": 1,
  "service": "washbot-api",
  "api_version": "v1",
  "robot_id": "washbot-001",
  "robot_name": "WashBot",
  "api_port": 8000
}
```

The response intentionally contains no robot IP. DHCP and multi-interface
selection are resolved from the UDP packet source address.

## Validation and throttling

The responder ignores malformed JSON, unknown magic values, and versions other
than integer `1`. Each source IP receives at most one reply per configured
throttle window (default 200 ms).

## Identity verification

A UDP reply is only a candidate. Before showing it as a verified robot, the
client must call:

```text
GET http://<remoteInfo.address>:<api_port>/api/v1/health
```

The health response must match `service=washbot-api`, `api_version=v1`, and the
same `robot_id`.

## Security boundary

The UDP responder supports only DISCOVER → DISCOVERY. It has no task, navigation,
shell, subprocess, ROS command, Nav2, base-driver, motion-gate, MCU, PWM, pump,
valve, or actuator integration.
