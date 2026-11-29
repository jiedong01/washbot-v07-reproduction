#!/usr/bin/env python3

import importlib.util
import pathlib
import struct
import sys
import unittest


MODULE_PATH = (
    pathlib.Path(__file__).resolve().parents[1]
    / "tools"
    / "fake_mcu_protocol4.py"
)
SPEC = importlib.util.spec_from_file_location(
    "fake_mcu_protocol4_p44", MODULE_PATH
)
fake = importlib.util.module_from_spec(SPEC)
assert SPEC.loader is not None
sys.modules[SPEC.name] = fake
SPEC.loader.exec_module(fake)


def controller():
    args = fake.build_argument_parser().parse_args(["--transport", "udp"])
    instance = fake.FakeLowerController(args)
    stop_payload = struct.pack(
        fake.CMD_FORMAT,
        0x1234,
        0,
        0,
        100,
        fake.MODE_STOP,
        fake.FLAG_COMMAND_VALID | fake.FLAG_ACTIVE_BRAKE_REQUEST,
    )
    instance.handle_frame(fake.Frame(fake.TYPE_CMD_VEL, 1, stop_payload), 1.0)
    return instance


def frames(instance):
    stats = fake.ParserStats()
    result = [
        fake.decode_datagram(response, stats)
        for response in instance.pending_responses
    ]
    instance.pending_responses.clear()
    assert all(frame is not None for frame in result)
    return result


class Protocol44MaintenanceFakeTests(unittest.TestCase):
    def test_get_returns_ack_then_report(self):
        instance = controller()
        payload = struct.pack(fake.GET_PARAM_FORMAT, 2, 0x0011)
        instance.handle_frame(
            fake.Frame(fake.TYPE_GET_PARAM, 2, payload), 1.1
        )
        response = frames(instance)
        self.assertEqual(
            [item.message_type for item in response], [0x7E, 0x11]
        )
        ack = struct.unpack(
            fake.MAINTENANCE_RESPONSE_FORMAT, response[0].payload
        )
        report = struct.unpack(fake.PARAM_REPORT_FORMAT, response[1].payload)
        self.assertEqual(ack, (2, fake.TYPE_GET_PARAM, 0, 0, 1))
        self.assertEqual(report[0:3], (2, 0x0011, 1))
        self.assertEqual(report[6], 150)
        self.assertEqual(report[7], 1)

    def test_set_changes_version_and_readback(self):
        instance = controller()
        payload = struct.pack(
            fake.SET_PARAM_FORMAT, 2, 0x0011, 1, 0, 175
        )
        instance.handle_frame(
            fake.Frame(fake.TYPE_SET_PARAM, 2, payload), 1.1
        )
        response = frames(instance)
        self.assertEqual(len(response), 1)
        ack = struct.unpack(
            fake.MAINTENANCE_RESPONSE_FORMAT, response[0].payload
        )
        self.assertEqual(ack, (2, fake.TYPE_SET_PARAM, 0, 0, 2))

        get_payload = struct.pack(fake.GET_PARAM_FORMAT, 3, 0x0011)
        instance.handle_frame(
            fake.Frame(fake.TYPE_GET_PARAM, 3, get_payload), 1.2
        )
        response = frames(instance)
        report = struct.unpack(fake.PARAM_REPORT_FORMAT, response[1].payload)
        self.assertEqual(report[6], 175)
        self.assertEqual(report[7], 2)
        self.assertEqual(report[4], 0)

    def test_duplicate_request_replays_identical_cached_response(self):
        instance = controller()
        payload = struct.pack(fake.GET_PARAM_FORMAT, 2, 0x0011)
        frame = fake.Frame(fake.TYPE_GET_PARAM, 2, payload)
        instance.handle_frame(frame, 1.1)
        first = list(instance.pending_responses)
        instance.pending_responses.clear()
        instance.handle_frame(frame, 1.2)
        self.assertEqual(instance.pending_responses, first)
        self.assertEqual(instance.runtime.maintenance_replays, 1)

    def test_duplicate_transaction_with_different_payload_is_nack(self):
        instance = controller()
        first_payload = struct.pack(fake.GET_PARAM_FORMAT, 2, 0x0011)
        instance.handle_frame(
            fake.Frame(fake.TYPE_GET_PARAM, 2, first_payload), 1.1
        )
        frames(instance)
        conflicting = struct.pack(fake.GET_PARAM_FORMAT, 2, 0x0012)
        instance.handle_frame(
            fake.Frame(fake.TYPE_GET_PARAM, 2, conflicting), 1.2
        )
        response = frames(instance)
        self.assertEqual(response[0].message_type, fake.TYPE_NACK)
        nack = struct.unpack(
            fake.MAINTENANCE_RESPONSE_FORMAT, response[0].payload
        )
        self.assertEqual(nack[3], fake.ERROR_DUPLICATE_TRANSACTION_CONFLICT)

    def test_old_request_is_dropped_and_request_types_track_independently(self):
        instance = controller()
        set_payload = struct.pack(
            fake.SET_PARAM_FORMAT, 10, 0x0011, 1, 0, 175
        )
        instance.handle_frame(
            fake.Frame(fake.TYPE_SET_PARAM, 10, set_payload), 1.1
        )
        self.assertEqual(frames(instance)[0].message_type, fake.TYPE_ACK)

        get_payload = struct.pack(fake.GET_PARAM_FORMAT, 2, 0x0011)
        instance.handle_frame(
            fake.Frame(fake.TYPE_GET_PARAM, 2, get_payload), 1.2
        )
        self.assertEqual(
            [item.message_type for item in frames(instance)],
            [fake.TYPE_ACK, fake.TYPE_PARAM_REPORT],
        )

        old_set_payload = struct.pack(
            fake.SET_PARAM_FORMAT, 9, 0x0011, 1, 0, 180
        )
        instance.handle_frame(
            fake.Frame(fake.TYPE_SET_PARAM, 9, old_set_payload), 1.3
        )
        self.assertEqual(instance.pending_responses, [])
        self.assertEqual(instance.parameters[0x0011], 175)
        self.assertEqual(instance.sequence_stats.old_frames, 1)

    def test_clear_fault_requires_recovered_condition(self):
        instance = controller()
        instance.inject_fault("left_driver_fault")
        fault_mask = fake.STATUS_LEFT_DRIVER_FAULT
        payload = struct.pack(fake.CLEAR_FAULT_FORMAT, fault_mask, 0xA55A)
        instance.handle_frame(
            fake.Frame(fake.TYPE_CLEAR_FAULT, 2, payload), 1.1
        )
        response = frames(instance)
        nack = struct.unpack(
            fake.MAINTENANCE_RESPONSE_FORMAT, response[0].payload
        )
        self.assertEqual(nack[3], fake.ERROR_FAULT_CONDITION_ACTIVE)

        instance.recover_fault_condition()
        payload = struct.pack(fake.CLEAR_FAULT_FORMAT, fault_mask, 0xA55A)
        instance.handle_frame(
            fake.Frame(fake.TYPE_CLEAR_FAULT, 3, payload), 1.2
        )
        response = frames(instance)
        self.assertEqual(response[0].message_type, fake.TYPE_ACK)
        self.assertEqual(instance.status_flags & fault_mask, 0)
        self.assertFalse(instance.fault_active)

    def test_persisted_value_survives_reboot(self):
        instance = controller()
        payload = struct.pack(
            fake.SET_PARAM_FORMAT, 2, 0x0011, 1, 1, 190
        )
        instance.handle_frame(fake.Frame(fake.TYPE_SET_PARAM, 2, payload), 1.1)
        frames(instance)
        version = instance.parameter_version
        instance.reboot(2.0)
        self.assertEqual(instance.parameters[0x0011], 190)
        self.assertEqual(instance.parameter_version, version)
        self.assertEqual(instance.parameter_sources[0x0011], 1)


if __name__ == "__main__":
    unittest.main()
