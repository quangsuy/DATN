"""Tests for the Pi Serial Coordinator adapter using a fake serial port."""

import math
import unittest
from unittest.mock import patch

from .board_planner import MotionPath
from .coordinator_protocol import decode_message, encode_message
from .serial_coordinator import SerialCoordinatorTransport


class FakeSerial:
    def __init__(self):
        self.writes = []
        self.responses = []

    def write(self, data):
        self.writes.append(data)
        message = decode_message(data)
        self.responses.append(encode_message(message.sequence, "ack", {"status": "completed"}))

    def readline(self):
        return self.responses.pop(0) if self.responses else b""


class EncoderSerial(FakeSerial):
    def __init__(self):
        super().__init__()
        self.counts = {}

    @property
    def in_waiting(self):
        return len(self.responses)

    def write(self, data):
        command = decode_message(data)
        self.writes.append(data)
        if "target_dist_mm" in command.payload:
            token = command.sequence
            count = self.counts.get(token, 0) + 1
            self.counts[token] = count
            self.responses.append(encode_message(0, "robot_status", {
                "robot_id": 1, "move_id": token >> 8, "wp_index": token & 255,
                "status": "arrived" if count >= 4 else "moving", "error_code": 0,
                "line_bits": "11011", "line_verified": True,
            }))


def _two_waypoint_path() -> MotionPath:
    return MotionPath(
        node_ids=(0, 1),
        waypoints=((0.0, 0.0, 0.0, 0.0, 0), (100.0, 0.0, 0.0, 1.0, 0)),
        cost_mm=100.0,
    )


def number_frames(provider):
    """Stamp simulated camera exposures, including misses, like CameraService."""
    sequence = 0
    previous = None
    def read(rid):
        nonlocal sequence, previous
        pose = provider(rid)
        stamp = pose["last_seen"] if pose else None
        if stamp != previous:
            sequence += 1
            previous = stamp
        return dict(pose, detection_seq=sequence, robot_id=rid) if pose else None
    return read


class SerialCoordinatorTests(unittest.TestCase):
    def test_arrival_requires_adjacent_stable_same_id_frames(self):
        clock = [1.0]
        # Destination x=100. Same stamp, wrong ID, missing sequence, then drift.
        samples = iter([(1, 1, 0), (2, 1, 90), (2, 1, 90), (3, 2, 90),
                        (4, 1, 91), (6, 1, 92), (7, 1, 110), (8, 1, 114)])
        observed = []
        def camera(rid):
            seq, observed_id, x = next(samples)
            clock[0] = 1 + seq * 0.06
            observed.append(seq)
            return dict(robot_id=observed_id, detection_seq=seq, last_seen=clock[0],
                        x_mm=x, y_mm=0, heading_rad=0)
        transport = SerialCoordinatorTransport(FakeSerial(), camera_control=True, camera_pose_provider=camera)
        with patch.object(transport, "_run_encoder_segment", return_value="arrived"), patch(
                "pi.serial_coordinator.monotonic", side_effect=lambda: clock[0]), patch(
                "pi.serial_coordinator.time.sleep"):
            result = transport.execute(1, _two_waypoint_path())
        self.assertEqual(result["status"], "completed")
        self.assertEqual(observed[-1], 8)
        self.assertEqual(result["ack"]["x_mm"], 114)

    def test_fault_code_5_explained_on_web(self):
        events = []
        transport = SerialCoordinatorTransport(FakeSerial(), on_event=events.append)
        transport._handle_async_message(decode_message(encode_message(1, "fault", {
            "robot_id": 5, "message": "robot_5_error_code_5"})))
        self.assertIn("encoder", events[-1]["message"])
        self.assertEqual(events[-1]["error_code"], 5)

    def test_marker_returns_in_after_800ms_stop_gap(self):
        clock = [1.0]
        def camera(rid):
            clock[0] += 0.025
            if 1.05 < clock[0] < 1.85:
                return None
            return dict(robot_id=rid, detection_seq=round(clock[0]*40), x_mm=100 if clock[0] >= 1.85 else 0,
                        y_mm=0, heading_rad=0, last_seen=clock[0])
        transport = SerialCoordinatorTransport(FakeSerial(), camera_control=True, camera_pose_provider=camera)
        with patch.object(transport, "_run_encoder_segment", return_value="arrived"), patch(
                "pi.serial_coordinator.monotonic", side_effect=lambda: clock[0]), patch(
                "pi.serial_coordinator.time.sleep"):
            self.assertEqual(transport.execute(5, _two_waypoint_path())["status"], "completed")

    def test_grid_line_flag_for_measured_segments(self):
        for ax, ay, x, y, expected in [
            (0, 0, 450, 35, True), (0, 0, 0, 450, True), (0, 0, 450, 36, False),
            (0, 0, 450, 450, True), (900, 0, 450, 450, True),
            (450, 450, 0, 900, True), (900, 900, 0, 0, True),
            (450, 0, 900, 450, False),
        ]:
            wire = FakeSerial()
            transport = SerialCoordinatorTransport(wire, camera_pose_provider=lambda rid: None)
            def send(packet):
                wire.write(packet)
                transport.motion_cancel.set()
            with patch.object(transport, "_write_packet", side_effect=send):
                transport._run_encoder_segment(5, math.hypot(x - ax, y - ay), ax, ay, x, y)
            self.assertIs(decode_message(wire.writes[0]).payload["line"], expected)

    def test_a2_b2_c3_resumes_from_measured_center_without_settle(self):
        clock = [1.0]
        runs = []
        def camera(rid):
            clock[0] += 0.025
            x, y = [(0, 450), (482, 450), (900, 900)][len(runs)]
            yaw = math.atan2(450, 418) if runs else 0
            return dict(robot_id=rid, detection_seq=round(clock[0]*40), x_mm=x, y_mm=y,
                        heading_rad=yaw, last_seen=clock[0])
        def drive(rid, distance, *segment):
            runs.append((distance, segment))
            return "arrived"
        path = MotionPath((3, 4, 8), ((0,450,0,0,0), (450,450,0,1,0), (900,900,0,2,0)), 1086)
        transport = SerialCoordinatorTransport(FakeSerial(), camera_control=True, camera_pose_provider=camera)
        with patch.object(transport, "_run_encoder_segment", side_effect=drive), patch.object(
                transport, "_settle_pulse") as pulse, patch(
                "pi.serial_coordinator.monotonic", side_effect=lambda: clock[0]), patch(
                "pi.serial_coordinator.time.sleep"):
            result = transport.execute(5, path)
        self.assertEqual(result["status"], "completed")
        pulse.assert_not_called()
        self.assertEqual(runs[1][1], (482, 450, 900, 900))
        self.assertAlmostEqual(runs[1][0], math.hypot(418, 450))

    def test_intermediate_bursts_then_rechecks(self):
        for gaps, count, outcome in (
                ([120, 90, 54], 2, "completed"), ([55], 0, "completed"), ([60.2, 52], 1, "completed"),
                ([95, 70, 50], 2, "completed"), ([96, 73, 54], 2, "completed"), ([80]*4, 3, "settle_stuck"),
                ([-60, -45], 1, "completed"), ([121], 0, "intermediate_waypoint_missed")):
            with self.subTest(gaps=gaps):
                clock = [1.0]
                runs = []
                wire = FakeSerial()
                def camera(rid):
                    clock[0] += 0.025
                    x = 0
                    if len(runs) == 1:
                        x = 450 - gaps[len(wire.writes)//3]
                    elif runs:
                        x = 900
                    return dict(robot_id=rid, detection_seq=round(clock[0]*40), x_mm=x, y_mm=0,
                                heading_rad=0, last_seen=clock[0])
                def drive(*args):
                    runs.append(args)
                    if len(runs) == 1 and gaps[0] == 96:
                        return "camera_waypoint_timeout"
                    return "arrived"
                path = MotionPath((3,4,5), ((0,0,0,0,0),(450,0,0,1,1),(900,0,0,2,1)), 900)
                transport = SerialCoordinatorTransport(wire, camera_control=True, camera_pose_provider=camera)
                with patch.object(transport, "_run_encoder_segment", side_effect=drive), patch(
                        "pi.serial_coordinator.monotonic", side_effect=lambda: clock[0]), patch(
                        "pi.serial_coordinator.time.sleep"), patch.object(transport.motion_cancel, "wait", return_value=False):
                    result = transport.execute(5, path)
                self.assertEqual(result["status"], outcome)
                pulses = [decode_message(raw).payload for raw in wire.writes if decode_message(raw).payload.get("left")]
                if gaps[0] == 96:
                    self.assertEqual(decode_message(wire.writes[0]).payload["left"], 0)
                self.assertEqual(len(pulses), count * 2)
                pwm = -70 if gaps[0] < 0 else 70
                for pulse in pulses:
                    self.assertEqual((pulse["left"], pulse["right"], pulse["lease_ms"]), (pwm, pwm, 115))

    def test_slow_432mm_camera_segment_ignores_stationary_odometry(self):
        clock = [0.0]
        wire = FakeSerial()
        def camera(rid):
            return dict(robot_id=rid, x_mm=130*clock[0], y_mm=0, last_seen=clock[0])
        transport = SerialCoordinatorTransport(wire, camera_pose_provider=camera)
        def feedback():
            transport.robot_states[5] = dict(tick_A=-628, tick_B=0, x_mm=1.4)
            transport.segment_feedback = ("moving", 0, clock[0])
        def advance(seconds):
            clock[0] += seconds
        with patch.object(transport, "_read_drive_telemetry", side_effect=feedback), patch(
                "pi.serial_coordinator.monotonic", side_effect=lambda:clock[0]), patch(
                "pi.serial_coordinator.time.sleep", side_effect=advance):
            self.assertEqual(transport._run_encoder_segment(5,432,0,0,432,0), "arrived")
        self.assertGreater(clock[0], 3.0)
        self.assertLessEqual(abs(432-130*clock[0]), 22)
        self.assertEqual(decode_message(wire.writes[-1]).payload["left"], 0)

    def test_settle_70mm_gyro_turn_then_forward_burst(self):
        clock, turns, landed = [1.0], [], []
        def camera(rid):
            clock[0] += 0.025
            return dict(robot_id=rid, detection_seq=round(clock[0]*40), last_seen=clock[0],
                        x_mm=(100 if burst.called else 30) if landed else 0, y_mm=0,
                        heading_rad=math.pi/2 if landed and not turns else 0)
        transport = SerialCoordinatorTransport(FakeSerial(), camera_control=True, camera_pose_provider=camera)
        def send(raw):
            cmd = decode_message(raw)
            if cmd.message_type == "turn":
                turns.append(cmd.payload)
                transport.turn_reports[5] = dict(turn_id=cmd.payload["turn_id"], turn_state="done")
        with patch.object(transport, "_run_encoder_segment", side_effect=lambda *a: landed.append(True) or "arrived"), patch.object(
                transport, "_settle_pulse") as burst, patch.object(transport, "_write_packet", side_effect=send), patch(
                "pi.serial_coordinator.monotonic", side_effect=lambda:clock[0]), patch("pi.serial_coordinator.time.sleep"):
            self.assertEqual(transport.execute(5, _two_waypoint_path())["status"], "completed")
        self.assertEqual(turns[0]["direction"], "left")
        self.assertEqual(turns[0]["angle_mrad"], 1571)
        burst.assert_called_once_with(5,70,70,0.115,2)

    def test_burst_wire_timing_and_cancel(self):
        for cancel in (False, True):
            wire = FakeSerial()
            transport = SerialCoordinatorTransport(wire)
            waits = []
            def wait(seconds):
                waits.append(seconds)
                return cancel and seconds == 0.04
            with patch.object(transport.motion_cancel, "wait", side_effect=wait):
                transport._settle_pulse(5, -70, -70, 0.115, 2)
            packets = [decode_message(raw).payload for raw in wire.writes]
            self.assertEqual(waits, [0.115, 0.04] + ([] if cancel else [0.115]))
            self.assertEqual([(p["left"], p["right"], p["lease_ms"]) for p in packets],
                             [(-70, -70, 115)] * (1 if cancel else 2) + [(0, 0, 350)])

    def test_single_robot_settle_actions(self):
        for start_x, target, yaw, expected, outcome in (
                (120, 100, 0, None, "completed"),
                (130, 100, 0, (-70, -70), "completed"),
                (75, 100, 0, (70, 70), "completed"),
                (145, 100, 0, (-70, -70), "completed"),
                (55, 100, 0, (70, 70), "completed"),
                (100, 230, 0, (70, 70), "completed"),
                (145, 100, math.radians(29), (-70, -70), "completed"),
                (1160, 1040, 0, (-70, -70), "completed"),
                (1160, 1040, math.pi/2, None, "settle_recovery_unaligned")):
            with self.subTest(x=start_x, yaw=yaw):
                clock = [1.0]
                landed = [False]
                pulses = []
                stops = []
                def camera(rid):
                    clock[0] += 0.02
                    x = (target if pulses else start_x) if landed[0] else 0
                    return dict(robot_id=rid, detection_seq=round(clock[0]*1000/20),
                                x_mm=x, y_mm=0, heading_rad=yaw if landed[0] else 0,
                                last_seen=clock[0])
                def arrived(*args):
                    landed[0] = True
                    stops.append(clock[0])
                    return "arrived"
                def pulse(rid, left, right, duration, count):
                    self.assertEqual(count, 2 if left == right and abs(target-start_x) > 30 else 1)
                    self.assertEqual(rid, 1)
                    self.assertGreaterEqual(clock[0]-stops[-1], 0.18)
                    pulses.append((left, right))
                    stops.append(clock[0])
                transport = SerialCoordinatorTransport(FakeSerial(), camera_control=True, camera_pose_provider=camera)
                path = MotionPath((0,1), ((0,0,0,0,0),(target,0,0,1,0)),target)
                with patch.object(transport, "_run_encoder_segment", side_effect=arrived), patch.object(
                        transport, "_settle_pulse", side_effect=pulse), patch(
                        "pi.serial_coordinator.monotonic",side_effect=lambda:clock[0]), patch(
                        "pi.serial_coordinator.time.sleep"):
                    result = transport.execute(1,path)
                self.assertEqual(result["status"], outcome)
                self.assertEqual(pulses, [expected] if expected else [])

    def test_straight_intermediate_node_is_not_a_stop(self):
        wire = FakeSerial()
        clock = [1.0]
        target = [0]
        @number_frames
        def camera(rid):
            clock[0] += 0.01
            return dict(x_mm=target[0], y_mm=0, heading_rad=0, last_seen=clock[0])

        transport = SerialCoordinatorTransport(wire, camera_control=True, camera_pose_provider=camera)
        def arrive(rid, distance, ax, ay, bx, by):
            target[0] = bx
            return "arrived"
        points = tuple((x, 0, 0, i, 0) for i, x in enumerate((0, 450, 900)))
        with patch.object(transport, "_run_encoder_segment", side_effect=arrive) as run, patch(
                "pi.serial_coordinator.monotonic", side_effect=lambda: clock[0]):
            result = transport.execute(1, MotionPath((0, 1, 2), points, 900))
        self.assertEqual(result["status"], "completed")
        run.assert_called_once_with(1, 900, 0, 0, 900, 0)

    def test_camera_controls_motors_and_confirms_post_stop_without_ack(self):
        clock = [1.0]
        capture = [0.0]
        frames = iter([(0, 0.0), (0, 0.0), (80, 0.0), (95, 0.0), (95, 0.0), (96, 0.0)])
        last_pose = None

        @number_frames
        def camera(robot_id):
            nonlocal last_pose
            if clock[0] - capture[0] >= 0.19:
                capture[0] = clock[0]
                x, heading = next(frames, (96, 0.0))
                last_pose = {"x_mm": x, "y_mm": 0, "heading_rad": heading, "last_seen": capture[0]}
            return last_pose

        wire = EncoderSerial()
        events = []
        transport = SerialCoordinatorTransport(wire, camera_control=True,
                                               camera_pose_provider=camera, on_event=events.append)
        def advance(seconds):
            clock[0] += seconds

        with patch("pi.serial_coordinator.monotonic", side_effect=lambda: clock[0]), \
             patch("pi.serial_coordinator.time.sleep", side_effect=advance):
            result = transport.execute(1, _two_waypoint_path())
        commands = [decode_message(data) for data in wire.writes]
        self.assertEqual(result["status"], "completed")
        self.assertEqual(commands[0].payload["target_dist_mm"], 100)
        self.assertEqual(commands[-1].payload["left"], 0)
        self.assertLessEqual(abs(result["ack"]["x_mm"] - 100), 35)

    def test_shortest_turn_both_directions_and_half_turn(self):
        from .serial_coordinator import shortest_turn
        for degrees, expected in ((225, -135), (-225, 135), (-180, 180), (358, -2), (-358, 2)):
            self.assertAlmostEqual(math.degrees(shortest_turn(math.radians(degrees))), expected)

    def test_relative_turn_keeps_direction_across_wrap_and_waits_for_camera(self):
        clock = [1.0]
        wire = EncoderSerial()
        transport = SerialCoordinatorTransport(wire, camera_control=True)
        capture = [0]
        poses = iter(((0, -math.pi), (0, 3.12), (0, -2.9), (0, 0), (0, 0), (0, 0), (440, 0)))

        @number_frames
        def camera(robot_id):
            capture[0] += 1
            if capture[0] == 4:
                sent = decode_message(wire.writes[0]).payload
                transport._handle_async_message(decode_message(encode_message(0, "robot_status", {
                    "robot_id": 1, "turn_id": sent["turn_id"], "turn_state": "done", "turn_degrees": 179,
                })))
            x, heading = next(poses, (440, 0))
            return {"x_mm": x, "y_mm": 0, "heading_rad": heading, "last_seen": clock[0]}

        def advance(seconds):
            clock[0] += seconds

        transport.camera_pose_provider = camera
        path = MotionPath(node_ids=(0, 1), waypoints=((0, 0, 0, 0, 0), (450, 0, 0, 4.5, 0)), cost_mm=450)
        with patch("pi.serial_coordinator.monotonic", side_effect=lambda: clock[0]), \
             patch("pi.serial_coordinator.time.sleep", side_effect=advance):
            result = transport.execute(1, path)

        messages = [decode_message(data) for data in wire.writes]
        self.assertEqual(result["status"], "completed")
        turns = [msg.payload for msg in messages if msg.message_type == "turn"]
        self.assertEqual(len(turns), 3)
        self.assertTrue(all(turn == turns[0] for turn in turns))
        self.assertEqual(turns[0]["direction"], "right")
        self.assertEqual(turns[0]["angle_mrad"], 3142)
        self.assertIn("target_dist_mm", messages[3].payload)

    def test_turn_done_does_not_allow_forward_if_fresh_camera_disagrees(self):
        clock = [1.0]
        wire = EncoderSerial()
        transport = SerialCoordinatorTransport(wire, camera_control=True)

        @number_frames
        def camera(robot_id):
            if wire.writes:
                command = decode_message(wire.writes[0]).payload
                transport.turn_reports[1] = {"turn_id": command["turn_id"], "turn_state": "done"}
            return {"x_mm": 0, "y_mm": 0, "heading_rad": math.pi / 4, "last_seen": clock[0]}

        def advance(seconds):
            clock[0] += seconds

        transport.camera_pose_provider = camera
        with patch("pi.serial_coordinator.monotonic", side_effect=lambda: clock[0]), \
             patch("pi.serial_coordinator.time.sleep", side_effect=advance):
            result = transport.execute(1, _two_waypoint_path())

        self.assertEqual(result["status"], "camera_turn_mismatch")
        written = [decode_message(data) for data in wire.writes]
        self.assertEqual(written[0].payload["direction"], "left")
        self.assertEqual(written[0].payload["angle_mrad"], round(math.radians(45) * 1000))
        self.assertEqual([msg.message_type for msg in written], ["turn", "drive"])
        self.assertEqual((written[-1].payload["left"], written[-1].payload["right"]), (0, 0))

    def test_mid_segment_recovery_then_resume_from_verified_position(self):
        clock, runs, pulses = [1.0], [], []
        seq = 0
        def camera(rid):
            nonlocal seq
            seq += 1
            clock[0] += 0.192
            if not runs:
                x, y, heading = 0, 0, 0
            elif len(runs) == 2:
                x, y, heading = 100, 0, 0
            else:
                x, y = 50, (65, 35, 8)[len(pulses)]
                heading = math.pi/2 if len(pulses) < 2 else 0
            return dict(robot_id=rid, detection_seq=seq, x_mm=x, y_mm=y,
                        heading_rad=heading, last_seen=clock[0])
        def run(rid, distance, *segment):
            runs.append(distance)
            return "camera_corridor_deviation" if len(runs) == 1 else "arrived"
        def pulse(rid,left,right,duration,count):
            self.assertEqual(count, 1 if pulses else 2)
            if pulses:
                self.assertGreater(clock[0]-pulses[-1],0.4)
            self.assertEqual((rid,left,right,duration),(1,-70,-70,0.115))
            pulses.append(clock[0])
        transport = SerialCoordinatorTransport(FakeSerial(), camera_control=True, camera_pose_provider=camera)
        with patch.object(transport,"_run_encoder_segment",side_effect=run), patch.object(
                transport,"_settle_pulse",side_effect=pulse), patch(
                "pi.serial_coordinator.monotonic",side_effect=lambda:clock[0]), patch(
                "pi.serial_coordinator.time.sleep"):
            result = transport.execute(1,_two_waypoint_path())
        self.assertEqual(result["status"],"completed")
        self.assertEqual(len(pulses),2)
        self.assertAlmostEqual(runs[1],math.hypot(50,8))

    def test_recovery_continues_past_twenty_improving_pulses(self):
        clock = [1.0]
        pulses = []
        def camera(rid):
            clock[0] += 0.025
            return dict(robot_id=rid, detection_seq=round(clock[0]*40), x_mm=50,
                        y_mm=86 - 3*len(pulses), heading_rad=math.pi/2, last_seen=clock[0])
        transport = SerialCoordinatorTransport(FakeSerial(), camera_control=True, camera_pose_provider=camera)
        with patch.object(transport, "_settle_pulse", side_effect=lambda *args: pulses.append(args)), patch(
                "pi.serial_coordinator.monotonic", side_effect=lambda: clock[0]), patch(
                "pi.serial_coordinator.time.sleep"):
            self.assertEqual(transport._recover_corridor(1, 0, 0, 100, 0), "recovered")
        self.assertEqual(len(pulses), 22)

    def test_corridor_recovery_rejects_wrong_id_and_wrong_heading(self):
        for observed, expected in ((2,"corridor_recovery_tracking_lost"),(1,"corridor_recovery_turn_failed")):
            clock = [1.0]
            def camera(rid):
                clock[0] += 0.025
                return dict(robot_id=observed, detection_seq=round(clock[0]*40), x_mm=50,
                            y_mm=65, heading_rad=0, last_seen=clock[0])
            wire = FakeSerial()
            transport = SerialCoordinatorTransport(wire, camera_control=True, camera_pose_provider=camera)
            with patch("pi.serial_coordinator.monotonic",side_effect=lambda:clock[0]), patch(
                    "pi.serial_coordinator.time.sleep", side_effect=lambda dt: clock.__setitem__(0, clock[0]+dt)):
                self.assertEqual(transport._recover_corridor(1,0,0,100,0), expected)
            self.assertGreaterEqual(len(wire.writes),1 if observed == 2 else 2)
            if observed == 1:
                self.assertEqual(decode_message(wire.writes[1]).message_type, "turn")
            self.assertEqual(decode_message(wire.writes[0]).payload["left"],0)

    def test_recovery_reacquires_after_rest_and_600ms_blur(self):
        clock, stops = [1.0], []
        def camera(rid):
            if stops and clock[0] - stops[0] < 1.0:
                return None
            return dict(robot_id=rid, detection_seq=round(clock[0]*60), x_mm=50,
                        y_mm=15 if stops else 60, heading_rad=math.pi/2, last_seen=clock[0])
        def advance(seconds):
            clock[0] += seconds
        transport = SerialCoordinatorTransport(FakeSerial(), camera_pose_provider=camera)
        with patch.object(transport, "_settle_pulse", side_effect=lambda *args: stops.append(clock[0])) as burst, patch(
                "pi.serial_coordinator.monotonic", side_effect=lambda: clock[0]), patch(
                "pi.serial_coordinator.time.sleep", side_effect=advance):
            self.assertEqual(transport._recover_corridor(5, 0, 0, 100, 0), "recovered")
        burst.assert_called_once_with(5, -70, -70, 0.115, 2)

    def test_recovery_missing_for_750ms(self):
        clock = [1.0]
        transport = SerialCoordinatorTransport(FakeSerial(), camera_control=True,
                                               camera_pose_provider=lambda rid: None)
        def advance(seconds):
            clock[0] += seconds
        with patch("pi.serial_coordinator.monotonic", side_effect=lambda: clock[0]), patch(
                "pi.serial_coordinator.time.sleep", side_effect=advance):
            result = transport._recover_corridor(1, 0, 0, 100, 0)
        self.assertEqual(result, "corridor_recovery_tracking_lost")
        self.assertAlmostEqual(clock[0] - 1, 0.75, delta=0.03)

    def test_forward_stops_outside_55_mm_corridor(self):
        clock = [1.0]
        wire = EncoderSerial()
        readings = iter(((0, 0.0), (0, 0.0), (75, 0.0)))
        transport = SerialCoordinatorTransport(wire, camera_control=True)

        @number_frames
        def camera(robot_id):
            sample = next(readings, None)
            if sample is None:
                return None
            y, heading = sample
            return {"x_mm": 0, "y_mm": y, "heading_rad": heading, "last_seen": clock[0]}

        def advance(seconds):
            clock[0] += seconds

        transport.camera_pose_provider = camera
        path = MotionPath(node_ids=(0, 1), waypoints=((0, 0, 0, 0, 0), (450, 0, 0, 4.5, 0)), cost_mm=450)
        with patch("pi.serial_coordinator.monotonic", side_effect=lambda: clock[0]), \
             patch("pi.serial_coordinator.time.sleep", side_effect=advance):
            result = transport.execute(1, path)

        self.assertEqual(result["status"], "corridor_recovery_tracking_lost")
        commands = [decode_message(data) for data in wire.writes]
        self.assertEqual([cmd.message_type for cmd in commands], ["drive", "drive", "drive"])
        self.assertEqual(commands[0].payload["target_dist_mm"], 450)
        self.assertEqual((commands[-1].payload["left"], commands[-1].payload["right"]), (0, 0))

    def test_camera_loss_or_corridor_deviation_stops_during_turn(self):
        for failure, second_pose in (("camera_tracking_lost", None),
                                     ("camera_corridor_deviation", (100, 0.0))):
            with self.subTest(failure=failure):
                clock = [1.0]
                wire = EncoderSerial()

                @number_frames
                def camera(robot_id):
                    if clock[0] < 1.15:
                        return {"x_mm": 0, "y_mm": 0, "heading_rad": -1.0, "last_seen": 1.0}
                    if second_pose is None:
                        return None
                    y, heading = second_pose
                    return {"x_mm": 0, "y_mm": y, "heading_rad": heading, "last_seen": clock[0]}

                def advance(seconds):
                    clock[0] += seconds

                transport = SerialCoordinatorTransport(wire, camera_control=True, camera_pose_provider=camera)
                with patch("pi.serial_coordinator.monotonic", side_effect=lambda: clock[0]), \
                     patch("pi.serial_coordinator.time.sleep", side_effect=advance):
                    result = transport.execute(1, _two_waypoint_path())
                self.assertEqual(result["status"], failure)
                turns = [decode_message(raw) for raw in wire.writes[:-1]]
                self.assertTrue(turns)
                self.assertTrue(all(msg.message_type == "turn" and msg.payload == turns[0].payload for msg in turns))
                stop = decode_message(wire.writes[-1]).payload
                self.assertEqual((stop["left"], stop["right"]), (0, 0))

    def test_execute_sends_each_trajectory_waypoint(self):
        serial_port = FakeSerial()
        transport = SerialCoordinatorTransport(serial_port, ack_timeout_s=0.01)

        result = transport.execute(1, _two_waypoint_path())

        self.assertEqual(result["status"], "completed")
        self.assertEqual(len(serial_port.writes), 2)
        self.assertEqual(decode_message(serial_port.writes[1]).payload["x_mm"], 100)

    def test_emergency_stop_uses_high_level_command(self):
        serial_port = FakeSerial()
        transport = SerialCoordinatorTransport(serial_port)

        transport.emergency_stop()

        message = decode_message(serial_port.writes[0])
        self.assertEqual(message.message_type, "emergency_stop")
        self.assertEqual(message.payload["scope"], "all")

    def test_move_id_is_consistent_across_all_waypoints(self):
        """Every waypoint in one execute() call must carry the same move_id.

        Before the fix, move_id was set to the sequence counter which
        increments per waypoint, so each waypoint had a different move_id.
        The ESP32 Coordinator would be unable to group them into one move.
        """
        serial_port = FakeSerial()
        transport = SerialCoordinatorTransport(serial_port, ack_timeout_s=0.01)
        logical_move_id = 7

        transport.execute(1, _two_waypoint_path(), move_id=logical_move_id)

        move_ids = [
            decode_message(raw).payload["move_id"]
            for raw in serial_port.writes
        ]
        # All waypoints must share the same logical move_id.
        self.assertTrue(all(mid == logical_move_id for mid in move_ids),
                        f"move_ids were not all {logical_move_id}: {move_ids}")

    def test_move_id_differs_from_sequence_counter(self):
        """move_id must remain stable even though the sequence counter advances."""
        serial_port = FakeSerial()
        transport = SerialCoordinatorTransport(serial_port, ack_timeout_s=0.01)

        transport.execute(1, _two_waypoint_path(), move_id=42)

        packets = [decode_message(raw) for raw in serial_port.writes]
        # Sequence numbers advance (0, 1) but move_id stays 42.
        sequences = [p.sequence for p in packets]
        move_ids = [p.payload["move_id"] for p in packets]
        self.assertEqual(len(set(sequences)), 2, "sequence numbers must be unique")
        self.assertEqual(set(move_ids), {42}, "move_id must be fixed at 42")

    def test_ping_roster_identifies_online_and_missing_robots(self):
        """ping_roster(robot_id=0) parses online_ids and missing_ids from Coordinator ACK."""
        class RosterSerial:
            def __init__(self):
                self.writes = []
                self.responses = []

            def write(self, data):
                self.writes.append(data)
                msg = decode_message(data)
                # Simulate Coordinator receiving robot_status from Xe 1..5 and returning roster ACK
                self.responses.append(
                    encode_message(32768, "robot_status", {"robot_id": 1, "status": "idle", "position": "0", "battery": 95})
                )
                self.responses.append(
                    encode_message(
                        msg.sequence,
                        "ack",
                        {
                            "status": "completed",
                            "robot_id": 0,
                            "active_peers": 5,
                            "total_robots": 6,
                            "online_ids": [1, 2, 3, 4, 5],
                            "missing_ids": [6],
                        },
                    )
                )

            def readline(self):
                return self.responses.pop(0) if self.responses else b""

        events = []
        port = RosterSerial()
        transport = SerialCoordinatorTransport(port, ack_timeout_s=0.05, on_event=events.append)
        roster = transport.ping_roster(timeout_s=0.05)

        sent = decode_message(port.writes[0])
        self.assertEqual(sent.message_type, "ping")
        self.assertEqual(sent.payload["robot_id"], 0)
        self.assertEqual(roster["active_peers"], 5)
        self.assertEqual(roster["online_ids"], [1, 2, 3, 4, 5])
        self.assertEqual(roster["missing_ids"], [6])
        self.assertEqual(transport.robot_states[1]["status"], "idle")
        self.assertEqual(events[0]["type"], "robot_status")

    def test_open_serial_transport_disables_rts_dtr_and_resets_buffer(self):
        """open_serial_transport disables dsrdtr/rtscts, sets rts=False and dtr=False, sleeps 2.5s, and flushes input."""
        import sys
        import types
        from unittest.mock import patch
        from .serial_coordinator import open_serial_transport

        created = {}

        class DummySerialInstance:
            def __init__(self, port, baudrate=115200, timeout=0.05, dsrdtr=True, rtscts=True):
                created["initial_port"] = port
                self.port = port
                created["baudrate"] = baudrate
                created["timeout"] = timeout
                created["dsrdtr"] = dsrdtr
                created["rtscts"] = rtscts
                self.rts = True
                self.dtr = True
                self.buffer_reset = False

            def open(self):
                created["device"] = self.port
                created["lines_at_open"] = (self.rts, self.dtr)

            def reset_input_buffer(self):
                self.buffer_reset = True

        fake_serial_module = types.SimpleNamespace(Serial=DummySerialInstance)
        with patch.dict(sys.modules, {"serial": fake_serial_module}), patch("time.sleep") as mock_sleep:
            transport = open_serial_transport("/dev/ttyUSB0", baudrate=115200, timeout_s=0.05)

        self.assertIsNone(created["initial_port"])
        self.assertEqual(created["device"], "/dev/ttyUSB0")
        self.assertEqual(created["lines_at_open"], (False, False))
        self.assertFalse(created["dsrdtr"])
        self.assertFalse(created["rtscts"])
        self.assertFalse(transport.serial_port.rts)
        self.assertFalse(transport.serial_port.dtr)
        self.assertTrue(transport.serial_port.buffer_reset)
        mock_sleep.assert_called_once_with(2.5)

    def test_in_transit_moving_telemetry_and_pose_ack_are_parsed(self):
        """Moving status packets during waypoint execution stream pose events and ACK returns final pose."""
        class StreamingSerial:
            def __init__(self):
                self.writes = []
                self.responses = []

            def write(self, data):
                self.writes.append(data)
                msg = decode_message(data)
                idx = msg.payload["index"]
                if idx == 0:
                    self.responses.append(
                        encode_message(
                            msg.sequence,
                            "ack",
                            {
                                "status": "reached",
                                "robot_id": 1,
                                "move_id": msg.payload["move_id"],
                                "wp_index": 0,
                                "x_mm": 0.0,
                                "y_mm": 0.0,
                                "yaw_rad": 0.0,
                                "tick_A": 0,
                                "tick_B": 0,
                            },
                        )
                    )
                else:
                    # Emit periodic MOVING telemetry before final ACK
                    self.responses.append(
                        encode_message(
                            36864,
                            "robot_status",
                            {
                                "robot_id": 1,
                                "status": "moving",
                                "position": "1",
                                "move_id": msg.payload["move_id"],
                                "wp_index": 1,
                                "x_mm": 55.0,
                                "y_mm": 1.5,
                                "yaw_rad": 0.02,
                                "tick_A": 290,
                                "tick_B": 288,
                                "rssi_dbm": -48,
                            },
                        )
                    )
                    self.responses.append(
                        encode_message(
                            msg.sequence,
                            "ack",
                            {
                                "status": "completed",
                                "robot_id": 1,
                                "move_id": msg.payload["move_id"],
                                "wp_index": 1,
                                "x_mm": 99.2,
                                "y_mm": 0.8,
                                "yaw_rad": 0.01,
                                "tick_A": 530,
                                "tick_B": 529,
                            },
                        )
                    )

            def readline(self):
                return self.responses.pop(0) if self.responses else b""

        events = []
        port = StreamingSerial()
        transport = SerialCoordinatorTransport(port, ack_timeout_s=0.1, on_event=events.append)
        result = transport.execute(1, _two_waypoint_path(), move_id=3)

        self.assertEqual(result["status"], "completed")
        self.assertAlmostEqual(result["ack"]["x_mm"], 99.2)
        self.assertEqual(result["ack"]["tick_A"], 530)
        moving_events = [e for e in events if e.get("type") == "robot_status" and e.get("status") == "moving"]
        self.assertEqual(len(moving_events), 1)
        self.assertAlmostEqual(moving_events[0]["x_mm"], 55.0)
        self.assertAlmostEqual(moving_events[0]["yaw_rad"], 0.02)

    def test_in_transit_corridor_deviation_triggers_emergency_stop(self):
        """If fresh Camera ArUco sees robot deviate > deviation_abort_mm from segment, emergency_stop fires."""
        class SlowSerial:
            def __init__(self):
                self.writes = []
                self.responses = []

            def write(self, data):
                self.writes.append(data)
                msg = decode_message(data)
                if msg.message_type == "waypoint" and msg.payload["index"] == 0:
                    self.responses.append(encode_message(msg.sequence, "ack", {"status": "reached"}))

            def readline(self):
                return self.responses.pop(0) if self.responses else b""

        events = []
        port = SlowSerial()
        transport = SerialCoordinatorTransport(
            port,
            ack_timeout_s=0.25,
            on_event=events.append,
            camera_pose_provider=lambda rid: {"robot_id": rid, "x_mm": 50.0, "y_mm": 180.0, "stale": False},
            deviation_warn_mm=85.0,
            deviation_abort_mm=145.0,
        )
        res = transport.execute(1, _two_waypoint_path(), move_id=9)
        self.assertEqual(res["status"], "corridor_deviation_abort")
        msg_types = [decode_message(w).message_type for w in port.writes]
        self.assertIn("emergency_stop", msg_types)


    def test_post_turn_tolerance_5_5_deg_triggers_fine_trim_then_drives(self):
        for residual_deg, expected_trims in ((-5.0, 0), (-7.0, 1)):
            with self.subTest(residual_deg=residual_deg):
                clock = [1.0]
                wire = EncoderSerial()
                transport = SerialCoordinatorTransport(wire, camera_control=True)

                @number_frames
                def camera(robot_id):
                    turns = [decode_message(w).payload for w in wire.writes
                             if decode_message(w).message_type == "turn"]
                    ids = {turn["turn_id"] for turn in turns}
                    if turns:
                        transport.turn_reports[1] = {"turn_id": turns[-1]["turn_id"], "turn_state": "done"}
                    if not turns:
                        heading = -1.0
                    elif len(ids) < 2 and expected_trims == 1:
                        heading = math.radians(residual_deg)
                    elif expected_trims == 1:
                        heading = 0.0
                    else:
                        heading = math.radians(residual_deg)
                    x = 440.0 if turns else 0.0
                    return {"x_mm": x, "y_mm": 0, "heading_rad": heading, "last_seen": clock[0]}

                def advance(seconds):
                    clock[0] += seconds

                transport.camera_pose_provider = camera
                path = MotionPath(node_ids=(0, 1), waypoints=((0, 0, 0, 0, 0), (450, 0, 0, 4.5, 0)), cost_mm=450)
                with patch("pi.serial_coordinator.monotonic", side_effect=lambda: clock[0]), \
                     patch("pi.serial_coordinator.time.sleep", side_effect=advance):
                    result = transport.execute(1, path)

                turns = [decode_message(w).payload for w in wire.writes if decode_message(w).message_type == "turn"]
                distinct = []
                for turn in turns:
                    if turn["turn_id"] not in [d["turn_id"] for d in distinct]:
                        distinct.append(turn)
                self.assertEqual(result["status"], "completed")
                self.assertEqual(len(distinct), 1 + expected_trims)
                if expected_trims:
                    self.assertAlmostEqual(distinct[1]["angle_mrad"], round(math.radians(7.0) * 1000), delta=3)

    def test_glare_dropout_during_straight_line_cruise_renews_drive_and_completes(self):
        """A ~350 ms ArUco glare dropout mid-segment renews gentle line-following drive instead of aborting early."""
        clock = [1.0]
        wire = EncoderSerial()
        events = []

        @number_frames
        def camera(robot_id):
            t = clock[0]
            if t < 1.15:
                return {"x_mm": 0.0, "y_mm": 0.0, "heading_rad": 0.0, "last_seen": t}
            if t < 1.67:
                # 350 ms ceiling-light glare dropout mid-segment while robot is cruising on black line
                return None
            if t < 1.75:
                return {"x_mm": 438.0, "y_mm": 0.0, "heading_rad": 0.0, "last_seen": t}
            return {"x_mm": 445.0, "y_mm": 0.0, "heading_rad": 0.0, "last_seen": t}

        def advance(seconds):
            clock[0] += seconds

        transport = SerialCoordinatorTransport(
            wire,
            camera_control=True,
            camera_pose_provider=camera,
            on_event=events.append,
        )
        transport.robot_states[1] = {"line_bits": "11011", "line_verified": True}
        path = MotionPath(node_ids=(0, 1), waypoints=((0.0, 0.0, 0.0, 0.0, 0), (450.0, 0.0, 0.0, 4.5, 0)), cost_mm=450.0)
        with patch("pi.serial_coordinator.monotonic", side_effect=lambda: clock[0]), \
             patch("pi.serial_coordinator.time.sleep", side_effect=advance):
            result = transport.execute(1, path)

        self.assertEqual(result["status"], "completed")
        commands = [decode_message(data) for data in wire.writes]
        grace_drives = [
            c.payload for c in commands
            if c.message_type == "drive" and c.payload.get("lease_ms") == 1350 and c.payload.get("target_dist_mm") == 450 and c.payload.get("line") is True
        ]
        self.assertGreaterEqual(len(grace_drives), 1)
        verified = [e for e in events if e.get("type") == "waypoint_verified"]
        self.assertEqual(len(verified), 1)
        self.assertEqual(verified[0]["status"], "CAMERA + LINE_BITS=11011 OK")


if __name__ == "__main__":
    unittest.main()
