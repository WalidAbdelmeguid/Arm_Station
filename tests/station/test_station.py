import asyncio
import math
from unittest.mock import Mock
from xml.etree import ElementTree

from fastapi.testclient import TestClient
import numpy as np
import pytest

from robotics_arm.planning import dh, kinematics
from robotics_arm.station.api import create_app
from robotics_arm.station.hardware import ArduinoArm
from robotics_arm.station.model import Configuration, Model, original_configuration
from robotics_arm.station.recordings import make_waypoint, plan_trajectory
from robotics_arm.station.session import Station, WATCHDOG_SECONDS
from robotics_arm.station.urdf import make_urdf


@pytest.fixture
def model():
    geometry = kinematics.load_geometry()
    return Model(original_configuration(geometry), geometry)


def test_forward_reference_and_calibration(model):
    radius = 13 * math.sin(math.radians(15)) + 12.5 + 10.5
    height = 13 + 13 * math.cos(math.radians(15)) - 8
    tip = model.telemetry([90, 135, 90, 90, 90])
    np.testing.assert_allclose(tip["tcp"], [radius, 0, height], atol=1e-9)
    np.testing.assert_allclose(tip["theta"], [0, -75, 165, 0, -90])
    np.testing.assert_allclose(tip["direction"], [0, 0, -1], atol=1e-9)
    np.testing.assert_allclose(np.linalg.multi_dot(tip["local"]), tip["frames"][-1], atol=1e-9)
    grip = np.asarray(tip["frames"][-1]) @ dh.standard_transform(10.5, 90, 0, 0)
    np.testing.assert_allclose(np.linalg.solve(grip, tip["end"]),
                               [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, -8], [0, 0, 0, 1]], atol=1e-9)


def test_inverse_consistency_and_joint_limits(model):
    q = np.array([91., 126., 110., 90., 59.])
    shift = np.array([0.12, 0, 0.06])
    tip = model.evaluate(q)[-1]
    np.testing.assert_allclose(kinematics.forward(model.analytic_geometry, *q[[0, 1, 2, 4]])[:3],
                               tip[:3, 3], atol=1e-9)
    solved = model.inverse(tip[:3, 3] + shift, q)
    np.testing.assert_allclose(model.evaluate(solved)[-1][:3, 3], tip[:3, 3] + shift, atol=1e-9)
    with pytest.raises(ValueError, match="outside"):
        model.validate_motion([90, -1, 110, 90, 59])
    with pytest.raises(ValueError):
        model.inverse([500, 0, 300], q)
    with pytest.raises(ValueError):
        model.validate_motion([90, 135, 90, float("nan"), 90])


def test_joint_and_cartesian_plan_follow_interpolation(model):
    q = np.array([90., 126., 110., 90., 59.])
    point = make_waypoint(model, q + [0, 0, 1, 0, 1], "Corner", dwell=0.2)
    segments, curve = plan_trajectory(model, q, [point], "joint", 1)
    np.testing.assert_allclose(curve[-1], point.tcp)
    assert len(curve) >= 2 and segments[-1].dwell == 0.2
    segments, curve = plan_trajectory(model, q, [point], "cartesian", 1)
    np.testing.assert_allclose(curve[-1], point.tcp)
    assert segments[-1].duration > 0
    assert model.duration(q, q + 4, 5) > model.duration(q, q + 4, 30)


def test_urdf_uses_active_dh(model):
    root = ElementTree.fromstring(make_urdf(model.config))
    assert len(root.findall("./joint[@type='continuous']")) == 5
    shoulder = root.find("./joint[@name='shoulder_offset']/origin")
    assert float(shoulder.get("xyz").split()[0]) == model.config.joints[1].a
    assert root.find("./joint[@name='pen_tip']/child").get("link") == "tcp"
    assert root.find("./joint[@name='pen_tip']/parent").get("link") == "pen_mount"
    assert root.find("./joint[@name='pen_tip']/origin").get("xyz") == "0 0 -8.0"


def test_legacy_inline_tool_configuration(model):
    data = model.config.model_dump(exclude={"pen_d_cm"})
    data["tool_length_cm"] = 17.5
    config = Configuration.model_validate(data)
    legacy = Model(config, model.analytic_geometry)
    tip = legacy.telemetry(model.home)
    np.testing.assert_allclose(tip["direction"], [1, 0, 0], atol=1e-9)
    np.testing.assert_allclose(tip["tcp"], [33.3646475863, 0, 25.5570357418], atol=1e-9)
    assert 'name="pen_mount"' not in make_urdf(config)


def test_upright_calibration_preview_and_hardware_limits(tmp_path):
    async def run():
        station = Station(tmp_path)
        client = station.connect_client()
        starting = station.q.copy()
        np.testing.assert_allclose(station.model.upright_reference(), [90, 150, 15, 90, 180])
        await station.dispatch(client, "calibration_reset", {})
        assert station.preview["kind"] == "calibration"
        np.testing.assert_allclose(station.preview["direction"], [0, 0, 1], atol=1e-9)
        frames = np.asarray(station.preview["frames"])
        np.testing.assert_allclose(frames[:4, :2, 3], 0, atol=1e-9)
        np.testing.assert_allclose(frames[[0, 1, 3], 2, 3], [13, 26, 38.5])
        np.testing.assert_array_equal(station.q, starting)
        assert station.motion is None

        config = station.model.config.model_dump()
        initial_tip_z = station.preview["tcp"][2]
        config["joints"][1]["a"] += 1
        await station.dispatch(client, "config_apply", {"configuration": config})
        assert station.preview["tcp"][2] == pytest.approx(initial_tip_z + 1)
        await station.dispatch(client, "calibration_reset", {})
        assert station.preview is None

        station.mode, station.device = "hardware", Mock()
        config["joints"][2]["servo_min"] = 60
        await station.dispatch(client, "config_apply", {"configuration": config})
        with pytest.raises(ValueError, match="outside the hardware envelope"):
            await station.dispatch(client, "calibration_reset", {})
        station.device.move.assert_not_called()
        assert station.motion is None

    asyncio.run(run())


def test_paper_placement_and_contact_preview(tmp_path):
    async def run():
        station = Station(tmp_path)
        client = station.connect_client()
        original = station.q.copy()
        config = station.model.config.model_dump()
        assert config["paper"] == {"x_cm": 23, "y_cm": -8, "z_cm": 10}
        config["paper"] = {"x_cm": 23, "y_cm": -7, "z_cm": 10.5}
        await station.dispatch(client, "config_save", {"configuration": config})
        assert Station(tmp_path).model.config.paper == station.model.config.paper
        await station.dispatch(client, "paper_preview", {})
        assert station.preview["kind"] == "paper"
        np.testing.assert_allclose(station.preview["tcp"], [23, -7, 10.5], atol=1e-9)
        np.testing.assert_allclose(station.preview["direction"], [0, 0, -1], atol=1e-9)
        np.testing.assert_array_equal(station.q, original)
        assert station.motion is None
        await station.dispatch(client, "paper_preview", {})
        assert station.preview is None
        config["paper"] = {"x_cm": 20, "y_cm": -22, "z_cm": 0.1}
        await station.dispatch(client, "config_apply", {"configuration": config})
        await station.dispatch(client, "paper_preview", {})
        assert station.snapshot()["motion_bounds"] == [[0, 180]] * 5
        np.testing.assert_allclose(station.preview["tcp"], [20, -22, 0.1], atol=1e-9)
        target = station.model.upright_reference()
        station.model.validate_motion(target)
        station.model.validate_motion(target, physical=True)
        config["paper"]["x_cm"] = 200
        await station.dispatch(client, "config_apply", {"configuration": config})
        with pytest.raises(ValueError, match="Cannot preview vertical marker contact"):
            await station.dispatch(client, "paper_preview", {})

    asyncio.run(run())


def test_old_angle_defaults_expand_without_losing_calibration(model):
    data = model.config.model_dump()
    data["version"] = 1
    shoulder = data["joints"][1]
    shoulder.update(a=12, d=12, servo_min=120, servo_max=150, joint_min=-90, joint_max=-60)
    config = Configuration.model_validate(data)
    assert config.version == 2
    assert config.joints[1].bounds == (0, 180)
    assert (config.joints[1].a, config.joints[1].d) == (12, 12)


def test_watchdog_does_not_resume_on_reconnect(tmp_path):
    async def run():
        now = [50.]
        station = Station(tmp_path, clock=lambda: now[0])
        client = station.connect_client()
        await station.dispatch(client, "jog", {"key": "a"})
        now[0] += WATCHDOG_SECONDS + 0.01
        await station.tick()
        assert not station.enabled and not station.motion and not station.jog
        assert "watchdog" in station.message
        await station.dispatch(station.connect_client(), "heartbeat", {})
        assert not station.enabled
    asyncio.run(run())


def test_persistence_and_hardware_failure(tmp_path):
    async def run():
        station = Station(tmp_path)
        client = station.connect_client()
        q = station.q.copy()
        data = station.model.config.model_dump()
        data["joints"][1]["a"] += 0.3
        await station.dispatch(client, "config_save", {"configuration": data})
        np.testing.assert_equal(station.q, q)
        await station.dispatch(client, "record", {"name": "Test point"})
        await station.dispatch(client, "save_recording", {"name": "Sample"})
        restored = Station(tmp_path)
        assert restored.model.config == Configuration.model_validate(data)
        assert restored.recordings[0].waypoints[-1].name == "Test point"
        fake = Mock()
        restored.mode, restored.device = "hardware", fake
        await restored.serial_failure(OSError("port unplugged"))
        fake.close.assert_called_once()
        assert not restored.enabled and restored.device is None and restored.phase == "stopped"
    asyncio.run(run())


def test_tcp_waypoint_edit_resolves_position_without_motion(tmp_path):
    async def run():
        station = Station(tmp_path)
        client = station.connect_client()
        pose = station.q.copy()
        await station.dispatch(client, "record", {"name": "Square corner"})
        waypoint = station.waypoints[-1]
        target = list(waypoint.tcp)
        target[0] += 0.25
        await station.dispatch(client, "preview", {"id": waypoint.id})
        await station.dispatch(client, "waypoint_edit", {"id": waypoint.id, "target_tcp": target})
        updated = station.waypoints[-1]
        np.testing.assert_allclose(updated.tcp, target, atol=1e-8)
        np.testing.assert_allclose(station.preview["tcp"], target, atol=1e-8)
        np.testing.assert_array_equal(station.q, pose)
        assert station.motion is None
        with pytest.raises(ValueError):
            await station.dispatch(client, "waypoint_edit", {
                "id": waypoint.id, "target_tcp": [1000, 0, 10],
            })
        assert station.waypoints[-1] == updated

    asyncio.run(run())


def test_serial_protocol_preserves_gripper(monkeypatch):
    board = Mock()
    replies = {"Q 270": "OK scale 270",
               "P": "POS 135.00 202.50 135.00 135.00 135.00 135.00 EN 000000 GUARD 1"}
    board.send.side_effect = lambda command, **kwargs: replies.get(command, "OK")
    monkeypatch.setattr("robotics_arm.station.hardware.Arm", lambda *a, **k: board)
    from threading import Event
    device = ArduinoArm("COM5", 115200)
    assert [call.args[0] for call in board.send.call_args_list] == ["Q 270", "P"]
    assert device.status()[0] == [90, 135, 90, 90, 90]
    device.enable([90, 135, 90, 90, 90], Event())
    device.move([90, 135, 90, 90, 90], [180, 135, 90, 90, 90], 2, Event())
    commands = [call.args[0] for call in board.send.call_args_list]
    assert "E" not in commands and not any(line.startswith("E 5") for line in commands)
    assert commands[-1] == "A 270.00 202.50 135.00 135.00 135.00 135.00"
    device.stop()
    board.s.write.assert_called_once_with(b"!")


def test_selecting_hardware_requires_explicit_enable(tmp_path, monkeypatch):
    board = Mock()
    board.status.return_value = ([90., 135., 90., 90., 90.], 90., "000000")
    monkeypatch.setattr("robotics_arm.station.session.ArduinoArm", lambda *args: board)

    async def run():
        station = Station(tmp_path)
        client = station.connect_client()
        await station.dispatch(client, "connection", {"mode": "hardware", "port": "SIMULATED", "baud": 115200})
        assert station.mode == "hardware" and not station.enabled
        assert station.snapshot()["measured"] is None
        board.enable.assert_not_called()
        board.move.assert_not_called()
        with pytest.raises(ValueError, match="enable"):
            await station.dispatch(client, "home", {})
        await station.dispatch(client, "enable", {"enabled": True})
        board.enable.assert_called_once()
        await station.disconnect_client(client)
        assert not station.enabled
        board.stop.assert_called_once()

    asyncio.run(run())


def test_websocket_rejects_invalid_or_stale_commands(tmp_path):
    with TestClient(create_app(tmp_path)) as client:
        assert client.get("/api/state").json()["mode"] == "simulation"
        with client.websocket_connect("/ws") as socket:
            socket.send_json({"seq": 1, "action": "move", "payload": {"servos": [90, -1, 90, 90, 90]}})
            messages = [socket.receive_json() for _ in range(2)]
            assert any(row.get("type") == "error" and "outside" in row["message"] for row in messages)
            socket.send_json({"seq": 1, "action": "home"})
            while (reply := socket.receive_json())["type"] == "state":
                pass
            assert "stale" in reply["message"]
