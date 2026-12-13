from unittest.mock import Mock
from uuid import uuid4

from fastapi.testclient import TestClient
import pytest

from robotics_arm.station.api import create_app
from robotics_arm.station.tracking import camera, routes


def test_leaving_tracking_pauses_control_and_closes_camera(tmp_path, monkeypatch):
    capture = Mock()
    capture.read.return_value = True, object()
    monkeypatch.setattr(camera, "open_camera", lambda index: capture)
    monkeypatch.setattr(camera.CameraLoop, "_publish", lambda self, frame: None)
    monkeypatch.setattr(routes.Controller, "prepare_camera", lambda self: None)
    app = create_app(tmp_path)
    client_id = str(uuid4())
    with TestClient(app, base_url="http://127.0.0.1") as client:
        def post(resource, **body):
            return client.post(f"/tracking/api/{resource}", params={"client": client_id}, json=body)

        assert post("session", action="open").status_code == 200
        assert post("camera", action="open").json()["camera"]["active"]
        owner = app.state.tracking.controller
        assert post("session", action="close").status_code == 200
        capture.release.assert_called_once()
        assert owner.mode == "paused"
        assert post("mode", mode="hand").status_code == 409
        assert post("session", action="open").status_code == 200
        state = client.get("/tracking/api/state", params={"client": client_id}).json()
        assert not state["camera"]["active"]
        assert state["mode"] == "paused"


@pytest.mark.parametrize("connect_in_tracking", [False, True])
def test_one_usb_connection_survives_workspace_switches(tmp_path, monkeypatch, connect_in_tracking):
    app = create_app(tmp_path)
    board = Mock()
    board.gripper = 90.0
    board.command_scale = 1.5
    board.board.s.in_waiting = 0
    board.board.s.read.return_value = b""
    board.board.send.return_value = "OK release-joint"
    board.status.return_value = ([90.0, 135.0, 90.0, 90.0, 90.0], 90.0, "000000")
    connect = Mock(return_value=board)
    monkeypatch.setattr("robotics_arm.station.session.ArduinoArm", connect)

    with TestClient(app, base_url="http://127.0.0.1") as client, client.websocket_connect("/ws") as socket:
        params = {"client": str(uuid4())}
        seq = 0

        def post(resource, **body):
            return client.post(f"/tracking/api/{resource}", params=params, json=body)

        def command(action, **payload):
            nonlocal seq
            seq += 1
            socket.send_json({"seq": seq, "action": action, "payload": payload})
            while True:
                reply = socket.receive_json()
                if reply.get("seq") == seq:
                    return reply

        if connect_in_tracking:
            assert post("session", action="open").is_success
        assert command("connection", mode="hardware", port="COM5")["type"] == "ack"
        assert command("connection", mode="hardware", port="COM5")["type"] == "ack"
        if not connect_in_tracking:
            assert post("session", action="open").is_success
        station = app.state.station
        gripper = app.state.tracking.controller.gripper
        assert gripper.ser is board.board.s
        assert gripper._wire_angle(90) == "135.00"
        assert command("enable", enabled=True)["type"] == "error"
        snapshot = client.get("/tracking/api/state", params=params).json()
        assert snapshot["serial"]["port"] == "COM5"
        assert snapshot["mode"] == "paused"

        board.status.return_value = ([93.0, 135.0, 90.0, 90.0, 90.0], 100.0, "111111")
        assert post("session", action="close").is_success
        assert gripper.ser is None
        assert station.snapshot()["servos"][0] == 93
        assert board.gripper == 100
        assert station.gripper_enabled
        assert station.snapshot()["port"] == "COM5"
        assert post("session", action="open").is_success
        assert gripper.motion_enabled
        assert gripper.acknowledged_pose == (93.0, 135.0, 90.0, 90.0, 90.0, 100.0)
        gripper._applied_speed = gripper.motion_speed
        replies = []
        board.board.s.write.side_effect = lambda command: replies.append(b"OK\n")
        board.board.s.read.side_effect = lambda count: replies.pop(0) if replies else b""
        assert post("mode", mode="arrows").is_success
        jog = post("jog", horizontal=1, vertical=0)
        assert jog.is_success, jog.text
        board.board.s.write.assert_called_once_with(b"J 0 144.00\n")
        board.status.return_value = ([96.0, 135.0, 90.0, 90.0, 90.0], 100.0, "111111")
        assert post("session", action="close").is_success
        assert station.snapshot()["servos"][0] == 96
        connect.assert_called_once_with("COM5", 115200)
        board.close.assert_not_called()
        board.stop.assert_not_called()

        assert command("connection", mode="disconnect")["type"] == "ack"
        board.close.assert_called_once()
        assert not station.snapshot()["connected"]
