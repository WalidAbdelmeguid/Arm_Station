import asyncio
from types import SimpleNamespace

from fastapi.testclient import TestClient
import pytest

from robotics_arm.station.api import create_app
from robotics_arm.station.session import Station
from robotics_arm.station.vision import DRAWING_CONFIGURATION, SHAPE_FILES


def test_capture_requires_confirmation_and_preserves_teach_waypoints(tmp_path, monkeypatch):
    app = create_app(tmp_path)
    with TestClient(app) as browser:
        station = app.state.station
        prediction = iter([None, SimpleNamespace(label="Square", confidence=0.92, bounds=(2, 3, 10, 10))])
        monkeypatch.setattr(station.vision, "recognize", lambda image: next(prediction))
        before = browser.get("/api/state").json()

        def capture():
            return browser.post("/api/vision/detect", content=b"\xff\xd8", headers={"Content-Type": "image/jpeg"})

        assert capture().json() == {"shape": None}
        result = capture().json()
        assert result["shape"] == "Square"
        assert browser.get("/api/state").json()["phase"] == "idle"

        with browser.websocket_connect("/ws") as socket:
            def send(seq, action, **payload):
                socket.send_json({"seq": seq, "action": action, "payload": payload})
                while True:
                    reply = socket.receive_json()
                    if reply.get("seq") == seq:
                        return reply

            assert send(1, "vision_confirm", token="invalid")["type"] == "error"
            assert send(2, "vision_confirm", token=result["token"])["type"] == "ack"
            state = browser.get("/api/state").json()
            assert state["phase"] == "playing"
            assert state["vision_shape"] == "Square"
            assert state["waypoints"] == before["waypoints"]
            assert send(3, "stop")["type"] == "ack"
            assert send(4, "vision_confirm", token=result["token"])["type"] == "error"


@pytest.mark.parametrize("shape", SHAPE_FILES)
def test_recorded_shape_plays_once_in_simulation(tmp_path, shape):
    async def run():
        now = 0.0
        station = Station(tmp_path, lambda: now, default_configuration=DRAWING_CONFIGURATION)
        client = station.connect_client()
        station.settings["loop"] = True
        await station.dispatch(client, "vision_confirm", {"token": station.vision.issue_confirmation(shape)})
        for _ in range(len(station.segments) + 1):
            await station.dispatch(client, "heartbeat", {})
            await station.tick()
            if station.motion:
                now += station.motion.duration + 0.05
        assert station.phase == "complete"
        assert station.vision_shape == shape
        assert station.motion is None

    asyncio.run(run())
