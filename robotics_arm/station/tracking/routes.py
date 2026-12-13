"""Serve the hand-tracking panel and its camera from the station process."""

import asyncio
import json
from pathlib import Path
import re
import time
from urllib.parse import urlparse

from fastapi import APIRouter, Depends, HTTPException, Request
from fastapi.responses import FileResponse, StreamingResponse

from .camera import CameraLoop
from .hand_control import Controller, MegaGripper
from .joint_control import ArmSafety

LEASE_SECONDS = 4
STREAM_HEADERS = {"Cache-Control": "no-store"}


async def require_local(request: Request):
    hosts = {"localhost", "127.0.0.1", "::1"}
    origin = request.headers.get("origin")
    if request.url.hostname not in hosts or (origin and urlparse(origin).hostname not in hosts):
        raise HTTPException(403, "Hand Tracking is available from the local station.")


ROUTER = APIRouter(prefix="/tracking", dependencies=[Depends(require_local)])


class TrackingSession:
    def __init__(self, directory):
        self.directory = Path(directory) / "tracking"
        self.camera = None
        self.client = None
        self.last_seen = 0

    @property
    def controller(self):
        return self.camera.ctl

    def prepare(self):
        if self.camera is None:
            controller = Controller(MegaGripper(), self.directory, ArmSafety())
            self.camera = CameraLoop(controller)
            self.camera.start()
    async def open(self, client, station):
        if self.client == client:
            self.last_seen = time.monotonic()
            return
        if self.client:
            raise HTTPException(409, "Hand Tracking is open in another tab.")
        await station.yield_to_tracking()
        await asyncio.to_thread(self.prepare)
        self.client = client
        if station.device:
            try:
                await asyncio.to_thread(self.attach, station.device, station.port)
            except (OSError, ValueError) as error:
                await station.serial_failure(error)
        self.last_seen = time.monotonic()

    def require(self, client):
        if not client or client != self.client:
            raise HTTPException(409, "Open the Hand Tracking tab to start a session.")

    def attach(self, device, port):
        with self.controller.lock:
            self.controller.set_mode("paused")
            self.controller.gripper.attach(device, port)

    def detach(self):
        with self.controller.lock:
            self.controller.set_mode("paused")
            self.controller.gripper.detach()

    def stop_motion(self):
        with self.controller.lock:
            self.controller.set_mode("paused")
            if not self.controller.gripper.connected:
                return False
            self.controller.gripper.release_servos()
            return True

    def close_camera(self):
        self.controller.set_mode("paused")
        self.camera.close()

    async def close(self, client, station):
        if client is None or self.client != client:
            return
        try:
            await asyncio.to_thread(self.close_camera)
            await asyncio.to_thread(self.detach)
            if station.device:
                error = self.controller.gripper.connection_error
                if error:
                    raise OSError(error)
                await station.update_hardware_pose()
        except (OSError, ValueError) as error:
            await station.serial_failure(error)
        finally:
            self.client = None

    async def watchdog(self, station):
        while True:
            await asyncio.sleep(1)
            if self.client and time.monotonic() - self.last_seen > LEASE_SECONDS:
                async with station.lock:
                    if self.client and time.monotonic() - self.last_seen > LEASE_SECONDS:
                        await self.close(self.client, station)

    def shutdown(self):
        if self.camera is not None:
            self.controller.set_mode("paused")
            self.camera.stop()
            self.camera.join()
            self.controller.close()

    def snapshot(self):
        camera = self.camera
        return {
            **self.controller.snapshot(),
            "camera": {"index": camera.index, "active": camera.active, "error": camera.error,
                       "dark": camera.dark, "brightness": round(camera.brightness, 1)},
        }

    def command(self, resource, body):
        controller = self.controller
        camera = self.camera
        action = body.get("action")
        if resource == "camera":
            if action == "close":
                camera.close()
            elif action == "open":
                error = camera.switch(int(body.get("index", camera.index)))
                if error:
                    raise HTTPException(409, error)
            else:
                raise ValueError("Choose open or close.")
        elif resource == "calibrate":
            if not controller.calibrate(body["which"]):
                raise HTTPException(409, "Hold your hand up to the camera first.")
        elif resource == "mode":
            controller.set_mode(body["mode"])
        elif resource == "manual":
            controller.set_manual_angle(int(body["angle"]))
        elif resource == "jog":
            controller.jog(body["horizontal"], body["vertical"])
        elif resource == "settings":
            allowed = {"open_angle", "closed_angle", "smoothing", "deadband", "motion_speed"}
            controller.update_settings(**{key: body[key] for key in allowed & body.keys()})
        elif resource == "steering":
            inverted = body.get("inverted")
            if type(inverted) is not bool:
                raise ValueError("Set inverted to true or false.")
            controller.set_steering_direction(inverted)
        elif resource == "serial":
            self.serial(action)
        else:
            raise HTTPException(404, "Unknown tracking command.")
        return self.snapshot()

    def serial(self, action):
        controller = self.controller
        gripper = controller.gripper
        with controller.lock:
            if action == "enable":
                gripper.enable_gripper()
            elif action == "enable_arm":
                controller.enable_arm_control()
            elif action == "release":
                gripper.release_servos()
                controller.hold_arm("Arm motion disabled")
            else:
                raise ValueError("Unknown serial action.")
            controller.sent_angle = None


@ROUTER.get("/", include_in_schema=False)
async def tracking_page():
    return FileResponse(Path(__file__).with_name("index.html"), headers={"Cache-Control": "no-cache"})


@ROUTER.post("/api/session")
async def session(request: Request, body: dict, client: str):
    if not re.fullmatch(r"[0-9a-f-]{36}", client):
        raise HTTPException(400, "Invalid tracking session.")
    tracking, station = request.app.state.tracking, request.app.state.station
    action = body.get("action")
    if action == "heartbeat":
        tracking.require(client)
        tracking.last_seen = time.monotonic()
    else:
        async with station.lock:
            try:
                if action == "open":
                    await tracking.open(client, station)
                elif action == "close":
                    await tracking.close(client, station)
                else:
                    raise HTTPException(400, "Unknown tracking session action.")
            except (OSError, ValueError) as error:
                raise HTTPException(409, str(error)) from error
    return {"ok": True}


@ROUTER.get("/api/{resource}")
async def read_state(request: Request, resource: str, client: str, refresh: bool = False):
    tracking = request.app.state.tracking
    tracking.require(client)
    if resource == "state":
        return await asyncio.to_thread(tracking.snapshot)
    if resource == "cameras":
        async with request.app.state.station.lock:
            tracking.require(client)
            camera = tracking.camera
            return {"cameras": await asyncio.to_thread(camera.cameras, refresh), "current": camera.index}
    raise HTTPException(404, "Unknown tracking resource.")


@ROUTER.post("/api/{resource}")
async def command(request: Request, resource: str, body: dict, client: str):
    tracking, station = request.app.state.tracking, request.app.state.station
    async with station.lock:
        tracking.require(client)
        try:
            return await asyncio.to_thread(tracking.command, resource, body)
        except (OSError, RuntimeError, ValueError, KeyError, TypeError) as error:
            raise HTTPException(400, str(error)) from error


@ROUTER.get("/events")
async def events(request: Request, client: str):
    tracking = request.app.state.tracking
    tracking.require(client)

    async def generate():
        while tracking.client == client:
            state = await asyncio.to_thread(tracking.snapshot)
            yield f"data: {json.dumps(state)}\n\n"
            await asyncio.sleep(1 / 15)

    return StreamingResponse(generate(), media_type="text/event-stream", headers=STREAM_HEADERS)


@ROUTER.get("/stream.mjpg")
async def video(request: Request, client: str):
    tracking = request.app.state.tracking
    tracking.require(client)
    camera = tracking.camera
    if not camera.active:
        raise HTTPException(503, "Camera is off.")

    async def frames():
        previous = None
        while tracking.client == client and camera.active:
            frame = camera.frame
            if frame is not None and frame is not previous:
                yield (b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                       + str(len(frame)).encode() + b"\r\n\r\n" + frame + b"\r\n")
                previous = frame
            await asyncio.sleep(.03)

    return StreamingResponse(frames(), media_type="multipart/x-mixed-replace; boundary=frame",
                             headers=STREAM_HEADERS)
