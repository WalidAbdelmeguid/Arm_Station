"""Local FastAPI application and WebSocket transport."""
import asyncio
from contextlib import asynccontextmanager
import logging
import os
from pathlib import Path
from urllib.parse import urlparse

from fastapi import FastAPI, HTTPException, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, PlainTextResponse
from fastapi.staticfiles import StaticFiles
from serial.tools import list_ports

from robotics_arm.paths import REPO_ROOT

from .session import Station
from .tracking.routes import ROUTER as TRACKING_ROUTER, TrackingSession
from .urdf import make_urdf
from .vision import DRAWING_CONFIGURATION, MAX_FRAME_BYTES

LOCAL_HOSTS = ("localhost", "127.0.0.1", "::1")
logger = logging.getLogger(__name__)


def create_app(directory=None):
    @asynccontextmanager
    async def lifespan(app):
        data = directory or os.environ.get("STATION_DATA")
        station = Station(default_configuration=DRAWING_CONFIGURATION) if data is None else Station(data)
        app.state.station = station
        tracking = app.state.tracking = TrackingSession(station.directory)
        station.tracking = tracking

        async def advance():
            while True:
                try:
                    await station.tick()
                    await station.refresh_plan()
                except (OSError, ValueError) as error:
                    await station.stop(str(error))
                await asyncio.sleep(0.04)

        task = asyncio.create_task(advance())
        watchdog = asyncio.create_task(tracking.watchdog(station))
        try:
            yield
        finally:
            task.cancel()
            watchdog.cancel()
            await asyncio.gather(task, watchdog, return_exceptions=True)
            await asyncio.to_thread(tracking.shutdown)
            if station.device:
                try:
                    await asyncio.to_thread(station.device.close)
                except OSError:
                    pass

    app = FastAPI(title="Arm Station", lifespan=lifespan)
    app.include_router(TRACKING_ROUTER)

    @app.get("/api/state")
    async def get_state():
        return app.state.station.snapshot()

    @app.get("/api/ports")
    async def get_ports():
        entries = await asyncio.to_thread(list_ports.comports)
        return [{"port": entry.device, "label": entry.description} for entry in entries]

    @app.get("/api/urdf")
    async def get_urdf():
        return PlainTextResponse(make_urdf(app.state.station.model.config), media_type="application/xml")

    @app.post("/api/vision/detect")
    async def detect_shape(request: Request):
        origin = request.headers.get("origin")
        if origin and urlparse(origin).hostname not in LOCAL_HOSTS:
            raise HTTPException(403, "Vision capture is available from the local station.")
        if request.headers.get("content-type") != "image/jpeg":
            raise HTTPException(415, "Send a JPEG camera frame.")
        image = bytearray()
        async for chunk in request.stream():
            if len(image) + len(chunk) > MAX_FRAME_BYTES:
                raise HTTPException(413, "The captured image is too large.")
            image.extend(chunk)
        if not image.startswith(b"\xff\xd8"):
            raise HTTPException(422, "The captured image could not be read. Try again.")
        vision = app.state.station.vision
        try:
            detection = await asyncio.to_thread(vision.recognize, image)
        except ValueError as error:
            raise HTTPException(422, str(error)) from error
        except Exception as error:
            logger.exception("Shape detection failed")
            raise HTTPException(503, "Shape detection is unavailable. Check the station terminal for details.") from error
        if detection is None:
            return {"shape": None}
        return {"shape": detection.label, "confidence": detection.confidence, "bounds": detection.bounds,
                "token": vision.issue_confirmation(detection.label)}

    @app.websocket("/ws")
    async def socket(websocket: WebSocket):
        origin = websocket.headers.get("origin")
        if origin and urlparse(origin).hostname not in LOCAL_HOSTS:
            await websocket.close(code=1008)
            return
        await websocket.accept()
        station = app.state.station
        client = station.connect_client()
        write_lock = asyncio.Lock()
        commands = asyncio.Queue(maxsize=16)

        async def send(message):
            async with write_lock:
                await websocket.send_json(message)

        async def write_snapshots():
            previous = None
            while True:
                snapshot = station.snapshot()
                values = {key: value for key, value in snapshot.items() if key not in ("sequence", "timestamp")}
                if values != previous:
                    await send({"type": "state", "state": snapshot})
                    previous = values
                await asyncio.sleep(0.05)

        async def execute(seq, action, payload):
            try:
                if not isinstance(action, str):
                    raise ValueError("A command needs a valid action.")
                if action == "connection":
                    change = asyncio.create_task(station.dispatch(client, action, payload))
                    try:
                        await asyncio.shield(change)
                    except asyncio.CancelledError:
                        # Opening a serial port in a worker thread cannot be cancelled.
                        await asyncio.gather(change, return_exceptions=True)
                        raise
                else:
                    await station.dispatch(client, action, payload)
            except (OSError, ValueError, TypeError, KeyError, IndexError) as error:
                await send({"type": "error", "seq": seq, "message": str(error)})
            else:
                if action != "heartbeat":
                    await send({"type": "ack", "seq": seq})

        async def read_commands():
            while True:
                await execute(*await commands.get())

        writer = asyncio.create_task(write_snapshots())
        worker = asyncio.create_task(read_commands())
        previous_seq = -1
        try:
            while True:
                message = await websocket.receive_json()
                seq = message.get("seq") if isinstance(message, dict) else None
                if type(seq) is not int or seq <= previous_seq:
                    await send({"type": "error", "message": "Command sequence is invalid or stale."})
                    continue
                previous_seq = seq
                action = message.get("action")
                args = (seq, action, message.get("payload", {}))
                if action == "heartbeat":
                    await execute(*args)
                elif action == "stop":
                    pending = []
                    while not commands.empty():
                        pending.append(commands.get_nowait()[0])
                    await execute(*args)
                    for cancelled in pending:
                        await send({"type": "error", "seq": cancelled, "message": "Command cancelled by stop."})
                elif commands.full():
                    await send({"type": "error", "seq": seq, "message": "The station command queue is full."})
                else:
                    commands.put_nowait(args)
        except (WebSocketDisconnect, RuntimeError):
            pass
        finally:
            writer.cancel()
            worker.cancel()
            await asyncio.gather(writer, worker, return_exceptions=True)
            await station.disconnect_client(client)

    distribution = Path(REPO_ROOT, "station", "web", "dist")
    if (distribution / "assets").is_dir():
        app.mount("/assets", StaticFiles(directory=distribution / "assets"), name="assets")

    @app.get("/", include_in_schema=False)
    async def index():
        document = distribution / "index.html"
        if document.is_file():
            return FileResponse(document)
        return PlainTextResponse("Start the Vite frontend or build it to serve it from this port.", status_code=503)

    return app


app = create_app()
