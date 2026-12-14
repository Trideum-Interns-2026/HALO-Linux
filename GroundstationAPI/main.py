import asyncio
import threading
from collections.abc import AsyncIterator
from datetime import datetime, timezone
from pathlib import Path

from fastapi import FastAPI, Request, Response
from fastapi.responses import FileResponse, StreamingResponse
from pydantic import BaseModel, Field


STATIC_DIR = Path(__file__).parent / "static"

app = FastAPI(title="Mini Ground Station API", version="0.1.0")


class Telemetry(BaseModel):
    latitude: float = Field(ge=-90, le=90)
    longitude: float = Field(ge=-180, le=180)
    altitude_m: float
    battery_percent: float | None = Field(default=None, ge=0, le=100)
    battery_time_remaining_s: float | None = Field(default=None, ge=0)
    flight_time_s: float | None = Field(default=None, ge=0)
    target_latitude: float | None = Field(default=None, ge=-90, le=90)
    target_longitude: float | None = Field(default=None, ge=-180, le=180)
    target_altitude_m: float | None = None
    target_distance_m: float | None = Field(default=None, ge=0)
    received_at: datetime = Field(default_factory=lambda: datetime.now(timezone.utc))


latest_telemetry: Telemetry | None = None
latest_camera_frame: bytes | None = None
latest_camera_received_at: datetime | None = None
camera_lock = threading.Lock()
MAX_CAMERA_FRAME_BYTES = 5 * 1024 * 1024
MJPEG_BOUNDARY = "halo-camera"


@app.get("/", include_in_schema=False)
def dashboard() -> FileResponse:
    return FileResponse(STATIC_DIR / "index.html")


@app.get("/api/health")
def health() -> dict[str, str]:
    return {"status": "ok"}


@app.post("/api/telemetry", response_model=Telemetry)
def receive_telemetry(telemetry: Telemetry) -> Telemetry:
    global latest_telemetry
    latest_telemetry = telemetry
    return telemetry


@app.get("/api/telemetry/latest", response_model=Telemetry | None)
def get_latest_telemetry() -> Telemetry | None:
    return latest_telemetry


@app.post("/api/camera/frame", status_code=204)
async def receive_camera_frame(request: Request) -> Response:
    global latest_camera_frame, latest_camera_received_at
    if request.headers.get("content-type") != "image/jpeg":
        return Response(status_code=415)
    frame = await request.body()
    if not frame or len(frame) > MAX_CAMERA_FRAME_BYTES:
        return Response(status_code=413)
    with camera_lock:
        latest_camera_frame = frame
        latest_camera_received_at = datetime.now(timezone.utc)
    return Response(status_code=204)


@app.get("/api/camera/status")
def get_camera_status() -> dict[str, str | bool | None]:
    with camera_lock:
        received_at = latest_camera_received_at
    return {
        "streaming": received_at is not None,
        "received_at": received_at.isoformat() if received_at is not None else None,
    }


@app.get("/api/camera/latest.jpg")
def get_camera_latest() -> Response:
    """The newest camera frame as one JPEG (204 until one has arrived). The dashboard polls
    this; unlike the MJPEG stream it never holds a connection open."""
    with camera_lock:
        frame = latest_camera_frame
    if not frame:
        return Response(status_code=204)
    return Response(
        content=frame, media_type="image/jpeg", headers={"Cache-Control": "no-store"})


async def camera_mjpeg() -> AsyncIterator[bytes]:
    while True:
        with camera_lock:
            frame = latest_camera_frame
        if frame:
            yield (
                f"--{MJPEG_BOUNDARY}\r\n"
                "Content-Type: image/jpeg\r\n"
                f"Content-Length: {len(frame)}\r\n\r\n"
            ).encode("ascii") + frame + b"\r\n"
        await asyncio.sleep(0.1)


@app.get("/api/camera/mjpeg")
def get_camera_mjpeg() -> StreamingResponse:
    return StreamingResponse(
        camera_mjpeg(),
        media_type=f"multipart/x-mixed-replace; boundary={MJPEG_BOUNDARY}",
        headers={"Cache-Control": "no-cache", "X-Accel-Buffering": "no"},
    )
