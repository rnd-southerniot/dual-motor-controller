"""FastAPI + WebSocket dashboard server for the speed-position controller.

Run standalone::

    cd speed-position-controller
    python -m host.dashboard.server --port 8080 --serial-port /dev/cu.usbmodem1403

The server:
* Serves static files from ``host/dashboard/static/``
* Broadcasts parsed telemetry JSON over ``/ws``
* Exposes REST endpoints for serial control and session recording
"""

from __future__ import annotations

import argparse
import asyncio
import json
import logging
import os
import sys
from pathlib import Path
from typing import Any

from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import JSONResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel

from .serial_bridge import SerialBridge, list_serial_ports
from .session_recorder import SessionRecorder
from .telemetry_parser import parse_line

# ---------------------------------------------------------------------------
# Logging
# ---------------------------------------------------------------------------

logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s %(levelname)-8s %(name)s  %(message)s",
)
logger = logging.getLogger("dashboard.server")

# ---------------------------------------------------------------------------
# Application state
# ---------------------------------------------------------------------------

_bridge = SerialBridge()
_recorder = SessionRecorder(output_dir="recordings")
_ws_clients: set[WebSocket] = set()

# ---------------------------------------------------------------------------
# FastAPI app
# ---------------------------------------------------------------------------

app = FastAPI(title="Speed-Position Controller Dashboard")

# Static files are mounted after argument parsing (see ``_mount_static``).


# ---------------------------------------------------------------------------
# Request / response models
# ---------------------------------------------------------------------------

class ConnectRequest(BaseModel):
    port: str
    baud: int = 115200


class CommandRequest(BaseModel):
    command: str


class RecordStartRequest(BaseModel):
    label: str = ""


# ---------------------------------------------------------------------------
# REST endpoints
# ---------------------------------------------------------------------------

@app.get("/api/ports")
async def get_ports() -> JSONResponse:
    """List available serial ports."""
    return JSONResponse(content={"ports": list_serial_ports()})


@app.post("/api/connect")
async def connect(req: ConnectRequest) -> JSONResponse:
    """Open a serial connection and start streaming."""
    try:
        _bridge.open(req.port, req.baud)
        # Start the broadcast task if not already running
        _ensure_broadcast_task()
        return JSONResponse(content={
            "ok": True,
            "port": req.port,
            "baud": req.baud,
        })
    except Exception as exc:
        return JSONResponse(
            status_code=400,
            content={"ok": False, "error": str(exc)},
        )


@app.post("/api/disconnect")
async def disconnect() -> JSONResponse:
    """Close the serial connection."""
    if _recorder.recording:
        _recorder.stop()
    _bridge.close()
    return JSONResponse(content={"ok": True})


@app.get("/api/status")
async def get_status() -> JSONResponse:
    """Return the current connection status."""
    return JSONResponse(content={
        "connected": _bridge.connected,
        "port": _bridge.port,
        "baud": _bridge.baud,
        "recording": _recorder.recording,
        "recording_samples": _recorder.sample_count,
        "ws_clients": len(_ws_clients),
    })


@app.post("/api/command")
async def send_command(req: CommandRequest) -> JSONResponse:
    """Send a raw command string to the firmware."""
    if not _bridge.connected:
        return JSONResponse(
            status_code=400,
            content={"ok": False, "error": "Not connected"},
        )
    try:
        _bridge.send(req.command)
        return JSONResponse(content={"ok": True, "command": req.command})
    except Exception as exc:
        return JSONResponse(
            status_code=500,
            content={"ok": False, "error": str(exc)},
        )


@app.post("/api/record/start")
async def record_start(req: RecordStartRequest) -> JSONResponse:
    """Start recording telemetry to a CSV file."""
    path = _recorder.start(
        port=_bridge.port,
        baud=_bridge.baud,
        label=req.label,
    )
    return JSONResponse(content={
        "ok": True,
        "filename": path.name,
    })


@app.post("/api/record/stop")
async def record_stop() -> JSONResponse:
    """Stop recording and return the file path."""
    path = _recorder.stop()
    return JSONResponse(content={
        "ok": True,
        "filename": path.name if path else None,
        "samples": _recorder.sample_count,
    })


@app.get("/api/recordings")
async def list_recordings() -> JSONResponse:
    """List all saved CSV recordings."""
    return JSONResponse(content={
        "recordings": _recorder.list_recordings(),
    })


# ---------------------------------------------------------------------------
# WebSocket endpoint
# ---------------------------------------------------------------------------

@app.websocket("/ws")
async def ws_endpoint(ws: WebSocket) -> None:
    await ws.accept()
    _ws_clients.add(ws)
    logger.info("WebSocket client connected (%d total)", len(_ws_clients))
    try:
        while True:
            # Listen for commands from the browser
            data = await ws.receive_text()
            if data and _bridge.connected:
                try:
                    msg = json.loads(data)
                    if "command" in msg:
                        _bridge.send(msg["command"])
                except (json.JSONDecodeError, KeyError):
                    pass
    except WebSocketDisconnect:
        pass
    finally:
        _ws_clients.discard(ws)
        logger.info("WebSocket client disconnected (%d remain)", len(_ws_clients))


# ---------------------------------------------------------------------------
# Background broadcast task
# ---------------------------------------------------------------------------

_broadcast_task: asyncio.Task | None = None


def _ensure_broadcast_task() -> None:
    """Create the broadcast coroutine if it isn't already running."""
    global _broadcast_task
    if _broadcast_task is not None and not _broadcast_task.done():
        return
    _broadcast_task = asyncio.get_event_loop().create_task(_broadcast_loop())


async def _broadcast_loop() -> None:
    """Read serial frames and broadcast to all WebSocket clients."""
    logger.info("Broadcast loop started")
    try:
        async for frame in _bridge.frames():
            # Record if active
            _recorder.write(frame)

            # Broadcast to WebSocket clients
            if _ws_clients:
                payload = json.dumps(frame)
                dead: list[WebSocket] = []
                for ws in _ws_clients:
                    try:
                        await ws.send_text(payload)
                    except Exception:
                        dead.append(ws)
                for ws in dead:
                    _ws_clients.discard(ws)
    except Exception as exc:
        logger.error("Broadcast loop error: %s", exc)
    finally:
        logger.info("Broadcast loop ended")


# ---------------------------------------------------------------------------
# Static file mounting
# ---------------------------------------------------------------------------

def _mount_static() -> None:
    """Mount the static file directory at root, falling back gracefully."""
    static_dir = Path(__file__).resolve().parent / "static"
    if static_dir.is_dir():
        app.mount("/", StaticFiles(directory=str(static_dir), html=True), name="static")
        logger.info("Serving static files from %s", static_dir)
    else:
        logger.warning("Static directory not found: %s", static_dir)


# Mount on import so uvicorn picks it up
_mount_static()


# ---------------------------------------------------------------------------
# CLI entry point (python -m host.dashboard.server)
# ---------------------------------------------------------------------------

def main() -> None:
    parser = argparse.ArgumentParser(
        description="Speed-Position Controller Dashboard Server",
    )
    parser.add_argument(
        "--port",
        type=int,
        default=8080,
        help="HTTP server port (default: 8080)",
    )
    parser.add_argument(
        "--serial-port",
        type=str,
        default="",
        help="Serial port to connect on startup (e.g. /dev/cu.usbmodem1403)",
    )
    parser.add_argument(
        "--serial-baud",
        type=int,
        default=115200,
        help="Serial baud rate (default: 115200)",
    )
    parser.add_argument(
        "--host",
        type=str,
        default="0.0.0.0",
        help="Bind address (default: 0.0.0.0)",
    )
    args = parser.parse_args()

    import uvicorn

    # If a serial port was provided, schedule auto-connect after startup
    if args.serial_port:

        @app.on_event("startup")
        async def _auto_connect() -> None:
            try:
                _bridge.open(args.serial_port, args.serial_baud)
                # Start telemetry streaming on the firmware
                import time
                time.sleep(0.5)
                _bridge.send("STREAM START 20")
                _ensure_broadcast_task()
                logger.info(
                    "Auto-connected to %s @ %d",
                    args.serial_port,
                    args.serial_baud,
                )
            except Exception as exc:
                logger.error("Auto-connect failed: %s", exc)

    uvicorn.run(
        app,
        host=args.host,
        port=args.port,
        log_level="info",
    )


if __name__ == "__main__":
    main()
