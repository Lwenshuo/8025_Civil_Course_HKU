from __future__ import annotations

import asyncio
import math
from typing import Any

from fastapi import FastAPI, WebSocket, WebSocketDisconnect

app = FastAPI(title="Civil Digital Twin Backend")

_state: dict[str, Any] = {
    "time": 0.0,
    "joint": [0.0, 0.0],
    "rpy": [0.0, 0.0, 0.0],
    "alive": True,
}
_clients: set[WebSocket] = set()
_lock = asyncio.Lock()


@app.get("/health")
def health() -> dict[str, str]:
    return {"status": "ok"}


@app.get("/api/state")
def get_state() -> dict[str, Any]:
    return _state


@app.websocket("/ws/telemetry")
async def ws_telemetry(ws: WebSocket) -> None:
    await ws.accept()
    _clients.add(ws)
    try:
        while True:
            await ws.send_json(_state)
            await asyncio.sleep(0.05)
    except WebSocketDisconnect:
        pass
    finally:
        _clients.discard(ws)


async def simulator() -> None:
    t = 0.0
    while True:
        t += 0.05
        async with _lock:
            _state["time"] = t
            _state["joint"] = [0.5 * math.sin(t), 0.7 * math.cos(0.6 * t)]
            _state["rpy"] = [0.1 * math.sin(0.8 * t), 0.05 * math.cos(0.7 * t), 0.2 * math.sin(0.4 * t)]
        await asyncio.sleep(0.05)


@app.on_event("startup")
async def startup_event() -> None:
    asyncio.create_task(simulator())
