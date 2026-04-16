import asyncio
import contextlib
import json
import random
import time
from typing import Any, Callable

import websockets
from websockets.exceptions import ConnectionClosed

from src.config import settings
from src.schema_validation import ProtocolValidator, ValidationError


class ReefnetBridge:
    def __init__(
        self,
        on_telemetry: Callable[[dict], None],
        on_alarm: Callable[[dict], None],
        validator: ProtocolValidator,
    ):
        self._on_telemetry = on_telemetry
        self._on_alarm = on_alarm
        self._validator = validator
        self._ws: Any = None
        self._recv_task: asyncio.Task | None = None
        self._runner_task: asyncio.Task | None = None
        self._stop_event = asyncio.Event()

    async def start(self) -> None:
        self._stop_event.clear()
        if self._runner_task is None or self._runner_task.done():
            self._runner_task = asyncio.create_task(self._run_connection_manager())

    async def stop(self) -> None:
        self._stop_event.set()
        if self._recv_task is not None:
            self._recv_task.cancel()
            with contextlib.suppress(asyncio.CancelledError):
                await self._recv_task
            self._recv_task = None
        if self._runner_task is not None:
            self._runner_task.cancel()
            with contextlib.suppress(asyncio.CancelledError):
                await self._runner_task
            self._runner_task = None
        if self._ws is not None:
            await self._ws.close()
            self._ws = None

    async def publish_command(self, payload: dict) -> None:
        if self._ws is None:
            raise RuntimeError("ReefNet WebSocket not connected")

        envelope = {
            "version": "1.0",
            "msg_type": "command",
            "timestamp_ms": int(time.time() * 1000),
            "payload": payload,
        }

        self._validator.validate_command(envelope)
        await self._ws.send(json.dumps(envelope))

    async def _run_connection_manager(self) -> None:
        attempt = 0
        while not self._stop_event.is_set():
            try:
                await self._connect()
                attempt = 0

                self._recv_task = asyncio.create_task(self._recv_loop())
                await self._recv_task
            except asyncio.CancelledError:
                raise
            except Exception:
                attempt += 1
            finally:
                if self._ws is not None:
                    with contextlib.suppress(Exception):
                        await self._ws.close()
                    self._ws = None

            if self._stop_event.is_set():
                break

            delay = min(
                settings.reefnet_reconnect_max_delay_s,
                settings.reefnet_reconnect_base_delay_s * (2 ** max(attempt - 1, 0)),
            )
            # Jitter prevents synchronized reconnect storms when multiple clients restart together.
            delay = delay * random.uniform(0.8, 1.2)
            await asyncio.sleep(delay)

    async def _connect(self) -> None:
        headers = {}
        if settings.reefnet_auth_token:
            headers["Authorization"] = f"Bearer {settings.reefnet_auth_token}"

        self._ws = await websockets.connect(
            settings.reefnet_ws_url,
            additional_headers=headers,
            open_timeout=settings.reefnet_connect_timeout_s,
            ping_interval=settings.reefnet_ping_interval_s,
            ping_timeout=settings.reefnet_ping_timeout_s,
        )

        hello = {
            "version": "1.0",
            "msg_type": "hello",
            "timestamp_ms": int(time.time() * 1000),
            "payload": {"client_id": settings.reefnet_client_id, "role": "pump_backend"},
        }
        await self._ws.send(json.dumps(hello))

    async def _recv_loop(self) -> None:
        if self._ws is None:
            return

        while not self._stop_event.is_set():
            try:
                raw = await asyncio.wait_for(self._ws.recv(), timeout=settings.reefnet_recv_timeout_s)
            except asyncio.TimeoutError as exc:
                raise ConnectionError("ReefNet receive timeout") from exc
            except ConnectionClosed:
                raise

            try:
                msg = json.loads(raw)
            except json.JSONDecodeError:
                continue

            msg_type = msg.get("msg_type")
            if msg_type == "telemetry":
                try:
                    self._validator.validate_telemetry(msg)
                except ValidationError:
                    continue
                self._on_telemetry(msg)
            elif msg_type == "alarm":
                try:
                    self._validator.validate_alarm(msg)
                except ValidationError:
                    continue
                self._on_alarm(msg)
