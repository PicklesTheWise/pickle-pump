import time
from collections import deque

from fastapi import FastAPI, HTTPException

from src.models import CommandEnvelope
from src.reefnet_bridge import ReefnetBridge
from src.schema_validation import ProtocolValidator

app = FastAPI(title="Pickle Pump Backend", version="0.1.0")

telemetry_buffer = deque(maxlen=2000)
alarm_buffer = deque(maxlen=500)
validator = ProtocolValidator()
bridge = ReefnetBridge(on_telemetry=telemetry_buffer.append, on_alarm=alarm_buffer.append, validator=validator)


@app.on_event("startup")
async def startup() -> None:
    await bridge.start()


@app.on_event("shutdown")
async def shutdown() -> None:
    await bridge.stop()


@app.get("/health")
def health() -> dict:
    return {"ok": True, "timestamp_ms": int(time.time() * 1000)}


@app.get("/telemetry/latest")
def telemetry_latest() -> dict:
    if not telemetry_buffer:
        raise HTTPException(status_code=404, detail="No telemetry yet")
    return telemetry_buffer[-1]


@app.get("/alarms/latest")
def alarms_latest() -> dict:
    if not alarm_buffer:
        raise HTTPException(status_code=404, detail="No alarms yet")
    return alarm_buffer[-1]


@app.post("/command")
async def post_command(command: CommandEnvelope) -> dict:
    await bridge.publish_command(command.payload.model_dump())
    return {"accepted": True, "timestamp_ms": int(time.time() * 1000)}
