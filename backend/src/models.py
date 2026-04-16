from pydantic import BaseModel, Field


class CommandPayload(BaseModel):
    target_rpm: int = Field(ge=0, le=4500)
    enable: bool
    feed_mode: bool
    ramp_rpm_per_sec: int = Field(ge=10, le=2500)


class CommandEnvelope(BaseModel):
    version: str = "1.0"
    msg_type: str = "command"
    timestamp_ms: int = Field(ge=0)
    payload: CommandPayload
