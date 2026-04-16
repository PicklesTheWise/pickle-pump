from __future__ import annotations

import json
from pathlib import Path

from jsonschema import Draft202012Validator, ValidationError


class ProtocolValidator:
    def __init__(self) -> None:
        schema_dir = Path(__file__).resolve().parents[2] / "contracts" / "jsonschema"
        self._command_validator = Draft202012Validator(self._load_schema(schema_dir / "command.v1.schema.json"))
        self._telemetry_validator = Draft202012Validator(self._load_schema(schema_dir / "telemetry.v1.schema.json"))
        self._alarm_validator = Draft202012Validator(self._load_schema(schema_dir / "alarm.v1.schema.json"))

    @staticmethod
    def _load_schema(path: Path) -> dict:
        with path.open("r", encoding="utf-8") as fp:
            return json.load(fp)

    def validate_command(self, envelope: dict) -> None:
        self._command_validator.validate(envelope)

    def validate_telemetry(self, envelope: dict) -> None:
        self._telemetry_validator.validate(envelope)

    def validate_alarm(self, envelope: dict) -> None:
        self._alarm_validator.validate(envelope)


__all__ = ["ProtocolValidator", "ValidationError"]