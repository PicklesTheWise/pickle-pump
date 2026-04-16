# Safety Limits And States

## Hard Limits (Firmware-Enforced)
- Max current: 2.5 A default (tune to real motor and shunt scaling).
- Max speed: 4200 rpm default.
- Max duty: 80 percent default.
- Max temperature: 70 C default.
- Min voltage: 10.5 V default.

## State Model
- boot: load persisted config, sanitize, and apply safe defaults.
- idle: output disabled, telemetry active.
- running: output enabled, ramp-limited control.
- fault_latched: output disabled, alarm active, manual recovery path.
- feed_mode: temporary reduced or paused output with timed return.

## Recovery Rules
- Critical faults require explicit acknowledgment and command re-enable.
- Comms timeout clears only after valid command and healthy sensors.
- Invalid config never applied; prior safe config remains active.
