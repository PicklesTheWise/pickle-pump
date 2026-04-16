# Frontend

Local UI for live control and telemetry visualization.

## Scope
- Command controls: speed setpoint, feed mode, on/off, ramp presets.
- Live status: RPM, current, voltage, temperature, fault state.
- Alarm panel: active alarms, acknowledgment status, recovery hints.
- History charts: setpoint vs measured values over time.

## Suggested Stack
- Vite + React + TypeScript
- Charting with uPlot or ECharts
- WebSocket or poll API from backend
