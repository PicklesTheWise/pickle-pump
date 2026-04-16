# Backend

Local control/orchestration gateway for Pickle Pump.

## Responsibilities
- Validate incoming control commands against protocol limits.
- Publish controller commands to ReefNet WebSocket.
- Consume telemetry and alarm messages and expose curated APIs.
- Act as source of truth for local history and orchestration state.

## Run (dev)
1. Create venv and install requirements.
2. Run: uvicorn src.main:app --host 0.0.0.0 --port 8080 --reload

## Environment
- PICKLEPUMP_REEFNET_WS_URL: ReefNet WebSocket endpoint.
- PICKLEPUMP_REEFNET_CLIENT_ID: Client identifier advertised on connect.
- PICKLEPUMP_REEFNET_AUTH_TOKEN: Optional bearer token.
- PICKLEPUMP_REEFNET_CONNECT_TIMEOUT_S: WebSocket connect timeout in seconds.
- PICKLEPUMP_REEFNET_PING_INTERVAL_S: WebSocket ping interval in seconds.
- PICKLEPUMP_REEFNET_PING_TIMEOUT_S: Ping response timeout in seconds.
- PICKLEPUMP_REEFNET_RECV_TIMEOUT_S: Max idle receive duration before reconnect.
- PICKLEPUMP_REEFNET_RECONNECT_BASE_DELAY_S: Initial reconnect delay in seconds.
- PICKLEPUMP_REEFNET_RECONNECT_MAX_DELAY_S: Maximum reconnect delay in seconds.

## API Endpoints
- GET /health
- GET /telemetry/latest
- GET /alarms/latest
- POST /command
