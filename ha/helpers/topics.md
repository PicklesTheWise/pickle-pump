# Integration Notes

Home Assistant control is out of scope for this project and handled by the main PickleReef controller.

This project focuses on ReefNet WebSocket integration:
- ws://<reefnet-host>/ws/reefnet: bidirectional command, telemetry, and alarm envelopes.
- Message contract versioning remains defined in contracts/jsonschema.
