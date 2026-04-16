# Electrical And Mechanical Envelope Checklist

Board-specific baseline: see `docs/architecture/mks-esp32-foc-mega-schematic-notes.md`.

## Electrical
- Confirm max pump power and startup inrush budget.
- Size fuse and trace current capacity above worst-case continuous load.
- Add reverse polarity protection and verify voltage drop impact.
- Verify isolated or properly partitioned logic and motor power domains.
- Validate brownout threshold and restart behavior under sag.

## Thermal
- Validate thermal path from MOSFETs and shunt to enclosure.
- Confirm airflow or heatsink assumptions for ambient worst case.

## Environmental
- Corrosion resistance for saltwater environment.
- Connector sealing and strain relief in wet or humid installs.

## Controls
- Verify emergency safe-state path independent of cloud/network state.
- Validate watchdog reset path under blocked loop and comms hangs.
