# Migration Plan

## Phase 0: Shadow Mode
- New controller publishes telemetry while legacy control remains primary.
- Compare key metrics: rpm stability, current, thermal behavior, alarms.

## Phase 1: Manual Control Cutover
- Disable cloud commands.
- Use local backend/UI for manual control sessions only.

## Phase 2: Scheduled Control Cutover
- Move schedules and automations to backend and HA entities.
- Observe alarm handling and recovery runbooks.

## Phase 3: Full Local Operation
- Remove legacy cloud dependency from control path.
- Keep rollback hardware/software path until soak criteria pass.

## Rollback Criteria
- Any unbounded fault loop.
- Unexplained thermal drift.
- Reconnect instability after broker or power events.
