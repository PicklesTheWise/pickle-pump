# Wet vs Dry Baseline Table

Date: 2026-04-18
Method: CALIBRATE_BASELINE (10s warmup at 30%, then 10s averaging per duty step)

## Calibration Results

| Duty (%) | Wet RPM | Dry RPM | Dry/Wet Ratio |
|---:|---:|---:|---:|
| 30 | 522.2 | 540.8 | 1.036 |
| 40 | 809.0 | 807.9 | 0.999 |
| 50 | 1064.8 | 1069.7 | 1.005 |
| 60 | 1354.2 | 1355.8 | 1.001 |
| 70 | 1685.3 | 1687.8 | 1.001 |
| 80 | 2067.7 | 2080.4 | 1.006 |
| 90 | 2400.0 | 2528.8 | 1.054 |
| 100 | 2466.8 | 3044.3 | 1.234 |

## Notes

- Separation between wet and dry is strongest at high duty, especially 100%.
- 30-80% separation is small and may be less reliable for dry-run discrimination.
- Use this table as the current reference for threshold tuning and alarm logic.
