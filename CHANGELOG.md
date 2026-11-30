# Changelog

## 1.0.0 (2026-11-30)

First release, extracted from the Titania robot (`wimblerobotics/titania` at `ec915ba`,
`titania_bringup/where_am_i.py`).

Changes from the Titania version:

- Package `wr_where_am_i`; depends on `wr_localization_watchdog` for `scan_map_fit`.
- The lidar mount comes from TF (`base_frame` → scan frame) instead of Titania's
  sensor configuration file, with `fallback_scan_*` parameters.
- Operator questions are published as JSON on `/where_am_i/question` (transient local),
  instead of a `titania_interfaces/Incident` for Telegram; `ask_operator` turns them off.
- Every topic, service and frame name is a parameter, as are the search and verdict
  constants (`rival_distance_m`, `agree_m`, `suspect_gain`, `candidate_step_m`,
  `robot_clearance_m`, `max_range_m`, `max_beams`).
- `rooms_file` is optional (no room names by default).
- Launch files (`where_am_i`, and `localization_recovery` with the watchdog), examples
  and documentation.
