# On-demand module evidence

Run `module FILE --module NAME` with a point or range window (maximum span 60 seconds). Use `--max-samples` to adjust the displayed head and tail, or narrow the window to bracket a transition. Inspect topic coverage, per-topic decode failures, omitted samples and event counts before concluding absence. Compare `header_stamp_ns` for aligned inputs and outputs and `log_time_ns` for recorder ordering.

| Module | Evidence to compare |
|---|---|
| `localization` | NDT score and publishing status, EKF update counters and covariance, GNSS, kinematic pose. An uncertainty estimate does not measure true position error. |
| `perception` | BEV raw and validated detections, then tracking. BEV messages have no tracked UUID. Match detections by time, frame, geometry and class. `has_twist=false` means the detection velocity is unavailable. |
| `prediction` | Same UUID and sample stamp across tracked and predicted objects. Compare initial twist, path endpoints, time step and confidence. |
| `planning` | Scenario, candidate paths, final trajectory, zero-speed points, validator and lane-area diagnostics. Verify any stop reason in logs or debug output. |
| `control` | Trajectory follower vs final gated commands, control mode, motion feedback, filtered AEB/FCW, obstacle debug, RSS and MRM. |
| `hardware` | Steering, drive and brake commands vs feedback, communication bits, observed counter changes and longest observed message interval. Confirm expected cadence before diagnosing a stalled counter. |
| `system` | Diagnostics, node logs, mode, engage, emergency and MRM state. A first observed active state is an initial condition. |

`--object-uuid` accepts a full UUID for tracking and prediction. Raw BEV rows stay unfiltered. Compare coverage against the data collected in the requested window and use `follow_up_evidence` to identify the configuration, version, or debug evidence needed to explain internal behavior offline.

## Pix control mode

Use `pix_control_mode` from `incident`, `module --module control` or `module --module system`. Read `/vehicle/status/control_mode` and `/control/current_gate_mode` using the recorded schema. Chassis and gate both `AUTO` (including chassis `AUTONOMOUS`) indicate autonomous driving. Chassis `MANUAL` with gate `AUTO` means the driver has switched to manual after starting autonomous driving. Both `MANUAL` indicate manual driving. Preserve a schema's `EXTERNAL` value as a distinct gate state. Mode pairing uses a 250 ms maximum recording skew. For `at_timestamp`, each sample also needs to be at or within 250 ms before the requested instant. Date transitions from earlier and later observations. Check engage, operation mode, control-enabled changes and takeover logs when investigating the handover itself.

## Pix map rules

Apply these rules to the user's selected Pix map. Verify the deployed map version and coordinate alignment before comparing geometry with the recording. See the [local vector map procedure](../../../../README.md#本地矢量地图).

- `high_priority` marks the lane Pix intends the planner to select. Compare the marked lane with the active route when recorded, the behavior `path_with_lane_id`, and the final trajectory in the same planning cycle. If selection differs, check candidate availability and the planner's recorded selection or rejection reason. Use recorded lane IDs and the local overlay to corroborate the comparison.
- `two_wheeler_parking_area` (also parsed from `two-wheeler-praking-area`) is intended to suppress predicted motion for a stationary two-wheeler inside the area and prevent an unnecessary stop. Verify that the target is inside the area in the aligned map frame and appears stationary across camera frames. Match tracking input and prediction output by UUID and sample time with `module --module prediction --object-uuid`. Compare tracked velocity, prediction initial velocity and predicted path motion to establish where the motion first appeared. Correlate the same target with a recorded planning stop reason or effective AEB request before attributing the braking to it.

## Repeated trajectory and AEB geometry

- Run `trajectory-staleness FILE ...` to identify identical final trajectory messages across relevant bags. Read the first and last `log_time`, header stamp, per-file counts and maximum gap. Compare validator state and whether the upstream trajectory header is still advancing to assess a possible fallback.
- Run `aeb-scene FILE` with the incident time to read AEB paths, swept outlines, collision point, obstacle hulls and recorded speed fields. `--object-uuid` overlays a selected prediction box in `base_link` when timestamp and frame checks allow. Use the reported timestamp offsets and compare the box with the recorded collision geometry to assess the association. The UUID is selected by the caller.
- Use `--plot` when the session can read PNG. Inspect and clean up the temporary image using `--hold` or `camera-cleanup LEASE_ID`. Use JSON geometry when media is unavailable.

## Field checks

- For AEB/FCW, prefer `*_req_filter` in the recorded `AebInfoShadow` topic. A raw request of `1` with filtered request `0` is `REQUEST_FILTERED`. Check the legacy `/pix_robobus/av_aeb_ctrl` when applicable. Compare timestamps for the effective request, actuator feedback and actual vehicle response. An AEB obstacle record can omit distance or speed when no target is available.
- Pix chassis steering angle uses degrees. `autoware_control_msgs/Control` uses `lateral.steering_tire_angle` in radians and `longitudinal.velocity`, `acceleration` and `jerk`. Check command and feedback units before comparing.
- Scenario is `current_scenario`. A planning-validator `is_valid_*=false` identifies a validation anomaly. Confirm its timing, published trajectory and downstream consumption before attributing a fallback or stop. Candidate paths and actual final trajectory are distinct interfaces.
