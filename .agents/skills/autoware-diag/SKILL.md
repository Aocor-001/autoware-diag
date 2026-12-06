---
name: autoware-diag
description: "Diagnose local Autoware or Pix Robobus MCAP recordings from symptoms or incident times. Trace module interfaces, AEB/MRM, traffic lights, sensor timing, and camera/BEV evidence. Excludes unrelated audio, software troubleshooting, and source-code-only questions."
---

# Autoware MCAP Diagnostics

Use the repository CLI to locate the earliest observed abnormal interface, cross-check nearby signals and compare the physical scene with the system output.

## Resolve the recording and time

- Use the supplied MCAP path or search `$HOME/.pix-mcap-cache/pix-failcase-data/<vehicle>/<date>/Mcap/` within the requested vehicle and date. Match the bag name or identifier, reuse known paths, and keep the search within that scope. Report the actual absolute path of each analyzed bag.
- A rough safety-driver description is enough to start once the recording or candidate scope is known. For several candidate bags and a known time, check their Summary with `inspect`. A missing Summary leaves coverage unknown. Ask for a narrower identifier or time if the available evidence cannot identify the bag or distinguish candidate events.
- Preserve a supplied time or range. Confirm the timezone if it is ambiguous and affects the match. Query on `log_time` with `--timestamp-iso TIME --window-seconds N` (N seconds on each side), or `--start-iso START --end-iso END`. Check the returned window and available coverage. Use focused windows, keeping the `incident` half-window within 30 seconds by default.

## Run the local CLI

From the loaded `SKILL.md`, go up four levels to the repository root. Confirm `scripts/autoware_diag.py` exists. Prefer the repository's `.venv/bin/python`, falling back to `python3` when it is absent. Use the CLI with the resolved path. Consult the [README](../../../README.md) for setup, time-window limits and examples, or use `<command> --help` for the exact interface.

```bash
"$REPO/.venv/bin/python" "$REPO/scripts/autoware_diag.py" incident "$BAG" \
  --timestamp-iso "$INCIDENT_TIME" --window-seconds 2
```

Pick the smallest query that distinguishes a candidate. Reuse existing evidence from the current task. Large bags can make full scans slow. Check the returned error before deciding whether a different query is appropriate.

| Input or symptom | First query and next check |
|---|---|
| Bag only | `triage` for topic coverage, logs, diagnostic status and AEB/MRM; select the next query from the result. |
| Known time or range | `incident` for a general event. Use `module --module NAME` or a relevant specialized query for a named fault. |
| Abrupt braking, AEB, MRM, unexpected takeover | Use `aeb` or `mrm` to locate the event if time is unknown. For a known window, compare filtered requests, Pix chassis/gate mode, final control and brake feedback. Add `aeb-scene` and camera evidence when investigating the obstacle. See [modules](references/modules.md). |
| Pose jump, control mismatch, communication or system fault | Use `module` for the corresponding interface, then compare the upstream input and downstream response. Whole-bag commands include `localization`, `chassis`, `planning-control`, `diagnostics` and `rosout`. See [modules](references/modules.md). |
| Wrong class, static/moving state or obstacle response | `bev-review` for BEV, tracking, prediction, planner evidence and optional camera frames. See [camera and BEV](references/camera.md#bev-review). |
| Green but stationary, red-light stop or signal mismatch | `traffic-light-review` for a known window or `traffic-light` to find candidate transitions. Verify the same signal group, planner action and mode. See [traffic lights](references/traffic-lights.md). |
| Latency, gaps or perception flicker | `sensor-timing` for source and recorder timestamps, camera decode coverage and object presence. See [sensor timing](references/sensor-timing.md). |
| Repeated final trajectory across split files | `trajectory-staleness` combines that trajectory topic only. Verify coverage at file boundaries before claiming continuity. See [modules](references/modules.md#repeated-trajectory-and-aeb-geometry). |
| Real motion, lane position, passing direction or obstacle appearance | Pick the camera views that cover the event. Read `camera-frames`, or `camera-clip` when continuous footage and video input are available. Follow [camera evidence](references/camera.md) for fallback and cleanup. |
| Lane change, return path or suspected missing lane coverage | Start with `module --module planning` for candidates, behavior path, final trajectory and validator. Cross-check localization, control and camera evidence as needed. If the user selects a map, add `map-review` and verify the deployed map version and coordinates before confirming alignment. |
| Unknown message definition or topic presence | `topics`, `schema`, `custom-messages`, or `inspect` for Summary-only metadata. |

## Keep private maps local

Use recorded evidence by default. A missing, unreadable or unaligned map limits conclusions about map coverage and lane boundaries. Continue the diagnosis from the MCAP, including recorded map markers when relevant and available. Load a map only when requested and use the selected file under `map/`. See the [local vector map procedure](../../../README.md#本地矢量地图). Keep map content, private filenames, coordinates and map-derived images out of model inputs, chat, uploads, shared artifacts and Git. For lane preference or braking around stationary two-wheelers, follow the [Pix map rules](references/modules.md#pix-map-rules). Use local `map-review` summaries in the report and leave optional overlays exclusively inside `map/.autoware-diag/` for the user to inspect locally. Use synthetic maps in tests.

## Evaluate the evidence

- Check `scope`, `ros2_decoding`, topic and window counts, tool filters, `decode_failures`, omitted samples and output truncation before interpreting a missing result. A command failure describes the query or setup. Missing coverage and decode failures leave the underlying event unresolved.
- State the applicable result precisely. Use **未录制／话题无消息** when inventory or counts establish it, **本窗口内未观察到** for an empty window, **内容无法解码** for unavailable payloads, or **结果有过滤／截断** for incomplete output. Reserve **在已查范围内未检测到** for adequate coverage, decoding and detection conditions.
- Build the timeline using `log_time`. Pair messages using a recorded ID, matching message stamp or verified spatial association. Keep time skew and coordinate frames visible. Check upstream, downstream and independent observations before attributing a cause. Use pre-window errors only when their state is observably continuous into the incident. Treat a window's first active sample as the initial observed state and use a transition to date onset.
- Link the command, source bag, topic and actual timestamp to each material finding. Account for source clock, transport and recording delay when interpreting order. If a link in the chain is missing, specify the evidence that would distinguish the candidate explanations.

## Report format

Lead with one sentence stating the event, earliest observed abnormal interface and any uncertainty that changes the conclusion. Put serious safety events first. Honor a one-sentence request. In a full report, follow with:

1. **现场图证**　Attach relevant inspected camera frames or plots when available. For direction and motion, choose a short timed sequence from useful views. Pair it with AEB geometry, labeled BEV or traffic-light overlays where relevant. For planning or timing issues, plot the available path, wall, speed or time intervals if the CLI data supports it. Caption each figure with the source bag, topics, actual times, pairing skew when material, and frame or units. Preserve camera collection and recording stamps. Label derived plots and candidate overlays. State unverified physical facts if images cannot be used. Keep the media as compact as the evidence allows and release intermediates using the [camera procedure](references/camera.md).
2. **信号时间线**　Give the absolute bag path and actual analysis range with timezone. For each signal supporting a key finding, report the exact ROS topic, full schema field path (including nested fields), and the raw recorded value or before → after values at the relevant `log_time`. Include the recovery transition when observed and keep decoded labels alongside raw values. For a combined finding such as brake and steer communication loss, list each signal separately. If the CLI only shows a summary or an alias, check the recorded schema and decode a focused window to recover the full field name and values. State any evidence still unavailable. Include call parameters and the basis for cross-topic pairing. Include coverage or decoding limits that affect the result.
3. **归因与复测**　Separate direct observations, supported candidates and unresolved links. For competing candidates, compare supporting evidence, observed counter-evidence and missing signals. Name the next discriminating capture or replay, its time window, operating conditions and observable pass result. Use requirements, configured limits or a validated baseline for numeric pass thresholds.

Respond in Chinese when the user writes Chinese. Keep literal topic, field and command names intact.
