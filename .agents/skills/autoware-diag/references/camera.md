# Camera evidence

See [camera commands and cache behavior](../../../../README.md#相机视频与缓存) for setup and CLI options. Select a recorded camera such as `front_3mm`, `front_left`, or `rear_right` using `--camera`.

Choose the evidence path using the media readers available in the current session. The CLI commands only extract media.

1. For a requested video review, use `camera-clip` (at most 15 seconds) when a reader can deliver video content to the model. If video input is unavailable or reading the MP4 fails, close or clean up that export and continue with the same camera and time range in step 2.
2. When the session can read images, use `camera-frames` (three samples by default, up to 12). Inspect the JPEGs with an available image reader such as `view_image`. Use the actual frame timestamps to order observations. For a physical-scene check, start here when still frames suffice.
3. When neither video nor images can be read, skip further media exports and use `incident` or `module` for the same time range. This also applies when camera dependencies or decodable frames are unavailable. Report that the physical scene could not be verified from camera evidence and cite the MCAP topics supporting the remaining observations.

Use `--hold` when the caller keeps stdin open. Read the JSON and inspect the returned paths, then close stdin or acknowledge on stdin. For independent CLI calls, run `camera-cleanup LEASE_ID` immediately after reading, even if the consumer fails. When a report needs visible evidence, create a small local attachment from the selected inspected frame(s) or plot before releasing the lease. Link the delivered attachment and retain its source metadata. Release intermediate frames and clips after reading. Avoid external upload without user authorization.

Cite the camera topic, source MCAP, frame stamp and log time. These times can differ materially. Check decode errors and actual returned frame coverage. Qualify observations if view, lighting or occlusion prevents confirming physical behavior.

## BEV review

Use `bev-review FILE --timestamp-iso USER_TIME --object-uuid UUID` for a suspected detection class or static/moving error. Omit the UUID if it is unknown. When the session can read images, add `--camera-frames` and choose a recorded view that covers the target. See the README for command options and cleanup. Read frames before deleting the media lease. Keep the JSON report if image extraction is unavailable. Use `camera-clip` for a continuous visual review when supported.

1. Use actual frame timestamps to compare the camera and the labeled BEV top view. Check the camera angle, occlusion and time skew. Use fixed scene references across frames or clips to assess physical motion while accounting for ego motion.
2. Compare the classes and `motion_flags` from raw BEV through validated detections, tracking and prediction. A missing flag is unavailable. A track can report `is_stationary=false` with `vx=0`. BEV candidates for a UUID are based on time and geometry. Verify identity with position, shape and movement across frames.
3. Compare static avoidance, obstacle cruise, stop and slow-down topics. Distinguish virtual-wall adds, delete updates and empty messages. Check marker text and publishing branch, including the planning validator. Use final trajectory speeds to verify the output and planning factors or target-specific debug to establish which object and condition selected a branch. A candidate path records a candidate. A generic debug array is evidence to interpret using the deployed definition. Report the specific evidence gap when the same target cannot be linked across perception and planning.

For a point-cloud comparison, establish time, frame and transform, then check fixed landmarks and coverage. `point_cloud_interfaces/CompressedPointCloud2` requires its message-specific decoder to recover XYZ. State whether the recording contains the raw sensor flow, a fused output or only derived markers before attributing spatial error.
