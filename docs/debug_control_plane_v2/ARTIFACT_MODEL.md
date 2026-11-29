# Artifact model

Artifacts record type/path/session/time/source mode/frame/SHA256/producer/valid/issues/provenance. Missing or empty files are invalid. Content changes, cross-session associations and unproven imported files are detectable.

An external file is `external_unbound`, not silently relabelled as this session's output. Files that resolve outside the session directory, including symlink targets, are external. Geometry defaults to frame `UNKNOWN`. A declared map frame alone is insufficient: currently proof can refer to an actual `frame_id` or `header.frame_id` field in the file. The manager never performs TF transforms or guesses map==odom.

`validate_binding` checks session consistency, integrity, proven provenance and geometry frame consistency. `inspect_binding` additionally distinguishes export session from mapping acquisition session. Missing manifests are LEGACY_UNVERIFIED/WARN, proven different sessions are FAIL, and unknown acquisition lineage stays UNKNOWN. Same export directory is not proof of shared mapping origin.

48.3 now connects `map_saver_cli`, typed `SerializePoseGraph`, typed `localize_wheels`, topic observations and the existing demo executable. Outcomes distinguish `MAP_SAVED_ONLY`, `MAP_AND_POSEGRAPH_SAVED`, `WHEEL_STOPS_EXPORTED`, `DEMO_ARTIFACT_CREATED`, `EXPORT_FAILED`. Failed serialization preserves MAP_SAVED_ONLY as the partial result, not overall success. A demo exit without an observed envelope fails. The producer's wheel YAML is copied byte-for-byte only from the declared semantic output directory; it is not synthesized from PoseArray or assigned an invented frame. No observation/export claims navigation readiness. Live exporters are not exercised on this Windows machine.

Known differences: outputs live under the export session, structured service success/file presence is required, and an owned demo-only rectangle helper is cleaned instead of retained. Existing external helpers are never killed. Source YAML/frame and mapping acquisition ownership remain unproven unless explicit evidence is supplied.
