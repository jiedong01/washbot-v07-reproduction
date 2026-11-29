# VehicleSidePolicy

Parameters live in `washbot_mode48_interfaces/config/vehicle_side_policy.json`.
The interface build generates the C++ constants; Python loads the same JSON.
The default and legacy entrances share these distance defaults. Legacy execution
remains available; the new PRE_CORNER BT applies to the default Nav2 profile.

Target 0.200 m, allowed band [0.150, 0.250] m. Two distinct observations beyond
0.145/0.255 trigger distance correction; the allowed band clears adjustment.
Normal Adjust retains its triangle and 0.035 m maximum lateral mini-step.
Feasibility reserves ceil(abs(d-target)/max_step)*adjust_forward plus 0.050 m
settle margin and 0.025 m uncertainty. The endpoint's projection along the
surface tangent supplies available length. Equality is insufficient.

Fresh transport/synchronization and hard safety take priority over every intent.
A confirmed safe, parallel corner outranks adjustment. A credible close raw-beam
endpoint candidate may suppress Adjust, but only the existing confirmed EDGE
can produce a CornerSnapshot. A candidate alone never authorizes a corner.

PRE_CORNER stops and physically settles, then uses the existing primitives.
Within corner-safe lateral limits it only aligns heading or advances at most
0.020 m to obtain the original EDGE confirmation. Outside them, it uses the
existing triangle angle and caps longitudinal travel to available length minus
both margins. It remeasures before the next plan. No safe correction, more than
eight bounded iterations, or five seconds without usable heading/geometry gives
an explicit recovery reason. It never drives on a remembered heading.

While Adjust executes, the same intent policy re-evaluates new edge evidence.
An infeasible or confirmed corner causes ZERO, cancel once, matching terminal,
physical settle, fresh geometry, then a new PRE_CORNER action. Data pauses retain
the original latest-state queues, receipt/stamp generation checks and replan.

The user authorized extending the radius upper limit to 0.4015 m. Both initial
path generation and paused-corner revalidation call one shared radius predicate.
The lower limit remains 0.2915 m. Actual radius still comes from the immutable
endpoint's normal projection at the current pose, not a fixed target radius.

Configured collision model: production costmaps use a 0.20 m circular body plus
0.01 m padding. For a convex 90-degree vehicle corner the nominal swept-body
clearance is R-0.21: 0.0915 through 0.1915 m over the new normal band. Existing
0.025 m path sampling's chord error stays below 0.0003 m. The offline sweep tests
verify this model; they do not certify unknown protrusions or other obstacles.
Nav2's live footprint collision checking, SafetyGate and hardware safety remain
unchanged. No DWB, progress, freshness or synchronization threshold is relaxed.
