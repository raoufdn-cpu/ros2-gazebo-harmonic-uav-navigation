# Simulation route planning revision — 2026-09-27

User report: measured yaw 380.36 degrees, measured map coverage 59.44%, range about
4.5 m, stationary BLOCKED. Root code issue: both scan completion and every proposed
corridor required all angular bins to be known. Even missing bins behind the vehicle
vetoed a forward route. The report does not identify why observations were missing:
pose/range cadence, tilt filtering and timing mismatches can all contribute.

## Changed behavior

The default explicit simulation_relaxed_planner profile finishes the initial scan
at one measured, unwrapped positive turn. Coverage remains raw measured coverage,
not synthetically increased. A periodic +/-45 degree sweep ends after measured
right, left and center endpoints. Each new scan has a new stationary anchor.

The planner validates the selected route's forward fan. An unknown bin can use the
minimum free extent of its two measured, fresh neighbours only if their total
angular separation is at most max_scan_gap_deg (default 8). No sector-edge or
large-gap extrapolation. This assumption can miss objects between rays; it is not
an occupancy proof and is intentionally specific to simulation experimentation.
Missing bins elsewhere are not a veto. Candidate points remain within the measured
forward sector for partial scans. Observed obstacles around the vehicle are also
checked for distance to the swept path, so known side returns are not discarded.

The endpoint reserve uses sensor offset plus nominal stop distance, not a second
full-speed braking reserve beyond a segment that ends at zero speed. Segment
length searches downward from 3 m when there is insufficient space for that length.
The unchanged live front guard uses measured closing speed, reaction and braking
acceleration. Default nominal stop distance is now 1 m; with 0.5 m/s the braking
trigger is about 1.41 m. This is a model, not a physical guarantee.

Known hit points in the last scan trigger braking when the moving vehicle comes
within 1 m of a point ahead or at the side. A subsequent plan can move away from
an already-close point rather than getting permanently trapped there. These points
are not live omnidirectional sensing; they age out and are cleared at the next
scan. No claim is made about unseen/rear/vertical/moving obstacles.

If the partial fan cannot produce a progressing route, perform a full scan.
If even the full scan cannot produce a measured route, BLOCKED remains valid.
Missing/stale telemetry, live range loss, excessive tilt/speed, external mode
changes, and large position jumps still stop the mission. No raw RC/attitude
control was added; commands remain ROS ENU velocity and absolute yaw via MAVROS.

## Preserved user changes and adapter limits

Gazebo single NaN edge rays are skipped and other rays reduced by minimum.
TooClose becomes Hit at configured range_min; isolated invalid samples retain the
last valid reading subject to the range timeout. Receipt-mode pose pairing remains
an arrival-time approximation, not synchronized capture-time registration.
The simulation profile is rejected with hardware input_type=range. Real hardware
also requires disabling Gazebo +infinity-as-clear and validating TF-Luna's quality
flags/checksum in its driver. The geometry model is not an optical TF-Luna model.

## Status and ownership fixes

Before accepted START the report displays requested coordinates with pending START,
not distance to the default zero vector. Once latched, goal reports the distance
to the actual world goal. Accepted scan count, rejected tilt/drift counts, last
range status and range age explain collection problems without waiting for a block.
On shutdown before accepted START the node does not send altitude commands for an
uninitialized goal. Finished-state hold is gated by fresh telemetry, a latched goal,
armed state and GUIDED mode. User's existing terminal altitude-hold behavior is
preserved; there is no automatic landing/disarm.

## Verification

ROS-independent core tested with strict GCC flags and ASAN/UBSAN. Regression cases
include 107/180 measured bins, a 4 m range with a shorter valid forward segment,
large-gap rejection, expired-map rejection, known side obstacle guard, 4 Hz pose
and lidar throughout complete missions, and the prior obstacle/dropout/heading
cases. A simulated first-order plant does not establish FCU stability or collision
clearance in Gazebo. Full ROS build and simulator execution require the user machine.
