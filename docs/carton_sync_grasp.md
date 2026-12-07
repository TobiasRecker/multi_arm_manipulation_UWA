# Synchronize and grasp held carton

In **UWA Robot Power → Program library**, open **Synchronize and grasp held
carton**. **Plan and preview** plans from an archived **Supported carton
grasp** lift and opens the model replay. **Run mock** plans the same path
and starts isolated ROS 2 mock control. **Plan 100 mm preview** opens
the video variant directly at the moving stand-off. The replay uses
controller time. Select a stage or drag the timeline to inspect its
position and gripper state. **Grasp view** centers the model on the
left-rear contact site.

The two right arms retain their recorded object-to-tool transforms.
The carton turns about its X and Z axes with a 1 to 2 frequency ratio.
The left-rear Robotiq follows the free long wall at 30 mm stand-off,
then advances to 20, 10 and 0 mm along its rotating entry axis.
The jaws close across the wall while the right arms keep turning.
After one period with the closed third grasp, all three arms settle with
the carton upright. The fourth arm remains at its archived position.
For the video variant, the follower advances from 100 through 65 and
30 to 0 mm while the carton turns. The complete longer path has its
own offline qualification.

## Review the contact-free pilot

In the N100-enabled Library, choose **Pilot stand-off**. **100 mm** is the
initial pilot. **65 mm** and **30 mm** are the closer contact-free stages.
The corresponding **Prepare … pilot** action uses the latest
completed drawing or carton lift, just as **Turn and draw held carton**
does. It reads all four joint positions and plans one steady period at
the selected stand-off, with entry and an upright stop at the current Motion
Review speed.
Preparation can run with the confirmations unchecked. A saved compatible
presentation can seed the search. The complete path and current start are
checked again. If the carton is outside the follower's reach for the full
cycle, the plan can include a checked transfer by both right arms.

At **30 mm**, **Raise carton 40 mm for ±10° rotation** selects a vertical
lift from the measured upright start. Both right arms raise the carton
before Left rear approaches. The carton stays at the raised height for
the ±10° cycle and the final upright hold. **Prepare raised 30 mm pilot**
generates the checked preview. **Review raised 30 mm pilot** also rehearses
the path in Mock and submits it for approval. Each run plans the requested
lift from the current height.

**20 mm**, **10 mm**, and **Open grasp position (0 mm)** follow the carton
through the ±10° cycle at its current height. At 0 mm the two open fingers
straddle the rim. The gripper stays open through entry, rotation and the
final upright hold. The complete path and the geometry of the open gripper
are checked from the measured start for each distance.

**Full moving grasp (30 mm start)** uses the current carton height and the
±10° rotation. Left rear enters at 30 mm, then advances through 20 and 10 mm
to the grip while the carton is turning. The closing command leads the
middle of the steady rotation by the measured delay to the contact report.
The three arms move together for a full period with the grip closed before
settling upright. If Left rear still holds the carton, select **Open Left
rear at the start while all arms are stationary** and confirm the displayed
gripper state. The opening and the complete moving sequence appear in the
same Motion Review.

In **UWA Robot Power → Motion review → Task settings**, select
**Synchronize and grasp held carton** and apply its dedicated speed limit.
The synchronized Cartesian phases use 33⅓% for 0.10 rad/s per joint and 30 mm/s
Cartesian translation. At 50%, the corresponding limits are 0.15 rad/s
and 45 mm/s. For higher speed, the approach starts earlier in the turn
to leave time for the measured gripper response. The contact target stays
at mid-turn. The joint-controlled entry keeps its existing joint speed
limit. Each review uses the checked timings at the selected setting.

At **Open grasp position (0 mm)**, **Close Left rear during the return to
upright** selects the first moving-grasp trial. **Review first moving grasp**
shows one closing command and the complete return to upright. Both right
arms maintain their existing grips. The trial ends upright. The execution
report records the gripper result, when the first contact indication
arrived, and the carton angular speed estimated from both holders around
that indication.

The preparation saves the four-arm snapshot, the qualified model replay
and a current OAK4 photo. Before choosing **Review … pilot**, click
**Carton is still held** and confirm that both left grippers are empty and
**Left rear** is open. The review action generates a fresh path, rehearses
its exact Cartesian reference in Mock and submits the path and photograph
to **Motion Review**. At the default **Trust** setting, the operator approves
the frozen start, path and photograph there. The task has medium risk.
The preview includes the
checked ingress and all three rotation phases.

N100 runs the checked ingress on the normal pausable joint controllers.
For the pilot, only the two right holders receive goals during any carton
transfer. The measured left-rear pose stays fixed. During the subsequent
left-rear approach both carton holders remain stationary. The planner
checks the left forearm-to-flange distance through the actual interpolant
and considers alternative carton positions. The current planning proxy
uses a 135 mm minimum distance from the flange centre to the forearm
segment after the first real run stopped at a measured proxy of 125.4 mm.
The value is specific to this pilot and geometry model. PolyScope still
applies its independent native clamping check.
At the selected stand-off, all three participating arms switch at rest to the
pilot's Cartesian profile. The two holders share the timed reference.
Left rear follows the carton estimate from their measured poses. The
contact-free pilot uses zero force admittance and keeps all grippers in
their current positions. On completion, the carton is held upright and
the controller owners return to the normal joint controllers. A common
stop during Cartesian following ends that attempt. Resume leaves the
existing hold in place. A further motion needs a new reviewed start.

If the run stops while reading the snapshot, check **Safety log** for the
arms with missing RTDE data and **Robot power** for their controller and
External Control states. A running UR program and regular ROS joint state
messages alone do not confirm current native RTDE data. The offline
preview and mock actions use a recorded start and remain available.

After a ROS driver restart, RTDE may return while an already-playing
`ros.urp` still has no External Control connection. **Start + ROS** waits for
the connection when the program already reports `PLAYING`. With the grip
confirmed on site, stop and replay the affected `ros.urp` at its Teach
Pendant. If Robot Power still reports `ros_not_connected`, verify the
External Control host and that arm's script port against the cell inventory.
If an arm is `unreachable`, check its controller power and wired network
connection before retrying the four-arm snapshot.

In the pilot's three-controller Mock replay, the difference between
the two holder-based carton pose estimates and the left TCP tracking error
are reported against the earlier comparison targets. Exceeding those
targets produces an advisory for this contact-free task. The replay checks
recorded joints offline against the cell and the rigid carton geometry at
each holder-based pose and their mean. These samples cover the motion from
the selected stand-off through the upright stop. The nominal offline proof
also covers the preceding transfer and entry.
The projected TCP stand-off describes the position along the entry axis.
The geometry check covers the robot links and the carton separately.

The holder pose difference describes what the two tool poses imply when
each is combined with its fixed grip transform. The operator expects the
open carton to give under small relative errors. The Mock has no physical
load or deformation model. The nominal path still uses 0.1 mm and 1 mrad
to verify the numerical consistency of the planned rigid grip. A tracking
deviation that could affect contact, grasp or clearance in another task
needs an assessment for that task, with an operator question when the
consequence is unclear.

## Reproduce locally

```bash
cell=src/multi_arm_manipulation_UWA
source "$cell/scripts/env.bash"
export PYTHONPATH="$cell/uwa_cell_motion:$cell/uwa_cell_tasks:$PYTHONPATH"
python3 "$cell/tools/run_carton_sync_grasp.py" --mode demo \
  --output setup/tasks/carton-sync-example
```

Use a fresh output directory for each run. Choose `--mode video` for the
100 mm preview or `--mode mock` for the 30 mm controller experiment.
The `sync/` folder contains the qualification
report, the common joint trajectory, the bound mock reference, and the
self-contained preview. The mock mode also writes `mock-result.json`.

## What the evidence measures

- The offline proof checks entry, two periodic seams, timed approach,
  articulated closure, the full closed-grip period, and the final hold.
  The two periods have different left-gripper states. Each proof binds
  its model and saved inputs by digest. The 40 mm neighboring-arm limit
  applies to all neighboring pairs in the four-arm scene.
- In Mock, the right arms replay their saved joints. Left rear uses the
  existing MATCH integrated Cartesian admittance controller and a
  timestamped object estimate reconstructed from both right tool poses.
  The target combines object motion with axial approach velocity. The
  outer correction uses the plugin's equilibrium pose, leaving the
  force-driven TCP deviation effective. Mock force is injected through
  the simulated sensor state.
- The controller comparison introduces a 350 ms holder phase shift,
  with 60 ms sensor delay for the measured object reference. Both
  runs use the same nominal stand-off schedule. The comparison starts at
  the checked 30 mm stand-off and covers the moving sequence. The offline
  proof also covers the preceding entry from the archived lift.
- The carton and finger geometry support a modeled contact result. The
  Mock results measure tracking and controller response to synthetic
  force. Physical pad contact and load sharing require separate evidence.
  The contact-free pilot's stop behavior was checked with the installed
  protection binary and isolated N100 Mock controllers.
  [N100 operating behavior](minimal_hardware_protection.md#behaviour)

For another object, reuse the common object reference and the relative
tool target. Supply its frozen holder transforms, contact feature,
approach axis and travel, and qualify each change of contact state.
