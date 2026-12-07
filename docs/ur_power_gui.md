# UWA Robot Power

Open **UWA Robot Power** from the Linux application menu. Opening the app only
reads the four arms; it does not switch them on or off. This is the normal
operating interface, not a test panel. Closing its window leaves the persistent
ROS drivers running. Standby stops the robot program and drives; local driver
processes can remain available for the next Start + ROS.

| Button | What happens |
| --- | --- |
| **Standby** | Stops the configured `ros.urp` if active, then switches off power to the arm drives. The control boxes, Teach Pendants and Dashboard stay online. |
| **Start + ROS** | Uses the [existing UR bringup](ur_bringup.md): reuses or starts the local ROS drivers, enables the arms, releases the brakes and starts the configured `ros.urp`. |
| **Restart ROS driver…** | In the N100 **Robot power** tab, select one arm, then confirm the restart of its N100 ROS service. Completion requires a new service instance and fresh RTDE joint positions from that arm. |
| **Shut down all four controllers…** | In the **Robot power** tab, opens a confirmation with **Cancel** selected by default. **Shut down all four** calls the four UR ROS dashboard `shutdown` services to switch off the control boxes and Teach Pendants. |
| **Safety log** | Shows recorded minimal-protection events, carton workflow failures and review decisions from the past 24 hours. **Refresh log** reads the sources again. **Save logs** saves a fresh snapshot on ROSmini. |

Finish the experiment and put down any load that needs powered holding before
Standby or controller shutdown. Standby leaves a non-ROS program alone and
reports it. Keep the work area clear for Start. For controller shutdown the
app reports success, rejection, or missing confirmation separately for each
arm. **SHUTDOWN ACKNOWLEDGED** records the controller's reply. To use the
cell again, power on the controllers at the Teach Pendants, then use **Start + ROS**.

Before restarting a ROS driver, finish active motion (held loads may remain held
since a driver restart moves no arms). The restart uses `systemctl --user restart`
and temporarily interrupts control of the selected arm. If the arm still needs
its External Control program after the restart, use **Start + ROS** when ready.
If telemetry is slow to return after a restart, it reports without blocking the
restart.

Each arm is reported independently. **DRIVES OFF** requires Dashboard
confirmation of `POWER_OFF` and a stopped program; **ROS READY** requires
`RUNNING`, the configured program playing, and the matching ROS reverse
connection. A missing Remote Control selection or other problem is shown in that
arm's row. Read-only refreshes don't clear the last action result.

Reinstall for the current desktop user if the workspace moves:

```bash
python3 ~/UWA_ws/src/multi_arm_manipulation_UWA/scripts/install_ur_power_desktop.py
```

For agents: `scripts/ur_cell_power.py status` emits one JSON event per arm
and a final event. The explicit `standby` and `start` CLI modes act on
physical hardware, share the bringup lock, and return nonzero on an incomplete
action. They are never run by a read-only refresh or app startup.
The N100 backend's explicit `power.sh restart-driver --arm right_front`
uses the same bringup lock and restarts the existing service for the named arm.
It sends no Dashboard or motion commands.
`scripts/shutdown_ur_controllers.sh check` only discovers the four shutdown
services. The explicit `shutdown` mode uses the same bringup lock and runs
on the host with the driver nodes. On the N100, its two helper files live
in `src/multi_arm_manipulation_UWA/scripts/` inside the selected runtime.

## N100 driver host

The window runs on ROSmini in both modes. `scripts/ur_power_gui.py --n100`
uses the N100 Ethernet SSH profile to run the same Power backend and displays
**N100 driver host**. A lost SSH response reports the status as unknown until
it can be read again. Close the current application window before changing
hosts. See the [N100 setup and cutover](../../../setup/n100/ur-runtime/README.md)
for the hardware handoff and how to set the application menu to the N100.

## Investigating a stop

**Safety log** is available from either main tab. You can also right-click the
**UWA Robot Power** launcher and choose **Safety log** while another window
or review session is open. From a terminal on ROSmini the same independent
viewer opens with this command.

```bash
python3 ~/UWA_ws/src/multi_arm_manipulation_UWA/scripts/ur_power_gui.py --n100 --safety-log
```

The N100 report reads the minimal protection status, saved carton workflow and phase
reports, and the review database. The mock viewer reads its own review
database. Each source shows its coverage. Times are UTC. The report
distinguishes a block before a phase command, an abort after observed motion,
monitor observations and native stop requests. Repeated native requests are
grouped by arm, cause and time. An occurrence count describes recorded evidence.
Confirming physical motion requires a motion measurement.

**Save logs** writes the readable report, its structured events and the
current window's event log into a local archive under
`~/UWA_ws/setup/logs/uwa-control/exports/`. Its path is displayed and written
to `~/UWA_ws/setup/logs/uwa-control/latest-export.txt`. In the archive,
open `session/safety-report.txt` first. The JSON alongside it includes
sources, event times, available measurements and references. If the N100
is unreachable, the archive records the collection error and local session.
The independent viewer has its own local session. An already-running older
power window starts recording its GUI events the next time it is launched.
