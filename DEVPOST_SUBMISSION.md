# KineChain 6DOF

A spatial robotics workbench that runs entirely in the browser. It computes
forward and inverse kinematics, scores how close a pose is to a singularity,
and maps that risk along a planned path, all with one zero-dependency engine
and no network request.

**Live demo** <https://aariv.xyz/kinechain-6dof/>

## Inspiration

At a singularity a robot arm cannot move its tool in some directions, however
fast its joints spin. Close to one, a small Cartesian move demands very large
joint rates, and a controller that does not see it coming will either stall or
slam into a joint limit. We wanted that risk to be visible in the time it takes
to open a link: one page, with nothing to install and no account, that shows
the risk of the pose the arm is in now and of every point along a path it is
asked to follow.

## What it does

- Three robot arms with joint limits: PUMA-560, a UR5e-class arm (six revolute
  joints each) and SCARA-4 (two revolute, one prismatic, one revolute).
- Each robot opens on a bent preset pose that is not singular. On the PUMA-560
  the status line then reads "Pose is regular" and the singularity risk reads
  "watch 0.53". **Home (zero)** returns to the zero pose, which is singular on
  all three robots.
- Drive each joint with a slider, or choose one of eight shipped pose presets.
- Two live projections, side (X,Z) and top (X,Y), redraw on every change.
- Solve a Cartesian target (position plus roll, pitch and yaw) with damped
  least squares inverse kinematics, with optional sphere obstacles in the
  workspace.
- Plan a quintic pick-and-place path and scrub along it, or queue up to twelve
  end-effector waypoints and play them through a cubic spline, a trapezoidal
  velocity profile or a quintic path.
- A singularity risk monitor. Yoshikawa manipulability and the ratio of
  smallest to largest singular value fold into a four-band score (safe, watch,
  warning, critical). The band colours the status card, the risk meter, the
  reach ring and end marker in both views, and the risk strip under the
  trajectory scrubber, so risk reads as a timeline along the whole path.
- A geometric Jacobian table (6 rows by n joints) for the current pose.
- Local exports: URDF, run JSON, trajectory CSV, a waypoint bundle, and a
  G-code toolpath, each with a SHA-256 checksum from a built-in implementation.
- An in-page self-test battery of ten checks, and bookmarks that keep robot,
  joint pose, waypoints and interpolator in the URL.
- The page states the problem it solves in one paragraph at the top of the
  workbench, beside a **Run 30s Judge Demo** button. One press moves the arm
  from its opening pose to the singular zero pose, solves a Cartesian target
  with inverse kinematics, plans the pick-and-place path and scrubs along it,
  then runs the self-test battery. A live proof card reports what the engine
  returned at each step and closes with a pass or review verdict over six
  computed checks.

Everything is computed in the page. A Content Security Policy forbids network
connections, and the page loads no remote resource.

## How we built it

`src/robotics.js` is the whole engine, a plain script that also loads under
Node, so the test suite runs the exact code the page runs. It covers dense
matrix math with eigendecomposition, SVD and rank, quaternions and SE(3)
transforms, Denavit-Hartenberg forward kinematics, the geometric Jacobian,
Yoshikawa manipulability and a singularity detector, damped least squares
inverse kinematics with joint limits, multi-start solving and sphere-obstacle
avoidance, quintic minimum-jerk trajectories, clamped cubic splines and
trapezoidal profiles, the Cartesian waypoint sequencer, the singularity risk
index, the velocity ellipsoid, deterministic exports, URL hash state and the
in-page self-test battery.

`app.js` is the browser shell that wires the engine to sliders, canvases,
downloads and an accessible control surface. `index.html` and `style.css` ship
it as a static page. There is no build step and no package to install.

## Challenges

- **The first picture was the wrong one.** The zero pose is singular on every
  shipped robot (a wrist singularity on the two six-joint arms, the arm
  stretched to its workspace boundary on the SCARA), so the page used to open
  on a straight arm and a red critical bar.
  Each robot now opens on a bent preset, **Home (zero)** still shows the
  singular case on purpose, and a test fails if any robot's opening pose
  becomes singular.
- **A bookmark did not survive its own reload.** Loading a bookmarked URL
  restored the pose but left the address bar holding the default state, so a
  second reload or a copied link lost the bookmark. The page now writes the
  restored state back to the address bar.
- **A control could name a pose the arm had left.** After a preset was applied,
  pressing Home or moving a slider left the preset menu naming the old pose.
  The menu now follows the arm and switches to Custom.
- **Saying exactly what is validated.** The URDF export is checked for XML
  structure and for recovering its Denavit-Hartenberg rows. That is a
  structural check, not a test of interoperability with ROS. Trajectory checks
  sample the path at intervals, which is not continuous validation. The page
  and the README say both things in those words.
- **Inverse kinematics near a singularity.** Damped least squares trades
  accuracy for stability, so the solver reports its residual and iteration
  count on the status line instead of only returning a joint vector. A pose
  the solver cannot reach is reported as a stall with the position and
  rotation error.

## Accomplishments

- 389 Node tests pass with 0 failures. They include forward kinematics against
  hand-checked poses and agreement between the analytic Jacobian and a central
  finite difference below 1e-5.
- The in-page battery passes 10 of 10 checks in the browser, among them the
  SHA-256 published "abc" test vector, an IK round trip on a forward-kinematics
  target, and a quintic trajectory that lands on its waypoints.
- Every robot opens on a pose that is not singular, and the singular zero pose
  remains one click away for comparison.
- Zero dependencies, zero network requests and zero page errors in headless
  Chrome at 1440x900, 1366x768 and 390x844, with no horizontal overflow.
- On a 390 by 844 phone screen the side view of the bent arm sits entirely
  inside the first screen.

## What we learned

- A default is a statement. Opening on the zero pose told every visitor that
  the tool was about a straight arm at critical risk.
- A feature is not finished until it survives a reload. The bookmark bug only
  showed when the restored page was reloaded or its link copied.
- The honest limit belongs next to the feature. Naming what a check does not
  cover is what lets the rest of the numbers be trusted.

## What's next

- A drag-to-rotate 3D view of the arm beside the two planar projections.
- An external anchor: check forward kinematics against a published
  Denavit-Hartenberg table and load the exported URDF with an independent
  parser in continuous integration.
- Gallery screenshots and a captioned demo video.

## Verification

Reproduced on December 4, 2026 on Node v26.8.1 and in headless Chrome.

| Check | Result | How |
| --- | --- | --- |
| Node test suite | 389 pass, 0 fail | `npm test` |
| Repository smoke audit in a real browser | 26 of 26 pass | `npm run audit` (needs Playwright, see the README) |
| In-page self-tests | 10 of 10 pass | **Run self-tests** in the workbench |
| Opening pose, PUMA-560 | Ready carry, risk watch 0.53, not singular | Load the page |
| Opening pose, UR5e | UR5e reach, risk watch 0.39, not singular | Robot menu |
| Opening pose, SCARA-4 | SCARA park, risk watch 0.49, not singular | Robot menu |
| Zero pose, PUMA-560 | Risk critical 1.00, wrist singularity | **Home (zero)** |
| Default pick-and-place plan | 3 segments, 6.60 s | **Plan quintic** |
| Target moved 5 cm from the current pose | IK converged in 4 iterations, residual 0.000000 | **Target = current**, change x, **Solve IK** |
| Page errors, external requests, horizontal overflow | 0, 0 and 0 px at 1440x900, 1366x768 and 390x844 | Headless Chrome |

The Node suite uses DOM and Canvas doubles for the page, not a real browser.
The smoke audit is the repository's own Playwright script. The remaining
browser rows were measured with a dependency-free script that records page
errors, network requests and element positions.

## Limits we state up front

- The arm is drawn as two planar projections. There is no 3D view.
- The URDF export is validated for XML structure and for recovering its
  Denavit-Hartenberg rows inside this project. That is not independent ROS
  semantic interoperability validation.
- Sampled trajectory validation checks the path at intervals. It is not
  continuous validation or a hardware-safety guarantee.
- The joint-state snapshot is custom XML with a `joint_state` root, not a URDF
  `robot` document or a native ROS JointState message.
- No physical robot was driven. Nothing here is validated against hardware.

## Judge demo

The guided route takes about half a minute.

1. **0 to 6 seconds:** Open <https://aariv.xyz/kinechain-6dof/>. Read the
   problem statement at the top of the workbench, then press
   **Run 30s Judge Demo** once.
2. **6 to 20 seconds:** The arm returns to its opening pose, straightens to the
   zero pose, moves to a solved Cartesian target, then follows the planned
   pick-and-place path while the status line reads the risk at each point. The
   live proof card fills in as each step completes. Press the button again to
   skip the remaining pauses.
3. **20 to 30 seconds:** Read the proof card. It gives the opening pose's
   manipulability and risk band, the zero pose's singularity, the inverse
   kinematics iteration count and residual, the planned segments and duration,
   where risk peaks along the path and how many samples read critical, and the
   self-test count, all computed during that run.

The same steps by hand:

1. The page opens with the arm already bent in the side and top views, the
   status line reads "Pose is regular", and the risk meter is in the watch
   band.
2. Press **Home (zero)**. The arm straightens, the Singularity card reads
   "wrist", and the risk meter turns critical at 1.00.
3. Choose **UR5e** and then **SCARA-4** in the Robot menu. Each opens on its
   own bent pose with the status line "Pose is regular".
4. Press **Plan quintic**, then drag **Trajectory time**. The status line reads
   "Planned 3 segments, 6.60 s total." The arm follows the path as you drag,
   and the strip under the scrubber is coloured by risk along the whole path.
5. Change **x (m)** under Cartesian target by a few hundredths, then press
   **Solve IK**. The arm moves to the new target and the status line reports
   the iterations and the residual.
6. Press **Run self-tests**. The panel reports "Self tests on PUMA-560: 10/10
   passed" with one line per check.
7. Press **Download .urdf** to take the robot model away, or copy the address
   bar to share the exact pose, waypoints and interpolator.

## Links

- Live demo, <https://aariv.xyz/kinechain-6dof/>.
- Source and test suite, see the `README.md` in this repository.
- License, MIT, see `LICENSE`.
- Security policy, see `SECURITY.md`.
