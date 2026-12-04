# KineChain 6DOF

An interactive spatial robotics workbench that runs entirely in the browser.
Denavit-Hartenberg forward kinematics, damped least squares inverse
kinematics, singularity analysis, quintic minimum-jerk trajectories and a
ROS URDF exporter, all computed locally by one zero-dependency engine with
no build step, no packages and no network requests.

**Live demo:** [https://aariv.xyz/kinechain-6dof/](https://aariv.xyz/kinechain-6dof/)

## The workbench

- Open on a working pose. Each robot starts on a bent shipped preset (Ready
  carry, UR5e reach or SCARA park) that is not singular. **Home (zero)**
  returns to the zero pose, which is singular on all three robots and reads
  critical on the risk monitor.
- Press **Run 30s Judge Demo** for a guided run through the same engine calls
  the controls use: the opening pose, the singular zero pose, an inverse
  kinematics solve, the pick-and-place path with its risk profile, a scrub
  along that path and the self-test battery. A live proof card reports what
  each step returned and closes with a pass or review verdict over six
  computed checks. Press the button again to skip the remaining pauses.
- Pick a robot arm: PUMA-560 and a UR5e-class arm (6 revolute joints each),
  or SCARA-4 (2 revolute, 1 prismatic, 1 revolute). Drive each joint slider
  or apply one of eight shipped pose presets.
- Two live projections redraw on every change: side view (X,Z) and top
  view (X,Y).
- Set a Cartesian target (position plus roll, pitch, yaw) and solve it with
  damped least squares IK, with optional sphere obstacles in the workspace.
- Plan a quintic pick-and-place trajectory and scrub it along its timeline,
  then download the model as URDF or the run as JSON and CSV.
- Queue up to twelve end-effector waypoints in the sequencer, each with an
  optional dwell hold, and play them through as a cubic spline, a
  trapezoidal velocity profile or a quintic path. Cubic motion runs are C2
  internally and stop at dwell boundaries; holds keep a constant joint pose
  with zero velocity, while acceleration can jump at cubic hold boundaries.
  The sequencer chains position IK solve to solve so the arm stays in one
  branch, and reports unconverged targets plus sampled trajectory joint-limit,
  floor-clearance and obstacle-contact warnings. Sampled trajectory validation
  is enabled by default; it is not continuous validation or a hardware-safety
  guarantee.
- Watch the live singularity risk monitor: Yoshikawa manipulability plus
  the sigma ratio fold into a four-band colour code on the stats, the
  reach envelope ring and the end marker in both views, a velocity
  ellipsoid at the tool point, and a risk heatmap strip under the
  trajectory scrubber.
- Export a portable bundle in one click: verified trajectory JSON with
  waypoint metadata and solve status, a CSV joint-angle table, a basic
  G-code toolpath and a custom XML joint-state snapshot whose joint names
  align with the URDF export, each with a SHA-256 checksum computed by a
  built-in pure JS implementation.
- Run the in-page self-test battery (FK/IK round trip, Jacobian finite
  difference parity below 1e-5, singular manipulability collapse, floor
  clearance, hash recovery and more) without a test runner.
- Bookmark the whole bench: robot, joint pose, waypoint list and
  interpolator mode serialise into the URL hash and restore on load.

## Architecture

`src/robotics.js` is the entire engine, a plain script that also loads
under Node via `require()`, so the test suite exercises the exact code the
page runs. Its modules cover:

- dense matrix math, symmetric eigendecomposition, SVD and matrix rank;
- quaternions, Euler angles and SE(3) rigid transforms;
- Denavit-Hartenberg forward kinematics and per-link frames;
- the geometric Jacobian, Yoshikawa manipulability and a singularity
  detector;
- damped least squares inverse kinematics with joint limits, multi-start
  solving and sphere-obstacle avoidance;
- quintic minimum-jerk trajectory planning, jerk cost and pick-and-place
  sequencing;
- clamped C2 cubic splines and trapezoidal velocity profiles for
  multi-waypoint joint paths;
- a Cartesian waypoint sequencer with IK chaining, dwell holds,
  floor-clearance and collision warnings;
- a singularity risk index, velocity ellipsoid computation and planar
  projection;
- deterministic exports: trajectory JSON/CSV, G-code, custom joint-state
  XML and SHA-256 checksums;
- URL hash state serialisation and the in-page self-test battery;
- sphere collision checking, link sampling and clearance profiles;
- URDF export with a built-in validator.

`app.js` is the browser shell: sliders, views, downloads, and an accessible
control surface. `index.html` and `style.css` ship the page as a static
site.

## Local development

Open `index.html` in any modern browser, or serve the folder over HTTP.

Run the test suite (Node 22+, no packages to install):

```sh
npm test
```

The suite has 389 tests. On December 4, 2026 all 389 passed with 0 failures on
Node v26.8.1, and GitHub Actions runs the same suite on every push. These are
Node tests; UI coverage uses DOM and Canvas doubles,
not a real browser. The suite covers transform
and quaternion identities, forward kinematics against hand-checked poses,
Jacobian analytical versus central finite-difference parity below 1e-5,
manipulability properties, singularity detection at elbow and wrist
alignments, IK convergence and joint limits, cubic spline and trapezoidal
boundary conditions, waypoint IK chaining, dwell holds, floor-clearance
and collision flags, deterministic export checksums, URL hash recovery,
URDF structural validation, malformed-input hardening, deterministic export
metadata, the opening pose of every robot, the preset control after the arm
leaves a preset, a bookmark keeping its pose in the address bar, and
page-level accessibility invariants.

The URDF exporter is validated for lightweight XML tag structure and DH-row
recovery inside this project. That is not independent ROS semantic
interoperability validation. The joint-state snapshot is custom XML with a
`<joint_state>` root, not a URDF `<robot>` document or a native ROS
JointState message.

## Optional real-browser smoke audit

`npm run audit` is separate real-browser evidence and is not part of
`npm test`. The app itself has zero runtime dependencies, but the audit
requires Playwright and a Chromium executable, intentionally not vendored in
this zero-dependency project. In a clean clone install them without changing
`package.json`:

```sh
npm install --no-save --no-audit --no-fund playwright@1.65.1
npx playwright install chromium-headless-shell
npm run audit
```

The audit first tries an installed Chrome channel and falls back to the
bundled Chromium headless shell. On Linux, Chromium also needs its system
shared libraries. With sudo, `npx playwright install-deps chromium` installs
them. On an unprivileged Ubuntu 24.04 Linux CI image,
the no-sudo bootstrap downloads `libnspr4`, `libnss3` and `libasound2t64`
with `apt-get download`, extracts them with `dpkg-deb` into a local root,
and prepends that root's `usr/lib/x86_64-linux-gnu` to `LD_LIBRARY_PATH`.

Submission copy for judges is in [DEVPOST_SUBMISSION.md](DEVPOST_SUBMISSION.md).

## License

MIT. See `LICENSE`.
