# CLAUDE.md

## What this is

Example code for Koyama, Marinho and Harada, "Vitreoretinal Surgical Robotic System with Autonomous
Orbital Manipulation using Vector-Field Inequalities", ICRA 2023 (doi 10.1109/ICRA48891.2023.10160795,
arXiv 2302.05567). Two instruments held by two KUKA LBR4+ arms enter an "eye" (a sphere of radius
0.25 m in this example) through moving RCM points. Orbital manipulation is enforced with vector-field
inequalities (VFIs) on the squared distance between the two RCMs, D_OM, solved as a QP
(dqrobotics + quadprog) every 4 ms. Published on PyPI as `marinholab-papers-icra2023-orbitalmanipulation`.

## Layout

- `src/marinholab/papers/icra2023/orbital_manipulation/`
  - `_orbital_manipulation.py`: the paper's equations: `get_tip_rcm_distance` (Eq. 11),
    `get_tip_rcm_distance_jacobian` (Eqs. 16-18), `get_t_om` (Eq. 10), `get_J_t_om` (Eq. 19),
    `get_J_om` (Eq. 20, without its factor 2), `get_D_om` (Eq. 8).
  - `_lbr4_kinematics.py`: LBR4+ DH model (port of the archived `LBR4pVrepRobot`), joint I/O via
    `DQ_CoppeliaSimInterfaceZMQ`.
  - `_main.py`: `main()` = the example controller (console script
    `marinholab_papers_icra2023_orbitalmanipulation`); infinite loop, CTRL+C to stop. Tip tracking
    to the `xd1`/`xd2` dummies + VFIs: D_OM in [0.025, 0.030], tips at most 0.245 m from the eye centre.
  - `_robot_manager.py`: plain data holder.
- `orbital_manipulation_403_rev3.ttt`: CoppeliaSim scene (binary, compressed; needs CoppeliaSim to read).
- `get_info_from_coppeliasim.py`: dumps scene poses to text files (needs a running CoppeliaSim).
- `docs/`: sphinx + autodoc2 website.

## Build / run (upstream)

`pip install marinholab-papers-icra2023-orbitalmanipulation` (or `pip install .`), plus
`dqrobotics-interface-coppeliasim-zmq` (imported by `_main.py`, not declared in `pyproject.toml`;
needs the system `libzmq.so.5`). Open the scene in CoppeliaSim, then run the console script and drag
`xd1`/`xd2`.

## Docker (replication)

- `Dockerfile` (root): `python:3.12-slim-bookworm`, pinned numpy 2.2.6, scipy 1.15.3, quadprog 0.1.13,
  dqrobotics 25.4.0a24, dqrobotics-interface-coppeliasim-zmq 25.4.0a19, apt `libzmq5`; installs this
  repo with `pip install .`; runs as user `demo`.
- `docker/demo/run_demo.py` (default CMD, about 3 s on CPU):
  - Part A: geometry (`t_OM` on the sphere and on the shaft line) and Jacobians vs central finite
    differences.
  - Part B: upstream `_main.main()` unmodified against `docker/demo/offline_sim.py` (a stand-in for
    `DQ_CoppeliaSimInterfaceZMQ`, scripted `xd1`/`xd2` motion, stops after `DEMO_STEPS` by raising
    KeyboardInterrupt). Informational.
  - Part C: same, with exact Jacobians patched in through `unittest.mock`.
  - Prints `[demo] RESULT: PASS|FAIL`. Parts A and C gate the result.
- Build and run:
  `docker build -t osrr/mmmarinho__icra2023_orbitalmanipulation:demo . && docker run --rm osrr/mmmarinho__icra2023_orbitalmanipulation:demo`
- `DEMO_OUTPUT_DIR` sets where the trajectories (`.npz`) are written. By default they go to a temp dir.

## Known issues found during replication

- `_main.py` calls `line_jacobian(Jt, x, k_)` with the translation Jacobian. `DQ_Kinematics.line_jacobian`
  expects the pose Jacobian, so the resulting J_l is wrong (FD relative error about 1.9).
- `get_tip_rcm_distance_jacobian` implements Eq. (17) as `J_h1 = 2 J_h2 - 2 t^T J_t`. The exact derivative
  of sqrt(<t,l>^2 - ||t||^2 + r^2) is `(<t,l> J_h2 - t^T J_t) / sqrt(.)`, so J_d has an FD relative error
  of about 2.
- With these Jacobians, the upstream loop lets D_OM leave the [0.025, 0.030] band and the tips leave
  the eye. With exact Jacobians, both VFIs hold to 1e-5.
- `_main.py` uses `td = p_xd + t_eye` while the tips are expressed in the eye frame. These agree only
  when the eye is at the world origin. The offline stand-in places the dummies to compensate.
- The `H` matrix of the QP is `Jc.T @ Jc + 0.01 + np.eye(14)`, which adds 0.01 to every entry
  (probably meant `0.01 * np.eye`). Harmless here.
- `pyproject.toml` declares `readme = "README.md"`, but the repo ships `README.rst`.
