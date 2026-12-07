# Rack underside block — real Gazebo physics test (tester2, 2026-12-07)

Headless `gz sim -s -r` (dartsim), world `sort_cell`, isolated partitions `tester2_rack_old` / `tester2_rack_new`,
no ROS, no GUI. Only amr1 (amr_lowdeck from the world SDF, single instance, moved with `/world/sort_cell/set_pose`),
driven by `/cmd_vel` Twist; truth from `/world/sort_cell/pose/info`. RTF ≈ 1.00 throughout.
Physics only — Nav2 keepout mask (`../rack_keepout_v0.*`) is NOT involved here.

Worlds: `worlds/old_head_sort_warehouse_racks.sdf` (git HEAD, no `c_underside_block`, md5 52c4da7f…),
`worlds/new_sort_warehouse_racks.sdf` (worktree, 3 × `c_underside_block` 0.70×4.00×0.10, md5 44de924e…).
AMR outer box incl. bumper ±0.20 × ±0.15 m, height ≤ 0.072 m; lowest rack beam z 0.10–0.20 → old world can drive under.

| test | start (x, y, yaw) | v, t | OLD end / front past rack edge | NEW contact → end / front past edge | NEW z max |
|---|---|---|---|---|---|
| left rack, between uprights, +y | (-4.45, 1.00, +π/2) | 0.15 m/s, 8 s | y 2.200 / **0.75 m inside** | y 1.450 @ t≈4.5 s → 1.450 / **0.000** | 3e-8 |
| center rack, front end, −x | (-0.80, 0.00, π) | 0.15, 8 s | x −2.008 / **0.73 m inside** | x −1.275 @ t≈4.2 s → −1.275 / **0.0001** | 3e-8 |
| right rack, back end, +x | (-6.15, −2.00, 0) | 0.15, 8 s | x −4.937 / **0.74 m inside** | x −5.675 @ t≈4.8 s → −5.675 / **0.000** | 3e-8 |
| aisle y 1.0 regression, −x | (-2.975, 1.00, π) | 0.20, 14.6 s (old 16 s) | x −6.229, free | x −5.963, free (reached ≤ −5.9) | 3e-8 |

Verdict: OLD = AMR drives under all 3 racks (bug reproduced). NEW = PASS — body stops exactly at the footprint edge
(front = rack edge 1.65 / −1.475 / −5.475), position plateaus (0 drift ≥3 s), no climb (z ≈ 0, yaw unchanged); aisle unobstructed.
Note: `plateau_last_1_5s_m` 0.054 for center is a sampling gap artefact (one 2.7 s CLI gap); trace shows −1.275 constant from t 4.18.
Evidence: `logs/old_head_left.json`, `logs/old_head_rest.json`, `logs/old_head_aisle.json`, `logs/new.json` (full traces),
`logs/server_*.log` (raw `.log` files are local only: repo `.gitignore` has `*.log`); harness `run_test.py`, `server.sh`.
