# Crowd movement and autonomous spatial exploration (2D and 3D)

Two commands bring a vision-driven crowd model to the pure-Rust engine.
Agents are **continuous-space pedestrians**: each has a position and heading,
walks one step per timestep, looks at its local isovist (32 compass bins) and
decides where to walk from what it sees. They are released at gates, explore
the space, avoid each other and leave visit counts, individual trails and a
coverage curve. This replaces the earlier visibility-graph walk (no hopping
between graph nodes).

| Command | Walkable space | Output |
| --- | --- | --- |
| `dmx agent2d <plan.dxf> --seeds 'x,y;…'` | 2D plan: the `PointMap` grid cells of the largest connected blank region; walls are the DXF blocker lines | cells CSV (`Id,x,y,Visits,FirstVisitStep[,VisibleNodes]`), optional trails CSV and summary JSON |
| `dmx agent3d <mesh.obj> --points views.csv --seeds 'x,y,z;…'` | 3D mesh: eye-level viewpoints of the CSV form the walkable cells, grouped into storeys by their z; shoppers stay on their storey and see through the 3D mesh | cells CSV (`Id,floor,x,y,z,Visits,FirstVisitStep`), optional trails CSV and summary JSON |

## 1. Model

Every agent combines three ingredients; each can be switched off by an option.

### 1.1 Visual decision rules (`--rule`)

A look computes the visible depth in 32 compass bins (11.25° each):

* **2D** – distance to the first blocker line along each ray, capped at
  `--view-max` (`PointMap::ray_distance`, blocker-grid voxel walk).
* **3D** – the full-sphere isovist volume per compass sector: at each
  sector's centre azimuth the rays sweep the whole vertical circle in
  horizon-densified elevation layers (`theta = sign(v)·(π/2)·v²`, exact
  solid-angle weights over each layer) against the mesh BVH
  (`Mesh3d::raycast`), capped at `--view-max`. The sector depth is the
  equivalent radius of the visible volume inside that sector,
  `r = (mean d³)^(1/3)` – the radius of the sphere holding the same visible
  volume. `--view-rays N` (default 384) sets the ray budget: `N / 32`
  elevation layers per azimuth sector (clamped to 2–64). Because it reads
  volumes rather than the longest sightline, a higher ceiling or an open
  atrium adds visible volume and raises the sector depth even when the
  horizontal view is unchanged.

The bins in the field of view `--fov DEG` around the current heading are
eligible (bin centres within ±FOV/2; the first look after release is a full
360° look). The chosen rule is:

| `--rule` | What it does | Source |
| --- | --- | --- |
| `los` (default) | Choose a direction bin with probability ∝ visible depth, then take a heading uniformly inside that bin. Prefers open, long views. | depthmapX line-of-sight length look (`onLoSLook`) |
| `standard` | Choose a target point uniformly over the visible set of the FOV (bin probability ∝ depth², radius ∝ depth·√u), walk towards it. | depthmapX standard look (`onStandardLook`) |
| `occ` | Each bin whose ray hits an obstacle within `--view-max` gives one occlusion target just in front of the wall; choose one with probability ∝ its distance. Walk towards it. | depthmapX occlusion looks (per-bin far distance) |
| `occ-memory` | Like `occ` but uniform per bin and with a per-agent target memory: occlusion targets chosen at the previous look are skipped while fresh edges exist. Memory is cleared when the target is reached. Agents keep seeking new visual edges. | depthmapX per-bin occlusion memory (`bin-memory`) |

After the first look, a look is repeated with probability `1/--look-interval`
per step, when a target-based rule reaches its target (within
`max(0.5·step, 0.15 m)`), and after a blocked step. If no occluding edge lies
inside the view, `occ` / `occ-memory` fall back to the line-of-sight choice; if
the whole view is blocked the heading is turned randomly inside the FOV.

### 1.2 Exploration memory (`--explore-weight`, `--explore-horizon`, `--explore-memory`)

Visitation memory records which walkable cells have already been entered; a
cell is either visited or not (frontier style). `--explore-memory` chooses the
memory that defines "unvisited":

* `shared` (default) – one crowd-wide visitation count per cell;
* `individual` – every agent remembers the cells it has entered itself;
* `both` – the average of the shared and the individual unseen indicator.

At every look, each eligible bin is probed at 4 points of its ray up to
`min(depth, --explore-horizon)`; the mean of the unvisited indicator over the
probed cells is the bin's novelty `nov[b] ∈ [0,1]`. All rule weights are
multiplied by

```
1 + explore_weight · nov[b]
```

so directions into unexplored space win over heavily visited ones. With
`--explore-weight 0` the walk is driven by the visual rule alone. Coverage is
the fraction of cells with at least one visit; the first visit timestep is
recorded per cell.

### 1.3 Crowd avoidance (`--avoid-radius`, `--avoid-weight`)

With avoidance enabled (both positive; default radius 1.6 m, weight 1.0), each
timestep every agent sums a horizontal repulsion from neighbours on the same
storey within `avoid_radius`:

```
rep = Σ (1 − d/r) · (pos_i − pos_j) / d      (d < r)
steer = heading(direction) + avoid_weight · min(‖rep‖, 1.5) · rep / ‖rep‖
```

Coordinates that coincide get a deterministic index-based push. In addition a
candidate step is rejected when its end point comes closer than
`0.3 · avoid_radius` (minimum separation) to any other agent's current
position; the agent then tries the next turn direction. Agents update their
live position in the step hash immediately, so the minimum separation holds
for the final positions too. Setting `--avoid-radius 0` or `--avoid-weight 0`
turns the crowd interaction off.

### 1.4 Movement, walls and voids

* One step moves `--step` metres (default: cell spacing; at most 1.5 × spacing)
  along the current heading. For target rules the heading aims at the target
  each step.
* The desired direction is tried first; when blocked, the heading is turned in
  45° steps (+45, −45, +90, −90, +135, −135, 180) until a free leg is found.
  If every direction fails the agent waits one step (a look is forced next).
* A step is accepted only when
  1. the overshot leg `pos → next + dir·margin` (`margin = max(0.05·spacing, 0.02 m)`)
     crosses no wall (`PointMap::visible` in 2D; `Mesh3d::occluded` in 3D), so
     endpoints cannot slip past a wall by rounding tolerance;
  2. the arrival point is within reach of the current cell or a walk-neighbour
     (`≤ 1.6 × spacing`; the attributed cell is the nearest of them);
  3. in 3D the downward ray under the point hits the storey floor at the same
     eye-to-floor distance as the storey's cells — at the end point, the
     overshot point and along the interior (25 %, 50 %, 75 %) — which keeps
     agents off atrium voids and rejects chords that clip a void;
  4. with avoidance on, the arrival point respects the minimum separation.
* No distance metric other than the geometry is used: 2D wall collision uses
  the exact blocker lines; 3D walls, shop/escalator prisms and floor slabs are
  triangles.

### 1.5 Gates and storey portals

* **Gates** (`--gates`): a gate is a line segment `x1,y1,x2,y2` (2D) or
  `x1,y1,x2,y2,floor` (3D, 1-based storey). Every accepted walking leg on that
  storey that properly crosses the segment (endpoints touching the gate do not
  count) increments the gate's crossing count; portal jumps do not cross
  gates. Counts are reported in the summary JSON (`gates[].crossings`) and on
  the progress line.
* **Storey portals** (`--portals`, `agent3d` only): a bidirectional link
  `x,y,radius,from_floor,to_floor[,x2,y2]` (1-based storeys) standing for a
  stair, escalator or lift. `(x, y)` is the landing on `from_floor` and the
  optional `(x2, y2)` is the landing on `to_floor`; stair mouths often sit at
  different plan positions on the two storeys, so the two landings are
  independent (`x2 = x, y2 = y`, or simply omitted, for a vertically aligned
  link). When an agent's accepted step lands within `radius` horizontally of
  the landing on its storey and its portal cooldown is zero, it is moved to
  the nearest walkable cell of the other storey (at that storey's eye level)
  at the other landing — for an aligned link, directly above the step — and
  its target is reset, a fresh look is forced on the next step, and it gets a
  4-step cooldown so it does not bounce straight back. Transfers are counted
  per portal (`portal_transfers`, summary `portals[].transfers`). Portal
  coordinates are supplied by the user; they are not extracted automatically
  from the mesh.

### 1.6 Releases, lifetime, randomness

* Each timestep a Poisson(`--release-rate`) number of agents is released at a
  uniformly chosen seed (jittered within `--seed-radius` when the jitter point
  stays walkable).
* An agent lives `--lifetime` timesteps (`0` = until the simulation ends).
* A seed is snapped to the nearest walkable cell: same-storey cells
  (`|z_seed − z_cell| ≤ 0.9 m`) within `--snap` horizontally first, otherwise
  the nearest cell in 3D within `--snap`. Defaults: 3 × spacing (2D),
  `max(5 m, 2 × spacing)` (3D).
* All randomness comes from splitmix64 seeded by `--seed`; identical input and
  options reproduce every number and trail byte for byte.

## 2. Commands and options

```
dmx agent2d <plan.dxf> --seeds 'x,y;x,y;…' [options]
dmx agent3d <mesh.obj> --points views.csv --seeds 'x,y,z;x,y,z;…' [options]
```

| Option | Default | Meaning |
| --- | --- | --- |
| `--seeds LIST` | required | release gates: `x,y` (2D) or eye-level `x,y,z` (3D), `;`-separated |
| `--timesteps N` | 600 | system timesteps |
| `--release-rate R` | 1.0 | mean agents released per timestep (Poisson) |
| `--lifetime N` | 0 | agent lifetime in timesteps (0 = whole run) |
| `--step M` | spacing | step length (m), at most 1.5 × spacing |
| `--rule MODE` | `los` | visual rule: `los`, `standard`, `occ`, `occ-memory` |
| `--fov DEG` | 160 | full field of view for turn decisions (degrees); the first look is 360° |
| `--look-interval K` | 10 | mean steps between turn decisions |
| `--view-max M` | 60 | sight distance cap for look decisions (m) |
| `--view-rays N` | 384 | `agent3d` omnidirectional isovist rays per look: 32 azimuth sectors × `N/32` elevation layers (2–64 layers; 2D uses one horizontal ray per sector) |
| `--explore-weight W` | 1.0 | exploration-memory novelty weight (0 = off) |
| `--explore-horizon M` | 10 | look-ahead distance probed for novelty (m) |
| `--explore-memory M` | `shared` | visitation memory for novelty: `shared`, `individual` or `both` |
| `--gates LIST` | none | gate segments whose crossings are counted: `x1,y1,x2,y2` (2D) or `x1,y1,x2,y2,floor` (3D, 1-based storey), `;`-separated |
| `--portals LIST` | none | `agent3d` storey links `x,y,radius,from_floor,to_floor[,x2,y2]` (1-based storeys, bidirectional; `x2,y2` = landing on the `to` storey when the two landings differ), `;`-separated |
| `--avoid-radius M` | 1.6 | crowd avoidance radius (m; 0 = off) |
| `--avoid-weight W` | 1.0 | crowd avoidance steering strength (0 = off) |
| `--seed-radius M` | 0.25 | release jitter radius around a seed (m) |
| `--snap M` | see §1.6 | largest snap distance from a seed to a cell |
| `--seed N` | 42 | integer PRNG seed |
| `--trails FILE` | none | write the trails of all released agents: `Agent,Step,x,y` (2D) / `Agent,Step,x,y,z` (3D) |
| `--summary FILE` | none | write the JSON summary (options, counts, coverage curve) |
| `--visible-degree` | off | `agent2d` only: also build the 2D visibility graph and add `VisibleNodes` (visible degree) to the cells CSV |
| `--grid SIZE` | extent / 100 | `agent2d` grid spacing (m, ≥ 0.1 m; same convention as `dmx vga`) |
| `--points FILE` | required | `agent3d` eye-level viewpoints CSV (`x,y,z` metres, same file as `dmx vga3d`) |

`-o FILE` / `--output FILE` writes the per-cell CSV; `-q/--quiet` suppresses
the progress lines.

## 3. Output

### 3.1 Cells CSV (`-o`)

* `agent2d`: `Id,x,y,Visits,FirstVisitStep[,VisibleNodes]`
* `agent3d`: `Id,floor,x,y,z,Visits,FirstVisitStep`

`Visits` counts entries into the cell (the release cell counts as an entry;
moving inside the same cell does not add another visit); `FirstVisitStep` is
`-1` when the cell was never visited; `floor` is the 1-based storey index
ordered by eye-level z; `VisibleNodes` (with `--visible-degree`) is the 2D
visibility degree of the cell (the same quantity as `dmx vga`'s per-point
visible count, computed from the visibility graph built on the filled grid
points).

### 3.2 Trails CSV (`--trails`)

One row per recorded position: `Agent,Step,x,y[,z]`. Each agent has a row at
its release and one after every accepted step (blocked/waiting steps add no
row).

### 3.3 Summary JSON (`--summary`)

`command, rule, timesteps, release_rate, lifetime, step_len, grid_spacing,
fov_deg, look_interval, view_max, view_rays (3D), explore_weight,
explore_memory, explore_horizon, avoid_radius, avoid_weight, seed_radius,
seed, floors (3D), cells, released, active_end, moves, visits_total,
cells_visited, coverage, coverage_curve`, plus `gates` (`gate, x1, y1, x2, y2, floor, crossings`) when
gates are given and `portals` (`portal, x, y, x2, y2, radius, from_floor,
to_floor, transfers`) when portals are given; `x2`/`y2` equal `x`/`y` for an
aligned link. `coverage_curve` has `timesteps + 1` entries
(index 0 = before the first step); its last entry equals `coverage`.

## 4. Validation on the Xidan Joy City pilot

Three-storey pilot model `out/xidan_joycity_3storey.obj` (1,518 triangles) with
the `--points` file `out/xidan_joycity_vga3d_points_2m.csv` (3,708 viewpoints,
1,236 per storey at z = 1.6 / 6.6 / 11.6 m) and the F1 drawing
`out/xidan_joycity_F1.dxf` (1 m grid, 5,175 cells). Common options: 600
timesteps, release rate 1.0, lifetime 400, `--rule los --fov 160
--look-interval 10 --explore-weight 1 --explore-horizon 10 --avoid-radius 1.6
--avoid-weight 1 --seed 42`, `--explore-memory shared`.

* **2D gates** on the central corridor at x = 40 and x = 85 (y = 50–70):
  crossings 242 and 279.
* **3D gates** on storey F1 (floor 2) at the same positions: crossings 127 and
  164.
* **3D storey portals**: ten bidirectional escalator links (five escalator
  locations × B1↔F1 and F1↔F2, radius 1.8 m, aligned landings) at (16,66),
  (84,38), (54,24), (96,58) and (78,10); 463 transfers in total (per portal
  B1↔F1/F1↔F2: 39/29, 85/6, 58/3, 63/37, 126/17).

| Run | Space | Released / active at end | Moves | Visits | Coverage | Runtime |
| --- | --- | --- | --- | --- | --- | --- |
| `agent2d` | F1 1 m grid, 5,175 cells; 6 release gates, 2 counting gates | 601 / 395 | 165,266 | 154,493 | 5,175 / 5,175 (100 %) | 0.8 s (incl. `--visible-degree`) |
| `agent3d` | 3 storeys, 3,708 cells; 6 release gates (2 per storey), 2 gates on F1, 10 portals; omnidirectional isovist (`--view-rays 384`) | 579 / 387 | 154,109 | 141,491 | 3,699 / 3,708 (99.8 %) | 6.6 s |

Coverage curve (fraction of cells visited):

| Timestep | 50 | 100 | 200 | 300 | 600 |
| --- | --- | --- | --- | --- | --- |
| 2D | 0.174 | 0.529 | 0.911 | 0.990 | 1.000 |
| 3D | 0.198 | 0.520 | 0.859 | 0.970 | 0.998 |

* Visits distribution: 2D median 27, mean 29.9, p95 54.3, max 205 (most visited
  cells (57, 95) = 205, (48, 95) = 138, (105, 90) = 137); 3D median 35, mean
  38.2, p95 85, max 187 (most visited (56, 94, B1) = 187, (56, 4, F1) = 173,
  (36, 10, F1) = 169); per-storey visits B1 48,260 / F1 51,458 / F2 41,773; the
  nine never-visited F2 cells are the four F2 portal centres ((78,10), (54,24),
  (84,38), (96,58) on z = 11.6, where agents hand over to the other storey
  before stepping onto those cells) and five neighbouring F2 cells around the
  escalator blocks ((56,22), (48,24), (50,24), (62,24), (84,36)).
* Because exploration memory spreads the crowd over all cells, accumulated
  visits are nearly unrelated to static centrality: Spearman(Visits, 2D
  visible degree) = 0.089, Spearman(Visits, 2D Integration [HH]) = −0.143;
  3D Visits vs 3D Connectivity = 0.134, vs 3D Isovist volume = 0.103, vs 3D
  Integration [HH] = −0.029, vs Visible_Floor_Count = −0.036. Static 2D visible
  degree itself still correlates 0.966 with the 3D Isovist volume (see
  `README.md` of the pilot).
* Geometry checks on all recorded trails (Shapely against the model geometry):
  2D 165,867 positions and 165,266 legs with 0 positions/legs inside shop or
  escalator blocks, max leg 1.001 m; 3D 154,688 positions and 153,646 walking
  legs plus 463 portal jumps (each exactly one storey: Δz = 5 m), 0 positions
  inside blocks or voids, 0 legs crossing walls, and three legs grazing the
  atrium edge by at most 0.004 m (mesh/polygon boundary rounding), max walking
  leg 2.001 m.
* Ablations (same seed): in 2D without exploration memory (`--explore-weight
  0`) the final coverage is 5,174 / 5,175 (99.98 %) and slightly slower early
  (t=100: 51.3 % vs 52.9 %; t=200: 90.4 % vs 91.1 %). With `--explore-memory
  individual` / `both` the 2D crowd again covers 5,175 / 5,175 (t=200: 92.0 %
  / 92.1 %). In 3D with portals, memory on/off both reach ~100 % (3,699 vs
  3,704 of 3,708; the two runs also release different Poisson counts, 579 vs
  564, so the curve difference, t=200: 85.9 % vs 89.3 %, is within run-to-run
  noise). Without crowd
  avoidance (`--avoid-radius 0`) coverage again saturates (5,174 / 5,175 in 2D,
  3D ~100 %), with a slightly faster spread at t=200 in 2D (93.0 % vs 91.1 %)
  because agents do not queue. With the original `occ-memory` rule instead of
  `los` the 2D crowd covers 95.3 % (4,934 / 5,175) after 600 steps, with a
  slower start (27.3 % at t=100).
* Reproduce:

```bash
DMX=depthmapX-rs/target/release/dmx
cd xidan_joycity
$DMX agent2d out/xidan_joycity_F1.dxf --grid 1 \
    --seeds "2,50;112,50;57,3;57,95;20,90;105,90" \
    --timesteps 600 --release-rate 1.0 --lifetime 400 --rule los --fov 160 \
    --look-interval 10 --explore-weight 1 --explore-horizon 10 \
    --avoid-radius 1.6 --avoid-weight 1 --seed 42 --visible-degree \
    --gates "40,50,40,70;85,50,85,70" \
    --trails out/xidan_joycity_F1_agent2d_paths.csv \
    --summary out/xidan_joycity_F1_agent2d_summary.json \
    -o out/xidan_joycity_F1_agent2d_visits.csv
$DMX agent3d out/xidan_joycity_3storey.obj --points out/xidan_joycity_vga3d_points_2m.csv \
    --seeds "2,50,1.6;57,95,1.6;57,3,6.6;112,50,6.6;20,90,11.6;105,90,11.6" \
    --timesteps 600 --release-rate 1.0 --lifetime 400 --rule los --fov 160 \
    --look-interval 10 --explore-weight 1 --explore-horizon 10 \
    --avoid-radius 1.6 --avoid-weight 1 --seed 42 --view-rays 384 \
    --gates "40,50,40,70,2;85,50,85,70,2" \
    --portals "16,66,1.8,1,2;16,66,1.8,2,3;84,38,1.8,1,2;84,38,1.8,2,3;54,24,1.8,1,2;54,24,1.8,2,3;96,58,1.8,1,2;96,58,1.8,2,3;78,10,1.8,1,2;78,10,1.8,2,3" \
    --trails out/xidan_joycity_agent3d_paths_2m.csv \
    --summary out/xidan_joycity_agent3d_summary_2m.json \
    -o out/xidan_joycity_agent3d_visits_2m.csv
python3 work/analyze_agent.py        # out/agent_simulation_summary.json
python3 work/make_agent_previews.py  # crowd preview figures
python3 work/validate_agent_trails.py  # trail geometry check + validation JSON
```

## 5. Tests

`cargo test --workspace` runs 117 tests: 67 in `dmx-core` (the crowd engine
below in `crates/dmx-core/src/analysis/agent.rs`), 33 in `dmx-gui`, 5 in
`dmx-cli` and 12 in `dmx-io` (`cargo test --workspace` passes with no
warnings). The `dmx-gui` tests cover the GUI panels and state without a
window: `crowd_run_adds_visits_layer_trails_and_plays_back`,
`crowd_respects_obstacles_on_other_visible_drawing_layers`,
`vga_uses_walls_of_every_visible_drawing_layer`,
`mesh_scene_loads_and_runs_3d_crowd_with_a_portal`,
`clicking_places_doors_and_vertical_transports`,
`gui_3d_crowd_scales_millimetre_drawings_and_parses_split_portals`,
`one_storey_scene_rejects_transport_placement`,
`storey_pairs_cycle_short_connections_first`,
`playback_position_is_interpolated_between_steps`; the `dmx-cli` tests cover
`parse_portal_list` (aligned 5-field and split-landing 7-field entries, every
malformed form), `parse_gate_list` (2D / 3D storeys), an end-to-end `agent3d`
run with a split-landing portal that checks the visits CSV, the trails
(agents first appear on the upper storey within the portal radius of the
upper landing) and the summary (`x2`/`y2`, `view_rays`, gates, transfers), and
rejection of `--view-rays` below 32 and of portals using a missing storey.

Engine tests in `dmx-core`:

* `deterministic_for_same_seed` – identical visits, trails and totals for the
  same seed; coverage curve length and consistency;
* `agents_walk_and_stay_inside_walls` – every trail position stays inside the
  test room, moves > 0, visited cells ≥ 20;
* `two_released_agents_keep_the_minimum_separation` – two agents released
  together end at least `0.3 · avoid_radius` apart;
* `crowd_avoidance_steers_away_from_an_occupied_step` – a step onto an occupied
  spot is turned to a free direction;
* `exploration_memory_increases_coverage` – novelty memory covers at least as
  many cells as the memoryless walk on an L-shaped room;
* `occ_memory_rule_runs_and_finds_edges` – all four visual rules move agents
  and stay inside walls, the occlusion-memory rule explores ≥ 15 cells;
* `wall_blocks_the_leg` – 2D leg/ray tests against a partition wall;
* `mesh_space_ray_depth_and_walk_adjacency` – 3D room mesh: cell spacing,
  8-neighbour adjacency, horizontal ray depth, full-sphere isovist volume per
  sector (the 32 sector spheres tile the 240 m³ room and the corner sector is
  deeper than the near-wall sector), wall-blocked leg, simulation on a storey
  plane, two-storey clustering and seed snapping;
* `isovist_sector_depth_is_volume_driven` – raising the ceiling from 3 to 6 m
  raises the sector radius by about 2^(1/3) while the horizontal sightline is
  unchanged; in a 20 × 6 × 3 room the long-axis sector is more than twice the
  side-wall sector; a small ray budget still returns finite positive depths;
* `exploration_memory_scopes_all_run` – `shared`, `individual` and `both`
  memory scopes all move agents, visit ≥ 20 cells, and give different walks;
* `gate_crossings_match_the_recorded_trails` – the gate count equals the number
  of trail legs crossing the gate segment; gates on another storey never count;
* `storey_portal_moves_agents_between_floors` – an aligned portal in a
  two-storey room transfers agents to the upper storey, agents end on its
  eye-level plane, and without portals nobody changes storey;
* `portal_landings_can_differ_between_storeys` – a portal whose upper landing
  (8, 6) differs from its lower landing (2, 2): every first appearance on the
  upper storey is within the portal radius of the upper landing, not above the
  lower one;
* `legacy_free_helpers` – angle wrapping helpers.
* `pointmap::tests::ray_distance_stops_at_the_first_blocker` – ray distance
  against cube walls and an interior partition, plus the `max_dist` cap.

## 6. Limits

* Exploration memory is a binary visited/unvisited frontier: `shared`
  (crowd-wide), `individual` (per agent) or `both`; there is no decayed or
  weighted episodic map. The novelty signal saturates once every cell has been
  visited, after which the visual rule alone drives the walk.
* 3D storey changes only happen through explicit `--portals` (stairs,
  escalators, lifts) supplied as coordinates, each with its own landing on
  both storeys (`x2,y2`); the engine does not extract escalator portals from
  the mesh, and a transfer is instantaneous (no travel time) with a 4-step
  cooldown. Agents otherwise walk horizontally on their storey. 3D vision
  integrates the full-sphere isovist volume per azimuth
  sector with a deterministic quadrature: rays at the sector's centre azimuth
  over horizon-densified elevation layers (`--view-rays`, default 384 = 12
  layers per sector), capped at `--view-max`; variation across the 11.25°
  wedge and surfaces narrower than the wedge are represented by the
  centre-azimuth sample. The 3D walkable cells come from the `--points` CSV
  (the supplied eye-level viewpoints grouped by z), so the resolution of the
  crowd space is the resolution of that CSV.
* Crowd avoidance is a repulsion steering term plus a hard minimum separation
  on step endpoints; there is no physical contact, desired-speed variation,
  queueing at bottlenecks or group following.
* Gates count proper crossings of line segments on one storey; they are not
  regions or turnstiles and have no capacity. Cells CSV, trails and the
  summary JSON are the outputs.
* 2D cells are the filled `PointMap` grid points (spacing from `--grid`);
  continuous positions are attributed to the nearest reachable cell and
  `--step` is limited to 1.5 × spacing so a step cannot skip a cell.
* The desktop GUI runs the 2D crowd on the active plan (`dmx-gui`, see
  section 7) with a fixed set of options and a playback of the recorded trails;
  the CLI remains the only interface for 3D crowd runs, gates, portals,
  ablations and export of trails.

## 7. Desktop GUI (`dmx-gui`)

The **Crowd agents** panel of the right sidebar runs both the 2D and the 3D
crowd model. Files are opened from `File > Open` / the built-in browser / drag
and drop, or on the command line: `dmx-gui plan.dxf --mesh model.obj --points
views.csv`.

* **2D crowd on the visible drawing layers.** `Run crowd` takes the walls of
  *every visible drawing layer* (outer boundary, shop blocks, escalator blocks,
  …), so the walkable space is the open area with all planar obstacles cut
  out. Parameters: `Timesteps`, `Release / step`, `Lifetime`, visual `Rule`
  (`LOS length`, `Standard`, `Occlusions`, `Occlusion memory`), `FOV deg`,
  `Explore weight`, `Avoid radius`, `PRNG seed` and optional `Seeds` (`x,y;…`).
  The grid is the `VGA grid` above (coarsened automatically when the filled
  point count exceeds the interactive limit, the same policy as VGA). The run
  adds a point layer named `Crowd <grid>` coloured by `Crowd Visits`
  (becomes the active layer, undoable) plus the animation state.
* **3D mesh and 3D crowd.** Open a Wavefront OBJ (`--mesh`, or any `.obj`) and
  the eye-level viewpoints CSV (`--points`, `x,y,z` columns — the `dmx agent3d
  --points` file). The panel shows the mesh name/triangle count and the
  viewpoint file; `Seeds 3D` (`x,y,z;…`), `Portals`
  (`x,y,radius,from,to[,x2,y2];…`) and `Run 3D crowd` run `agent3d` on that
  mesh: storeys, omnidirectional 3D isovist, crowd avoidance and storey
  portals. The run replaces the animation and switches the canvas to the 3D
  view.
* **Doors and vertical transport by clicking the plan** (under the 3D section):
  * `Pick 2D door` – the next click adds the nearest walkable grid cell to
    `Seeds`; `Pick 3D door` – the next click adds the nearest viewpoint of the
    selected `Storey` to `Seeds 3D`. `Storey` cycles the storey used by
    `Pick 3D door`.
  * `Transport`: choose `Stair`, `Escalator` or `Lift`; `Floors` cycles the
    storey pair `from -> to` (short connections first: 1->2, 2->3, 1->3, then
    downwards). `Draw transport` then takes **two clicks**: the first sets the
    landing on the `from` storey (snapped to the nearest viewpoint there), the
    second sets the landing on the `to` storey — the two landings may sit at
    different plan positions. The drawn element is added to `transports`,
    drawn on the plan (crossed ring = `from` landing, small ring = `to`
    landing, thin line between, label `S/E/L F<storey>`), drawn in the 3D view
    (stair flight with treads, escalator with rails/treads/balustrades, lift
    shaft with cabin), and passed to `Run 3D crowd` as a storey portal
    `x,y,radius,from,to,x2,y2`. `Clear` removes all drawn transports.
* **Playback**: `Play / Pause`, `Reset`, a speed in timesteps/s (5–240), a
  time-step slider and a status block (time, coverage, agents, moves, visits,
  grid; for a 3D run also storeys and portals). While playing, the playhead
  advances each frame and loops. Agent positions are interpolated between the
  recorded trail points (a storey-portal jump is never interpolated), so
  motion stays smooth at any speed.
* **2D canvas**: each agent is drawn at its interpolated position with its
  last 24 trail points; release doors are white rings; drawn transports and
  their labels are overlaid. Door/transport clicks are exclusive with shape
  selection.
* **3D view** (`3D view` checkbox, automatic after `Run 3D crowd`): an orbit
  camera (drag to orbit, wheel to zoom, `Fit 3D` resets to the scene bounds).
  With a mesh loaded the OBJ triangles are drawn as a shaded painter's-algorithm
  surface (storey slabs, outer wall, shop and escalator prisms), the 3D crowd
  cells are coloured by visits, agents are eye-height pins on their storey with
  trail tails on their slab, drawn stairs/escalators/lifts appear as models,
  and any remaining text portals as orange vertical links. Without a mesh the
  visible 2D layers are drawn on z = 0 and the 2D crowd as eye-height pins.
* **Units and grid**: length options are metres and converted to the drawing
  unit; grid minimum 0.1 m.
* Limits: playback shows the already computed trails (it is not a live
  step-by-step simulation); the panel exposes the default `shared` exploration
  memory and no gates; trails are kept in memory for the current run only.
  The GUI has no exporter for the drawn transports — use `--portals` on the
  CLI (same `x,y,radius,from,to,x2,y2` format) for scripts.
