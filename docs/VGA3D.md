# 3D visibility analysis and corridor-skeleton axial/segment maps

Two extensions of the pure-Rust engine, both usable from `dmx` without
external crates:

| Command | Purpose |
| --- | --- |
| `dmx vga3d <mesh.obj> --points <views.csv>` | 3D isovist (volume, storey-band volumes, visible-floor count) and 3D visibility graph analysis (connectivity, mean depth, Integration [HH]/[P-value]/[Tekl], entropy) |
| `dmx planlines <plan.dxf>` | Corridor skeleton (centreline) line map extracted from the walkable space of a wall drawing |
| `dmx axial <plan.dxf> --skeleton` | same skeleton, then axial integration / choice on it |
| `dmx segment <plan.dxf> --skeleton` | same skeleton, then segment (angular/topological/metric) analysis on it |

## 1. `dmx vga3d`

```
dmx vga3d mesh.obj --points views.csv [--rays 512] [--bands 0,5,10,15]
         [--radii n|3,5,n] [--mode all|isovist|graph] [--max-dist 150]
         [--threads N] [-o out.csv]
```

### Inputs

* **mesh.obj** – ASCII Wavefront OBJ triangles (`v`, `f`; quads/polygons are
  fan-triangulated, negative indices supported). Triangles are double-sided;
  no normals or UVs are needed. Metres are assumed.
* **views.csv** – one viewpoint per row with header columns `x,y,z` (eye-level
  coordinates in the same metric system; extra columns such as `floor` or
  `Ref2D` are ignored). The viewpoints are the nodes of the visibility graph.

### 3D isovist (`analysis::vga3d::isovist3d_point`)

For each viewpoint `p` and `N` uniform sphere directions `d_i`
(Fibonacci spiral, equal solid-angle weight `4π/N`, half-step indexing
`k = i + 0.5` for both height and azimuth):

```
t_i      = nearest ray/mesh hit distance in (1e-5, max_dist)   (capped at max_dist if a ray escapes)
V        = (4π / 3N) · Σ t_i³                                  [m³]
```

With `--bands z0,z1,…,zk` (strictly ascending, e.g. `0,5,10,15` for B1/F1/F2)
each ray is clipped to every z band `[z_j, z_{j+1})` by radial intervals, and
the band volumes are integrated with the same quadrature. A band counts as
visible when its visible volume exceeds `0.01 m³`; `Visible_Floor_Count` is
the number of visible bands (1–k). `Isovist_Mean_Radial_m` and
`Isovist_Max_Radial_m` summarise the ray lengths.

### 3D visibility graph (`build_visibility_graph_3d`, `analyze_visibility_graph_3d`)

Two viewpoints are connected when the open segment between them does not
intersect any triangle (`Mesh3d::occluded`). The graph is stored as a packed
bitset (`N` rows × `ceil(N/64)` `u64` words) and built by scoped `std`
threads; the lower triangle is mirrored afterwards. For every root a
word-wise breadth-first search yields the depth distribution; metrics are
snapshotted at each finite radius and at the full graph (`n`), using the same
normalisation as the 2D VGA module (`analysis::math::dvalue/pvalue/teklinteg`):

* `3D Connectivity` – degree of the viewpoint (number of other viewpoints
  directly visible);
* `3D Node Count`, `3D Mean Depth`, `3D Integration [HH]`,
  `3D Integration [P-value]`, `3D Integration [Tekl]`, `3D Entropy`,
  `3D Relativised Entropy` – identical definitions to `dmx vga`'s
  `Visual …` columns, with column suffixes ` R<r>` for finite radii.

`--mode isovist|graph|all` restricts the output columns; `--radii` accepts a
comma list of topological steps and/or `n` (default `n`).

### Output columns

`Id,x,y,z` followed by (depending on mode):

`Isovist_Volume_m3, Isovist_Mean_Radial_m, Isovist_Max_Radial_m,
Visible_Floor_Count, Vol_Band_1_m3 … Vol_Band_k_m3` and/or
`3D Connectivity, 3D Node Count[ Rr], 3D Mean Depth[ Rr],
3D Integration [HH][ Rr], 3D Integration [P-value][ Rr],
3D Integration [Tekl][ Rr], 3D Entropy[ Rr], 3D Relativised Entropy[ Rr]`.

## 2. `dmx planlines` / `dmx axial --skeleton` / `dmx segment --skeleton`

```
dmx planlines plan.dxf [--grid 1] [--prune 4] [--simplify 0.75]
              [--layer NAME] [--region X0,Y0,X1,Y1] [-o lines.csv]
dmx axial   plan.dxf --skeleton [--grid 1] [--prune 4] [--simplify 0.75] \
            [--radii 3,5,n] [--choice] [--full] [--local] [-o axial.csv]
dmx segment plan.dxf --skeleton [--grid 1] [--prune 4] [--simplify 0.75] \
            [--angular|--topological|--metric] [--choice] [-o segment.csv]
```

Algorithm (`analysis::planlines`):

1. Rasterise the wall lines (DXF lines or any supported line input) into a
   `PointMap` at `--grid` spacing; `make_points_largest()` marks the largest
   connected open region as the walkable floor (the same grid convention as
   `dmx vga`).
2. Zhang–Suen thinning to a one-cell-wide centreline.
3. Prune dead-end spurs shorter than `--prune` cells at junctions.
4. Trace polylines between endpoints/junctions (8-neighbourhood without
   redundant diagonal shortcuts; closed loops handled).
5. Ramer–Douglas–Peucker simplification (`--simplify`, metres; default
   0.75 × grid) and emit the polyline segments as a line map.

`dmx planlines` writes the map as a CSV line table (`Ref,x1,y1,x2,y2`) that
any existing command can read; `--skeleton` on `axial`/`segment` feeds the
same generated lines directly into `axial_integration` / `make_segment_map` +
`segment_analysis`, so a wall drawing goes to axial/segment results in one
command.

Notes: the skeleton is **planar (one storey)**. A three-storey plate whose
levels share the same plan is represented by its F1 map. Zhang–Suen thinning
tapers dead-ends (corridor endpoints retract by roughly half the corridor
width), which is expected.

## 3. Validation on the Xidan Joy City 3-storey pilot

Model: `out/xidan_joycity_3storey.obj` (1,518 triangles: B1/F1/F2 slabs with
two atrium voids, outer wall, 7 shop prisms × 3, 6 escalator prisms × 3).
14,634 eye-level viewpoints on the 1 m grid (4,878 per floor × 3 floors).

* **Isovist parity with the Python pilot** (`--rays 2048 --bands 0,5,10,15
  --mode isovist` on all 14,634 viewpoints): 0 escaped rays, 6.0 s on 6
  threads; against the Python `model3d.py` results (`out/xidan_joycity_3storey_isovist_1m.csv`):
  mean relative volume difference `8.5e-7`, p99 `3.9e-6`, max `8.3e-4`
  (CSV rounding), `Visible_Floor_Count` mismatches **0 / 14,634**.
* **3D VGA on a 2 m sample** (3,708 viewpoints, 512 rays, `--radii n`):
  401,242 edges in 0.6 s; graph analysis 0.1 s; whole run 1.0 s on 6 threads.
  Observed ranges: 3D Connectivity 8–540 (median 233), 3D Mean Depth
  2.39–4.70 (median 3.41), 3D Integration [HH] 2.51–6.69 (median 3.85);
  every viewpoint is in the same connected component (Node Count = 3,708).
* **Corridor skeleton of F1** (`dmx planlines out/xidan_joycity_F1.dxf --grid 1
  --prune 4`): 82 skeleton lines, total length 616.3 m, 134 segment-map
  segments from 82 lines; axial Integration [HH] 0.271–0.822 and segment
  Angular Integration [HH] 0.566–2.070 (central spine highest, perimeter
  branches lowest).

## 4. Tests

`cargo test --workspace` (62 tests in `dmx-core`) covers:

* `mesh3d`: BVH ray casting against brute force on random triangle soups,
  occlusion, OBJ parsing (quads/negative indices), Fibonacci sphere unit
  norm/balance.
* `vga3d`: analytical room volume, band visible-floor counting, visibility
  graph completeness on a room (K6) and wall occlusion, radius snapshots.
* `planlines`: thinning of a solid block, spur pruning, RDP simplification,
  corridor skeleton centred in a rectangular corridor.

## 5. Limits

* 3D VGA is $O(N^2)$ line-of-sight tests and $O(N^2/64)$ memory for the
  bitset; use a sampled viewpoint set (1–4 m grid) for graphs with several
  thousand nodes. Isovist-only mode is cheap (5–6 s for 14.6k × 2,048 rays).
* The visibility graph is undirected and purely visual (no walking edges,
  stairs or escalators); axial/segment skeleton analysis is per-storey planar
  — multi-level weighted graphs joining storeys through vertical circulation
  are left for future work.
* 3D isovist volumes assume a closed mesh; open meshes are capped at
  `--max-dist` and report escaped rays in the progress line.
