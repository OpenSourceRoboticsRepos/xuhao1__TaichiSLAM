# CLAUDE.md

## What this is

TaichiSLAM (Xu Hao, HKUST Aerial Robotics): a dense-mapping backend written in Taichi-Lang (Python DSL that
JIT-compiles to CPU/LLVM or CUDA) - Octomap-style occupancy, Voxblox-style TSDF/ESDF, submaps, marching cubes, and
the **topological skeleton graph generator** of Chen et al., "Fast 3D Sparse Topological Skeleton Graph Generation
for Mobile Robot Global Planning" (IROS 2022, arXiv 2208.04248). Note: the paper's own experiments use a C++/PCL
point-cloud implementation that is not in this repo; here the same algorithm is re-implemented on a TSDF map in
Taichi (`taichi_slam/mapping/topo_graph.py`). Repo at commit 5d616cb (Jan 2023). No ROS needed for the topo demo.

## Layout

- `taichi_slam/mapping/` - `dense_tsdf.py` (`DenseTSDF`, `loadMap`, `load_numpy`, `raycast`), `dense_esdf.py`,
  `taichi_octomap.py`, `submap_mapping.py`, `marching_cube_mesher.py`, `mapping_common.py` (`BaseMap`),
  `topo_graph.py` (`TopoGraphGen`: `detect_collisions` (ray sampling), `generate_poly_on_blacks` (scipy ConvexHull
  of black rays), `add_mesh` (facelets, frontier detection, edges), `verify_frontier`, `generate_topo_graph`
  (FIFO frontier expansion), `node_expansion_benchmark`).
- `taichi_slam/utils/visualization.py` - `TaichiSLAMRender` (Taichi GGUI window; needs a display + Vulkan).
- `tests/gen_topo_graph.py` - upstream interactive skeleton-graph demo (GGUI window, endless render loop).
- `scripts/taichislam_node.py`, `launch/*.launch` - ROS 1 node for realsense/L515 bags (not containerized).
- `data/ri_tsdf.npy`, `data/ri_new_tsdf.npy` - bundled TSDF maps (pickled dicts, 0.1 m voxels, ~100 x 11 m).

## Build / run (upstream)

```bash
pip install -r requirements.txt     # numpy scipy matplotlib taichi transformations
python tests/gen_topo_graph.py [--benchmark] [--map data/ri_tsdf.npy] [--start_pt "1.0, 0, 1.0"]
```

## Docker (replication)

- `Dockerfile` (`python:3.10-slim-bookworm`, taichi 1.4.1, numpy<2, scipy<1.12, matplotlib<3.8; X11/GL runtime
  libs because `taichi_core` links libX11 even headless). Non-root `USER slam`. CPU by default
  (`TAICHI_ARCH=cpu`, `TAICHI_THREADS=3`); `TAICHI_ARCH=cuda` with `--gpus all` is supported by Taichi but untested.
- `docker/run_topo_demo.py` (default CMD) - headless equivalent of `tests/gen_topo_graph.py`: loads the map, runs
  the node-expansion benchmark, generates the skeleton graph, writes `nodes.npy`, `edges.npy`, `facelets.npy`,
  `skeleton_topdown.png` to `$OUTPUT_DIR` (default a tempfile dir) and prints `[demo] RESULT: PASS|FAIL`
  (PASS: >= 10 nodes, edges present, finite, no edge longer than 4 x ray distance). Two workarounds without
  editing upstream files: (1) own map loader, because the bundled maps store `voxel_size` but `DenseTSDF.loadMap`
  reads `voxel_scale` (KeyError); (2) `neighbor_node_ids` enlarged from `coll_det_num` (64) to 4096 entries -
  upstream overflows it (up to ~86 neighbours per node), corrupting Taichi memory and producing ~340 spurious
  edges up to 39 m long; `--no_neighbor_fix` reproduces the upstream behaviour.
- `.dockerignore` - keeps `.git` and output folders out of the build context.

```bash
docker build -t taichislam .
docker run --rm --cpus=3 taichislam
docker run --rm --cpus=3 -e OUTPUT_DIR=/out -v "$PWD/out:/out" taichislam
docker run --rm --cpus=3 taichislam python3 docker/run_topo_demo.py --map data/ri_new_tsdf.npy
```
