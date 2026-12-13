# Hangar Scan Challenge – autonomous multi-scanner system

A simulated, fully autonomous system that finds an unknown object in the GMR challenge hangar
and outputs **one stitched point cloud (PLY) in the hangar world frame**.

**Hardware (all commercial products, see `config/sensors.yaml` and the BOM PDF):**

| Unit | Platform | Sensor |
|---|---|---|
| `amr1`, `amr2` | Clearpath Husky A300 UGV + 1.4 m mast | FARO Focus Premium terrestrial laser scanner |
| `crane` | the hangar's existing overhead crane (bridge, trolley, hoist) with a stabilised four-fall sensor head | FARO Focus Premium, mounted inverted |
| fiducials | 114 × 145 mm reference spheres on the catwalk railings and wall posts (not sensors) | – |

Perception sensors: 3 FARO + 2 SICK TiM781 (AMR navigation) + 2 SICK DL100 (crane position) = 7 (limit 20).

## How it works

```
 truth side (sim/truth)            executor (sim/executor.py)          pipeline side (sim/pipeline)
 ─────────────────────             ──────────────────────────          ────────────────────────────
 hangar STL + object STL  ──►  raw scans: (encoder angles, range)  ──►  map registration (hangar STL)
 C BVH ray caster                 + each robot's own prior pose         sphere resection (surveyed spheres)
 datasheet noise models          real speeds, battery, timeline        map difference → object points
 collision checks (truth)  ◄──   motion commands                  ◄──   object model + free-space map
                                                                        next-best-view planner (3 units)
                                                                        stitch → voxel thin → PLY
```

* **Truth / pipeline boundary (Rules 7, 8, 12).** Only `sim/truth` opens the object STL – to build the
  scene, to make the simulated sensor data and to detect collisions (allowed by the FAQ). `sim/pipeline`
  never imports `sim/truth` and never reads the object STL; it gets only what the real scanners give
  (encoder angles + ranges) and each robot's own noisy pose estimate. `sim/executor.py` is the only module
  that imports both sides. The `_part` labels that the truth side attaches to rays are used only by the
  viewer and the dev scorer, never by the pipeline.
* **Search.** All three scanners make a full-dome scan at start (crane parked at x = −12 m). Returns the
  hangar map cannot explain are the object. If nothing is found, the crane scans a search grid.
* **Position estimation.** Each scan is registered to the published hangar map by projective point-to-plane
  ICP (walls, floor, catwalks, crane), then refined by fitting the surveyed 145 mm spheres. A scan is
  accepted only if the map fit is good, ≥ 3 surveyed spheres agree and the correction is
  consistent with the robot's own prior (each scan sector is widened to contain ≥ 4 spheres). Typical error vs. simulator truth (audit only): < 1–2 mm.
* **Planning.** The pipeline keeps 10 cm surface voxels with the best effective range R/cos θ seen so far.
  A voxel is done when R/cos θ ≤ 8 m (point spacing ≤ 2.5 mm at the 1/2 resolution setting). Each unit
  picks the next view that maximises (new done surface) / (travel + scan time), with line-of-sight checks
  against the sensed surface. AMRs drive only through floor space they have seen empty (unknown = occupied);
  the crane head keeps 1.3 m from sensed surfaces and its cables must hang through free space.
* **Stitching.** Registered object points are merged in disk tiles and thinned on a 5 mm grid (point nearest each voxel centre) into one PLY with a sensor tag.

## Sample result: Boeing 787-10 (`docs/sample_report_787.json`, video `docs/demo_787.mp4`)

| | GMR sample | this system |
|---|---|---|
| coverage within 3 mm (truth audit) | 0.13 % | **88.1 %** |
| coverage within 100 mm | 10.9 % | **99.8 %** |
| simulated time | 5.2 h (stopped) | **76.5 min** (70-scan budget) |
| collisions | 0 | **0** |
| pose error vs. truth (audit) | ~20 mm | **0.95 mm mean, 1.9 mm max** |
| hardware estimate | $335,595 | **$275,590** |

## Run it locally

```bash
pip install -r requirements.txt
sh build.sh                       # compiles the C ray caster (gcc)
python server.py                  # open http://localhost:7860 , upload an STL
# or headless:
python run_local.py assets/hangar.stl path/to/object.stl out_dir
#   -> out_dir/scan.ply, out_dir/report.json, out_dir/run.json
```

Docker: `docker build -t hangar-scan . && docker run -p 7860:7860 hangar-scan`

Dev scorer (truth side, not used by the pipeline): `python tools/score.py object.stl out_dir/scan.ply`

## Files

* `config/sensors.yaml` – every sensor / robot value with its datasheet link (sensor configuration file)
* `config/targets.csv` – design and surveyed coordinates of the registration spheres
* `urdf/` – robot models (links and joints) used by the viewer
* `web/` – 3D viewer (three.js): live / background runs, playback with fast-forward, paths, fields of view,
  spheres, collisions, point cloud
* `deploy/hf_space/` – Hugging Face Space files (pulls this repo at build time)
