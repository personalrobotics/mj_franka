# Design: collision geometry from Franka's description (#114)

**Status: protocol frozen before any variant is compared.** Results will be appended below the
protocol. Nothing here changes the packaged models until the per-link selection has been
reviewed.

**Principle.** Collision geometry follows Franka Robotics' official robot description. This
study adds only the approximation that MuJoCo requires: each mesh geom collides as its convex
hull, so a link whose hull is a poor fit is split into convex pieces.

## Sources

- **Reference.** [franka_description 2.9.0](https://github.com/frankarobotics/franka_description/tree/2.9.0),
  the tarball and SHA-256 that `tools/make_panda_model.py` already pins.
  - Panda: `meshes/robots/fer/collision/link{0..7}.stl`.
  - FR3: `meshes/robots/fr3/collision/link{0..7}.stl`.
  - Hand: `meshes/robot_ee/franka_hand_white/collision/hand.stl`. The black copy and
    `robots/fer/collision/hand.stl` are byte-identical to it.
  - Fingers: the four boxes per finger in `end_effectors/common/franka_hand.xacro`. These are
    MuJoCo primitives, so they are represented exactly.
- **Official visual meshes**, used as a diagnostic: `meshes/robots/{fer,fr3}/visual/link*.dae`,
  `meshes/robot_ee/franka_hand_white/visual/{hand,finger}.dae`.
- **Historical baseline**: the packaged models and their Menagerie visual meshes, at main 15d5bed.

## Inventory, recorded before any comparison

- **Packaged Panda.** Its collision meshes are byte-identical to Franka's `fer` meshes, except
  link5. There, Menagerie's three convex pieces replace Franka's single 300-triangle mesh.
- **Packaged FR3.** Its arm collision meshes are byte-identical to Franka's **Panda** (`fer`)
  meshes, not to Franka's `fr3` meshes. Its link5 is therefore the Panda's.
- **Hand.** Both packaged hands use Franka's `hand.stl`, byte-identical.
- **Fingers.** Both packaged arms use Menagerie's finger mesh plus five pad boxes per finger.
  Franka's fingers are four boxes each.
- **Frames.** Every Franka collision mesh's bounding box agrees with the packaged link frame and
  with its own visual mesh to within 3 mm. The one exception is Panda link5, whose collision mesh
  reaches 5.6 mm beyond its visual mesh along z. Franka's link meshes need no transform; its
  units are metres.
- **Visual meshes.** Menagerie's visual meshes are Franka's, vertex for vertex (every vertex
  within 0.001 mm), except Panda link0, where Franka's mesh has detail up to 5.5 mm from any
  Menagerie vertex. The historical and the official visual references therefore differ only
  there.
- **Integrity.**
  - Every Franka collision mesh is a single component with consistent winding.
  - All are watertight except FR3 link0 (Euler characteristic −2) and FR3 link6 (Euler
    characteristic 1). The inside test below covers those two.
  - The visual meshes are not watertight; they have up to 16,000 components.

## Quantities

Let R be a link's reference triangles (Franka's collision mesh), H the shape MuJoCo collides
(the union of the convex hulls of its pieces), and V a visual mesh.

- **Sampling.** Each surface is subdivided until every edge is 1 mm or shorter. Its samples are
  the vertices of the subdivided mesh, so every surface point is within c = 1/√3 ≈ 0.58 mm of a
  sample. A **sampled** maximum is a lower bound; the **certified** bound is the sampled maximum
  plus c. Distance to a surface is 1-Lipschitz, and a point outside a solid with a sample inside
  it is within c of the boundary.
- **Inside test.** A point is inside a mesh if its generalized winding number is at least 0.5.
  The winding number is the sum of the triangles' solid angles. It is exact for watertight
  meshes and degrades gracefully for small holes (FR3 link0, link6). Inside a convex piece is
  inside every one of its half-spaces.
- **Hulls** are computed with Qhull (scipy) on the same vertices MuJoCo compiles. For every
  piece, the hull's vertex count is checked against MuJoCo's compiled `mesh_graph`.
- **Excess material**: max over points p of ∂H outside R of dist(p, ∂R). This is material MuJoCo
  collides with that Franka's mesh does not have.
- **Missing material**: max over points p of ∂R outside H of dist(p, ∂H). This is material Franka's
  mesh has that MuJoCo misses. A single hull has none by construction.
- **Upstream discrepancy** (diagnostic; never a gate). V has no defined inside, so:
  - R against V: max over p of ∂R of dist(p, ∂V), the collision mesh's inflation or deviation;
  - V against R: max over p of ∂V outside R of dist(p, ∂R), visual surface that the collision
    mesh leaves uncovered.

## Tolerances (declared before comparison)

| Quantity | Tolerance |
|---|---|
| Excess material, certified | ≤ 5.0 mm |
| Missing material, certified | ≤ 2.0 mm |
| Numerical ambiguity band ε | 1.0 mm (above the sampling cover c) |
| Contact distance tolerance | MuJoCo contact = signed distance < 0 (margin 0, as packaged) |

## Per-link selection

- **Candidates.** For each link, hand and finger:
  - a single hull;
  - CoACD (pinned version, seed 0, `threshold` 0.02, other settings at their defaults) with
    `max_convex_hull` k ∈ {2, 3, 4, 6, 8, 12}; the piece count actually produced is recorded;
  - CoACD at `threshold` 0.2, 0.1 and 0.05 with no cap, for reference.
- **Rule.** Choose the fewest pieces among the tested candidates that meet both link-level
  tolerances. When two candidates have the same piece count, the one with lower measured
  collision cost wins. A link meeting the tolerances as a single hull keeps one hull. If no
  candidate up to 12 pieces passes, the link is reported with its trade-off for review, and no
  choice is made.
- **External probes**, per link, as a check of the selection. Sphere probes with radius r ∈
  {5, 25} mm are placed at 2,000 area-weighted surface points of R (seed 114010), plus 500
  points (seed 114011) in the regions where the single hull's excess exceeds 1 mm. Each centre
  is p + n·(r + δ) with δ ∈ {0, 3} mm; centres inside R are skipped. The reference clearance
  is dist(centre, ∂R) − r, and the error is MuJoCo's `mj_geomDistance` minus it.
  - Gate: excess-type error (MuJoCo nearer) ≤ 5 mm and missing-type error (MuJoCo farther,
    reference in contact) ≤ 2 mm, at both radii.
- **Grasp geometry.** At finger joint positions q ∈ {0, 10, 20, 30, 40} mm (gripper width 2q),
  record the pad-to-pad distance, the inner pad face's position and the pad's extent along the
  finger. Do this for the packaged fingers, Franka's boxes and Franka's visual finger. Gate
  (Franka's boxes only): pad-to-pad distance within 2q ± 1 mm.

## Assembled variants

| Variant | Arm links | Hand | Fingers |
|---|---|---|---|
| A packaged | Menagerie (Panda: `fer` with link5 in 3 pieces; FR3: `fer`) | Franka hull | Menagerie |
| B official unsplit | Franka (`fer` / `fr3`), one hull each | Franka hull | Franka boxes |
| C FR3 link5 only | as A, but FR3 link5 = Franka `fr3` link5 as selected | as A | as A |
| D selective | the per-link selection | as selected | Franka boxes |
| D′ selective, packaged hand | as D | as A | as A |
| E full CoACD 0.2 | Franka, CoACD threshold 0.2 for every link | CoACD 0.2 | Franka boxes |

Each variant keeps the packaged collision bits and SRDF exclusions. The physics parameters
(friction, solref, solimp, margin) are kept, and only the collision shapes change.

## Contact classification

- **Pairs.** For each pose and each eligible robot pair (not parent and child, not excluded by
  the SRDF list):
  - d_H: MuJoCo's signed distance, the minimum `mj_geomDistance` over the pair's geoms, with
    `distmax` 50 mm. A MuJoCo contact is d_H < 0.
  - d_R: the reference signed distance between Franka's collision triangles. When they are apart
    it is FCL's distance. When they overlap it is minus the greater of the two one-sided
    penetration depths: the deepest sample of one surface inside the other, as a distance to
    the other's surface.
  - d_V, d_Vm: the visual distances (FCL on Franka's and on Menagerie's visual triangles). They
    are 0 when the meshes overlap; a visual overlap has no depth.
- **Classes.**
  - **false**: MuJoCo contact with d_R > 5 mm (gate). Strict false (d_R > ε) is reported.
  - **missed**: no MuJoCo contact with d_R < −2 mm (gate). Strict missed (d_R < −ε) is reported
    with its depth and pose, and each one is investigated.
  - **ambiguous**: any other disagreement, inside the bands. Reported.
  - **historical false**, as in the original survey: MuJoCo contact while the Menagerie visual
    meshes do not overlap. The same is reported against Franka's visual meshes.
- **Excluded pairs** (SRDF) are evaluated and reported separately, never gated.

## Pose sets (generated and hashed before any variant is evaluated)

- **S0, tuning.** The original 4,000 uniform joint-limit samples (seed 0, fingers at the home
  keyframe), and the wrist grid: joints 6 and 7 over their full ranges, 61 × 121, the other
  joints at home.
- **S1, held-out uniform.** 20,000 samples per arm, seed 114001, fingers uniform in [0, 40] mm.
- **S2, held-out folded.** 5,000 per arm, seed 114002: joint 4 within 0.3 rad of its lower limit,
  everything else uniform, fingers uniform.
- **S3, held-out near-contact.** From 20,000 uniform samples per arm (seed 114003, fingers
  uniform), the poses where some eligible pair's d_R lies in [−5, 10] mm. This uses the
  reference only, never a variant.
- **S4, gripper.** The home arm at finger openings {0, 10, 20, 30, 40} mm.
- S0 and the link-level metrics select. S1–S4 are evaluated only after the selection is frozen
  in a commit. The pose arrays' SHA-256 values are recorded here before evaluation.

Generated on siddh by `bench/collision_geometry.py poses` at 21b557f (run 20261216T161601Z),
before any variant was evaluated on them. Each row is 7 arm joints, then the finger joint
position. S3 kept 1,451 of its 20,000 pool poses for the Panda and 524 for the FR3. The first
generation run (20261216T155336Z) failed before writing any file: its workers raced to fetch
the tarball.

| File | Shape | SHA-256 |
|---|---|---|
| panda-S0.npy | 4000×8 | `201c2cd82a10cfd2ba91135ce8d6101268f26563595b96e9293183621dd971d8` |
| panda-grid.npy | 7381×8 | `29f2333cec5f8ebd4e43104c82c2246d369dc5d4edee2c599faba2daf836b967` |
| panda-S1.npy | 20000×8 | `37b847e18fffd87f1144fb490feb07a0d77b01e1e07f12314fb5b9563e7efc39` |
| panda-S2.npy | 5000×8 | `03f4c620bf46025e96cfc98107fa97bc45ac9eb73149868bab186aff8cbc5a61` |
| panda-S4.npy | 5×8 | `53127aec118b94fbe5f1a14b594138c540bd12b5c6c9ba183b99d595f693c31d` |
| panda-S3.npy | 1451×8 | `b3732f77b80174d52bd6500cbbf54ac51934cade9b6e9399a0f7c664e4d293cf` |
| fr3-S0.npy | 4000×8 | `eec982349024924296d173e1f3a50445252ee39c88ca22d56eda99a3f2641ddf` |
| fr3-grid.npy | 7381×8 | `a2658f6bb4ce7b1a915d975b5a1d04cbc4f873158fb765e071f2f525c778ea93` |
| fr3-S1.npy | 20000×8 | `dca335d6dca113be1eb2322df9028e37a0298ce9aea189effa2fe85909556f67` |
| fr3-S2.npy | 5000×8 | `25bd94c185bd8012c2110c53786a5d99fdc003dbc411757e8c2598fd3d9309f7` |
| fr3-S4.npy | 5×8 | `53127aec118b94fbe5f1a14b594138c540bd12b5c6c9ba183b99d595f693c31d` |
| fr3-S3.npy | 524×8 | `54754eac8d68a2c47925f99569751c91a4581aaafc1b1f1d707677eed6da1466` |


## Gates for the assembled selection (D)

1. Historical false self-contacts on S0 against Menagerie's visual meshes: zero, as in the
   original survey. If upstream inflation (R against V) makes this unattainable for every
   variant, the trade-off is reported for review. The gate is not relaxed.
2. false = 0 and missed = 0 on S0–S4, both arms, with the hand and bare.
3. The FR3 hand–link5 historical false contacts are gone on S0 and the grid. The folded-elbow
   contacts are kept: `tests/test_models.py` `self` and `tests/test_self_collision.py`.
4. The external-probe and grasp gates for every selected link.

## Behaviour and cost (after selection)

- **Behaviour.** With the candidate models, run `tests/test_self_collision.py`,
  `tests/test_models.py`, the examples suite and the libfranka motion tests. Record every change
  in contact references, model identity, and headless against visual physics.
- **Cost on a quiet siddh**, single process on CPU 2, with #106's paired protocol:
  - `bench/collision_classes.py`/`collision_profile` times `mj_collision` at the positions
    recorded from the packaged floor and table workloads, so geometry cost is separated from
    any change in the simulated trajectory;
  - full steps as in `bench/self_collision.py`;
  - `Pool` batch latency, 32 items at 16 workers.
  - Reported as the median of paired ratios over 30 rounds, with bootstrap intervals, against A.
  - The per-link cost column times each selected link's decomposition on top of B.
- **Downstream.** Push-T replay against the new model identity is recorded. It is a downstream
  check, not a gate.

## Addition after the per-link audit (declared before it ran)

The audit (siddh run 20261216T162447Z, at d18b62a) found no candidate of at most 12 pieces within
tolerance for FR3 link0, link2, link3, link4 and link6. The issue allows finer candidates where
warranted, so an extended sweep tests only those links and nothing else:
- links that failed: `max_convex_hull` 16, 20, 24 and 32, and threshold 0.03 and 0.02 uncapped;
- intermediate counts where a pass sits just above a failure: link1 at 9, 10 and 11 pieces,
  link5 at 9, and link7 at 5 and 7 pieces and threshold 0.15 and 0.12.

The tolerances and the selection rule are unchanged. A link that still fails within the sweep is
reported for review with its trade-off.

## Disclosure: runs before this protocol was committed

- **Synthetic check.** An L-shaped prism with known answers validated the link metrics: single
  hull excess 40.0 mm and missing 0; the two boxes 0 and 0; one arm alone missing 80.0 mm.
- **Code smoke tests.** These ran on S0 only and saw no held-out pose:
  - the grasp geometry above (packaged pads 0.0 / 20.0 mm, Franka's boxes −0.04 / 19.96 mm,
    Franka's visual finger 0.0 / 19.83 mm, at q = 0 / 10 mm);
  - the distance code on 50 S0 poses of the packaged models.
- **#111's investigation**, earlier: the FR3 survey and wrist grid, and full-arm CoACD at 0.2,
  0.1 and 0.05 on Franka's `fr3` meshes (see #114's comments). It informed this protocol; this
  protocol's tolerances were not fitted to it.

## Out of scope

Visual assets, inertias, joint dynamics, finger behaviour (#112), exclusion policy (#113),
friction, margins, controller settings, and physical trials.
