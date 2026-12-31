# Design: a path-independent model identity (#220)

**Status: design, for approval.** Nothing here changes the library, the bindings or a recorded
result. The implementation waits for a decision on the items in
[What needs approval](#what-needs-approval).

## Summary

`model_id` is FNV-1a 64 over the compiled model's `mj_saveModel` bytes (`src/model.cpp`,
`hash_model`). Since the port to MuJoCo 4.2, a compiled model stores each asset's *resolved
path*, directory included, so the bytes, and the id, depend on where the model's files are. Two
copies of the same packaged model at different paths get different ids, and a checkpoint taken on
one is refused by the other, although the two continue bitwise the same.

The recommendation (option A) hashes every size and array of the compiled model that MuJoCo's own
field list (`mjxmacro.h`) names, except the asset paths and the offsets into them. File contents
are already in the compiled arrays (mesh vertices and faces, texture pixels, height fields), so
nothing that changes the model's behaviour is dropped. Every other difference that changes the id
today still changes it. A prototype gives one id per variant across 18 loads in three
installations, and still tells apart every content change tested.

Every `model_id` value changes, the packaged models' included. Under 4.2 none of them was stable
anyway: each depended on the install path.

## Root cause

### What is hashed

`hash_model` (`src/model.cpp:41`) hashes `mj_saveModel(m, nullptr, buf, mj_sizeModel(m))`, the
`.mjb` image. `PandaModel::model_id`, `mj_franka.model_id(model)`, `Checkpoint::model_id`, the pool's
kernel check (`src/pool.cpp:130`) and `calibration_report()["model_id"]` all use it. `config_id`
hashes the `PandaConfig` fields only and holds no path.

### Which fields carry the path

MuJoCo 4.2 records, for every asset loaded from a file, its path as the compiler resolved it: the
model file's directory, then `meshdir` or `texturedir`, then the `file` attribute. Absolute if the
model was loaded by an absolute path, as `models.load` does. Relative to the working directory if
it was loaded by a relative one. The fields are:

| Field | What it holds | Why it moves |
|---|---|---|
| `paths` (`npaths` chars) | each asset's resolved path, NUL-terminated | the directory is in the string |
| `npaths` | the buffer's length | longer directory, longer buffer |
| `mesh_pathadr`, `skin_pathadr`, `hfield_pathadr`, `tex_pathadr` | offsets into `paths` | each offset follows the earlier paths' lengths |
| `tex_contenttypeadr` | offset of a texture's content type in `paths` | as above (none in the packaged models) |
| `nbuffer` | the model buffer's size | includes `npaths` |

Comparing every `MJMODEL_SIZES` and `MJMODEL_POINTERS` entry of two copies of the package, one at
a short path and one at a long one, gives exactly `npaths`, `nbuffer`, `mesh_pathadr` and `paths`
on all eight variants. Nothing else differs. Two copies at paths of equal length differ only inside
`paths`: 40 to 268 bytes per variant, four per mesh, for `eq_aaaa` against `eq_bbbb`. Replacing
the directory prefix in one copy's `mj_saveModel` bytes makes them byte-identical, on all eight.

The panda's `npaths` is 1410 loaded from one venv, 1058 and 1916 from two copies, and 310 by a
relative path. The same file gives a different id if it is loaded by a relative path rather than an
absolute one.

### Not pre-existing: MuJoCo 3.14 stored the file names only

Under mj-franka 0.5.0 from PyPI (MuJoCo 3.14.0), `paths` holds the `file` attribute as written
(`link0.stl`, 145 chars for the panda). The eight variants give the same id from the package and
from two copies at paths of different lengths. These ids equal the values recorded in
`results/model_editing_baseline_macos-arm64.json`. #220 is a regression from the MuJoCo 4.2 port
(#158). CI did not see it because it compares two runs in one checkout.

### Consequences today

- **Cross-directory restore is refused on both arms.** A tick checkpoint captured on `panda`, or
  on `fr3`, loaded from one copy is refused by the same variant loaded from another:
  `ValueError: the checkpoint is of another model (model_id 120d465bd8792d2c, this model
  b2872a73728403cd)`. Moving the same world and controller blocks across with
  `Checkpoint.from_state` and running 50 ticks on each gives bitwise the same `qpos` on both arms.
  The refusal protects nothing.
- **Separate installations disagree.** Two venvs, and a source tree, give three ids for each
  variant. A `.mjb` from `models.export` keeps the exporting directory's paths, so it matches the
  exporter's id but not the same model compiled from XML anywhere else.
- **`tests/branching`'s report differs between checkouts** (the symptom #220 reports), because
  `tests/packaged_scene.hpp` loads the packaged XML from the checkout.

## Is anything meaningful in the paths?

No. The compiled model holds what a file contributes:
- meshes: `mesh_vert`, `mesh_face`, `mesh_normal`, the hull (`mesh_graph`, `mesh_hull*`) and the
  derived `bvh_*`, `geom_*` and body inertia;
- textures: `tex_data`, the decoded pixels, with `tex_width`, `tex_height` and `tex_nchannel`;
- height fields: `hfield_data`;
- skins: `skin_vert` and the other `skin_*` arrays.

Simulation never reads `paths`. The checks:
- a mesh file replaced by another mesh's content under the same name changes `mesh_vert`;
- a 2×2 PNG texture replaced by another colour under the same name changes `tex_data`
  (`ntexdata` 12);
- the same mesh content under another file name compiles to the same arrays;
- a file changed in place and reloaded in the same process is not served from a stale cache.

What a path would add is provenance: which file the content came from. That is not model
identity. Two models with the same arrays step identically, whatever their files are called.

## Options

| | Same content, other path | Other content, same name | Calibration, tool or payload, geometry, solver options | `.mjb` round trip | MuJoCo upgrade |
|---|---|---|---|---|---|
| **today** | different id (the defect) | different | different | equal only at the exporter's path | new id |
| **A: X-macro fields without paths** | equal | different | different | equal everywhere | new id if fields or compiled values change |
| **B: rewrite the paths, then hash the bytes** | equal for basenames | different | different | equal everywhere | as A |
| **C: a hand-made list of physics fields** | equal | different if the list covers it | different only for listed fields | equal | silently misses new fields |
| **D: hash the mjSpec** | equal | **equal** (the spec holds no file contents) | different, at 6 digits | not applicable | as A |
| **E: A plus each path's basename** | equal | different | different | equal everywhere | as A |

**A. Hash MuJoCo's field list, without the paths.** Hash `sizeof(mjtNum)`; every `MJMODEL_SIZES`
entry except `npaths` and `nbuffer`; `mjOption`, `mjStatistic` and `mjVisual` field by field from
`MJOPTION_FIELDS`, `MJSTATISTIC_FIELDS` and `MJVISUAL_*_FIELDS`, which excludes struct padding;
each texture's content type as a string; and every `MJMODEL_POINTERS` array except `paths` and
the five offsets into it, in the X-macro order. The X-macros are MuJoCo's own list of every
`mjModel` size and array, and the field comparison above located every differing byte through
them. So A covers what `mj_saveModel` writes, minus the paths. A field that a later MuJoCo adds is hashed without a
change here. The exclusion list is the only thing to maintain. A compile-time check keeps it
honest (see [Recommendation](#recommendation-option-a)). It needs no allocation. Today's
implementation allocates the whole `.mjb` image for each id.

**B. Rewrite the paths, then hash `mj_saveModel` bytes.** This keeps "the id is a hash of the `.mjb`
image". But `npaths` sizes the model buffer, so changing the paths means building a second model,
through `mj_makeModel` with every size, or through an mjSpec. That is a full model copy for each id.
The model does not record its root directory, so "relative to the root" cannot be computed. What
is left is basenames, or stripping the longest common prefix. The common prefix depends on what
else the scene loads. A scene with a mesh from mj_franka and a texture from the user's directory
has a prefix that moves with both installs. A scene with a single asset strips down to its
basename. Stripping is option E done less reliably.

**C. A defined list of physics-relevant arrays.** This would let visual-only edits keep their id.
But a fixed list silently stops covering a model when MuJoCo adds or splits a field. Against 3.14,
4.2's `mjxmacro.h` adds 57 field names and drops 25. That weakens mismatch protection, which the requirement rules out. It
would also break documented behaviour: a scaled visual mesh changes `model_id`
(`tests/test_model_editing.py`, "edits"). Rejected.

**D. Canonicalize at the mjSpec level.** `model_id(const mjModel *)` must work on a compiled model
with no spec, such as a `.mjb` loaded in C++ (`examples/downstream/spec_edit.cpp`). The spec holds
file names, not file contents, so a mesh changed under its old name would keep its id.
`MjSpec.to_xml` also rounds to 6 digits (docs/api.md). Rejected.

**E. A plus basenames.** Same as A, but a renamed asset file with identical content gets a new id.
That distinction has no effect on the simulation. It does make an id depend on how a lab names
its files, and on whether a scene came from XML or from an in-memory asset dict, With an
asset dict, MuJoCo records the dict's keys as the paths. Not recommended. See [open question 1](#open-questions).

## Recommendation: option A

**Definition.** `model_id(m)` is FNV-1a 64 over:
1. the tag `mj_franka model identity 2`, which versions the definition;
2. `sizeof(mjtNum)`;
3. each `MJMODEL_SIZES` entry except `npaths` and `nbuffer`;
4. `m->opt`, `m->stat` and `m->vis`, field by field, in their X-macro order;
5. each texture's content type, as a length-prefixed string, empty for none;
6. each `MJMODEL_POINTERS` array except `paths`, `mesh_pathadr`, `skin_pathadr`,
   `hfield_pathadr`, `tex_pathadr` and `tex_contenttypeadr`, as `sizeof(type) × nr × nc` bytes in
   X-macro order.

The algorithm, the 64-bit width, the lazy computation (`PandaModel::model_id`, `std::call_once`)
and every caller stay as they are. Only `hash_model` changes.

**Guard against a future path field.** The exclusion list is a `constexpr` array of names. A
`static_assert` over the X-macro names requires every field whose name contains `path` to be in it,
and every listed name to exist. A MuJoCo upgrade that adds, say, `plugin_pathadr` then fails the
build instead of quietly making the id path-dependent again. A later upgrade that renames a field
fails the build too.

**Still distinguished, as today:**
- every compiled value, including names, visual geometry, options, keyframes and plugin attributes;
- calibration, a mounted tool and its payload;
- geometry, a mesh's content under the same file name, and solver options;
- the MuJoCo version wherever it changes a size, a field or a compiled value. MuJoCo is pinned
  exactly, and checkpoints do not cross builds (docs/api.md, "No cross-platform transfer").

**No longer distinguished:**
- where the files are;
- whether the model was loaded by a relative or an absolute path;
- what the asset files are called.

**Prototype.** [bench/i220_identity_proto.cpp](../../bench/i220_identity_proto.cpp) implements the
definition above without the guard, against the MuJoCo 4.2.0 wheel's headers. Its "current" column
equals `mj_franka.model_id`, which checks the harness. The prototype's ids are illustrative. The
implementation may differ in the tag, so they are not values to record.

| Variant | Prototype id |
|---|---|
| panda | `1d1e46776c4a21f3` |
| panda_visual | `353d3172d0d0eb26` |
| panda_flange | `b546f630a0875c1b` |
| panda_flange_visual | `8e256fbcbcd34af9` |
| fr3 | `d9fb421cccf1f438` |
| fr3_visual | `61742827a1564202` |
| fr3_flange | `35c55a481d969353` |
| fr3_flange_visual | `f6eb68b9471ab06c` |

Each variant was loaded 18 ways, six in each of three installations:
- two wheel installs, in venvs at paths of different lengths;
- an editable install from the source tree, whose models are the checkout's files;
- in each, the package itself, two equal-length copies, a short copy, a long copy, and the
  exported `.mjb`.

Those 18 loads give 15 distinct current ids per variant, and one prototype id. Each `.mjb` gives
its exporter's current id.

Every content case gives a different prototype id from its base, in each installation:
- calibration, and two calibrations against each other;
- tool payload mass 0.1 kg against 0.2 kg, and a tool against none;
- the floor geom's size, and a visual mesh scaled by 1.05;
- solver iterations and timestep;
- a geom's name;
- a mesh's content under the same file name;
- a texture's image under the same file name.

The same mesh under another file name, and the same texture at another path, give the same id.
Every case's prototype id agrees across the three installations. Not one case's current id does.

### Reproduce

```sh
# one wheel, three installations (two venvs, one editable from the source tree)
uv build --wheel -o wheels .
for v in venvA venv_longer_name_BBBBBBBBBBBB; do
  uv venv --python 3.14 $v && VIRTUAL_ENV=$PWD/$v uv pip install wheels/*.whl pyyaml
done
uv venv --python 3.14 venvSrc && VIRTUAL_ENV=$PWD/venvSrc uv pip install -e . pyyaml -C build-dir=$PWD/build-src
MJ=$(venvA/bin/python -c "import mujoco, os; print(os.path.dirname(mujoco.__file__))")
c++ -std=c++20 -O2 -I$MJ/include bench/i220_identity_proto.cpp -L$MJ -lmujoco.4.2.0 \
    -Wl,-rpath,<a directory holding mujoco.framework/Versions/A/libmujoco.4.2.0.dylib> -o proto
for v in venvA venv_longer_name_BBBBBBBBBBBB venvSrc; do
  $v/bin/python bench/i220_identity_repro.py emit OUT/$v
done
venvA/bin/python bench/i220_identity_repro.py compare ./proto OUT   # exit 0: every oracle holds
```

On Linux, link `-lmujoco` with an rpath to the wheel's directory. `emit` writes `emit.json` per
installation, with the current ids, the differing fields, the prefix swap and the checkpoint
restore. `compare` writes `compare.json` with each case's current and prototype ids and its
oracle. The run for this document used commit d6134cd, macOS arm64, Python 3.14.7, MuJoCo 4.2.0
and NumPy 2.6.0. The 3.14 check used mj-franka 0.5.0 from PyPI with MuJoCo 3.14.0. Both scripts
are throwaway. Remove them with the implementation, or keep them out of the package as `bench/`
already is.

## Compatibility

**Every `model_id` value changes**, for every model, the packaged ones included. The id was a
function of the install path under 4.2, so no stable 4.2 value existed to keep. The 3.14 values
recorded in the repository cannot be reproduced under 4.2 by any definition that hashes the model,
because 4.2's compiled model has other fields and values. #220's acceptance criterion "the
packaged models' recorded `model_id` values don't change" cannot be met. It needs replacing by "a
model's `model_id` is the same in every directory and installation" (approval item 2).

**Checkpoints from 0.5.** A `Checkpoint` is an in-memory object. It has no file format, no pickle
support and no constructor that takes an id. The only way into 0.6 is through the raw blocks
(`Checkpoint.from_state`), which take the 0.6 `PandaModel`'s ids. So no 0.5 checkpoint can reach a
0.6 `restore` carrying a 0.5 id, and there is no stale-id case to refuse. Within 0.5 on MuJoCo 4.2
(unreleased), the same applies.

**`config_id`, `control_config_id`, `law_id` and `baseline_id` are unaffected.** None hashes the
model. `baseline_id` hashes the calibratable parameters read from the spec.

**Semver.** The definition is documented (docs/api.md, "Compatibility": "an FNV-1a hash of the
compiled model's `mj_saveModel` bytes"). Changing it is a changed documented rule, which is a
major change from 1.0. During 0.x a minor release may make it (docs/semver_policy.md), so 0.6.0
can, with a "Changed" entry in the release notes. No simulated result changes. It is not
admissible in a patch release.

### Every recorded or documented `model_id`

Recorded values, none read by a test today:
- `results/model_editing_baseline_macos-arm64.json`: 18 values (the eight variants, their eight
  `edited` models, `cpp_panda` and `cpp_fr3`), recorded with MuJoCo 3.14.0 and mj_franka 0.3.0.
  They are a historical record and already differ from every 4.2 value. Recommendation: leave
  unchanged.
- `results/branching_siddh_issue3.json`: `4887db4f370c8edb`, the #3 run on siddh, also before 4.2.
  Recommendation: leave unchanged.
- The FCI corpus (`tests/data`), `reference/`, the fixtures and `tools/` record none.

Values written at run time, compared between two runs in CI, with no literal to update:
- `tests/branching.cpp:405`: the report's `model_id` per scene. After the change, this report is
  byte-identical across checkouts, which is #220's own acceptance check.
- `tests/test_model_editing.py`: the report's `model_id` fields, `calibration_report`'s, and
  `cpp_*`. The "cpp" stage compares with `examples/downstream/spec_edit.cpp:84`'s printed value.
- `examples/downstream/terminate.cpp:52`, `bench/mpc_timing.cpp:171`, `tests/alloc.cpp:119` and
  `examples/downstream/mpc_sphere.cpp:157` compute the id from the model at run time.

Text to update with the implementation:
- `include/mj_franka/model.hpp:16–18`, `:31–35`;
- `python/bindings.cpp:4084` (the docstring);
- `docs/api.md:886–888` (the definition).

Text that stays true and needs no edit:
- docs/api.md:217, :268–269, :300–302, :372, :433, :447 and :837;
- `python/mj_franka/models/__init__.py:94`, `:114`;
- docs/observations.md:347 and docs/rollout.md:92.

docs/api.md:300–302 ("`mj_loadModel` ... gets the same model, bitwise, with the same `model_id`")
becomes true in any directory rather than only the exporter's.

`mjb_sha256` in `tests/test_model_editing.py`'s report is the `.mjb` image's digest, and is
path-dependent under 4.2 by MuJoCo's format. It stays the right check for "same bytes in one
place", but not across directories (open question 3).

## Acceptance criteria and test plan

Each criterion has a semantic oracle:
- a path-only change gives an equal id, and a restore is accepted and continues bitwise as the
  uninterrupted run;
- a content change gives a different id, and the restore is refused with "the checkpoint is of
  another model".

Following AGENTS.md, these extend the end-to-end checks that own the behaviour, not new unit
tests: an "identity" stage in `tests/test_model_editing.py`, plus `tests/branching` across two
checkouts. The stage writes its ids and outcomes to the JSON report, which CI already produces
twice and compares with `cmp`.

| # | Case | Oracle |
|---|---|---|
| I1 | each of the 8 variants from the package, from copies at two paths of different lengths, and by a relative path | one id per variant |
| I2 | separate installations: the wheel in two venvs at paths of different lengths, and the source tree (`tests/branching` built from two checkouts) | equal ids; `branching`'s report byte-identical across checkouts (`cmp`) |
| I3 | calibration: the same calibration from two copies; calibrated against packaged; two calibrations | equal; different; different. `calibration_report()["model_id"]` equals the id of its exported `.mjb` loaded from another directory |
| I4 | tools and payloads: the documented pusher at 0.1 and 0.2 kg; a tool against none; the same tool built from two copies | different; different; equal. A checkpoint across payloads is refused |
| I5 | geometry: a geom size; a visual mesh scaled by 1.05; a mesh file replaced by other content under the same name; the same mesh content under another file name | different, different, different; equal |
| I6 | solver options: timestep; iterations | different |
| I7 | `.mjb` round trip: `models.export` in directory A, moved to B, loaded with `mj_loadModel`, in Python and in C++ (`spec_edit`) | the same id as the XML loaded in A and in B |
| I8 | cross-directory restore, panda and fr3 with the hand: capture on the model from copy A, restore on copy B, run 50 ticks | accepted; `qpos` bitwise equal to the run on A. For each content change in I3–I6: refused, naming both ids |
| I9 | a texture: the same image at two paths; another image under the same file name | equal; different |
| I10 | the build-time guard: every mjModel field named `*path*` is excluded, and every excluded name exists | compiles; a deliberately unlisted path field fails the build (checked once by hand, not in CI) |

I2's two-venv half and I8 are what the prototype harness already shows. The implementation PR
moves them into the stage above, so the identity stays protected without the throwaway scripts.

## What needs approval

1. **Redefine `model_id`** as option A, exactly as in [Recommendation](#recommendation-option-a):
   the six-part definition, the exclusion list (`npaths`, `nbuffer`, `paths`, `mesh_pathadr`,
   `skin_pathadr`, `hfield_pathadr`, `tex_pathadr`, `tex_contenttypeadr`) and the build-time
   guard.
2. **Every `model_id` value changes**, the eight packaged variants included. Replace #220's
   criterion "recorded values don't change" with "the same in every directory and installation".
3. **Asset file names stop counting**: the same content under another file name, or from an
   in-memory asset dict, gives the same id (open question 1).
4. **Leave the two historical `results/` files as recorded.** Update the three definition texts
   listed above.
5. **Release note** for 0.6.0 under "Changed": the new definition, and that ids recorded by
   earlier versions (`calibration_report`, logs) are not comparable with 0.6's.

## Open questions

1. **Hash basenames too (option E)?** Recommended no: they add no physical difference, and they
   make the id depend on file naming and on XML against asset-dict loading. With yes, a renamed
   mesh file changes the id and the rest is unchanged.
2. **Hash the MuJoCo version string too?** Recommended no: the version already shows wherever it
   changes the compiled model. Checkpoints do not cross builds, and MuJoCo is pinned exactly. With
   yes, every MuJoCo patch upgrade changes every id even for identical models.
3. **`tests/test_model_editing.py --baseline` compares `mjb_sha256`,** which stays
   path-dependent. Recommended: keep it as the same-directory byte check and add the
   path-independent `model_id` beside it. With "replace it", the baseline compares across
   directories but loses the byte-level check.
