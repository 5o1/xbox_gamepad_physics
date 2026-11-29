# SAPIEN a4: scene-creation external-force option

Version `3.0.3+concon.physx5.6.1.a4` = a3 plus one opt-in scene option,
`enable_external_forces_every_iteration` (PhysX
`eENABLE_EXTERNAL_FORCES_EVERY_ITERATION_TGS`), and its readback
`PhysxSystem.get_enable_external_forces_every_iteration()`. The default is
False, as upstream. Enabling it with `enable_tgs=False` raises `ValueError`
before either PhysX system constructor creates a scene. There is no CFM binding.
The PhysX patch is a3's, byte for byte.

Owner approval (2026-11-29): "开始第一步" (start step 1), for items 1-2 of
`docs/reports/2026-11-19-snap-prototype/PRODUCTIZATION_PLAN.md`. Published on
the owner's request (2026-11-29) as the engine release
`sapien-3.0.3-concon.physx5.6.1.a4`: https://github.com/5o1/xbox_gamepad_physics/releases/tag/sapien-3.0.3-concon.physx5.6.1.a4.

## Patch

`sapien-a4-flag.patch` is applied after a3's `SAPIEN.patch`. It was derived
mechanically from the l2dev1 patch (`../snap_prototype/l2_binding/sapien-l2-bindings.patch`)
by `make_a4_patch.py`, which:
- drops the CFM binding (both `articulation_link_component` files and the CFM
  hunks in `physx.cpp` and `physx.pyi`);
- drops the CPU step-in-progress marker, which l2dev1 needed only for the CFM
  setter's idle check, so `mStepInProgress` stays in `PhysxSystemGpu` as in a3;
- sets the version to a4.

Every kept hunk is otherwise identical to l2dev1. A full-tree diff of
l2dev1 against a4 shows only those removals and the version line.

| Input | Commit or SHA256 |
| --- | --- |
| SAPIEN 3.0.3 | `731622eac5b140b320076c8a1b6eb4b553c3ccd4` |
| PhysX 5.6.1 | `5ca9f472105a90d70d957c243cb0ef36fe251a9f` |
| a3 `INPUTS.json` | `15fbf9ef81df27fccc5bc57986597a544cca2e4d1f17714e28aa2cf396bbfeb0` |
| a3 `DEPENDENCIES.json` | `ef44c116656b271ab87ce1111df2faac9d7ba982a7cf56d9639b6caa820de36d` |
| a3 `SAPIEN.patch` | `6680d3baab97d555e8e3b4a716668d259cba30dac44e0763f19a3e6005a8dcdf` |
| a3 `PhysX.patch` (unchanged) | `c72d1f07c33549bfe692c0eee637ab1188e7f814d4bb61efe60f62e403337394` |
| l2dev1 binding patch (source of the derivation) | `6e39bba0695cfc9e08442e320ecc9e0c1a377f651667ed28749e43f06db6e54b` |
| `sapien-a4-flag.patch` | `f8a5f255cac22ebffac6f1061ee2867139c66c2562618ddfbcd67d09692ce091` |

## Build

Same cached route as l2dev1 (`../snap_prototype/l2_binding/README.md`), on the
host that has the locked a3 toolchain: GCC 12.3 (C) / G++ 11.4, CUDA 12.4.131
for SAPIEN, the cached a3 PhysX SDK (GNU 11.4 / CUDA 12.8.93, not rebuilt),
Python 3.10.12, CMake 3.31.6, Ninja 1.11.1.4, auditwheel 6.2.0, patchelf 0.17.2.1.
`$A3_CACHE` is the existing a3 build (PhysX git checkout with built SDK, `deps/`).
`$SEEDS` holds `a3-bundle.tar.gz` and `a3-reconstructed.tar.gz` (made by
`../snap_prototype/l2_binding/make_seed.py`).

```bash
cp "$SEEDS"/a3-bundle.tar.gz "$SEEDS"/a3-reconstructed.tar.gz "$BUILD_ROOT"/
python3 prepare_a4.py --root "$BUILD_ROOT" --cache "$A3_CACHE" --patch sapien-a4-flag.patch
python3 ../snap_prototype/l2_binding/clone_venv.py \
  --source-python "$A3_BUILD_VENV/bin/python" --target "$BUILD_ROOT/build-venv"
export PUBLIC_BUILD_ROOT="$BUILD_ROOT" BUILD_VENV="$BUILD_ROOT/build-venv"
export CUDA_PATH="$CUDA_124"
bash ../snap_prototype/l2_binding/build.sh
```

`prepare_a4.py` checks the a3 input hashes, rebuilds PhysX sources from the
pinned commit with the unchanged a3 patch, compares every patched PhysX file
with the cached SDK source before reusing its binaries, and checks the pinned
dependencies. The only change to a3's build script is the repaired-wheel
filename (a3 -> a4). No previous SAPIEN binary build directory is reused.

## Package (no publication)

```bash
python3 package_a4.py --root "$BUILD_ROOT" --patch sapien-a4-flag.patch --output "$OUT" \
  --private-token "$PRIVATE_HOST_STRING"   # repeat for each private string to scan for
```

`$OUT` gets the a3 release layout: the repaired wheel; the source bundle
`sapien-3.0.3-concon-physx5.6.1-a4-source.tar.gz`, which is a3's bundle with the a4
patch added and listed in `INPUTS.json` `extra_patches`, `prepare_sources.py`
applying listed extra patches, the a4 wheel name in `build_sapien.sh` and an a4
README preface; the patch itself; `INPUT_HASHES.json` and the three a3 input
manifests; `ENGINE.json`; and `SHA256SUMS`. It also writes
`build-logs-private.tar.gz`, which contains build-host paths and is never
published. `ENGINE.json` records a byte scan of both archives for the build
root and every `--private-token`, and every wheel ELF RPATH/RUNPATH.

## Validation

CPU only, no renderer, `CUDA_VISIBLE_DEVICES=` and one BLAS thread. Install the
repaired wheel with `pip install --no-index --no-deps` into a fresh venv cloned
from the a3 environment (`clone_venv.py --omit-sapien`), and compare both
freezes: only `sapien` may differ.

- Bindings: `tests/acceptance/robotwin/test_sapien_a4.py` (defaults False and no
  CFM binding, both `set_scene_config` overloads, created-scene readback, PGS
  rejection before CPU and GPU scene creation, pickle with 7 and 8 fields).
- RC1 one-DOF equilibrium, a4 default against a3: `rc1_compare.py`. The a4
  flag-off traces must equal a3's bit for bit and reproduce the a3 error
  (0.12813 T); with the option on, the error must be at most 1% of travel.
  `PYTHONPATH` must contain a mirror with
  `experiments/common/snap_prototype/protocol.py` and `protocol.json`; the
  fixture URDF is the S2/Task R `mobility.urdf`
  (`b52c15ea8190854e97fec1ee17b61b4b69d1bf01739df3aaf016369ddac87ec1`).

GPU PhysX, the full snap matrix and RL performance are outside this validation.
