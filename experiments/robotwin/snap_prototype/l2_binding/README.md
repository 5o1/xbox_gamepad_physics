# SAPIEN a3 L2 binding prototype

Version: `3.0.3+concon.physx5.6.1.a3.l2dev1`. Two opt-in capabilities only:
creation-time TGS external-force distribution and per-link CFM scale. Defaults
remain False and 0.025. No PhysX source change beyond the original a3 patch.

`$A3_BUNDLE` means the published a3 `source_bundle`; `$UPSTREAM` is a read-only
SAPIEN checkout with its pinned git objects. `$BUILD_ROOT` is a fresh dedicated
large-data directory on the build host; `$A3_CACHE` is the existing a3 build.
`$L2` is this directory. Do not build in or mutate either upstream checkout.

## Inputs and hashes

| Input | Commit or SHA256 |
| --- | --- |
| SAPIEN 3.0.3 | `731622eac5b140b320076c8a1b6eb4b553c3ccd4` |
| PhysX 5.6.1 | `5ca9f472105a90d70d957c243cb0ef36fe251a9f` |
| a3 `INPUTS.json` | `15fbf9ef81df27fccc5bc57986597a544cca2e4d1f17714e28aa2cf396bbfeb0` |
| a3 `DEPENDENCIES.json` | `ef44c116656b271ab87ce1111df2faac9d7ba982a7cf56d9639b6caa820de36d` |
| a3 `SAPIEN.patch` | `6680d3baab97d555e8e3b4a716668d259cba30dac44e0763f19a3e6005a8dcdf` |
| a3 `PhysX.patch` (unchanged) | `c72d1f07c33549bfe692c0eee637ab1188e7f814d4bb61efe60f62e403337394` |
| `sapien-l2-bindings.patch` | `6e39bba0695cfc9e08442e320ecc9e0c1a377f651667ed28749e43f06db6e54b` |

The executed seed archive, cached SDK binary hashes, wheel hash, compiler versions,
logs, fixture hash, package snapshots, and results are in the checkout-only
`build/experiments/snap_phase2/sapien_l2/` evidence directory and `B2_REPORT.md`.

## Recipe delta

Follow the a3 README and its locked toolchain/dependency recipe. Apply
`sapien-l2-bindings.patch` **after** a3's SAPIEN patch. Preserve the PhysX patch
byte for byte. Change the exact wheel filename in the a3 repair command to include
`.l2dev1`; that repair-script substitution is packaging metadata only.

The executed cached route reconstructs SAPIEN from git archives, including the
three fixed submodules. It copies cached dependencies into the new directory and
checks them using the a3 helper. It reconstructs PhysX from its fixed git commit,
applies the unchanged a3 patch, compares each patched file with the cached SDK
source, and copies the already-built SDK binaries. It never reuses a previous
SAPIEN binary build directory. No source or package fetch was necessary.

```bash
python3 "$L2/make_seed.py" --checkout "$UPSTREAM" --bundle "$A3_BUNDLE" \
  --output "$SEED_DIR"
# Transfer a3-reconstructed.tar.gz and a tar of A3_BUNDLE named a3-bundle.tar.gz
# into BUILD_ROOT; copy this directory there as l2_binding (ordinary files).
python3 "$BUILD_ROOT/l2_binding/prepare_cached.py" --root "$BUILD_ROOT" --cache "$A3_CACHE"
python3 "$BUILD_ROOT/l2_binding/clone_venv.py" \
  --source-python "$CACHED_BUILD_VENV/bin/python" --target "$BUILD_ROOT/build-venv"
export PUBLIC_BUILD_ROOT="$BUILD_ROOT" BUILD_VENV="$BUILD_ROOT/build-venv"
export CUDA_PATH="$CUDA_124"
bash "$BUILD_ROOT/l2_binding/build.sh"
```

`clone_venv.py` creates a fresh venv, copies the source environment's installed
packages as ordinary files, and regenerates entry points with the new interpreter. It also copies standalone
executables from wheel script data (including the native patchelf executable).
It makes no writes to the source environment and needs no package network access.
For runtime validation/delivery, use `--omit-sapien`, install the repaired wheel
with `pip install --no-deps`, and compare both freezes by package name/version.
Keep the old environment's freeze before and after to prove it stayed unchanged.

## Tests

Copy the unchanged shared `protocol.py` and `protocol.json` into the task mirror
under `experiments/common/snap_prototype/`, and supply the S2 built URDF explicitly.
All tests run CPU-only without a renderer. Recheck CPU availability before choosing
`$CORE`; these tests do not allocate a GPU. Run from outside the engine source tree:

```bash
export CUDA_VISIBLE_DEVICES= DISPLAY= OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
export MKL_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 PYTHONPATH="$TEST_MIRROR"
taskset -c "$CORE" "$NEW_ENV/bin/python" "$L2/tests/test_bindings.py"
taskset -c "$CORE" "$NEW_ENV/bin/python" "$L2/tests/rc1_smoke.py" \
  --urdf "$NODE_URDF" --output "$OUT/rc1"
```

Tests (a)-(d) cover defaults, both config overloads, scene readback, PGS rejection
in both constructors via the explicit-device overload, 7/8-element pickle compatibility,
CFM validation, subtree re-parent/detach, and clone. Test (e) copies S2 fixture
code with the narrow deltas recorded in `tests/fixture_provenance.json`. It holds
branch H fixed, applies qf = 0.6 Fp for 2 s, and measures the final 0.25 s.

The PGS/GPU rejection test needs no GPU. Actual GPU creation, asynchronous CFM
rejection, incoming-joint-force reporting, contact readiness, the full snap
matrix, and RL performance require separate validation. Upstream drafts are in
`UPSTREAM_DRAFTS.md`; nothing is submitted externally by this task.
