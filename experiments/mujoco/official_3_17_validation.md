# M-2 Official MuJoCo 3.17.0

**December 2, 2026 · M-2-1 regression environment parity**

Implementation commit `8a70781a914962618f1f9be57d03892c29714506` on `task/mujoco-official-3.17` targets the first release after v0.5.1. The matched fast regression found zero branch-only failures. Official MuJoCo matched all 104 frozen-suite verdicts across the two supported interpreters.

## Implementation

- `[mujoco]` and the `setup.py` mirror pin the official Linux x86_64 wheels for Python 3.10 and 3.11 by PyPI URL and SHA-256. [MuJoCo 3.17.0 release files](https://pypi.org/project/mujoco/3.17.0/#files).
- The runtime and `doctor` share an exact 3.17.0 pin. They check the imported engine and installed distribution metadata, respectively. Exact matching follows the project's tested-engine policy. A range would add versions without corresponding acceptance evidence.
- New resources report 3.17.0 in the MuJoCo manifest and builder fingerprint. The existing numerical policy stores 3.16.0 as its source version so older policy records remain compatible. Physical parameters and frozen scoring retain their original values.
- The project adopted the fork on October 19, 2026. Upstream merged the fix on October 21 and published 3.17.0 on October 22. The owner's December 2 decision retires the fork in the release after v0.5.1. The README and Chinese integration docs describe the transition. The separate patch for `CLAUDE.md` and `AGENTS.md` passed `git apply --check`. [Upstream PR #3689](https://github.com/google-deepmind/mujoco/pull/3689).

## Classification of the initial fast regression errors

The original Python 3.10 run already had the build, example, teleop, and maintainer extras. It imported the ordinary installed wheel. I reproduced all 10 errors from that archive and environment after the ruling. I then changed only the package import origin to the archive's `src` directory through `PYTHONPATH`. All 10 tests passed in 0.65 s, with the same dependencies and archive contents. The two full editable-install runs also passed all 10. This isolates the original cause to the package import location.

The line numbers below refer to `logs/py310-fast.log` and `logs/py310-fast-triage.log` under the original run root. Environment paths in the error excerpts are abbreviated.

| Test | Classification | Original log line | Reproduction traceback line and error |
|---|---|---:|---|
| `test_regeneration_reuses_recorded_fingerprint_across_days` | Environment | 76–78 | 30, `ValueError` because installed `builders/recipes/common.py` lies outside the source archive |
| `test_visual_meshbase_is_absent_from_both_collision_chains` | Environment | 107 | 42 and 53, missing `assets/xbox_one_s/resource_versions.json` under the venv |
| `test_modifying_each_executed_package_file_changes_fingerprint` | Environment | 116 | 63, `ValueError` because installed `builders/recipes/collision_meshbase.py` lies outside the archive |
| `test_each_recipe_changes_only_its_own_direct_fingerprint` | Environment | 139 | 75, the same `collision_meshbase.py` relative-path error |
| `test_generic_orchestrator_bytes_change_no_stage_fingerprints` | Environment | 140 | 87, the same `collision_meshbase.py` relative-path error |
| `test_recipe_changes_reach_children_only_via_upstream_ids` | Environment | 141 | 99, the same `collision_meshbase.py` relative-path error |
| `test_shared_recipe_common_changes_all_direct_fingerprints` | Environment | 142 | 111, the same `collision_meshbase.py` relative-path error |
| `test_stage_sources_exclude_render_builders` | Environment | 194–195 | 127, `git hash-object` exit 128 while reading `scripts/build_shell_correction.py` under the venv |
| `test_repository_precedes_project_root` | Environment | 215 | 137, `ResourceNotFoundError` after the test changed into its temporary directory and the wheel had no checkout ancestor |
| `test_direct_cli_matches_recipe_inventory_including_used_shared_reader` | Environment | 383 | 151, `FileNotFoundError` for `scripts/build_shell_textures.py` under the venv |

The initial Python 3.11 fast setup also had a missing validation dependency. The offline cache contained only the cp310 build of `lxml==6.1.3` (`logs/py311-fast-deps.log`, lines 2–9). That process stopped in the resolver before test execution. Both parity runs use the release template's Python 3.10, and the dedicated Python 3.11 MuJoCo run uses the smaller backend dependency set.

## Fast regression parity

I used the v0.5.1 release tools' `node_regression.sh` setup as the template on a CPU node. Both archives used fresh Python 3.10.12 `uv venv --seed` environments, editable installs with `[build,robotwin,mujoco,example,teleop,maintainer]`, release-pinned dependencies, and offline regeneration of both native backends. Both passed `uv pip check`. The recorded freezes matched on all 47 entries other than the MuJoCo wheel and editable project URL. The two builds shared SAPIEN a5, Node 22.23.2, and CPU-only settings with Mesa lavapipe. The engine pins were satisfied using SHA-256-verified offline wheels.

| Clean archive | Engine | Unittest run / passed / skipped | Failed scene-injection subtests | Other failures or errors | MuJoCo pytest | Node |
|---|---|---:|---:|---:|---:|---:|
| Main `579283d` | `3.16.0+concon.sdf3689.2` | 635 / 566 / 68 | 2 | 0 | 33/33 | 35/35 |
| Branch `8a70781` | Official `3.17.0` | 636 / 567 / 68 | 2 | 0 | 33/33 | 35/35 |

The two failed subtests belong to one unittest method. The extra branch test checks rejection of the old fork. Both `fast` wrappers returned 1 at unittest and stopped. I ran their remaining pytest and Node commands directly in each environment, and all four invocations exited 0.

Both `default` and `rt` scene-injection subtests reached `render.RenderSystem("cuda:0")` and failed with `RuntimeError: failed to find device "cuda:0"`. The normalized traces match across the two runs. See `main/fast.log` lines 812–840 and `branch/fast.log` lines 813–841 under the parity root. The CPU-only run reached the renderer requirement before scene comparison. The M-2-1 gate passes with zero branch-only failures.

## Dedicated MuJoCo checks

The clean branch archive was also extracted for an independent run with fresh seeded Python 3.10.12 and 3.11.15 environments. Both installed the project wheel built earlier from those same archive bytes with `[build,mujoco]` and pytest. The node verified the official wheel hashes against PyPI. The package was installed using local URI overrides after the original direct node download from a real PyPI file IP timed out. The wheel metadata still contains the original PyPI URLs.

| Python | Official wheel SHA-256 | SDF wrong-sign records | `doctor` exit | Doctor unittest | MuJoCo pytest |
|---|---|---:|---:|---:|---:|
| 3.10.12 | `0fa2b5731e2bee273e52e93fd3349d0b2651d2cb95ee30da0e7c5c1af1e6f125` | 0 | 0 | 3/3 | 33/33 |
| 3.11.15 | `d66928d86a2d1b601bbaa4dc11db50214d17d5301bb8afd84721313b67ff0874` | 0 | 0 | 3/3 | 33/33 |

Both SDF checks also passed the M-1 MjSpec force probe. The initial M-2 actual CLI check with the archived fork returned exit 1 and reported just the version mismatch. The classic-render pixel comparison is recorded in M-1.

## Frozen contact suites

Both interpreters used the SDF-backed MuJoCo resources built from the final implementation archive. The two frozen fixture files and D-pad scoring reference match the v0.5.1 comparator bytes. The comparison checks suite identities, case order, fixture mappings, and the overall, physics, signal, return, and misfire verdicts against the v0.5.1 fork's recorded results.

| Suite | v0.5.1 fork executed / passed | Official 3.17.0 Python 3.10 executed / passed | Official 3.17.0 Python 3.11 executed / passed | Candidate verdict changes |
|---|---:|---:|---:|---:|
| v1 | 26 / 26 | 26 / 26 | 26 / 26 | 0 of 52 |
| v2 | 26 / 26 | 26 / 26 | 26 / 26 | 0 of 52 |

All four candidate suites exited 0, with 104 completed cases and zero verdict changes. The largest minimum hold-signal change from the fork was +0.000127269 for v1 `right_y_pos` and −0.000032519 for v2 `left_x_neg`. The per-case CSV retains the underlying values.

### Case-by-case verdicts

| Case | v1 fork | v1 3.10 | v1 3.11 | v2 fork | v2 3.10 | v2 3.11 |
|---|---|---|---|---|---|---|
| `A` | Passed | Passed | Passed | Passed | Passed | Passed |
| `B` | Passed | Passed | Passed | Passed | Passed | Passed |
| `X` | Passed | Passed | Passed | Passed | Passed | Passed |
| `Y` | Passed | Passed | Passed | Passed | Passed | Passed |
| `LB` | Passed | Passed | Passed | Passed | Passed | Passed |
| `RB` | Passed | Passed | Passed | Passed | Passed | Passed |
| `View` | Passed | Passed | Passed | Passed | Passed | Passed |
| `Menu` | Passed | Passed | Passed | Passed | Passed | Passed |
| `Guide` | Passed | Passed | Passed | Passed | Passed | Passed |
| `Pair` | Passed | Passed | Passed | Passed | Passed | Passed |
| `L3` | Passed | Passed | Passed | Passed | Passed | Passed |
| `R3` | Passed | Passed | Passed | Passed | Passed | Passed |
| `Dpad_up` | Passed | Passed | Passed | Passed | Passed | Passed |
| `Dpad_down` | Passed | Passed | Passed | Passed | Passed | Passed |
| `Dpad_left` | Passed | Passed | Passed | Passed | Passed | Passed |
| `Dpad_right` | Passed | Passed | Passed | Passed | Passed | Passed |
| `left_x_pos` | Passed | Passed | Passed | Passed | Passed | Passed |
| `left_x_neg` | Passed | Passed | Passed | Passed | Passed | Passed |
| `left_y_pos` | Passed | Passed | Passed | Passed | Passed | Passed |
| `left_y_neg` | Passed | Passed | Passed | Passed | Passed | Passed |
| `right_x_pos` | Passed | Passed | Passed | Passed | Passed | Passed |
| `right_x_neg` | Passed | Passed | Passed | Passed | Passed | Passed |
| `right_y_pos` | Passed | Passed | Passed | Passed | Passed | Passed |
| `right_y_neg` | Passed | Passed | Passed | Passed | Passed | Passed |
| `LT` | Passed | Passed | Passed | Passed | Passed | Passed |
| `RT` | Passed | Passed | Passed | Passed | Passed | Passed |

## Unauthorized choices I made

- I selected the matched editable setup from the release tooling and repeated the original errors in their installed-wheel environment to isolate the import-path problem. I used the release template's Python 3.10 for both full regression environments.
- I used cached, verified wheels with local URI overrides. The two parity environments used the same pip 26.0.1, setuptools 83.0.0, and wheel 0.45.1. The release dependency versions listed in `common-release-requirements.txt` were carried over from v0.5.1.
- I used an unmatched CUDA UUID and the Mesa lavapipe ICD for the CPU-only comparison. I ran the remaining fast phases separately after the raw wrapper exited at unittest.
- I ran the frozen suites on both supported interpreters in separate environments. I widened each worker's CPU affinity after finding the v2 mesh compiler contending on one logical CPU. The affinity receipt records the masks and timestamps.
- I committed this report under `experiments/mujoco/` and copied it to the requested report path. The report-only commit follows the implementation commit whose archives were tested.

## Verification handles

- Main archive commit `579283d2c2aadbd89f0621e8d634b8ec71467357`, SHA-256 `7c1206dc86822240344895eb301b333027792c952ee7f81798d3aa522effb82d`.
- Branch archive commit `8a70781a914962618f1f9be57d03892c29714506`, SHA-256 `5f5a94b3e0943e10cec10fc25294806853a438e41306491b3a8c742efb646927`. The parity and dedicated checks used fresh extractions of those verified archive bytes. The tested project wheel SHA-256 is `bd45231b58a30f66d3dfc74396540bbb9a90c6ad4c21fd59c0deee223bd8171e`.
- Parity and frozen run root on a CPU node is `<cpu-node-tmp>/xgp-m2-1-20261202/`. It contains `evidence/fast-full.json`, `evidence/matched-freeze.txt`, `main/fast.log`, `branch/fast.log`, both complete environment freezes, and the separately recorded pytest and Node phase results.
- The same root holds `evidence/scoring-inputs.sha256`, `evidence/frozen-comparison.json`, `evidence/frozen-comparison.csv`, and the raw manifests and traces under `frozen/results/py310/` and `frozen/results/py311/`. SDF and pytest receipts are in `frozen/evidence/`. The archived comparator manifests are `<cpu-node-tmp>/xgp-release-v051/evidence/suites/mujoco_v1/results.json` and `<cpu-node-tmp>/xgp-release-v051/evidence/suites/mujoco_v2/results.json`.
- Original fast regression and targeted triage logs are under `<cpu-node-tmp>/xgp-mujoco-official-20261202-8a70781/logs/`. `py310-fast-triage.log` holds the 10 reproductions and `py310-fast-triage-src.log` holds the 10 passing controls. `old-fork-doctor.log` holds the original rejection result.
