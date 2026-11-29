# RoboTwin acceptance harness

Checkout-only tools for the frozen RoboTwin/SAPIEN acceptance. They are not runtime gates or
wheel assets. Run them from the checkout root with the package importable.

## Run configurations

`data/scene_configurations.json` registers the PhysX settings under which the harness creates
its CPU scenes (`run_suite.cpu_scene`, used by `run_suite`, `timestep_suite`,
`run_candidate_checks` and `station_rtf`). A run configuration changes only how the scene is
created; the frozen cases, criteria and thresholds stay the same.

- `production` (default, registered 2026-11-30, owner: "按生产配置建场景"): the settings
  `robotwin.recommended_scene_config(dt)` gives callers, TGS and
  `enable_external_forces_every_iteration=True`. The option is set for the scene's creation
  only and needs SAPIEN `3.0.3+concon.physx5.6.1.a4` or later; on older builds the readback is
  recorded as null. No pass counts are registered in advance: `timestep_suite` accepts a
  production run when the native readbacks match, every suite runs completely and no frozen
  T4 baseline case regresses.
- `physx_default`: the inherited global config with the option off, which every run before
  2026-11-30 used (all results through v0.4.3 and the v0.5.0 flag-off comparison). It stays
  selectable to reproduce that history, with its historical expectations.

Select one with `--scene-config`:

```sh
python -m tests.acceptance.robotwin.timestep_suite --timestep .004 \
  --resources ./gamepad_resources --output ./build/timestep_4ms --scene-config production
python -m tests.acceptance.robotwin.run_suite --suite tests/acceptance/data/ruling20_sdf303_v2.json \
  --timestep .004 --collect-all --resources ./gamepad_resources --output ./build/v2_4ms \
  --scene-config physx_default
```

Every case receipt records `scene_readback` (configuration name, TGS and the native option).
The Isaac preview harness has the same switch (`tests/acceptance/isaac/stick_click.py
--scene-config`), which sets `PhysxCfg.enable_external_forces_every_iteration`.
