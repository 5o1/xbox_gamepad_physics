# 外壳修正接入资源生成链：设计说明与空跑记录（2026-11-28，阶段 1）

本文是阶段 1 的产出，只做设计和空跑，仓库里的代码和资产都没有改。空跑全部在 <gpu-host> 上进行，临时目录为 `<gpu-data-root>/tmp/xgp-chain-dryrun-20261128/`。空跑用的脚本放在 `build/experiments/chain_dryrun_20261128/`，这个目录被 git 忽略。

目标是把"上游作者 GLB → 外壳修正 → 现有生成链"做成一条可复现的流程。下游全部由生成链自己重新生成，包括为新外壳重新生成 CoACD。中间产物不手工导出，检查也不放宽。

结论先行：
1. 修正可以直接作用在上游作者 GLB 上，产出"修正版作者 GLB"。它和上游只差 Controller Body 一个图元，其余部分逐字节相同。
2. 原样的生成链跑不通。阻断分两类：
   - 修正带来的：源哈希锁定、写死的面数和面编号、冻结的凸包；
   - 与修正无关的工具链漂移：用上游原版 GLB 重跑，今天的工具链同样会失败。
3. 所以接入之前，要先让生成链对上游原版可复现，再把锁定值改成从输入推导。

## 1. 生成链全序

### 1.1 维护者脚本（不在 DAG 里，手工按顺序运行）

| 步骤 | 脚本 | 输入 | 输出 |
|---|---|---|---|
| S1 | `scripts/export_xbox_one_s_visual_parts.py`（Blender 4.5.9） | 作者 GLB | `assets/xbox_one_s/visual/`：STATIC_VISUAL GLB、16 个部件 OBJ、`inventory.json` |
| S2 | `scripts/build_visual_meshbase.py` | 仓库内的 STATIC_VISUAL 和 inventory（:23-24, :350, :363） | `assets/xbox_one_s/visual_meshbase/`（覆盖正式快照时必须带 `--archive`，:354-361） |
| S3 | DAG 的 `sim_visual` 节点（见下） | — | `build/resources/common/xbox_one_s/visual`，作为 S4 的输入 |
| S4 | `scripts/build_collision_meshbase.py` | S3 的产物（`VISUAL_REL`，:24） | `assets/xbox_one_s/collision_meshbase/` |
| S5 | `scripts/regenerate_collision_coacd.py` → `builders/maintainer_coacd.py:141-155` | 碰撞网格基底和策略 | 审查目录（覆盖正式快照前必须先 `--archive`，:150-152） |

### 1.2 DAG 节点

定义在 `src/xbox_gamepad_physics/builders/build_resources.py:55-137`，按依赖排序：

1. `kinematics`（:97-105）：读 inventory 的 `bounds_native`，得出 `metric_scale = 1708 宽 / 全部部件 X 跨度`（`build_kinematics.py:156-165`）。要求 inventory 的 `source_sha256` 等于动画摘要里的值（:150），并把 `source_glb_sha256` 写入 profile（:628）。
2. `common_motion`（:106-109）：不读几何。
3. `sim_visual`（:110-119）：几何只来自 `visual_meshbase.glb`（`export_sim_visual_assets.py:48`），作者 GLB 只提供贴图。它断言作者 GLB 的哈希等于 profile 里的哈希（:45），STATIC_VISUAL 的哈希等于 profile 记录（:46）。
4. `collision`（:120-124）：
   - 冻结凸包只比较 CoACD 策略是否相同，就直接复制（`common_collision.py:94-103`）；
   - 网格基底按壳体拆成 SDF OBJ（:106-119），要求每条边恰好两个面（:44）；
   - 要求凸包和网格基底的组件名一致（:130）。
5. `common_physical`（:125-127）：跳过 shell 和前盖（`backends/common/physical.py:492`）。本体质心和惯量是写死的遗留值（:523-524），不从几何推导。
6. `robotwin_left_stick`（:128-131）：左摇杆枢轴与运动学 profile 做精确相等比较（`build_robotwin_left_stick.py:153-154`）。整机包围盒是写死的（:283-292）。
7. `robotwin_full_controls`（:132-136）：从 sim_visual 读部件包围盒（`build_robotwin_full_controls.py:168-176`），从 collision 读壳体的 CoACD 和 SDF（:211-228），写出 `bounding_box.json`（:301）。
8. `mujoco_full_controls`（`mujoco/builder.py:106-118`）：读 visual、SDF 和 CoACD。

Isaac 不是 `build_resources` 能直接构建的后端。`backends/registry.py:36-42` 要求运行时为 `isaac_app`，USD 只能在调用方的 AppLauncher 进程里生成。

### 1.3 消费外壳几何、面编号、面数或其派生值的位置

| 位置 | 内容 | 与外壳的关系 |
|---|---|---|
| `scripts/export_xbox_one_s_visual_parts.py:24-31`；`references/xbox_one_s_material_validation.json:4` | 锁定作者 GLB 的 SHA-256 | 任何改动的源文件都会被拒 |
| 同一脚本 :44 | 要求导入后恰好 16 个网格 | 见基线问题 B1 |
| `build_kinematics.py:150`；`src/xbox_gamepad_physics/build_data/references/xbox_one_s_artist_animation_summary.json:5`（`references/` 下另有一份） | 源哈希与动画摘要必须相同 | DAG 读的是 build_data 那份 |
| `build_kinematics.py:156-165` | 全部部件 X 跨度决定 metric_scale | 本次修正前后宽度都是 153.0 mm，跨度一致到 1e-4 |
| `export_sim_visual_assets.py:45-46, :133-135` | 作者 GLB 和 STATIC_VISUAL 的哈希链 | |
| `scripts/build_visual_meshbase.py:151-162` | 各部件三角形数必须等于 inventory | |
| 同一脚本 :259-260 | 读取 `specularColorTexture` | 见基线问题 B2 |
| 同一脚本 :368-369 | 半透明（BLEND）面必须恰好 256 个、alpha 恒为 64 | 只在 ABXY 键帽上，与外壳无关 |
| `scripts/build_collision_meshbase.py:47-61` | 写死的本体面编号：`FOLD_FACES`、`FLIPPED_EDGES`、`LOWER_INTERFACE_FACES`、`USB_FACES`，以及 `BODY_COMPONENT_FACES = [4068,150,68,42,10,10]` | |
| 同一脚本 :332-333 | 本体分块面数门槛 | 面数变了就拒绝 |
| 同一脚本 :336-346 | 按编号翻边、替换面 | |
| 同一脚本 :360、:363 | 按键和摇杆的分块数 | 见基线问题 B3 |
| `assets/xbox_one_s/collision_coacd/manifest.json:236` | shell 凸包对应的 `face_count: 4164` | 来自旧网格基底 |
| `references/full_controls.json:243-246` | `collision_policy.uncertainty_by_component.shell` 2.42/1.15 mm | 描述旧网格基底相对凸包的误差 |
| `references/left_stick.json:37`；build_data 副本 :61 | `body_opening_min_radius_m` 0.01007 | 来自旧本体；代码里没有使用 |
| `build_robotwin_left_stick.py:283-292` | 写死的整机包围盒 | |
| `build_robotwin_left_stick.py:153-154` | 左摇杆枢轴精确相等比较 | |
| `tests/infrastructure/test_visual_meshbase_asset.py:43, :62, :81`；`test_visual_meshbase_integration.py:100`；`docs/importing.md:11` | 不透明 6590 面、半透明 256 面 | |
| `tests/infrastructure/test_common_collision_asset.py:58-60` | 网格基底的每个顶点都必须落在凸包内，容差 1e-5 m | |
| `tests/infrastructure/test_collision_meshbase_asset.py:91-160` | 组件集合、闭合、流形、朝外 | 结构性检查，不写死面数 |
| `assets/xbox_one_s/approved_render.json:4-5` | 已批准的打包场景按哈希绑定 | 场景里是旧外壳；作为外观参考，不参与生成 |

## 2. 空跑记录

**环境**：
- Blender 4.5.9 LTS（glTF 插件 4.5.51），即 `xbox_one_s_material_validation.json:6` 锁定的导入工具链；
- Python 用 `envs/mujoco-release-v043`（numpy 2.2.6、trimesh 4.5.3、manifold3d 3.5.4、MuJoCo 分支 3.16.0）；
- `coacd==1.0.14` 和 `scipy` 装在临时目录的 `pylib/` 里，通过 PYTHONPATH 加载，现有环境不动。

仓库拷贝到 `…/repo`，排除了 `.git`、`build/` 和 `experiments/`。

### 2.1 第 0 步：修正版作者 GLB

1. 导入上游作者 GLB（sha256 `5c5671c8…`），定在第 0 帧，原样执行修正脚本：`apply_round_in_approved_blend.py`（md5 `b1240ad8`）加 `v10b_displacement.npz`（md5 `374d0777`）。结果和在批准场景里完全相同：
   - 匹配 3332 个顶点，移动 1018 个；
   - 外壳 4588 个面；
   - 世界矩阵与上游相同。
2. 外壳按自身的局部坐标导出单网格 GLB，导出时三角化，得到 4858 个三角形。导出约定用"未修改外壳的往返导出"核对过：位置和 UV 的最大偏差 4.8e-7。
3. 移植（`transplant_body.py`）：只把 Controller Body 图元的属性和索引访问器换成新追加的数据。
   - 其余 JSON 完全相同；
   - 原二进制前缀逐字节相同；
   - 旧外壳的访问器 75–79 留在文件里，不再被引用。
4. 切线约定：Blender 导出的副切线方向与作者文件相反（作者文件 100% 的三角形角都是 +dP/dv，Blender 导出的是 −dP/dv）。所以修正版的 TANGENT.w 取反，与作者文件一致（复查 99.2% 一致，余下是退化三角形）。
5. 输出：`correction/xbox_one_s_controllergamepad_animated.corrected.glb`，sha256 `45394b2bf72d537e077f8be4a520c8158959e230df77f8e21f10e127b7afa72e`。
6. 逐部件复核（`verify_corrected_glb.py`，Blender 4.5.9 分别导入两份 GLB）：
   - 39 个对象名称相同，父链相同，世界矩阵偏差为 0；
   - 另外 15 个部件的顶点逐个完全相同；
   - 外壳上 3332 个上游顶点中有 2664 个原样保留，其余在底端修正区。

### 2.2 第 1 遍：原样的生成链

修正版 GLB 放在源文件位置，按顺序运行。某一步成功，才把它的产物装进临时仓库。

| 步骤 | 退出码 | 失败位置与信息 |
|---|---|---|
| S1 导出 STATIC_VISUAL | 1 | `export_xbox_one_s_visual_parts.py:28`（经 :20 `require`）：`RuntimeError: Different source … SHA-256 45394b2b… does not match …xbox_one_s_material_validation.json (5c5671c8…)` |
| S2 visual_meshbase | 0 | S1 没有产物，仍在旧 STATIC_VISUAL 上运行，结果与新外壳无关 |
| S3 sim_visual | 1 | `export_sim_visual_assets.py:45`：`AssertionError`（作者 GLB 哈希 ≠ profile 的 `source_glb_sha256`） |
| S4 碰撞网格基底 | 1 | `build_collision_meshbase.py:380`：S3 没有产物，`manifest.json` 不存在 |
| S5 CoACD | 1 | `maintainer_coacd.py:108`：S4 没有产物，网格基底不存在 |
| S6 robotwin | 1 | 同 S3：`export_sim_visual_assets.py:45` `AssertionError` |
| S6 mujoco | 1 | 同上 |
| S6 isaac | 1 | `backends/registry.py:40`：`isaac builder requires runtime='isaac_app'` |

**补充**：不加 `--python-exit-code 1` 时，S1 的 Python 异常不会让 Blender 返回非零退出码，失败会被当成成功（第一次空跑就是这样）。

### 2.3 基线：上游原版 GLB 用今天的工具链重跑

这一遍用来区分"修正引起的失败"和"工具链漂移"。

| 步骤 | 退出码 | 失败位置与信息 |
|---|---|---|
| S1 | 1 | `export_xbox_one_s_visual_parts.py:44`：`Expected 16 source mesh objects, found 17`（B1） |
| S1，探测绕过 B1 | 0 | 外壳 4348 个三角形。但 16 个部件 OBJ 的哈希全部变了，包围盒偏差 5.4e-7，STATIC_VISUAL 哈希也变了：导出不能逐位复现 |
| S2 | 1 | `build_visual_meshbase.py:260`：`KeyError: 'specularColorTexture'`（B2） |
| S2，探测绕过 B2 | 0 | 不透明 6590、半透明 256，与已审查版本相同 |
| S3 | 0 | |
| S4 | 1 | `build_collision_meshbase.py:360`：`ValueError: a: unexpected key pieces [68, 14]`（B3） |
| S6 robotwin | 1 | `build_robotwin_left_stick.py:153-154`：`left-stick pivot differs from the reviewed kinematic profile`（B4） |
| S6 mujoco | 0 | |

基线问题的原因：
- **B1**：glTF 4.5.51 导入器给骨架生成一个 Icosphere 显示形状网格。
- **B2**：导出器现在写的是 `KHR_materials_specular.specularTexture`，已审查的 STATIC_VISUAL 里是 `specularColorTexture`。
- **B3**：~~重新导出后的顶点合并差异改变了 A 键的分块数~~（更正，2026-11-28，由 Codex A 发现、Claude 在节点上核实）。根因是 `build_collision_meshbase.py::_load_part` 只读第 0 个图元。外观网格基底在 2026-10-16 按透明度拆分后，ABXY 零件变成两个图元，A 键为 82 面加 64 面，键帽是那 64 面，于是键帽丢失，分块数变成 `[68, 14]`。碰撞网格基底是 2026-10-11 生成的，早于这次拆分，所以当时没有暴露。修法：加载器读取全部图元。
- **B4**：枢轴按浮点数精确比较，重新导出的坐标差在 5e-7 以内也会失败。

这四处都与本次修正无关：已冻结的中间产物在今天的工具链下已经无法重新生成。

### 2.4 第 2 遍：修正版作者 GLB，只在临时副本里探测性绕过

每处绕过都打印为 `PROBE BYPASS`，只用来暴露下游的失败。

| 步骤 | 退出码 | 结果 |
|---|---|---|
| S1，绕过源哈希和 B1 | 0 | 新 inventory：外壳 4858 个三角形、4128 个顶点；包围盒与上游相同（X −1.3673…1.3625 原生单位） |
| S2，绕过 B2 | 0 | 共 7356 个三角形：不透明 7100、半透明 256；接缝门槛、K1 都通过。测试固定的 6590 会失败 |
| S3 | 1 | `build_kinematics.py:150`：`visual and motion sources differ` |
| S3，再绕过 build_data 里的动画摘要哈希 | 0 | |
| S4 | 1 | `build_collision_meshbase.py:333`：`controller body components differ from the reviewed source`。实测各分块面数 [4578,150,68,42,10,10]，审查值 [4068,150,68,42,10,10] |
| S6 robotwin | 1 | B4（左摇杆枢轴），与基线相同 |
| S6 mujoco | 0 | 构建成功：外观是新外壳，碰撞网格基底和凸包仍是旧外壳的。生成链对这种不一致没有任何检查 |
| S4，把分块面数门槛按实测值放行 | 1 | `build_collision_meshbase.py:337` → `:202`：`ValueError: faces 2296 and 2298 do not share an edge`。写死的 `FLIPPED_EDGES = [(4047, 4045)]` 在新外壳里指向了不相邻的两个面，说明后面的 `FOLD_FACES`、`LOWER_INTERFACE_FACES`、`USB_FACES` 同样无法沿用 |
| S5，CoACD（新外壳，输出到审查目录） | 1 | `maintainer_coacd.py:153` → `:108`：`FileNotFoundError …/s4_collision_meshbase/manifest.json`。原样的 S4 造不出新外壳的网格基底，所以凸包没有可用的输入 |
| S6 robotwin，枢轴按 1e-9 m 容差 | 1 | `build_robotwin_left_stick.py:155`：仍然对不上。实测枢轴漂移 3.3e-9 m，来自重新导出的坐标 |
| S6 robotwin，枢轴按 1e-6 m 容差 | 0 | `full_controls` 和 `left_stick` 都构建成功，但同样用的是旧外壳的碰撞输入 |
| S6 isaac | 1 | `backends/registry.py:40`：要求 `isaac_app` 运行时，这是设计如此 |

又试了一种从输入推导的办法：按三个顶点坐标完全一致（1 nm 网格），把审查时写死的面编号对应到新外壳上（`remap_faces.py`）。结果只有 3007/4348 个上游面能在新外壳里找到原样的对应。原因是 v10b 位移移动了全身 1018 个顶点，不只是底端。写死的面里：
- `FOLD_FACES` 有 11/31 找不到；
- `LOWER_INTERFACE_FACES` 28/28 全部找不到（位于扩展口内腔附近，已被开孔上移和弯面改变）；
- `USB_FACES` 有 10/16 找不到；
- `FLIPPED_EDGES` 2/2 都找不到。

所以连这一层探测性对应也造不出有效的网格基底，S4 和 S5 仍然失败，退出码 1，失败位置同上。随后在同一副本里再跑 S6：robotwin 和 mujoco 退出码 0，isaac 退出码 1（`registry.py:40`）；这几次构建用的仍是冻结的旧碰撞输入。

**按"来源面"对应：探测成功**（`provenance_remap.py`，Blender 4.5.9）：
1. 修正前，给上游外壳的每个面写一个整数属性 `src_face`。修正中的切分由 bmesh 继承这个属性，外壳共 4588 个多边形。
2. S4 看到的每个三角形，按最近点对回所在的 Blender 多边形（偏差上限：上游 1.0e-5，修正版 6.5e-4 原生单位）。
3. 审查时的面编号经"上游三角形 → 来源面 → 修正版三角形"映射过去：`FOLD_FACES` 31 个、`LOWER_INTERFACE_FACES` 28 个、`USB_FACES` 16 个全部映射成功，`FLIPPED_EDGES` 映射为 `(4041, 4039)`，没有缺失。
4. 另外 15 个部件与上游逐字节相同，B3 触发时直接取冻结版组件（A、B、X、Y 键帽各一次）。

此后各步的结果：

| 步骤 | 退出码 | 结果 |
|---|---|---|
| S4（新外壳） | 0 | shell 4678 面，水密，绕向一致，体积 2.96662e-4 m³（冻结版 4164 面、3.00567e-4 m³）；front plate 158 面，水密 |
| S5 CoACD（新外壳，输出到 `p2/out/s5_coacd_review`，先归档） | 0 | shell 92 个凸包（冻结版 121 个） |
| 审查输出直接作为冻结快照 | — | `common_collision.py:98` 报 `KeyError: 'collision_policy'`：审查输出是"已构建资源"的布局，冻结快照另有一套布局（各组件带 `file`，顶层带 `collision_policy`）。仓库里没有转换脚本 |
| 转换后（临时副本内）S6 robotwin | 0 | `common/…/collision` 中 shell 为 92 个凸包、1 个 SDF；`robotwin/full_controls` 和 `left_stick` 都生成了 |
| 转换后 S6 mujoco | 0 | 同上，生成了 `mujoco/full_controls` |
| 转换后 S6 isaac | 1 | `backends/registry.py:40`：设计如此，需要 AppLauncher |
| `test_common_collision_asset`（凸包包含网格基底，1e-5 m） | 0 | OK |
| `test_robotwin_full_controls_asset` | 0 | 4 项 OK，整机本体质量 0.2610 kg |
| `test_collision_meshbase_asset` | 1 | 两项失败：① shell 有非相邻三角形交叉 `[(1272, 1279), (1272, 4344)]`，审查时的封闭补丁套在新几何上产生了自交；② 新目录缺 `README.md`，脚本不生成说明文件 |

**由此对 F4 的补充**：
- 面的对应不能靠坐标，要靠来源。修正步骤输出 STATIC_VISUAL 时，把 `src_face` 一起写出；S4 按来源编号选面，不再写死编号。
- 封闭补丁要在新几何上重新生成，并保留现有的自交检查。上面两处交叉就是它要拦住的问题。
- 还要补两样东西：CoACD 审查输出到冻结快照的转换脚本，以及网格基底的 README 生成。

## 3. 插入点的选择

**修正步骤放在作者 GLB 和 S1 之间**：产出修正版作者 GLB，S1 以后全部由现有生成链重新生成。理由：
1. 这是最早的插入点。STATIC_VISUAL、inventory、两个网格基底、CoACD、各后端资产全部由链本身重新生成，没有手工中间产物。
2. 移植只替换外壳图元，另外 15 个部件、动画、层级、材质和贴图逐字节不变，几何一致性问题只局限在外壳上。
3. 修正脚本已经证明可以直接作用在作者 GLB 的导入结果上，匹配和移动的顶点数与批准场景一致。

不采用的方案：
- 在 STATIC_VISUAL 之后替换外壳：这就是手工中间产物，而且 inventory 和 STATIC_VISUAL 的哈希链需要手工伪造。
- 在批准的 .blend 里改：无法从上游复现，还会改动已批准的场景。

## 4. 修正步骤的输入、输出与来源

**输入**：
- 上游作者 GLB：`assets/xbox_one_s/source/xbox_one_s_controllergamepad_animated.glb`，sha256 `5c5671c8…`，保持不变。
- 修正程序：由 `apply_round_in_approved_blend.py` 整理成 `src/xbox_gamepad_physics/builders/` 下的模块，加一个 `scripts/` 薄包装，在锁定的 Blender 4.5.9 中运行。
- 修正数据：
  - `v10b_displacement.npz`（表格坐标系、毫米，包含 `v0_table_mm`、`d_table_mm`、`table_from_pad_mm`）；
  - 修正脚本里的常量：`BEND_POLY`、耳机孔和扩展口的位置尺寸、`PORT_K`、合模线 `GROOVE_TOP`、卡扣偏移等。

  每一项都要进入 `references/` 下的证据记录，写明单位、来源（主人实物测量和逐轮目视确认的记录）、推导和不确定度；没有证据的值保留为 null 并写明原因。这部分在阶段 2 先整理，再写代码。

**输出**：
- 修正版作者 GLB：外壳几何，以及重新烘焙的外壳贴图（见第 10 节）；
- 修正清单：上游哈希、修正输入哈希、工具链版本、输出哈希、匹配和移动的顶点数、保留的上游顶点数、外壳面数，以及第 2.1 节第 4 条的切线约定；
- 供几何一致性确认的正视图。

## 5. 每处失败的修法（从输入推导，不放宽检查）

### 5.0 门禁清理的原则（主人 2026-11-28 认可）

这次碰到的失败大多不是"数据坏了"，而是"数据变了"。阶段 2 按四类处理：

1. **身份门禁：删掉，改为只记录来源**。这一类要求输入和审查时一模一样，与"不断言哈希、冻结快照只记来源、构建路径只报告缺失或无效的输入"的规则冲突。包括：
   - 源文件哈希锁定（`export_xbox_one_s_visual_parts.py:24-31`、`build_kinematics.py:150`、`export_sim_visual_assets.py:45-46`）；
   - 写死的面数和分块数（`build_collision_meshbase.py:332`、`:360`、`:363`，测试里的 6590/256）；
   - 浮点数精确相等（`build_robotwin_left_stick.py:153-154`，比较的是同一个值的两份拷贝）。

   哈希仍然写进各层的 manifest 作为来源记录，但不拿来比较拦截。同一个值只保留一个来源。
2. **写死的、只属于一个网格的数据：改为从直接输入推导**。包括面编号（F4）、整机包围盒（F6）和外壳派生的参考值（F7）。
3. **对工具输出格式的脆弱假设：按实际输出读取**（B1、B2）。
4. **该查而没查的地方：补上**。
   - Blender 维护者命令加 `--python-exit-code 1`；
   - 资源组合不配套时报告"无效组合"（第 6 节，由版本记录体现，不断言哈希）。

有效性检查全部保留：闭合、流形、朝外、无自交、凸包包含网格基底、半透明面规则。这次在新外壳上抓到两处自交的，正是这一类检查。


### 5.1 先恢复对上游原版的可复现性（与修正无关）

- **B1**：导入时设 `disable_bone_shape=True`；或者像修正脚本那样，按骨骼的 `custom_shape` 排除辅助网格。16 个部件的检查保留。
- **B2**：按导出器实际写入的字段读高光贴图，并在清单里记录用的是 `specularTexture` 还是 `specularColorTexture`。已有文档已经说明两者的对应关系推迟处理。
- **B3**：加载器读取全部三角形图元（不再只读第 0 个）。分块数改为从部件网格推导，保留"必须闭合、单一主体"的检查意图。
- **B4**：左摇杆枢轴只保留一个来源，即运动学输出。`references/left_stick.json` 里的那份拷贝改为记录（来源说明），不再拿来做相等比较。实测漂移 3.3e-9 m。
- **退出码**：所有 Blender 维护者命令都加 `--python-exit-code 1`。

### 5.2 修正带来的

- **F1 源哈希锁定**（`export_xbox_one_s_visual_parts.py:24-31`）：删掉锁定。S1 读取版本配置（第 6 节）里指定的源文件，把它的哈希和来源写进 inventory，不比较拦截。上游原版 GLB 作为"source"资源的一个版本保留。
- **F2 动画来源锁定**（`build_kinematics.py:150`、`export_sim_visual_assets.py:45`）：删掉断言。inventory 和 profile 记录上游源哈希、修正版源哈希和修正步骤版本，用于追溯。动画摘要描述的是作者的动画，修正不会改它，所以它只需记录自己对应的上游版本。
- **F3 外观面数**：测试里的 6590/256 改为从输入推导：不透明数 = inventory 三角形总数 − 半透明数。半透明规则（256 个、alpha 64、只在 ABXY）不变。`docs/importing.md:11` 同步更新。
- **F4 碰撞网格基底**：自动算法直接读取 `static_visual` 的 `inventory.json` 和 16 个部件 OBJ，按 `kinematics` 推导的统一比例转换为米。Guide 的扫掠切除继续使用由同一份 `static_visual` 派生的 `common_motion`。
  - **2026-11-30（D-1）**：修复碰撞链误接到 `visual_meshbase` 和 `sim_visual` 的依赖。渲染和碰撞网格基底是 `static_visual` 的并列下游，渲染层的透明度分类和 ABXY 字形等修改无需重新生成碰撞网格、凸包或质量数据。
  - **现状**：这几组面编号是 agent 手工挑的，不是算法推导的。2026-10-10 的提交 `5cdb566` 建立了 `FOLD_FACES`、`LOWER_INTERFACE_FACES`、`USB_FACES`、`FLIPPED_EDGES`；2026-10-11 的提交 `02e7b48` 又按编号加了面 355、411，并翻转了一条对角线。这违反"几何处理交给算法、不由 agent 手改"的规则。
  - **不采用"来源面"映射**：第 2.4 节的映射只是探测，用来证明生成链能在新外壳上跑通。它把同一批手选的面搬到新网格上，而且让碰撞网格跨四层（修正、外观导出、外观网格基底、sim_visual）依赖最上游网格的面编号，每层都得携带上游元数据。搬过去以后，新外壳上还出现了两处自交。
  - **方向**：
    - 拆分组件：已经是自动的（连通分量）；
    - 封闭开口：沿用自动的边界环封口；"哪些开口该封"用几何判据，例如开口里有同层其他部件就封；
    - 自相交：自动检测并自动修复；
    - 装饰性凹槽和接口凹槽：自动去除，例如用形态学闭运算或同类方法，按半径控制并报告偏差；
    - 有效性检查全部保留。
  - **调研结论**（R1，2026-11-28；全文在 `build/handoff/20261128/R1_collision_survey.md`；[V] 表示调研者读到了原文，[I] 表示推断）：
    - **碰撞网格基底必须是 2-流形实体**。CoACD 默认的 `auto` 预处理遇到非流形输入时，会用 OpenVDB 按它自己的分辨率（50）重新体素化，碰撞网格基底等于被悄悄替换了 [V，CoACD `preprocess.cpp`]。所以"闭合、流形、无自交"是硬要求。
    - **三类方法**：
      - 局部修复：焊接、补洞（Liepa 2003、CGAL 孔洞填补）、局部自交修复（MeshFix 式）。偏差最小，自写代码最多。
      - 精确排列加内外判定：CGAL `autorefine`、libigl mesh arrangements、广义环绕数。
      - 体积闭合或包裹：CGAL Alpha Wrap，保证流形、无自交、外包；或 SDF 闭运算、fTetWild。保证最强，但会把整个表面重新采样，并整体外扩一个 offset。
    - **许可证**：
      - CGAL（PMP、Alpha Wrap）、PyMeshLab、MeshFix 都是 GPL，只能作为维护者工具，把输出冻结成版本资源，不能进入用户构建链。
      - trimesh、gpytoolbox（copyleft 子模块除外）、Open3D 是 MIT；manifold3d、OpenVDB（v12 起）是 Apache-2.0；fTetWild 是 MPL-2.0。
      - alecjacobson/alpha-wrap 是 MIT，但 2026-07 才出现，成熟度和确定性未经验证。
    - **"哪些开口该封"**：文献里只有按尺寸的判据，没找到按装配关系的判据。调研者建议用"缝 / 被占据 / 可触及 / 平面"四个谓词判定 [I]，其中"被占据"与 A 会话的柱体判据（裁定 A-1）同类。
    - **确定性**：CoACD 带随机性，用种子复现（默认 1234）；manifold3d 并行时可能不确定，串行稳定 [S]。
  - **可行性试验结果**（Codex A，2026-11-28；报告 `build/experiments/collision_autorepair_20261128/REPORT.md`）：
    - **外壳自动修复可行**。P3（PyMeshLab 修复序列，GPL）、P2（MeshFix，GPL/AGPL）和 CGAL alpha wrap（GPL）在上游外壳和修正后外壳上都得到闭合、流形、朝外、无自交、两次运行逐字节相同的结果。Claude 在节点上复算了 P3 修正后外壳：4666 面，每条边恰好两个面，水密，体积 2.95396e-4 m³，与报告一致。
    - **只用 MIT 许可代码的 P1**在上游外壳上通过，在修正后外壳上失败：耳机孔孔壁最深端有两处边界分叉（顶点度为 4），坐标约为 (−20.9, −16.0, 4.0) mm。这很可能是早先上移耳机孔时留下的拓扑缺陷，A 正在核实。
    - **开口判据**：按裁定 A-1 的柱体判据，上游外壳 7 个圆孔全部判对，加上前盖后开口共 8/8；旧判据只判对 3/7。
    - **未达到的部分**：装饰凹槽（底部接口凹槽、USB 凹槽）在 P1/P2/P3 下都还保留着；ABXY 键帽因加载器缺陷（见 B3）没有读进来。所以 17 个组件的完整替换还没有成立。
    - **凸包**：在 P3 修正后外壳上，CoACD 生成 108 个凸包，2335 个顶点全部被包住（容差 10 µm）。
    - **下一步**（裁定 A-2，进行中）：
      - 加载器改为读取全部图元；
      - 用对照试验查清分叉的来源；
      - P1b：把分叉顶点按边界环拆开，仍是 MIT 许可代码；
      - 对比两种去除装饰凹槽的闭合方式：修复后再做 alpha wrap，或形态学闭运算；
      - 17 个组件全量运行，再逐个组件跑凸包。
- **F5 冻结凸包**（`common_collision.py:94-103`）：凸包不再是手工冻结的单份快照，改为生成链自动生成，并按第 6 节的版本配置管理。凸包和它所用的碰撞网格基底是否配套，由版本记录体现，不断言哈希。这样可以堵住第 2 遍里 MuJoCo 用旧凸包构建成功却没有任何提示的问题。
- **F6 写死的整机包围盒**（`build_robotwin_left_stick.py:283-292`）：改为从 sim_visual 的部件包围盒乘以 metric_scale 推导。本次外包尺寸没变，但也改成推导值。
- **F7 外壳派生的参考值**：
  - `full_controls.json:243-246` 的 shell 误差：用新的网格基底和新凸包重新计算；
  - `left_stick.json:37` 和 build_data 副本 :61 的 `body_opening_min_radius_m`：用新网格基底重新测量。

  两者都要写证据记录，并保留旧值作为来源。
- **F8 Isaac**：不经过 `build_resources`。在 Isaac 节点上用 AppLauncher，基于新的公共产物生成 USD（`isaac/builder.py`）。
- **不变项**：本体质量、质心、惯量是遗留的固定值（`physical.py:520-524`），不从几何推导，本次不动，在报告里注明。

## 6. 资源版本与回退

**现状的问题**：
- 构建只读固定路径；
- 只有凸包快照带一个 `"snapshot": "v0.2.0"` 标签；
- 审查输出可以被静默覆盖（`maintainer_coacd.py:102`）；
- 正式快照在原地替换，构建产物每次整体替换、不留历史；
- 归档目录"只用于溯源"，没有任何回退手段。

**方案**：用一个配置文件 `assets/xbox_one_s/resource_versions.json` 写明构建用的每种资源的版本号。

```json
{
  "schema_version": 1,
  "resources": {
    "source":             {"version": "upstream"},
    "shell_correction":   {"version": "v10c-2026-11-28"},
    "shell_textures":     {"version": ""},
    "static_visual":      {"version": "2026-10-08"},
    "visual_meshbase":    {"version": "2026-10-16"},
    "collision_meshbase": {"version": "2026-10-11"},
    "collision_coacd":    {"version": "v0.2.0"}
  }
}
```

规则：
1. 每个版本是一个独立目录，`assets/xbox_one_s/<资源>/<版本号>/`，带自己的 manifest。manifest 记录生成器、工具版本、日期，以及它所用的上游资源版本，例如"collision_coacd 某版本由 collision_meshbase 某版本生成"。
2. **不覆盖**：生成器只会新建版本目录。目标版本已经存在时，内容相同就复用，内容不同就报错，不会改写已有版本。
3. **自动生成**：上游资源的版本变了，生成链自动生成下游的新版本，版本号为"日期 + 输入指纹"，CoACD 也在其中（一次约 104 秒）。指纹只用来给目录命名、判断能否复用，不用来断言或拦截。
4. **构建读配置**：条目写了版本号，就用那个版本（固定）；条目不存在或为空，就用最新版本（主人 2026-11-28 决定）。"最新"指由当前上游版本生成的版本里最新的一个，还没有就当场生成。这样上游固定在旧版本时，下游不会拿到和它不配套的新版本。某个版本在 manifest 里记录的上游版本，和配置里写的上游版本不一致时，作为"无效组合"报告出来，不静默使用。
5. **回退**：把配置里的版本号改回旧版本即可。旧版本从不删除，原来的 `archive/` 目录并入版本目录，例如 `collision_meshbase/2026-10-10/`。
6. **采用**：条目留空的资源，新版本一生成就自动使用；要固定或回退，就写上版本号。
7. **发布**：输入包只打包配置里引用到的版本。

**迁移**：现有快照按原有标识移入版本目录：
- `collision_coacd/v0.2.0/`；
- `collision_meshbase/2026-10-11/`，以及归档的 `2026-10-10/`；
- `visual_meshbase/2026-10-16/`；
- `static_visual/2026-10-08/`。

字节不变，配置先指向现有版本，所以迁移后构建结果不变。

## 7. 重新生成顺序

1. 修正步骤，产出修正版作者 GLB 和修正清单。
2. S1，产出 STATIC_VISUAL、部件 OBJ 和 inventory。
3. S2，产出 visual_meshbase。
4. DAG：`kinematics` → `common_motion` → `sim_visual`。
5. S4，产出碰撞网格基底。
6. S5，产出 CoACD 审查版。
7. DAG：`collision` → `common_physical` → `robotwin_left_stick` → `robotwin_full_controls` → `mujoco_full_controls`。
8. Isaac：在 AppLauncher 里生成 USD。
9. 导出夹具 STL（第 9 节）。

## 8. 测试与验收计划

1. **软件层**：
   - `python3 scripts/run_regression.py fast`；
   - `tests/infrastructure/built_profile_checks.py`；
   - 资产测试：visual_meshbase、collision_meshbase、common_collision（凸包包含，1e-5 m）、common_motion、robotwin left_stick 和 full_controls。

   跳过的测试逐个列出原因。
2. **26 例接触验收**：
   - RoboTwin：`tests/acceptance/robotwin/run_suite.py`，1 ms 下基线 25/26；
   - MuJoCo：`tests/acceptance/mujoco/run_suite.py`，基线 25/26；
   - Isaac：`tests/acceptance/isaac/` 在 AppLauncher 中运行，基线 23/26。

   逐例与基线对比，有差异的逐项解释。按键和摇杆的几何没有变，预计差异只出现在与外壳接触的用例上。
3. **外观**：
   - 修正版的正视图交主人做几何一致性确认；
   - 已批准场景的 Cycles 渲染；
   - SAPIEN 和 MuJoCo 的原生渲染。

   以上都交主人目视判断。软件集成通过不等于外观验收或接触验收。

## 9. 夹具 STL 导出

从修正步骤的输出导出，不从任何 Blender 场景导出：
1. 读修正版作者 GLB，在第 0 帧把 16 个部件转换到世界坐标。
2. 乘以 kinematics 的 `meters_per_native_unit` 换成毫米，再按 `table_from_pad` 变换（与以往的 `controller_v10b_shellonly.stl` 和 `textured_port.py` 一致）写到桌面坐标系。
3. 同时输出整机版和只含外壳的版本，并报告每个部件是否水密、开口边数。

做成维护者脚本，输入是修正清单里登记的 GLB。

## 10. Cycles 渲染下的外观核对

已批准的打包场景（sha256 `1ff81e02…`，与 `approved_render.json:5` 一致），Boiler Room 世界，Cycles 64 采样，OptiX。图片在本机 `<owner-local>\controller_mesh_iter\mcp_views\node_chk\cycles\` 下，每个点位都有 `upstream_<点位>.png`、`corrected_<点位>.png` 两张，另有对比总图 `cycles_sheet.png`。

| 点位 | Cycles 下的结论 |
|---|---|
| 合模线左端 `parting_left_end` | 握把一侧被照亮发白，与端面之间有一条竖直分界。凹线拐上握把后变成浅色双线，对比度明显低于端面上的深槽；修正前后完全相同，所以是上游的问题。另外，修正版在耳机孔上方的端面上多了一条很淡的近水平明暗分界，上游没有 |
| 合模线右端 `parting_right_end` | 凹线拐上握把后仍是清楚的深色双线，Cycles 下看不到白膜；修正前后相同 |
| 弯面近左握把 `bend_left_grip` | 修正版可见：一块较暗的楔形，有一条从弯面上沿斜向下的分界，握把拐角处还有面片明暗。上游这里是平滑的 |
| 弯面近右握把 `bend_right_grip` | 修正版在靠近握把的弯面上沿有几块小的深色碎片。上游在这里是一条尖锐的水平棱，加一条竖直的拼合线 |
| 扩展口外框下方 `under_port_frame` | 修正版在外框正下方有一条很淡、横贯整个画面的水平分界，在 R 行（弯面起点）附近；上游的外框下是连续的渐变 |
| 批准相机 `approved_camera` | 正面整机修正前后看不出差别（正面外壳没有改动） |

**主人决定（2026-11-28）：贴图重新烘焙。**
- 修正后的外壳不再靠逐条缝改 UV 映射，而是从上游外壳和上游贴图，把贴图重新烘焙到修正后外壳的 UV 上。
- 法线贴图按新几何重新烘焙，弯面上不再带上游手绘的圆角渐变。
- 烘焙结果是新的版本化资源 `shell_textures`，进入第 6 节的版本配置。
- 上游贴图文件保持不变。所有部件共用一张 2048² 图集，新图集只改外壳 UV 岛上的像素，另外 15 个部件的像素不变。

调研结论（R2，2026-11-28；全文在 `build/handoff/20261128/R2_rebake_survey.md`）：
- **不能按空间位置烘焙**（例如 Cycles Selected to Active）。开孔上移了 5.3 mm，装饰圈、外框和合模线也都挪过位置；按空间位置烘焙会把这些特征放回旧处。
- **按对应关系转移**：以修正后外壳现有的 UV 为来源（`UV_src`），因为它记录了主人认可的各特征位置；烘焙到新的、互不重叠、无镜像的 UV（`UV_new`）上，留边至少 16 px。
  - 颜色类贴图用 Emission 着色器直接读取后烘焙。
  - 法线贴图在切线空间里重新表达。弯面区域转成表面梯度后做高通，只保留合模线这类窄细节，去掉画上去的大范围圆角，再用 RNM 合成。
- **各渲染器的差异**：
  - MuJoCo 的经典渲染器只用颜色贴图，忽略法线贴图；
  - SAPIEN 的光线追踪着色器忽略 TANGENT.w，所以不能有镜像的 UV 岛；
  - Isaac 怎样构建切线没有文档。

  所以要在四个渲染器里看起来一致的特征，只能放进几何或颜色贴图。
- **验证**：
  - 往返测试：用上游外壳和原 UV 跑同一流程，必须复现上游贴图；
  - 空烘焙：平法线输入应得到均匀的 (0.5, 0.5, 1)；
  - 外壳以外的像素逐字节不变；
  - 跨渲染器做 FLIP 对比。
- **原型**：Codex D 会话；裁定 D-1 已把方法从空间烘焙改为对应关系转移。

## 11. 待主人决定的事项

1. **工具链问题**：B1–B4 是现有维护链本身的问题，与修正无关。是否在阶段 2 先修复，并在修复后用上游原版 GLB 复现已审查的产物，作为基线？可复现的判据也需要主人定：逐位相同，还是按容差比较。
2. ~~碰撞网格基底~~：已定（2026-11-28）。改为只依赖直接输入的自动算法，不用来源面映射；调研和试验完成后给出方案再定。
3. ~~新版本的采用方式~~：已定（2026-11-28）。条目不存在或为空时用最新版本，写了版本号就固定用该版本。
4. ~~外观问题~~：已定（2026-11-28），贴图重新烘焙，先调研再给方案。

## 12. 任务清单（2026-11-28 记录，按主人要求不丢任务）

| # | 任务 | 状态 |
|---|---|---|
| T1 | 碰撞网格基底自动生成方法调研：自交修复、开口封闭判据、装饰去除、偏差控制、许可证 | 完成（R1，见 F4 与 `build/handoff/20261128/R1_collision_survey.md`） |
| T2 | 贴图重新烘焙方法调研：转移与烘焙、切线空间一致性、只改外壳 UV 岛、多渲染器一致、许可证 | 完成（R2，见第 10 节） |
| T3 | 节点上的可行性试验：用现成工具处理新外壳，检查闭合、流形、无自交，量出与外观网格的偏差 | 完成。只用 MIT 代码的 P1e（P1d 加上焊接后先量化到输出精度）在两套输入的 17 个组件上全部通过；Claude 用 PyMeshLab 独立复查，自交 0、凸包包含（10 µm）全部通过 |
| T4 | 碰撞网格基底自动生成器入库 | E-1/E-2 完成（P3 版，Claude 复核：只用分支内容即可复用全部版本，两条链构建、测试通过）；E-3 进行中：改用 MIT 的 P1e，移除 GPL 工具 |
| T5 | 贴图重新烘焙的生产化 | D 的原型（V2：外壳单独一套贴图，按对应关系转移）通过了 R0/R1 以及外壳以外零改动的检查。剩下的三处瑕疵来自修正阶段的法线，交给 C3。生产化要等 C3；构建链需要支持多材质 |
| T6 | 资源版本配置 `resource_versions.json` 和版本目录的实现与迁移（第 6 节） | 完成（Codex B/B2，`task/chain-refactor` 3a77521，Claude 复核 G1 逐字节相同、回归通过；按指纹跨日期复用） |
| T7 | 门禁清理（5.0）和 B1–B4 修复；修复后用上游原版复现已审查产物作为基线 | 完成（Codex B）；B3 的根因修复（读全部图元）在 T4 的生成器里 |
| T8 | 修正步骤模块化：`apply_round_in_approved_blend.py` 迁入 `src/…/builders/`，在 Blender 4.5.9 中运行，修正数据写入证据记录 | 完成（Codex C/C2，`task/shell-correction-stage` fe01f6f，修正版 `2026-11-28-d7b0fe66`；Claude 复核：开放边 160 与上游相同，分叉边界顶点 0，表面位移不超过 5.6e-6 mm） |
| T9 | CoACD 自动生成节点，以及审查输出与版本目录的对接（F5、第 6 节） | 完成（Codex B 节点 + E-1 实跑：修正版外壳 108 个凸包，上游 98 个，包含检查通过） |
| T10 | Isaac：在 AppLauncher 里生成 USD | 待阶段 2 开工 |
| T11 | 测试与 26 例验收，与基线逐例对比（第 8 节） | 完成，见 T16 和 T17 |
| T12 | 夹具 STL 从修正步骤的输出导出（第 9 节） | 已从 d7b0fe66 导出：`<owner-local>/controller_mesh_iter/stl_20261128/c3/` |
| T13 | 修正版正视图交主人做几何一致性确认；Cycles 与原生渲染对比 | 完成：主人 2026-11-29 审阅通过 R7（重新烘焙的修正版链） |
| T14 | 修正版外壳在 Cycles 下的外观问题（第 10 节）由 T5 的烘焙解决后复查 | D 已查明：握把楔形亮区、矩形边界、分模线下的斜带都出在修正阶段的法线上（不是贴图），C3 进行中 |
| T15 | CoACD 凸包包含的稳健性 | A-6 查明：CoACD 1.0.14 计算凸包时把坐标量化为每轴 10,216 级（所以正式版本的偏差贴近 10 µm），而且没有最终的包含检查。Claude 决定采用 H1：把漏掉的顶点并入距离最近的凸包后重算凸包，再复查。H1 只修好了存档的失败案例（一个凸包外扩 0.40 mm），34 组正式数据逐字节不变。H2（逐三角形证明覆盖）要改 23 组、单个凸包最多外扩 22 mm，不作默认。“整个表面连续覆盖”的保证暂不采用，作为局限记录。H1 由 E-6 移入凸包生成阶段 |
| T16 | 26 例冻结接触验收（T11 的实际执行） | 已完成（E-7）：RoboTwin 1 ms 与 MuJoCo 在原 v0.4.3 资源、上游新链、修正版新链（不含重新烘焙）上均为 25/26（仅 Pair 失败），逐例无变化。质量改由自动生成的碰撞网格体积推导：摇杆 −2.7%/−3.6%、扳机 +6.0%、B −1.4%，所有锥形稳态角约 −0.002°，RoboTwin 附带的锥形检查右摇杆 +Y 记为 5/6（22.89846° < 22.9°）。负责人 2026-11-29 回复“接受” |
| T17 | R7 设为默认配置并合入 main | 主人 2026-11-29 批准。默认固定修正源 `2026-11-29-cc244bab`、外壳贴图 `2026-11-29-0af89466` 及其下游各版本。交互验收与原资源逐例一致，只有 RoboTwin 1 ms 摇杆圆锥为 5/6（主人接受按几何推算的质量后的结果）。测试改为按所选版本的结构检查，2026-10-16 外观快照的审阅记录单独钉住 |
| T18 | 已发布版本中的本机路径脱敏 | 合并前检查发现 13 个版本文件写有本机路径（修正数据 evidence 里的更新日志路径、build.log 里的 Blender 安装路径）。主人 2026-11-29 选择就地脱敏、保留版本号：在未推送的分支历史里替换为 `<owner-local>` 与 `<blender-root>`，并同步更新记录的 sha256；几何、贴图、碰撞字节不变。这些修正源版本记录的指纹是按脱敏前的原文计算的，以后重新构建修正源会得到新版本号（日志脱敏的代码改动本身也会导致这一点）。代码已改为不再写入此类路径，`tests/infrastructure/test_asset_text_portability.py` 会检查 |
