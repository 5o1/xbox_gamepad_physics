# RoboTwin / SAPIEN 的 ABXY 内嵌字母

Xbox One S 的可选着色器包仅支持 Linux x86-64 上的 SAPIEN
`3.1.0.dev0+concon.physx5.11.a6`，适用于 CPython 3.11 和 3.12。
同一场景可以同时放置普通相机和启用内嵌字母的相机。调用方负责相机、灯光和渲染设置。

## 相机用法

先在场景中加载手柄，然后使用专属目录创建相机。将相机加入手柄所在场景后，
在第一次拍摄前绑定。

```python
import sapien
from xbox_gamepad_physics.robotwin.cap_letters import bind_cap_letters, shader_directory

kind = "rt"  # 光栅化用 "default"
camera = sapien.render.RenderCameraComponent(1280, 720, str(shader_directory(kind)))
camera.set_fovy(0.6981317, compute_x=True)
camera.near = 0.001
camera.far = 10
mount = sapien.Entity()
mount.add_component(camera)
scene.add_entity(mount)
bind_cap_letters(camera, pad, kind=kind)
```

每次绑定对应一个手柄。构造相机所用的目录和绑定时的 `kind` 必须一致。
相机移出场景再加入后，需要重新绑定。手柄移出并重新加入时，场景内的形状 ID
也会重新分配，需要重新绑定。

参考渲染示例可用 `--set params.cap_letters=rt` 启用。也支持
`--set params.cap_letters=default`。

## 资源和错误

在已准备好输入资源的环境中，`shader_directory()` 按需准备
`robotwin_cap_letters` 节点。也可以事先运行
`xbox-gamepad-physics build-resources --target robotwin_cap_letters --offline`。
节点从 `visual_meshbase` 生成字母遮罩、逐纹素深度和 UV 分界，并复制 wheel 中
对应版本的模板。光栅和 RT 共用紧凑的二维层次包围盒数据。着色器通过三角形恢复每个
纹素的顶面，并从相机取得厚度。成品目录位于
`robotwin/xbox_one_s/cap_letters/shader_packs/<sapien-version>/`。
资源根可能是只读的（例如共享的已构建根）。需要在包的基础上追加或修改着色器时，
请只复制文件内容到自己的目录（例如 `shutil.copytree(..., copy_function=shutil.copyfile)`），
并为副本设置可写权限；不要原地修改成品目录。

`CapLetterPackError` 会报告不支持的 SAPIEN 版本、缺失的着色器和哈希不一致的文件。
无效的 `kind`、不同场景中的相机和手柄，以及缺失、重复或无效的形状 ID 会触发
`ValueError`。

## 渲染边界

字母顶面取自原模型的朝外三角形，沿按压轴向下延伸 **2.0 mm**。从外壳首次命中处沿直线
步进，在字母体内的首个交点做二分细化。顶面保留原有的哑光响应，侧壁法线来自遮罩梯度，
亮度由环境照明和外壳的菲涅耳项决定。光线越过字母底部或没有命中字母时，仍显示原有
深色底座和内部。外壳的反射、透射和高光保持在字母前方。RT 的最小光线距离仍是 1 mm。

厚度证据见 [ABXY 字母厚度记录](../references/xbox_one_s_abxy_letter_thickness.json)。
2026-12-02，所有者给出 2–3 mm 的估计，并从 2.0、2.5、3.0 mm 的对照图中选中
2.0 mm。该范围是所有者的估计。此值只控制渲染。上游 4.2–7.5 mm 的字母挤出厚度
不用于生成浮雕，也不改变物理模型或碰撞体。

光栅相机的 G-buffer 隐藏原字母三角形，阴影贴图仍包含原三角形。
RT 相机及其阴影光线在 any-hit 阶段跳过原字母。该选项属于软件渲染。
RT 的 OIDN 降噪可能使启用着色器包的图像中其他物体的像素发生变化。SAPIEN a6 的
GPU 相机组只支持光栅模式。大角度侧视时，RT 外壳高光仍可能遮挡笔画，浮雕步进也会
显著增加近景 RT 渲染时间。

R-8 平面字母对照曾观察到同一启用着色器包的 RT 图像中，其他物体的像素通道变化
最高为 5/255。该数值对应旧渲染实现。当前浮雕实现的限制见上文。
