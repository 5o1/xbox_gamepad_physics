"""V2 source-island layout, overlap isolation and deterministic packing."""


def prepare_blender(ob, work_dir, scale_mm, settings):
    from .blender import prepare_blender as prepare
    return prepare(ob, work_dir, scale_mm, settings)


def apply_blender(ob, work_dir, settings):
    from .blender import apply_blender as apply
    return apply(ob, work_dir, settings)


def run_pack(work_dir, settings, *, failure_path=None):
    from .packing import run_pack as pack
    return pack(work_dir, settings, failure_path=failure_path)
