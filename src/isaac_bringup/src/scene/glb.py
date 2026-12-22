"""Convert self-contained GLBs to reusable USD assets inside Isaac Sim."""

import fcntl
import hashlib
import os
from pathlib import Path
import time


def _cache_dir(source):
    cache = Path(os.environ.get("XDG_CACHE_HOME") or Path.home() / ".cache").expanduser()
    with source.open("rb") as stream:
        if stream.read(4) != b"glTF":
            raise ValueError(f"Expected a binary GLB at {source}. For Git LFS assets, run git lfs pull.")
        stream.seek(0)
        digest = hashlib.file_digest(stream, "sha256")
    digest.update(os.fsencode(source))
    return cache / "rol-rm" / "glb" / digest.hexdigest()


def _convert(app, source, output, check):
    import omni.kit.app
    from omni.kit.async_engine import run_coroutine

    manager = omni.kit.app.get_app().get_extension_manager()
    if not manager.set_extension_enabled_immediate("omni.kit.asset_converter", True):
        raise RuntimeError("Isaac Sim could not enable omni.kit.asset_converter")
    import omni.kit.asset_converter as converter

    options = converter.AssetConverterContext()
    options.ignore_animations = options.ignore_camera = options.ignore_light = True
    options.create_world_as_default_root_prim = True
    options.use_meter_as_world_unit = True
    options.disabling_instancing = True
    task = converter.get_instance().create_converter_task(str(source), str(output), None, options)
    result = run_coroutine(task.wait_until_finished())
    try:
        while not result.done():
            check()
            app.update()
        if not result.result():
            raise RuntimeError(f"Cannot convert {source}: {task.get_error_message()}")
    finally:
        if not result.done():
            task.cancel()
            result.cancel()


def convert_glb(app, source: Path, stopping, deadline: float) -> Path:
    """Cache the USD and its textures together without writing into the package."""
    from pxr import Usd

    def check():
        if stopping() or not app.is_running():
            raise InterruptedError(f"Stopped while importing {source}")
        if time.monotonic() >= deadline:
            raise TimeoutError(f"Timed out importing {source}")

    check()
    source = source.resolve(strict=True)
    folder = _cache_dir(source)
    folder.mkdir(parents=True, exist_ok=True)
    model = folder / "model.usd"
    # Serialize texture extraction when two simulator processes load the same GLB.
    with (folder / "convert.lock").open("a") as lock:
        while True:
            check()
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                break
            except BlockingIOError:
                app.update()
        if model.is_file():
            return model
        pending = folder / "pending.usd"
        pending.unlink(missing_ok=True)
        _convert(app, source, pending, check)
        check()
        stage = Usd.Stage.Open(str(pending))
        if not stage or not stage.GetDefaultPrim():
            raise ValueError(f"Converted GLB has no default prim: {source}")
        pending.replace(model)
    return model
