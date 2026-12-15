"""动作库：`action_library/*.json` 的枚举、读取与保存（动作屏播放的数据源）。

文件是动作轨迹载荷（`{target_ids, points:[{time_from_start_ms,
motor_id, position, velocity, torque|effort}]}`）。本模块只管文件层；播放入口
位于前端 `components/ActionLibraryPanel.vue`，经 `core/playback.ts` 调用 BFF 的
`/api/playback/*`，通过受监督的主机控制路径执行。

工作区读写统一使用源码 `action_library/`，与 BVH 目录同步；
独立部署或自定义 web_root 使用其兄弟目录 `action_library/`。
"""

import json
import os
import re
import stat
import uuid
from pathlib import Path

# 文件名白名单：仅允许单层、非隐藏的 JSON 文件名。
_NAME_RE = re.compile(r"[A-Za-z0-9_][A-Za-z0-9_.\-]{0,63}\.json$")
_MAX_TEXT_BYTES = 8 * 1024 * 1024
_MAX_BVH_BYTES = 20 * 1024 * 1024


def actions_directory(web_root: str) -> Path:
    """工作区安装优先使用源码动作库；独立部署使用安装动作库。"""
    package = Path(web_root).absolute().parent
    # colcon 支持 isolated install 与 merge install 两种布局。
    if package.name == 'web_host' and package.parent.name == 'share':
        prefix = package.parent.parent
        if prefix.name == 'web_host':
            prefix = prefix.parent
        if prefix.name == 'install':
            source = prefix.parent / 'src' / 'web_host' / 'action_library'
            if (source.parent / 'package.xml').is_file() and source.is_dir():
                return source
    return Path(web_root).parent / "action_library"


def bvh_directory(web_root: str) -> Path:
    """BVH 与 JSON 共用同一个动作库目录。"""
    return actions_directory(web_root)


def _checked_path(directory: Path, name) -> Path:
    # 不 resolve：symlink-install 的内置动作允许指向源码目录。
    if not isinstance(name, str) or not _NAME_RE.fullmatch(name):
        raise ValueError("非法动作文件名（单层、字母数字._-、以 .json 结尾）")
    return directory / name


def _checked_bvh_path(directory: Path, name) -> Path:
    if (
        not isinstance(name, str)
        or not name
        or name != Path(name).name
        or name.startswith(".")
        or "\\" in name
        or "\0" in name
        or not name.isprintable()
        or len(name.encode("utf-8")) > 255
        or Path(name).suffix.lower() not in (".bvh", ".bhv")
    ):
        raise ValueError("非法 BVH 文件名（须为单层、可显示的 .bvh/.bhv 文件名）")
    return directory / name


def action_summary(document) -> dict:
    """动作轨迹载荷 → 列表用摘要；不是该格式就抛 ValueError。"""
    if not isinstance(document, dict):
        raise ValueError("不是 JSON 对象")
    ids = document.get("target_ids")
    points = document.get("points")
    if (not isinstance(ids, list) or not ids
            or not isinstance(points, list) or not points):
        raise ValueError("不是 MotorTrajectory 载荷（缺 target_ids/points）")
    times = []
    for point in points:
        if not isinstance(point, dict) or "time_from_start_ms" not in point:
            raise ValueError("路点缺 time_from_start_ms")
        value = point["time_from_start_ms"]
        if type(value) is not int or not 0 <= value <= 0xFFFFFFFF:
            raise ValueError("路点时间必须为 uint32 整数")
        times.append(value)
    if any(type(motor_id) is not int or not 0 <= motor_id <= 0xFFFF for motor_id in ids):
        raise ValueError("电机编号必须为 uint16 整数")
    return {
        "target_ids": ids,
        "target_count": len(ids),
        "point_count": len(points),
        "duration_ms": max(times) - min(times),
    }


def list_actions(web_root: str) -> list[dict]:
    """枚举动作库并附摘要；解析失败的文件保留条目并携带 error。"""
    directory = actions_directory(web_root)
    if not directory.is_dir():
        return []
    actions = []
    for path in sorted(directory.glob("*.json")):
        entry = {"name": path.name}
        try:
            entry.update(action_summary(json.loads(path.read_text(encoding="utf-8"))))
        except (UnicodeDecodeError, json.JSONDecodeError, ValueError,
                OSError) as exc:
            entry["error"] = str(exc)
        actions.append(entry)
    return actions


def read_action(web_root: str, name) -> str:
    """读取动作文件原文（保留原格式，供前端解析）。"""
    path = _checked_path(actions_directory(web_root), name)
    if not path.is_file():
        raise FileNotFoundError(name)
    return path.read_text(encoding="utf-8")


def save_action(web_root: str, name, text, overwrite: bool = False) -> dict:
    """导入动作到动作库（校验 JSON 与载荷格式）；同名需显式 overwrite。"""
    if not isinstance(text, str) or not text.strip():
        raise ValueError("动作内容为空")
    if len(text.encode("utf-8")) > _MAX_TEXT_BYTES:
        raise ValueError("动作文件超过 8 MB 上限")
    summary = action_summary(json.loads(text))
    path = _checked_path(actions_directory(web_root), name)
    write_action_text(path, text, overwrite=overwrite)
    return {"name": name, **summary}


def _validate_bvh_text(text: str) -> dict:
    """基础校验 BVH 文本结构；若 bvh_broadcaster 可用则做完整解析校验。"""
    if "HIERARCHY" not in text or "MOTION" not in text:
        raise ValueError("不是有效的 BVH 文件（缺少 HIERARCHY 或 MOTION 段）")
    try:
        from bvh_broadcaster.bvh import BvhClip
    except ImportError:
        return {}
    import tempfile
    with tempfile.NamedTemporaryFile(mode="w", suffix=".bvh", encoding="utf-8", delete=True) as tmp:
        tmp.write(text)
        tmp.flush()
        clip = BvhClip.load(Path(tmp.name), preserve_names=True)
    return {
        "frames": len(clip.frames),
        "frame_time": float(clip.frame_time),
        "joint_count": sum(1 for j in clip.joints if not j.is_end),
    }


def save_bvh_action(web_root: str, name, text, overwrite: bool = False) -> dict:
    """上传/保存 BVH 文件到动作库目录；同名需显式 overwrite。"""
    if not isinstance(text, str) or not text.strip():
        raise ValueError("BVH 内容为空")
    encoded = text.encode("utf-8")
    if len(encoded) > _MAX_BVH_BYTES:
        raise ValueError("BVH 文件超过 20 MB 上限")
    path = _checked_bvh_path(actions_directory(web_root), name)
    meta = _validate_bvh_text(text)
    write_action_text(path, text, overwrite=overwrite)
    return {"name": name, "size_bytes": len(encoded), **meta}


def delete_action(web_root: str, name) -> dict:
    """从动作库删除单个 .json 或 .bvh/.bhv 文件。"""
    if not isinstance(name, str) or not name:
        raise ValueError("非法动作文件名")
    directory = actions_directory(web_root)
    suffix = Path(name).suffix.lower()
    if suffix == ".json":
        path = _checked_path(directory, name)
        kind = "json"
    elif suffix in (".bvh", ".bhv"):
        path = _checked_bvh_path(directory, name)
        kind = "bvh"
    else:
        raise ValueError("仅支持删除动作库内的 .json 或 .bvh/.bhv 文件")
    if not path.is_file():
        raise FileNotFoundError(name)
    path.unlink()
    return {"name": name, "kind": kind}


def write_action_text(path: Path, text: str, *, overwrite=False):
    """在已校验的目标路径原子发布完整动作文件。"""
    path.parent.mkdir(parents=True, exist_ok=True)
    # 覆盖仍写回 symlink-install 的源文件；暂存完成前不改动旧内容。
    destination = path.resolve() if overwrite else path
    try:
        mode = stat.S_IMODE(destination.stat().st_mode) if overwrite else None
    except FileNotFoundError:
        mode = None
    temporary = None
    try:
        candidate = destination.with_name(f".action-{uuid.uuid4().hex}")
        with candidate.open("x", encoding="utf-8") as handle:
            temporary = candidate
            if mode is not None:
                os.fchmod(handle.fileno(), mode)
            handle.write(text)
            handle.flush()
            os.fsync(handle.fileno())
        if overwrite:
            os.replace(temporary, destination)
        else:
            # 完整文件以硬链接发布，目标已存在时原子拒绝，不能先检查再覆盖。
            os.link(temporary, destination)
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)
