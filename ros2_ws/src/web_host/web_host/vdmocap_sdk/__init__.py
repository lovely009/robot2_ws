"""Cross-platform VDMocap DataRead SDK wrapper (Linux x86_64/arm64 & Windows x64)."""

from __future__ import annotations

from collections import namedtuple
import ctypes
from ctypes import (
    POINTER,
    Structure,
    byref,
    c_bool,
    c_char_p,
    c_float,
    c_int,
    c_ubyte,
    c_uint,
    c_ushort,
    create_string_buffer,
    pointer,
)
from pathlib import Path
import platform
import re
import threading
from time import sleep

BUNDLED_SDK_DIR = Path(__file__).resolve().parent

LENGTH_BODY = 23
LENGTH_HAND = 20
LENGTH_FACE = 52
BROADCAST_MAX_NUM = 20
UPDATEID_MAX_ID = 10

NAMES_JOINT_BODY = [
    'Hips',
    'RightUpperLeg',
    'RightLowerLeg',
    'RightFoot',
    'RightToe',
    'LeftUpperLeg',
    'LeftLowerLeg',
    'LeftFoot',
    'LeftToe',
    'Spine',
    'Spine1',
    'Spine2',
    'Spine3',
    'Neck',
    'Head',
    'RightShoulder',
    'RightUpperArm',
    'RightLowerArm',
    'RightHand',
    'LeftShoulder',
    'LeftUpperArm',
    'LeftLowerArm',
    'LeftHand',
]

NAMES_JOINT_HAND_RIGHT = [
    'RightHand',
    'RightThumbFinger',
    'RightThumbFinger1',
    'RightThumbFinger2',
    'RightIndexFinger',
    'RightIndexFinger1',
    'RightIndexFinger2',
    'RightIndexFinger3',
    'RightMiddleFinger',
    'RightMiddleFinger1',
    'RightMiddleFinger2',
    'RightMiddleFinger3',
    'RightRingFinger',
    'RightRingFinger1',
    'RightRingFinger2',
    'RightRingFinger3',
    'RightPinkyFinger',
    'RightPinkyFinger1',
    'RightPinkyFinger2',
    'RightPinkyFinger3',
]

NAMES_JOINT_HAND_LEFT = [
    'LeftHand',
    'LeftThumbFinger',
    'LeftThumbFinger1',
    'LeftThumbFinger2',
    'LeftIndexFinger',
    'LeftIndexFinger1',
    'LeftIndexFinger2',
    'LeftIndexFinger3',
    'LeftMiddleFinger',
    'LeftMiddleFinger1',
    'LeftMiddleFinger2',
    'LeftMiddleFinger3',
    'LeftRingFinger',
    'LeftRingFinger1',
    'LeftRingFinger2',
    'LeftRingFinger3',
    'LeftPinkyFinger',
    'LeftPinkyFinger1',
    'LeftPinkyFinger2',
    'LeftPinkyFinger3',
]

# Vendor geographic-frame (WS_Geo, Z-up, meters) initial T-pose skeleton.
INITIAL_POSITION_BODY = [
    [0, 0, 1.022],
    [0.074, 0, 1.002],
    [0.097, 0, 0.593],
    [0.104, 0, 0.111],
    [0.114, 0.159, 0.005],
    [-0.074, 0, 1.002],
    [-0.097, 0.001, 0.593],
    [-0.104, 0, 0.111],
    [-0.114, 0.158, 0.004],
    [0, 0.033, 1.123],
    [0, 0.03, 1.246],
    [0, 0.014, 1.362],
    [0, -0.048, 1.475],
    [0, -0.048, 1.549],
    [0, -0.016, 1.682],
    [0.071, -0.061, 1.526],
    [0.178, -0.061, 1.526],
    [0.421, -0.061, 1.526],
    [0.682, -0.061, 1.526],
    [-0.071, -0.061, 1.526],
    [-0.178, -0.061, 1.526],
    [-0.421, -0.061, 1.526],
    [-0.682, -0.061, 1.526],
]

INITIAL_POSITION_HAND_RIGHT = [
    [0.682, -0.061, 1.526],
    [0.71, -0.024, 1.526],
    [0.728, -0.008, 1.526],
    [0.755, 0.013, 1.526],
    [0.707, -0.05, 1.526],
    [0.761, -0.024, 1.525],
    [0.812, -0.023, 1.525],
    [0.837, -0.022, 1.525],
    [0.709, -0.058, 1.526],
    [0.764, -0.046, 1.528],
    [0.816, -0.046, 1.528],
    [0.845, -0.046, 1.528],
    [0.709, -0.064, 1.526],
    [0.761, -0.069, 1.527],
    [0.812, -0.069, 1.527],
    [0.835, -0.069, 1.527],
    [0.708, -0.072, 1.526],
    [0.755, -0.089, 1.522],
    [0.791, -0.089, 1.522],
    [0.81, -0.089, 1.522],
]

INITIAL_POSITION_HAND_LEFT = [
    [-0.682, -0.061, 1.526],
    [-0.71, -0.024, 1.526],
    [-0.728, -0.008, 1.526],
    [-0.755, 0.013, 1.526],
    [-0.707, -0.05, 1.526],
    [-0.761, -0.024, 1.525],
    [-0.812, -0.023, 1.525],
    [-0.837, -0.022, 1.525],
    [-0.709, -0.058, 1.526],
    [-0.764, -0.046, 1.528],
    [-0.816, -0.046, 1.528],
    [-0.845, -0.046, 1.528],
    [-0.709, -0.064, 1.526],
    [-0.761, -0.069, 1.527],
    [-0.812, -0.069, 1.527],
    [-0.835, -0.069, 1.527],
    [-0.708, -0.072, 1.526],
    [-0.755, -0.089, 1.522],
    [-0.791, -0.089, 1.522],
    [-0.81, -0.089, 1.522],
]

SensorState = namedtuple('SensorState', [
    'SS_NONE',
    'SS_Well',
    'SS_NoData',
    'SS_UnReady',
    'SS_BadMag',
])._make(range(5))

WorldSpace = namedtuple('WorldSpace', [
    'WS_Geo',
    'WS_Unity',
    'WS_UE4',
])(0, 1, 2)


class MocapData(Structure):
    _fields_ = [
        ('isUpdate', c_bool),
        ('frameIndex', c_uint),
        ('frequency', c_int),
        ('nsResult', c_int),
        ('sensorState_body', c_int * LENGTH_BODY),
        ('position_body', c_float * 3 * LENGTH_BODY),
        ('quaternion_body', c_float * 4 * LENGTH_BODY),
        ('gyr_body', c_float * 3 * LENGTH_BODY),
        ('acc_body', c_float * 3 * LENGTH_BODY),
        ('velocity_body', c_float * 3 * LENGTH_BODY),
        ('sensorState_rHand', c_int * LENGTH_HAND),
        ('position_rHand', c_float * 3 * LENGTH_HAND),
        ('quaternion_rHand', c_float * 4 * LENGTH_HAND),
        ('gyr_rHand', c_float * 3 * LENGTH_HAND),
        ('acc_rHand', c_float * 3 * LENGTH_HAND),
        ('velocity_rHand', c_float * 3 * LENGTH_HAND),
        ('sensorState_lHand', c_int * LENGTH_HAND),
        ('position_lHand', c_float * 3 * LENGTH_HAND),
        ('quaternion_lHand', c_float * 4 * LENGTH_HAND),
        ('gyr_lHand', c_float * 3 * LENGTH_HAND),
        ('acc_lHand', c_float * 3 * LENGTH_HAND),
        ('velocity_lHand', c_float * 3 * LENGTH_HAND),
        ('isUseFaceBlendShapesARKit', c_bool),
        ('isUseFaceBlendShapesAudio', c_bool),
        ('faceBlendShapesARKit', c_float * LENGTH_FACE),
        ('faceBlendShapesAudio', c_float * 26),
        ('localQuat_RightEyeball', c_float * 4),
        ('localQuat_LeftEyeball', c_float * 4),
        ('gestureResultL', c_int),
        ('gestureResultR', c_int),
    ]


class Version(Structure):
    _fields_ = [
        ('Project_Name', c_ubyte * 26),
        ('Author_Organization', c_ubyte * 128),
        ('Author_Domain', c_ubyte * 26),
        ('Author_Maintainer', c_ubyte * 26),
        ('Version', c_ubyte * 26),
        ('Version_Major', c_ubyte),
        ('Version_Minor', c_ubyte),
        ('Version_Patch', c_ubyte),
    ]


def _normalize_system(system: str | None) -> str:
    raw = (platform.system() if system is None else system).strip().lower()
    if raw.startswith('linux'):
        return 'linux'
    if raw.startswith('win'):
        return 'windows'
    if raw in ('darwin', 'macos'):
        return 'darwin'
    return raw


def _normalize_machine(machine: str | None) -> str:
    raw = (platform.machine() if machine is None else machine).strip().lower()
    if raw in ('x86_64', 'amd64', 'x64'):
        return 'x86_64'
    if raw in ('aarch64', 'arm64'):
        return 'arm64'
    return raw


def _detect_glibc_version() -> tuple[int, int] | None:
    lib, ver = platform.libc_ver()
    if lib.lower() != 'glibc' or not ver:
        return None
    m = re.match(r'^(\d+)\.(\d+)', ver.strip())
    if not m:
        return None
    return int(m.group(1)), int(m.group(2))


def _relative_candidates(
    norm_sys: str,
    norm_arch: str,
    glibc_version: tuple[int, int] | None,
) -> list[str]:
    if norm_sys == 'linux' and norm_arch == 'arm64':
        return [
            'libs/linux_arm64/libVDMocapSDK_DataReadArm64.so',
            'linux_arm64/libVDMocapSDK_DataReadArm64.so',
            'SDK/Linux SDK/ubuntu_22_04_arm64/libVDMocapSDK_DataReadArm64.so',
            'SDK/Linux SDK/ubuntu_20_04_arm64/libVDMocapSDK_DataReadArm64.so',
            'Linux SDK/ubuntu_22_04_arm64/libVDMocapSDK_DataReadArm64.so',
            'Linux SDK/ubuntu_20_04_arm64/libVDMocapSDK_DataReadArm64.so',
            'libVDMocapSDK_DataReadArm64.so',
            'libVDMocapSDK_DataRead.so',
        ]
    if norm_sys == 'linux' and norm_arch == 'x86_64':
        prefer_234 = glibc_version is None or glibc_version >= (2, 34)
        tiers = (
            [('linux_x86_64_glibc234', 'ubuntu_22_04_x64'), ('linux_x86_64_glibc229', 'ubuntu_20_04_x64')]
            if prefer_234
            else [('linux_x86_64_glibc229', 'ubuntu_20_04_x64'), ('linux_x86_64_glibc234', 'ubuntu_22_04_x64')]
        )
        out: list[str] = []
        for bundled_sub, vendor_sub in tiers:
            out.extend([
                f'libs/{bundled_sub}/libVDMocapSDK_DataRead.so',
                f'{bundled_sub}/libVDMocapSDK_DataRead.so',
                f'SDK/Linux SDK/{vendor_sub}/libVDMocapSDK_DataRead.so',
                f'Linux SDK/{vendor_sub}/libVDMocapSDK_DataRead.so',
            ])
        out.append('libVDMocapSDK_DataRead.so')
        return out
    if norm_sys == 'windows' and norm_arch == 'x86_64':
        return [
            'libs/windows_x64/VDMocapSDK_DataRead.dll',
            'windows_x64/VDMocapSDK_DataRead.dll',
            'SDK/Windows SDK/VDMocapSDK_DataRead.dll',
            'Windows SDK/VDMocapSDK_DataRead.dll',
            'VDMocapSDK_DataRead.dll',
        ]
    return []


def resolve_library_candidates(
    sdk_dir: str | Path | None = None,
    *,
    system: str | None = None,
    machine: str | None = None,
    glibc_version: tuple[int, int] | None = None,
) -> list[Path]:
    """Return ordered existing native SDK library paths for the target OS/arch/glibc."""
    norm_sys = _normalize_system(system)
    norm_arch = _normalize_machine(machine)
    eff_glibc = _detect_glibc_version() if (glibc_version is None and norm_sys == 'linux') else glibc_version

    root = BUNDLED_SDK_DIR if sdk_dir is None else Path(sdk_dir)
    if root.is_file():
        return [root.resolve()]

    rels = _relative_candidates(norm_sys, norm_arch, eff_glibc)
    if not rels:
        return []

    found: list[Path] = []
    seen: set[Path] = set()
    for rel in rels:
        cand = root / rel
        if cand.is_file():
            resolved = cand.resolve()
            if resolved not in seen:
                seen.add(resolved)
                found.append(resolved)
    return found


_BODY_ARR = c_float * 3 * LENGTH_BODY
_HAND_ARR = c_float * 3 * LENGTH_HAND


def _encode_ip(ip: str):
    return create_string_buffer(str(ip).encode('ascii'), 30)


class VDMocapDataRead:
    """Thread-safe ctypes binding around libVDMocapSDK_DataRead(.so/.dll)."""

    MocapData = MocapData
    Version = Version
    SensorState = SensorState
    WorldSpace = WorldSpace

    def __init__(self, library_path: Path):
        self.library_path = Path(library_path).resolve()
        self._lib = ctypes.CDLL(str(self.library_path))
        self._configure_signatures()

    def _configure_signatures(self) -> None:
        lib = self._lib
        lib.GetVersionInfo.argtypes = [POINTER(Version)]
        lib.GetVersionInfo.restype = None

        lib.UdpOpen.argtypes = [c_int, c_ushort]
        lib.UdpOpen.restype = c_bool

        lib.UdpClose.argtypes = [c_int]
        lib.UdpClose.restype = None

        lib.UdpIsOpen.argtypes = [c_int]
        lib.UdpIsOpen.restype = c_bool

        lib.UdpRemove.argtypes = [c_int, c_char_p, c_ushort]
        lib.UdpRemove.restype = c_bool

        lib.UdpSendRequestConnect.argtypes = [c_int, c_char_p, c_ushort]
        lib.UdpSendRequestConnect.restype = c_bool

        lib.UdpSetPositionInInitialTpose.argtypes = [
            c_int, c_char_p, c_ushort, c_int, _BODY_ARR, _HAND_ARR, _HAND_ARR,
        ]
        lib.UdpSetPositionInInitialTpose.restype = c_bool

        lib.UdpGetRecvInitialTposePosition.argtypes = [
            c_int, c_char_p, c_ushort, c_int, _BODY_ARR, _HAND_ARR, _HAND_ARR,
        ]
        lib.UdpGetRecvInitialTposePosition.restype = c_bool

        lib.UdpRecvMocapData.argtypes = [c_int, c_char_p, c_ushort, POINTER(MocapData)]
        lib.UdpRecvMocapData.restype = c_bool

    def get_version(self, ver: Version) -> None:
        self._lib.GetVersionInfo(byref(ver))

    def udp_open(self, index: int, port: int) -> bool:
        res = self._lib.UdpOpen(c_int(index), c_ushort(port))
        sleep(0.1)
        return bool(res)

    def udp_close(self, index: int) -> None:
        sleep(0.1)
        self._lib.UdpClose(c_int(index))

    def udp_is_open(self, index: int) -> bool:
        return bool(self._lib.UdpIsOpen(c_int(index)))

    def udp_remove(self, index: int, ip: str, port: int) -> bool:
        return bool(self._lib.UdpRemove(c_int(index), _encode_ip(ip), c_ushort(port)))

    def udp_send_request_connect(self, index: int, ip: str, port: int) -> bool:
        res = self._lib.UdpSendRequestConnect(c_int(index), _encode_ip(ip), c_ushort(port))
        sleep(0.1)
        return bool(res)

    def udp_set_position_in_initial_tpose(self, index, ip, port, ws, body, r_hand, l_hand) -> bool:
        c_body = _BODY_ARR()
        c_rhand = _HAND_ARR()
        c_lhand = _HAND_ARR()
        for i in range(min(LENGTH_BODY, len(body))):
            for j in range(3):
                c_body[i][j] = c_float(body[i][j])
        for i in range(min(LENGTH_HAND, len(r_hand))):
            for j in range(3):
                c_rhand[i][j] = c_float(r_hand[i][j])
        for i in range(min(LENGTH_HAND, len(l_hand))):
            for j in range(3):
                c_lhand[i][j] = c_float(l_hand[i][j])
        return bool(
            self._lib.UdpSetPositionInInitialTpose(
                c_int(index), _encode_ip(ip), c_ushort(port), c_int(ws), c_body, c_rhand, c_lhand,
            )
        )

    def udp_get_recv_initial_tpose_position(self, index, ip, port, ws, body, r_hand, l_hand) -> bool:
        c_body = _BODY_ARR()
        c_rhand = _HAND_ARR()
        c_lhand = _HAND_ARR()
        res = self._lib.UdpGetRecvInitialTposePosition(
            c_int(index), _encode_ip(ip), c_ushort(port), c_int(ws), c_body, c_rhand, c_lhand,
        )
        sleep(0.1)
        for i in range(min(LENGTH_BODY, len(body))):
            for j in range(3):
                body[i][j] = float(c_body[i][j])
        for i in range(min(LENGTH_HAND, len(r_hand))):
            for j in range(3):
                r_hand[i][j] = float(c_rhand[i][j])
        for i in range(min(LENGTH_HAND, len(l_hand))):
            for j in range(3):
                l_hand[i][j] = float(c_lhand[i][j])
        return bool(res)

    def udp_recv_mocap_data(self, index: int, ip: str, port: int, mocap_data: MocapData) -> bool:
        return bool(
            self._lib.UdpRecvMocapData(
                c_int(index), _encode_ip(ip), c_ushort(port), pointer(mocap_data),
            )
        )


_SDK_CACHE_LOCK = threading.Lock()
_SDK_CACHE: dict[Path, VDMocapDataRead] = {}


def load_sdk(
    sdk_dir: str | Path | None = None,
    *,
    system: str | None = None,
    machine: str | None = None,
    glibc_version: tuple[int, int] | None = None,
) -> VDMocapDataRead:
    """Resolve and load the platform-matched VDMocap DataRead native library."""
    norm_sys = _normalize_system(system)
    norm_arch = _normalize_machine(machine)
    candidates = resolve_library_candidates(
        sdk_dir, system=system, machine=machine, glibc_version=glibc_version,
    )
    if not candidates:
        target = BUNDLED_SDK_DIR if sdk_dir is None else Path(sdk_dir)
        raise OSError(
            f'未找到适配当前平台 ({norm_sys}/{norm_arch}) 的 VDMocap SDK 动态库（搜索目录: {target}；'
            '支持 Linux x86_64、Linux arm64/aarch64 与 Windows x64）'
        )
    errors: list[str] = []
    for lib_path in candidates:
        with _SDK_CACHE_LOCK:
            cached = _SDK_CACHE.get(lib_path)
        if cached is not None:
            return cached
        try:
            instance = VDMocapDataRead(lib_path)
        except OSError as exc:
            errors.append(f'{lib_path}: {exc}')
            continue
        with _SDK_CACHE_LOCK:
            return _SDK_CACHE.setdefault(lib_path, instance)
    raise OSError(
        f'加载 VDMocap SDK 动态库失败 ({norm_sys}/{norm_arch})：' + '；'.join(errors)
    )
