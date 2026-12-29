import os
from pathlib import Path

PROJECT_DIR = Path(__file__).resolve().parents[1]
DATA_DIR = PROJECT_DIR / "data"
MODEL_CACHE_DIR = PROJECT_DIR / "model_cache"
POSITION_FILE = PROJECT_DIR / "position.txt"

JSON_FILE_PATHS = [
    DATA_DIR / "流行.json",
    DATA_DIR / "文化.json",
    DATA_DIR / "文学.json",
    DATA_DIR / "科技.json",
]

SERIAL_PORT = os.getenv("NFC_SERIAL_PORT", "/dev/ttyUSB1")
BAUD_RATE = int(os.getenv("NFC_BAUD_RATE", "115200"))
TIMEOUT = float(os.getenv("NFC_TIMEOUT", "1.0"))

NFC_SERIAL_PORT = SERIAL_PORT
NFC_BAUD_RATE = BAUD_RATE
NFC_TIMEOUT = TIMEOUT

MOTION_SERIAL_PORT = os.getenv("MOTION_SERIAL_PORT", "/dev/ttyUSB2")
MOTION_BAUD_RATE = int(os.getenv("MOTION_BAUD_RATE", "115200"))
MOTION_TIMEOUT = float(os.getenv("MOTION_TIMEOUT", "1.0"))

APP_MODE_ALIASES = {
    "lookup-only": "lookup_only",
    "lookup": "lookup_only",
    "query_only": "lookup_only",
    "query-only": "lookup_only",
}
APP_MODES = {"auto", "mock", "hardware", "lookup_only"}


def _has_module(module_name: str) -> bool:
    try:
        __import__(module_name)
    except ImportError:
        return False
    return True


def normalize_app_mode(mode: str | None) -> str:
    requested_mode = (mode or "auto").strip().lower()
    requested_mode = APP_MODE_ALIASES.get(requested_mode, requested_mode)
    if requested_mode not in APP_MODES:
        print(f"⚠️ 未知 APP_MODE={requested_mode}，已回退到 auto")
        return "auto"
    return requested_mode


def resolve_app_mode(mode: str | None = None) -> str:
    """解析运行模式：mock 用于 Windows 测试，hardware 用于 Linux 实机。"""
    requested_mode = normalize_app_mode(mode or os.getenv("APP_MODE", "lookup_only"))
    if requested_mode != "auto":
        return requested_mode

    hardware_deps_ready = _has_module("serial") and _has_module("rclpy")
    if os.name == "nt" or not hardware_deps_ready:
        return "mock"
    return "hardware"


APP_MODE = resolve_app_mode()

