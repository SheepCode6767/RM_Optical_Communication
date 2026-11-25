from __future__ import annotations

import json
import math
import threading
import time
import uuid
from collections import deque
from dataclasses import dataclass, field
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

import cv2
import numpy as np


PORT = 5000
WIDTH = 640
HEIGHT = 480
CAMERA_FPS = 120
STREAM_FPS = 15
STREAM_ENABLED = True
JPEG_QUALITY = 68
EXPOSURE_US = 4000
ANALOGUE_GAIN = 1.5
BRIGHTNESS_THRESHOLD = 180
OFF_BRIGHTNESS_THRESHOLD = 145
MIN_AREA = 4
FRAME_GAP_MS = 120.0
PROTOCOL_VERSION = "v4b"
PROTOCOL_V3 = "v3"
PROTOCOL_V4B = "v4b"
PROTOCOL_V5 = "v5"
PHYSICAL_SYMBOL_MS = 1000.0 / 60.0
PHASE_LIMIT_SYMBOLS = 1.25
DECODE_COMPLETION_TAIL_SYMBOLS = 1.50
TRACK_STATE_TIMEOUT_SECONDS = 0.8
TRACK_SUPPRESS_RELEASE_SECONDS = 0.15
TRACK_SUPPRESS_REFRESH_SECONDS = 5.0
MODULATION_WINDOW_SECONDS = 0.30
MODULATION_MIN_EDGES = 4
TRACK_POSITION_SLACK_PX = 12.0
TRACK_SIZE_SLACK_PX = 4.0
TRACK_SIZE_CHANGE_RATIO = 0.75
TRACK_ASPECT_LOG_LIMIT = 0.9
SETTINGS_VERSION = 5
RECOGNITION_MODE_NORMAL = "normal"
RECOGNITION_MODE_SINGLE = "single"
RECOGNITION_MODE_CONTINUOUS = "continuous"
RECOGNITION_MODES = (
    RECOGNITION_MODE_NORMAL,
    RECOGNITION_MODE_SINGLE,
    RECOGNITION_MODE_CONTINUOUS,
)
DEFAULT_TEST_REPETITIONS = 100
TEST_RESULTS_MAXLEN = 10000
EVENT_HISTORY_MAXLEN = TEST_RESULTS_MAXLEN + 64

PAYLOAD_BITS = 7
CRC_BITS = 8
V4B_SYNC = [1, 0, 1, 0, 1, 0]
V4B_END = [1, 0]
V4B_4B5B_CODES = (
    "00100",
    "00101",
    "00110",
    "01001",
    "01010",
    "01011",
    "01100",
    "01101",
    "10010",
    "10011",
    "10100",
    "10101",
    "10110",
    "11001",
    "11010",
    "11011",
)
V4B_4B5B_TO_NIBBLE = {
    code: value for value, code in enumerate(V4B_4B5B_CODES)
}
V4B_DATA_NIBBLE_COUNT = 6
V4B_DATA_SYMBOL_COUNT = len(V4B_4B5B_CODES[0]) * V4B_DATA_NIBBLE_COUNT
V4B_SYMBOL_COUNT = (
    len(V4B_SYNC) + V4B_DATA_SYMBOL_COUNT + len(V4B_END)
)
V4B_BLOCK_MS = V4B_SYMBOL_COUNT * PHYSICAL_SYMBOL_MS
V3_DATA_NIBBLE_COUNT = 4
V3_DATA_SYMBOL_COUNT = len(V4B_4B5B_CODES[0]) * V3_DATA_NIBBLE_COUNT
V3_SYMBOL_COUNT = len(V4B_SYNC) + V3_DATA_SYMBOL_COUNT + len(V4B_END)
V3_BLOCK_MS = V3_SYMBOL_COUNT * PHYSICAL_SYMBOL_MS
V4B_GF16_POLYNOMIAL = 0x13
V4B_RS_GENERATOR = (1, 3, 2)
V5_PAYLOAD_BITS = 5
V5_DATA_BITS = 16
V5_BCH_GENERATOR = 0x537
V5_PHYSICAL_MASK = 0x49F
V5_SYMBOL_COUNT = len(V4B_SYNC) + V5_DATA_BITS + len(V4B_END)
V5_BLOCK_MS = V5_SYMBOL_COUNT * PHYSICAL_SYMBOL_MS


def bch16_encode(payload: int) -> int:
    payload &= 0x1F
    remainder = payload << 10
    for bit in range(14, 9, -1):
        if remainder & (1 << bit):
            remainder ^= V5_BCH_GENERATOR << (bit - 10)
    code15 = (payload << 10) | (remainder & 0x3FF)
    return (code15 << 1) | (code15.bit_count() & 1)


V5_BCH_CODEWORDS = tuple(
    (payload, bch16_encode(payload))
    for payload in range(1 << V5_PAYLOAD_BITS)
)


def bch16_decode(physical_word: int) -> tuple[int, int] | None:
    received = (physical_word ^ V5_PHYSICAL_MASK) & 0xFFFF
    best_payload = -1
    best_distance = 17
    for payload, codeword in V5_BCH_CODEWORDS:
        distance = (received ^ codeword).bit_count()
        if distance < best_distance:
            best_payload = payload
            best_distance = distance
    if best_distance > 3:
        return None
    return best_payload, best_distance


@dataclass(frozen=True)
class ProtocolSpec:
    mode: str
    name: str
    data_nibble_count: int
    data_symbol_count: int
    symbol_count: int
    block_ms: float
    uses_rs: bool
    uses_4b5b: bool = True
    uses_bch: bool = False
    payload_bits: int = 7
    min_gap_symbols: float = 4.5
    allow_internal_gap_abort: bool = True


PROTOCOLS = {
    PROTOCOL_V3: ProtocolSpec(
        mode=PROTOCOL_V3,
        name="V3 4B5B + CRC-8",
        data_nibble_count=V3_DATA_NIBBLE_COUNT,
        data_symbol_count=V3_DATA_SYMBOL_COUNT,
        symbol_count=V3_SYMBOL_COUNT,
        block_ms=V3_BLOCK_MS,
        uses_rs=False,
    ),
    PROTOCOL_V4B: ProtocolSpec(
        mode=PROTOCOL_V4B,
        name="V4-B 4B5B + RS(6,4) + CRC-8",
        data_nibble_count=V4B_DATA_NIBBLE_COUNT,
        data_symbol_count=V4B_DATA_SYMBOL_COUNT,
        symbol_count=V4B_SYMBOL_COUNT,
        block_ms=V4B_BLOCK_MS,
        uses_rs=True,
    ),
    PROTOCOL_V5: ProtocolSpec(
        mode=PROTOCOL_V5,
        name="V5 BCH(16,5) + 原始亮灭码元",
        data_nibble_count=2,
        data_symbol_count=V5_DATA_BITS,
        symbol_count=V5_SYMBOL_COUNT,
        block_ms=V5_BLOCK_MS,
        uses_rs=False,
        uses_4b5b=False,
        uses_bch=True,
        payload_bits=V5_PAYLOAD_BITS,
        min_gap_symbols=6.5,
        allow_internal_gap_abort=False,
    ),
}


def normalize_protocol_mode(value: object) -> str:
    mode = str(value).strip().lower()
    return mode if mode in PROTOCOLS else PROTOCOL_V4B


def normalize_recognition_mode(value: object) -> str:
    mode = str(value).strip().lower()
    return mode if mode in RECOGNITION_MODES else RECOGNITION_MODE_NORMAL


DEFAULT_TUNING = {
    "camera_fps": CAMERA_FPS,
    "exposure_us": EXPOSURE_US,
    "analogue_gain": ANALOGUE_GAIN,
    "brightness_threshold": BRIGHTNESS_THRESHOLD,
    "off_brightness_threshold": OFF_BRIGHTNESS_THRESHOLD,
    "min_area": MIN_AREA,
    "frame_gap_ms": FRAME_GAP_MS,
    "stream_enabled": STREAM_ENABLED,
    "stream_fps": STREAM_FPS,
    "protocol_mode": PROTOCOL_V4B,
    "recognition_mode": RECOGNITION_MODE_NORMAL,
    "test_repetitions": DEFAULT_TEST_REPETITIONS,
    "settings_version": SETTINGS_VERSION,
}
SETTINGS_FILE = (
    Path.home() / ".config" / "pi-camera-recognizer" / "settings.json"
)


class RuntimeTuning:
    def __init__(self, path: Path = SETTINGS_FILE) -> None:
        self.path = path
        self.lock = threading.Lock()
        self.values = dict(DEFAULT_TUNING)
        self.revision = 0
        self.save_warning = ""
        self._load()

    @staticmethod
    def _validate(raw: dict[str, object]) -> tuple[dict[str, object], list[str]]:
        errors: list[str] = []
        try:
            camera_fps = int(raw["camera_fps"])
            exposure_us = int(raw["exposure_us"])
            analogue_gain = float(raw["analogue_gain"])
            brightness = int(raw["brightness_threshold"])
            off_brightness = int(raw["off_brightness_threshold"])
            min_area = int(raw["min_area"])
            frame_gap_ms = float(raw["frame_gap_ms"])
            stream_enabled = bool(raw["stream_enabled"])
            stream_fps = int(raw["stream_fps"])
            protocol_mode = normalize_protocol_mode(raw["protocol_mode"])
            recognition_mode = normalize_recognition_mode(
                raw["recognition_mode"]
            )
            test_repetitions = int(raw["test_repetitions"])
        except (KeyError, TypeError, ValueError):
            return {}, ["参数必须是数字"]

        if camera_fps != CAMERA_FPS:
            errors.append(f"当前协议只允许 {CAMERA_FPS} FPS")
        if not 1 <= brightness <= 255:
            errors.append("亮度阈值必须在 1 到 255 之间")
        if not 1 <= off_brightness <= 255:
            errors.append("灭灯亮度阈值必须在 1 到 255 之间")
        if off_brightness >= brightness:
            errors.append("灭灯亮度阈值必须小于开灯亮度阈值")
        if not 1 <= min_area <= 1_000_000:
            errors.append("最小面积必须在 1 到 1000000 之间")
        if not 0.1 <= analogue_gain <= 32.0:
            errors.append("模拟增益必须在 0.1 到 32.0 之间")
        symbol_ms = PHYSICAL_SYMBOL_MS
        if camera_fps * symbol_ms / 1000.0 < 2.0:
            errors.append("每个协议码元至少需要约2张相机图像")
        if not 1.0 <= frame_gap_ms <= 5000.0:
            errors.append("帧间灭灯阈值必须在 1 到 5000 ms 之间")
        if frame_gap_ms < symbol_ms * 4.5:
            errors.append(
                "帧间灭灯阈值必须大于当前协议最长同电平时间"
            )
        if not 1 <= stream_fps <= 60:
            errors.append("图像流帧率必须在 1 到 60 FPS 之间")
        if recognition_mode not in RECOGNITION_MODES:
            errors.append("识别模式必须是 normal、single 或 continuous")
        if not 1 <= test_repetitions <= TEST_RESULTS_MAXLEN:
            errors.append(
                f"测试次数必须在 1 到 {TEST_RESULTS_MAXLEN} 之间"
            )

        max_exposure = max(100, int(1_000_000 / max(camera_fps, 1)) - 100)
        if not 100 <= exposure_us <= max_exposure:
            errors.append(
                f"曝光必须在 100 到 {max_exposure} us 之间，"
                "且不能超过当前帧间隔"
            )
        if exposure_us > symbol_ms * 1000:
            errors.append("曝光时间不能超过协议码元时间")

        values: dict[str, object] = {
            "camera_fps": camera_fps,
            "exposure_us": exposure_us,
            "analogue_gain": round(analogue_gain, 3),
            "brightness_threshold": brightness,
            "off_brightness_threshold": off_brightness,
            "min_area": min_area,
            "frame_gap_ms": round(frame_gap_ms, 3),
            "stream_enabled": stream_enabled,
            "stream_fps": stream_fps,
            "protocol_mode": protocol_mode,
            "recognition_mode": recognition_mode,
            "test_repetitions": test_repetitions,
            "settings_version": SETTINGS_VERSION,
        }
        return values, errors

    def _load(self) -> None:
        if not self.path.exists():
            return
        try:
            raw = json.loads(self.path.read_text(encoding="utf-8"))
            if int(raw.get("settings_version", 1)) < SETTINGS_VERSION:
                if raw.get("frame_gap_ms") in (None, 80, 80.0):
                    raw["frame_gap_ms"] = FRAME_GAP_MS
                raw.setdefault("off_brightness_threshold", OFF_BRIGHTNESS_THRESHOLD)
                raw.setdefault("stream_enabled", STREAM_ENABLED)
                raw.setdefault("stream_fps", STREAM_FPS)
                raw.setdefault("protocol_mode", PROTOCOL_V4B)
                raw.setdefault("recognition_mode", RECOGNITION_MODE_NORMAL)
                raw.setdefault(
                    "test_repetitions",
                    DEFAULT_TEST_REPETITIONS,
                )
                raw["settings_version"] = SETTINGS_VERSION
            raw["protocol_mode"] = normalize_protocol_mode(
                raw.get("protocol_mode", PROTOCOL_V4B)
            )
            raw.pop("half_bit_ms", None)
            values, errors = self._validate({**DEFAULT_TUNING, **raw})
            if not errors:
                self.values = values
                if raw.get("settings_version") == SETTINGS_VERSION:
                    self._save()
            else:
                self.save_warning = "；".join(errors)
        except (OSError, ValueError, TypeError) as exc:
            self.save_warning = f"设置文件读取失败: {exc}"

    def _save(self) -> None:
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            temporary = self.path.with_suffix(".tmp")
            temporary.write_text(
                json.dumps(self.values, ensure_ascii=False, indent=2),
                encoding="utf-8",
            )
            temporary.replace(self.path)
            self.save_warning = ""
        except OSError as exc:
            self.save_warning = f"参数已应用，但保存失败: {exc}"

    def snapshot(self) -> dict[str, object]:
        with self.lock:
            values = dict(self.values)
        max_exposure = max(
            100,
            int(1_000_000 / int(values["camera_fps"])) - 100,
        )
        return {
            "values": values,
            "revision": self.revision,
            "save_warning": self.save_warning,
            "limits": {
                "camera_fps": [CAMERA_FPS, CAMERA_FPS],
                "exposure_us": [100, max_exposure],
                "analogue_gain": [0.1, 32.0],
                "brightness_threshold": [1, 255],
                "off_brightness_threshold": [1, 255],
                "min_area": [1, 1000000],
                "frame_gap_ms": [1.0, 5000.0],
                "stream_fps": [1, 60],
                "test_repetitions": [1, TEST_RESULTS_MAXLEN],
            },
        }

    def update(self, updates: dict[str, object]) -> dict[str, object]:
        with self.lock:
            candidate = {**self.values, **updates}
            candidate.pop("reset", None)
            values, errors = self._validate(candidate)
            if errors:
                return {"ok": False, "errors": errors}
            self.values = values
            self.revision += 1
            self._save()
            return {
                "ok": True,
                "values": dict(self.values),
                "revision": self.revision,
                "warning": self.save_warning,
            }


def crc8(payload: int) -> int:
    value = 0xFF ^ (payload & 0xFF)
    for _ in range(8):
        value = (
            ((value << 1) ^ 0x07) & 0xFF
            if value & 0x80
            else (value << 1) & 0xFF
        )
    return value


def gf16_mul(left: int, right: int) -> int:
    result = 0
    value = left & 0x0F
    multiplier = right & 0x0F
    while multiplier:
        if multiplier & 1:
            result ^= value
        multiplier >>= 1
        value <<= 1
        if value & 0x10:
            value ^= V4B_GF16_POLYNOMIAL
    return result & 0x0F


V4B_GF16_MUL = tuple(
    tuple(gf16_mul(left, right) for right in range(16))
    for left in range(16)
)
V4B_GF16_INV = tuple(
    (
        next(
            value
            for value in range(1, 16)
            if V4B_GF16_MUL[candidate][value] == 1
        )
        if candidate
        else 0
    )
    for candidate in range(16)
)
def _gf16_power(exponent: int) -> int:
    value = 1
    base = 2
    while exponent:
        if exponent & 1:
            value = gf16_mul(value, base)
        base = gf16_mul(base, base)
        exponent >>= 1
    return value


V4B_GF16_EXP = tuple(_gf16_power(index) for index in range(15))
V4B_GF16_LOG = tuple(
    V4B_GF16_EXP.index(candidate) if candidate else -1
    for candidate in range(16)
)


def rs64_encode(data_nibbles: list[int]) -> list[int]:
    if len(data_nibbles) != 4:
        raise ValueError("RS(6,4) requires four data nibbles")
    work = [value & 0x0F for value in data_nibbles] + [0, 0]
    for index in range(4):
        coefficient = work[index]
        if coefficient == 0:
            continue
        for offset, generator in enumerate(V4B_RS_GENERATOR):
            work[index + offset] ^= V4B_GF16_MUL[coefficient][generator]
    return ([value & 0x0F for value in data_nibbles] + work[4:6])


def rs64_syndromes(nibbles: list[int]) -> tuple[int, int]:
    first = 0
    second = 0
    exponent = 5
    for nibble in nibbles:
        first ^= nibble
        second ^= V4B_GF16_MUL[nibble][V4B_GF16_EXP[exponent]]
        exponent -= 1
    return first, second


def rs64_decode(
    received: list[int],
    erasures: list[int],
) -> tuple[list[int] | None, int, int]:
    if len(received) != 6 or len(erasures) > 2:
        return None, 0, len(erasures)

    corrected = [value & 0x0F for value in received]
    erasures = sorted(set(erasures))
    first, second = rs64_syndromes(corrected)
    corrected_count = 0

    if erasures:
        if len(erasures) == 1:
            position = erasures[0]
            corrected[position] ^= first
            corrected_count = 1
        else:
            first_position, second_position = erasures
            first_power = 5 - first_position
            second_power = 5 - second_position
            denominator = (
                V4B_GF16_EXP[first_power]
                ^ V4B_GF16_EXP[second_power]
            )
            if denominator == 0:
                return None, 0, len(erasures)
            second_error = V4B_GF16_MUL[
                second ^ V4B_GF16_MUL[first][V4B_GF16_EXP[first_power]]
            ][V4B_GF16_INV[denominator]]
            first_error = first ^ second_error
            corrected[first_position] ^= first_error
            corrected[second_position] ^= second_error
            corrected_count = 2
    elif first or second:
        if first == 0:
            return None, 0, 0
        ratio = V4B_GF16_MUL[second][V4B_GF16_INV[first]]
        exponent = V4B_GF16_LOG[ratio]
        if not 0 <= exponent < 6:
            return None, 0, 0
        position = 5 - exponent
        corrected[position] ^= first
        corrected_count = 1

    if rs64_syndromes(corrected) != (0, 0):
        return None, 0, len(erasures)
    return corrected, corrected_count, len(erasures)


def bits_value(bits: list[int]) -> int:
    value = 0
    for bit in bits:
        value = (value << 1) | bit
    return value


@dataclass
class DecodedFrame:
    timestamp: float
    track_id: int
    payload: int
    message_type: int
    drone_id: int
    code: int
    crc_received: int
    crc_expected: int
    format_ok: bool
    crc_ok: bool
    tracking_time_ms: int | None = None
    track_age_ms: int | None = None
    decode_phase_ms: float = 0.0
    signal_quality: float = 0.0
    corrected_symbols: int = 0
    corrected_bits: int = 0
    erasure_count: int = 0
    protocol: str = PROTOCOL_VERSION
    camera_start_to_result_ms: int | None = None
    first_block_to_result_ms: int | None = None
    first_block_success: bool | None = None
    attempts_to_result: int | None = None
    decode_cpu_ms: float | None = None
    decode_total_cpu_ms: float | None = None
    modulation_wait_ms: int | None = None
    frame_drops_to_result: int | None = None
    decode_failures: dict[str, int] = field(default_factory=dict)
    recognition_mode: str = RECOGNITION_MODE_NORMAL
    test_session_id: int | None = None
    test_index: int | None = None
    test_repetitions: int | None = None
    test_target: str | None = None
    test_match: bool | None = None
    test_misrecognitions: int | None = None
    test_completed: bool | None = None
    continue_to_result_ms: int | None = None

    @property
    def valid(self) -> bool:
        return self.format_ok and self.crc_ok

    @property
    def type_name(self) -> str:
        return {0: "CMD", 1: "ACK", 2: "CONFIRM"}.get(
            self.message_type, "INVALID"
        )

    @property
    def content_name(self) -> str:
        if self.message_type == 0:
            return f"指令{self.code + 1}"
        if self.message_type == 1:
            return "接收正确" if self.code == 0 else "接收错误"
        if self.message_type == 2:
            return "允许执行" if self.code == 0 else "禁止执行"
        return f"保留内容{self.code}"

    def as_dict(self) -> dict[str, object]:
        return {
            "time": datetime.now().isoformat(timespec="milliseconds"),
            "track_id": self.track_id,
            "drone_id": self.drone_id + 1,
            "type": self.type_name,
            "content": self.content_name,
            "payload": f"0x{self.payload:02X}",
            "format_ok": self.format_ok,
            "crc_ok": self.crc_ok,
            "crc_received": f"0x{self.crc_received:02X}",
            "crc_expected": f"0x{self.crc_expected:02X}",
            "valid": self.valid,
            "tracking_time_ms": self.tracking_time_ms,
            "track_age_ms": self.track_age_ms,
            "decode_phase_ms": self.decode_phase_ms,
            "signal_quality": round(self.signal_quality, 3),
            "corrected_symbols": self.corrected_symbols,
            "corrected_bits": self.corrected_bits,
            "erasure_count": self.erasure_count,
            "protocol": self.protocol,
            "camera_start_to_result_ms": self.camera_start_to_result_ms,
            "first_block_to_result_ms": self.first_block_to_result_ms,
            "first_block_success": self.first_block_success,
            "attempts_to_result": self.attempts_to_result,
            "decode_cpu_ms": self.decode_cpu_ms,
            "decode_total_cpu_ms": self.decode_total_cpu_ms,
            "modulation_wait_ms": self.modulation_wait_ms,
            "frame_drops_to_result": self.frame_drops_to_result,
            "decode_failures": dict(self.decode_failures),
            "recognition_mode": self.recognition_mode,
            "test_session_id": self.test_session_id,
            "test_index": self.test_index,
            "test_repetitions": self.test_repetitions,
            "test_target": self.test_target,
            "test_match": self.test_match,
            "test_misrecognitions": self.test_misrecognitions,
            "test_completed": self.test_completed,
            "continue_to_result_ms": self.continue_to_result_ms,
        }


class V4BDecoder:
    def __init__(
        self,
        symbol_seconds: float,
        gap_threshold_seconds: float,
        protocol_mode: str = PROTOCOL_V4B,
        enabled: bool = True,
    ) -> None:
        self.symbol_seconds = symbol_seconds
        self.protocol_mode = normalize_protocol_mode(protocol_mode)
        self.protocol_spec = PROTOCOLS[self.protocol_mode]
        self.gap_threshold = max(
            gap_threshold_seconds,
            symbol_seconds * self.protocol_spec.min_gap_symbols,
        )
        self.enabled = enabled
        self.timeline: deque[tuple[float, bool]] = deque(maxlen=384)
        self.previous_time: float | None = None
        self.previous_on: bool | None = None
        self.off_since: float | None = None
        self.last_gap_start: float | None = None
        self.active = False
        self.start_time: float | None = None
        self.gap_count = 0
        self.attempt_count = 0
        self.valid_count = 0
        self.failure_counts: dict[str, int] = {}
        self.last_failure: dict[str, object] | None = None
        self.last_attempt: dict[str, object] | None = None
        self.last_output_key: tuple[int, int, int, int] | None = None
        self.last_output_time: float | None = None
        self.first_block_started_at: float | None = None
        self.first_block_attempt_number: int | None = None
        self.last_decode_cpu_ms: float | None = None
        self.total_decode_cpu_ms = 0.0

    def begin_initial_candidate(self, now: float) -> None:
        """Start from the latest complete-frame boundary seen so far."""
        self.enabled = True
        self.active = True
        full_duration = self.protocol_spec.symbol_count * self.symbol_seconds
        start_time = now
        if (
            self.last_gap_start is not None
            and now - self.last_gap_start
            <= full_duration + self.gap_threshold + self.symbol_seconds * 2.0
        ):
            start_time = self.last_gap_start
        self.start_time = start_time

    def _find_recent_v5_sync_start(self, now: float) -> float | None:
        if self.protocol_mode != PROTOCOL_V5:
            return None

        full_duration = self.protocol_spec.symbol_count * self.symbol_seconds
        cutoff = now - full_duration - self.gap_threshold
        candidates: list[tuple[float, float]] = []
        off_start: float | None = None
        previous_time, previous_on = self.timeline[0]
        for sample_time, is_on in list(self.timeline)[1:]:
            if is_on != previous_on:
                edge_time = (previous_time + sample_time) * 0.5
                if is_on:
                    off_duration = (
                        edge_time - off_start
                        if off_start is not None
                        else 0.0
                    )
                    if (
                        off_duration >= self.symbol_seconds * 3.0
                        and edge_time >= cutoff
                        and now
                        >= edge_time
                        + self.symbol_seconds * len(V4B_SYNC)
                    ):
                        for fraction in (
                            -0.375,
                            -0.250,
                            -0.125,
                            0.0,
                            0.125,
                            0.250,
                            0.375,
                        ):
                            candidate = (
                                edge_time
                                + self.symbol_seconds * fraction
                            )
                            bits = []
                            for symbol_index in range(len(V4B_SYNC)):
                                state, count = self._sample_symbol(
                                    candidate,
                                    symbol_index,
                                )
                                if state is None or count == 0:
                                    break
                                bits.append(1 if state else 0)
                            if bits == V4B_SYNC:
                                candidates.append(
                                    (off_duration, candidate)
                                )
                                break
                    off_start = None
                else:
                    off_start = edge_time
            previous_time = sample_time
            previous_on = is_on
        if not candidates:
            return None
        return max(candidates, key=lambda item: item[0])[1]

    def update(self, is_on: bool, now: float) -> DecodedFrame | None:
        self.timeline.append((now, is_on))
        if self.previous_time is None or self.previous_on is None:
            self.previous_time = now
            self.previous_on = is_on
            if not is_on:
                self.off_since = now
            return None

        old_time = self.previous_time
        old_on = self.previous_on
        edge_time = (old_time + now) * 0.5
        if is_on != old_on:
            if is_on:
                off_duration = (
                    edge_time - self.off_since
                    if self.off_since is not None
                    else 0.0
                )
                if off_duration >= self.gap_threshold:
                    self.last_gap_start = edge_time
                    if self.enabled:
                        self.active = True
                        self.start_time = edge_time
                        self.gap_count += 1
                self.off_since = None
            else:
                self.off_since = edge_time

        if not self.enabled:
            self.previous_time = now
            self.previous_on = is_on
            return None

        result = None
        if self.active and self.start_time is not None:
            full_duration = self.protocol_spec.symbol_count * self.symbol_seconds
            if (
                now
                >= self.start_time
                + full_duration
                + self.symbol_seconds * DECODE_COMPLETION_TAIL_SYMBOLS
            ):
                result = self._decode_candidates(now)
                self.active = False
                self.start_time = None
                if result is None and self.protocol_mode == PROTOCOL_V5:
                    sync_start = self._find_recent_v5_sync_start(now)
                    if sync_start is not None:
                        self.active = True
                        self.start_time = sync_start
            elif (
                self.protocol_spec.allow_internal_gap_abort
                and
                not is_on
                and self.off_since is not None
                and now - self.off_since > self.gap_threshold
            ):
                self.active = False
                self.start_time = None

        self.previous_time = now
        self.previous_on = is_on
        if result is not None and result.valid:
            key = (
                result.payload,
                result.message_type,
                result.drone_id,
                result.code,
            )
            if (
                key == self.last_output_key
                and self.last_output_time is not None
                and now - self.last_output_time <= 1.5
            ):
                return None
            self.last_output_key = key
            self.last_output_time = now
        return result

    def _sample_symbol(
        self,
        candidate_start: float,
        symbol_index: int,
    ) -> tuple[bool | None, int]:
        symbol = self.symbol_seconds
        center = candidate_start + symbol * (symbol_index + 0.5)
        choices = [
            (sample_time, state)
            for sample_time, state in self.timeline
            if abs(sample_time - center) <= symbol * 0.40
        ]
        if not choices:
            choices = [
                (sample_time, state)
                for sample_time, state in self.timeline
                if abs(sample_time - center) <= symbol * 0.50
            ]
        if not choices:
            return None, 0

        weighted = sum(1 if state else -1 for _, state in choices)
        if weighted == 0:
            _, state = min(choices, key=lambda item: abs(item[0] - center))
        else:
            state = weighted > 0
        return state, len(choices)

    def _record_attempt(
        self,
        now: float,
        reason: str,
        phase_ms: float,
        bits: list[int],
        decode_cpu_ms: float,
        block_started_at: float,
        sync_valid: bool,
    ) -> None:
        self.attempt_count += 1
        detail: dict[str, object] = {
            "time": datetime.now().isoformat(timespec="milliseconds"),
            "sample_time": now,
            "reason": reason,
            "phase_ms": round(phase_ms, 3),
            "bits": "".join(str(bit) for bit in bits),
            "decode_cpu_ms": round(decode_cpu_ms, 3),
            "block_started_at": block_started_at,
            "sync_valid": sync_valid,
        }
        self.last_attempt = detail
        if reason:
            self.failure_counts[reason] = (
                self.failure_counts.get(reason, 0) + 1
            )
            self.last_failure = detail
        else:
            self.valid_count += 1

    def _decode_bits(
        self,
        bits: list[int],
        now: float,
        phase_ms: float,
    ) -> tuple[DecodedFrame | None, str]:
        data_start = len(V4B_SYNC)
        data_end = data_start + self.protocol_spec.data_symbol_count
        data_symbols = bits[data_start:data_end]
        if self.protocol_spec.uses_bch:
            decoded = bch16_decode(bits_value(data_symbols))
            if decoded is None:
                return None, "bch"
            payload, corrected_bits = decoded
            drone_id = (payload >> 3) & 0x03
            code = payload & 0x07
            return (
                DecodedFrame(
                    timestamp=now,
                    track_id=0,
                    payload=payload,
                    message_type=0,
                    drone_id=drone_id,
                    code=code,
                    crc_received=0,
                    crc_expected=0,
                    format_ok=True,
                    crc_ok=True,
                    decode_phase_ms=phase_ms,
                    corrected_bits=corrected_bits,
                    protocol=self.protocol_mode,
                ),
                "",
            )

        nibbles: list[int] = []
        erasures: list[int] = []
        for index in range(0, self.protocol_spec.data_symbol_count, 5):
            code = "".join(
                str(bit) for bit in data_symbols[index:index + 5]
            )
            nibble = V4B_4B5B_TO_NIBBLE.get(code)
            if nibble is None:
                erasures.append(index // 5)
                nibble = 0
            nibbles.append(nibble)

        if self.protocol_spec.uses_rs:
            corrected, corrected_count, erasure_count = rs64_decode(
                nibbles,
                erasures,
            )
            if corrected is None:
                return None, "4b5b" if erasure_count > 2 else "rs"
        else:
            corrected_count = 0
            erasure_count = len(erasures)
            if erasure_count:
                return None, "4b5b"
            corrected = nibbles

        data16 = (
            (corrected[0] << 12)
            | (corrected[1] << 8)
            | (corrected[2] << 4)
            | corrected[3]
        )
        if data16 & 1:
            return None, "pad"

        payload = (data16 >> 9) & 0x7F
        received = (data16 >> 1) & 0xFF
        expected = crc8(payload)
        message_type = (payload >> 5) & 3
        drone_id = (payload >> 3) & 3
        code = payload & 0x07
        format_ok = (
            message_type != 3
            and (message_type == 0 or code <= 1)
        )
        return (
            DecodedFrame(
                timestamp=now,
                track_id=0,
                payload=payload,
                message_type=message_type,
                drone_id=drone_id,
                code=code,
                crc_received=received,
                crc_expected=expected,
                format_ok=format_ok,
                crc_ok=received == expected,
                decode_phase_ms=phase_ms,
                corrected_symbols=corrected_count,
                erasure_count=erasure_count,
                protocol=self.protocol_mode,
            ),
            "",
        )

    def _decode_candidates(self, now: float) -> DecodedFrame | None:
        if self.start_time is None:
            return None

        decode_started_at = time.perf_counter()
        block_started_at = self.start_time
        sync_valid = False
        sync_phase_fraction: float | None = None
        best_result: DecodedFrame | None = None
        best_bits: list[int] = []
        best_reason = "no_samples"
        best_phase_ms = 0.0
        best_rank = -1
        best_score = (-1, -math.inf, -math.inf)
        phase_fractions = tuple(
            index / 8.0
            for index in range(
                round(-PHASE_LIMIT_SYMBOLS * 8),
                round(PHASE_LIMIT_SYMBOLS * 8) + 1,
            )
        )

        for fraction in phase_fractions:
            candidate_start = (
                self.start_time + self.symbol_seconds * fraction
            )
            bits: list[int] = []
            reason = ""
            for symbol_index in range(self.protocol_spec.symbol_count):
                state, count = self._sample_symbol(
                    candidate_start,
                    symbol_index,
                )
                if state is None or count == 0:
                    reason = "no_samples"
                    break
                bits.append(1 if state else 0)
                if (
                    len(bits) == len(V4B_SYNC)
                ):
                    if bits == V4B_SYNC:
                        sync_valid = True
                        if (
                            sync_phase_fraction is None
                            or abs(fraction) < abs(sync_phase_fraction)
                        ):
                            sync_phase_fraction = fraction
                    else:
                        reason = "sync"
                        break

            rank = 0
            result: DecodedFrame | None = None
            phase_ms = self.symbol_seconds * fraction * 1000.0
            if not reason:
                rank = 1
                if bits[:len(V4B_SYNC)] != V4B_SYNC:
                    reason = "sync"
                elif bits[-len(V4B_END):] != V4B_END:
                    rank = 2
                    reason = "end"
                else:
                    rank = 3
                    result, reason = self._decode_bits(
                        bits,
                        now,
                        phase_ms,
                    )
                    if result is not None:
                        if not result.crc_ok:
                            reason = "crc"
                        elif not result.format_ok:
                            rank = 4
                            reason = "format"
                        else:
                            reason = ""
                            rank = 5

            score = (
                rank,
                -abs(fraction),
                -(
                    result.corrected_bits
                    if result is not None
                    else 10**9
                ),
            )
            if score > best_score:
                best_score = score
                best_rank = rank
                best_result = result
                best_bits = bits
                best_reason = reason
                best_phase_ms = phase_ms

        decode_cpu_ms = (time.perf_counter() - decode_started_at) * 1000.0
        self.last_decode_cpu_ms = decode_cpu_ms
        self.total_decode_cpu_ms += decode_cpu_ms
        attempt_number = self.attempt_count + 1
        if sync_valid and self.first_block_started_at is None:
            self.first_block_started_at = (
                block_started_at
                + self.symbol_seconds * (sync_phase_fraction or 0.0)
            )
            self.first_block_attempt_number = attempt_number
        self._record_attempt(
            now,
            best_reason,
            best_phase_ms,
            best_bits,
            decode_cpu_ms,
            block_started_at,
            sync_valid,
        )
        if best_result is not None:
            best_result.first_block_to_result_ms = (
                max(
                    0,
                    round(
                        (now - self.first_block_started_at) * 1000.0
                    ),
                )
                if self.first_block_started_at is not None
                else None
            )
            best_result.first_block_success = (
                best_result.valid
                and self.first_block_attempt_number == attempt_number
            )
            best_result.attempts_to_result = attempt_number
            best_result.decode_cpu_ms = round(decode_cpu_ms, 3)
            best_result.decode_total_cpu_ms = round(
                self.total_decode_cpu_ms,
                3,
            )
            best_result.decode_failures = dict(self.failure_counts)
        return best_result

    def _abort(self) -> None:
        self.active = False
        self.start_time = None


@dataclass
class LightTrack:
    track_id: int
    center: tuple[float, float]
    bbox: tuple[int, int, int, int]
    last_seen: float
    first_seen: float
    last_state_change: float
    is_on: bool = True
    decoder: V4BDecoder | None = None
    last_result: DecodedFrame | None = None
    tracking_time_ms: int | None = None
    brightness_score: float = 0.0
    velocity: tuple[float, float] = (0.0, 0.0)
    signal_quality: float = 0.0
    modulation_qualified: bool = False
    modulation_qualified_at: float | None = None
    waveform: deque[tuple[float, float, bool]] = field(
        default_factory=lambda: deque(maxlen=1200)
    )
    reported_gaps: int = 0
    reported_attempts: int = 0
    reported_valid: int = 0
    last_failure: dict[str, object] | None = None


class LightTracker:
    def __init__(
        self,
        symbol_seconds: float,
        gap_threshold_seconds: float,
        protocol_mode: str = PROTOCOL_V4B,
        recognition_started_at: float | None = None,
    ) -> None:
        self.symbol_seconds = symbol_seconds
        self.gap_threshold_seconds = gap_threshold_seconds
        self.protocol_mode = normalize_protocol_mode(protocol_mode)
        self.protocol_spec = PROTOCOLS[self.protocol_mode]
        self.recognition_started_at = recognition_started_at
        self.tracks: dict[int, LightTrack] = {}
        self.results: dict[int, DecodedFrame] = {}
        self.next_id = 1
        self.gap_count = 0
        self.frame_attempts = 0
        self.valid_frames = 0
        self.track_recreated_count = 0
        self.failure_counts: dict[str, int] = {}
        self.last_failure: dict[str, object] | None = None
        self.suppressed_regions: list[dict[str, object]] = []
        self.last_recognized_at: float | None = None
        self.suppression_refresh_count = 0

    def update(
        self,
        gray: np.ndarray,
        lights: list[dict[str, object]],
        now: float,
        brightness_threshold: int,
        off_brightness_threshold: int,
    ) -> list[DecodedFrame]:
        if self.recognition_started_at is None:
            self.recognition_started_at = now
        new_results: list[DecodedFrame] = []
        matched: set[int] = set()
        if self.last_recognized_at is None:
            self.last_recognized_at = now
        elif now - self.last_recognized_at >= TRACK_SUPPRESS_REFRESH_SECONDS:
            self.suppressed_regions.clear()
            self.suppression_refresh_count += 1
            self.last_recognized_at = now
        self._update_suppressed_regions(lights, now)

        pairing_options: list[tuple[float, int, int]] = []
        for light_index, light in enumerate(lights):
            for track_id, track in self.tracks.items():
                score = self._association_score(track, light, now)
                if score is not None:
                    pairing_options.append((score, light_index, track_id))
        pairing_options.sort(key=lambda item: item[0])

        assigned_tracks: dict[int, int] = {}
        for _, light_index, track_id in pairing_options:
            if light_index in assigned_tracks or track_id in matched:
                continue
            assigned_tracks[light_index] = track_id
            matched.add(track_id)

        for light_index, light in enumerate(lights):
            cx, cy = light["center"]
            track_id = assigned_tracks.get(light_index)
            if track_id is None:
                if self._is_suppressed(float(cx), float(cy)):
                    continue
                track = LightTrack(
                    track_id=self.next_id,
                    center=(float(cx), float(cy)),
                    bbox=light["bbox"],
                    last_seen=now,
                    first_seen=now,
                    last_state_change=now,
                    decoder=V4BDecoder(
                        self.symbol_seconds,
                        self.gap_threshold_seconds,
                        self.protocol_mode,
                        enabled=False,
                    ),
                )
                self.tracks[track.track_id] = track
                self.next_id += 1
                self.track_recreated_count += 1
                track.is_on = True
                if self.protocol_mode == PROTOCOL_V5:
                    # V5 has no 4B5B runs longer than the inter-frame gap.
                    # Start immediately so a partial block is replaced by
                    # the first complete block after the next known gap.
                    track.decoder.enabled = True
                    track.decoder.begin_initial_candidate(now)
            else:
                track = self.tracks[track_id]
                elapsed = max(0.0, now - track.last_seen)
                if 0.0 < elapsed <= 0.25:
                    measured_vx = (cx - track.center[0]) / elapsed
                    measured_vy = (cy - track.center[1]) / elapsed
                    track.velocity = (
                        track.velocity[0] * 0.45 + measured_vx * 0.55,
                        track.velocity[1] * 0.45 + measured_vy * 0.55,
                    )
                track.center = (float(cx), float(cy))
                track.bbox = light["bbox"]
                track.last_seen = now
                track.is_on = True

            light["track_id"] = track.track_id
            matched.add(track.track_id)

        for track in self.tracks.values():
            track.brightness_score = self._roi_score(gray, track.bbox)
            previous_on = track.is_on
            if track.track_id in matched:
                track.is_on = True
            elif track.brightness_score >= brightness_threshold:
                track.is_on = True
            elif track.brightness_score <= off_brightness_threshold:
                track.is_on = False
            if track.is_on != previous_on:
                track.last_state_change = now
            track.waveform.append(
                (now, round(track.brightness_score, 2), track.is_on)
            )
            if track.decoder is not None and not track.decoder.enabled:
                candidate_start = self._modulation_candidate_start(track, now)
                if candidate_start is not None:
                    track.modulation_qualified = True
                    track.modulation_qualified_at = now
                    track.decoder.begin_initial_candidate(candidate_start)
            track.signal_quality = self._protocol_quality(track, now)
            result = (
                track.decoder.update(track.is_on, now)
                if track.decoder
                else None
            )
            self._observe_decoder(track)
            if result is not None:
                self._store(track, result)
                new_results.append(result)
                if result.valid:
                    self.last_recognized_at = now

        stale_ids: list[int] = []
        for track_id, track in self.tracks.items():
            unchanged_too_long = (
                now - track.last_state_change
                >= TRACK_STATE_TIMEOUT_SECONDS
            )
            lost_too_long = now - track.last_seen > 4.0
            if not (unchanged_too_long or lost_too_long):
                continue
            if unchanged_too_long and track.is_on:
                self.suppressed_regions.append(
                    {
                        "center": track.center,
                        "radius": max(
                            20.0,
                            min(50.0, math.hypot(track.bbox[2], track.bbox[3])),
                        ),
                        "last_bright": now,
                    }
                )
            stale_ids.append(track_id)
        for track_id in stale_ids:
            del self.tracks[track_id]
            self.results.pop(track_id, None)
        return new_results

    def _update_suppressed_regions(
        self,
        lights: list[dict[str, object]],
        now: float,
    ) -> None:
        active: list[dict[str, object]] = []
        for region in self.suppressed_regions:
            cx, cy = region["center"]
            radius = float(region["radius"])
            near_bright = any(
                math.hypot(float(light["center"][0]) - cx,
                           float(light["center"][1]) - cy) <= radius
                for light in lights
            )
            last_bright = float(region["last_bright"])
            if near_bright:
                if now - last_bright > TRACK_SUPPRESS_RELEASE_SECONDS:
                    continue
                region["last_bright"] = now
                active.append(region)
            elif now - last_bright <= TRACK_SUPPRESS_RELEASE_SECONDS:
                active.append(region)
        self.suppressed_regions = active

    def _is_suppressed(self, x: float, y: float) -> bool:
        return any(
            math.hypot(x - float(region["center"][0]),
                       y - float(region["center"][1]))
            <= float(region["radius"])
            for region in self.suppressed_regions
        )

    def _association_score(
        self,
        track: LightTrack,
        light: dict[str, object],
        now: float,
    ) -> float | None:
        cx, cy = (float(value) for value in light["center"])
        track_w = max(1, int(track.bbox[2]))
        track_h = max(1, int(track.bbox[3]))
        light_w = max(1, int(light["bbox"][2]))
        light_h = max(1, int(light["bbox"][3]))

        if abs(light_w - track_w) > max(
            TRACK_SIZE_SLACK_PX,
            track_w * TRACK_SIZE_CHANGE_RATIO,
        ):
            return None
        if abs(light_h - track_h) > max(
            TRACK_SIZE_SLACK_PX,
            track_h * TRACK_SIZE_CHANGE_RATIO,
        ):
            return None

        track_aspect = math.log((track_w + 1.0) / (track_h + 1.0))
        light_aspect = math.log((light_w + 1.0) / (light_h + 1.0))
        aspect_error = abs(track_aspect - light_aspect)
        if aspect_error > TRACK_ASPECT_LOG_LIMIT:
            return None

        elapsed = min(max(now - track.last_seen, 0.0), 0.25)
        predicted_x = track.center[0] + track.velocity[0] * elapsed
        predicted_y = track.center[1] + track.velocity[1] * elapsed
        distance = math.hypot(cx - predicted_x, cy - predicted_y)

        average_side = 0.5 * (track_w + track_h)
        motion_step = math.hypot(*track.velocity) * elapsed
        position_limit = max(
            TRACK_POSITION_SLACK_PX,
            average_side * 1.5,
            motion_step * 1.5,
        )
        if distance > position_limit:
            return None

        size_error = 0.5 * (
            abs(math.log((light_w + 1.0) / (track_w + 1.0)))
            + abs(math.log((light_h + 1.0) / (track_h + 1.0)))
        )
        position_error = distance / max(position_limit, 1.0)
        quality_bonus = min(max(track.signal_quality, 0.0), 1.0)
        return (
            position_error
            + size_error * 0.8
            + aspect_error * 0.5
            - quality_bonus * 0.03
        )

    def _modulation_candidate_start(
        self,
        track: LightTrack,
        now: float,
    ) -> float | None:
        samples = [
            sample
            for sample in track.waveform
            if sample[0] >= now - MODULATION_WINDOW_SECONDS
        ]
        if len(samples) < MODULATION_MIN_EDGES + 1:
            return None

        edge_times: list[float] = []
        previous_time, _, previous_on = samples[0]
        for sample_time, _, is_on in samples[1:]:
            if is_on != previous_on:
                edge_times.append((previous_time + sample_time) * 0.5)
            previous_time = sample_time
            previous_on = is_on
        if len(edge_times) < MODULATION_MIN_EDGES:
            return None

        regular_count = 0
        interval_count = 0
        for first, second in zip(edge_times, edge_times[1:]):
            units = (second - first) / max(self.symbol_seconds, 1e-6)
            if units > 4.6:
                continue
            interval_count += 1
            nearest = max(1, min(int(round(units)), 4))
            if abs(units - nearest) <= 0.55:
                regular_count += 1
        if interval_count < MODULATION_MIN_EDGES - 1:
            return None
        if regular_count / interval_count < 0.75:
            return None
        return samples[0][0] if samples[0][0] > track.first_seen else track.first_seen

    def _protocol_quality(self, track: LightTrack, now: float) -> float:
        if track.decoder is None or not track.decoder.enabled:
            return 0.0
        symbol = max(self.symbol_seconds, 1e-6)
        window = max(
            1.0,
            symbol * self.protocol_spec.symbol_count * 1.35,
        )
        samples = [
            sample
            for sample in track.waveform
            if sample[0] >= now - window
        ]
        if len(samples) < 8:
            return 0.0

        edge_times: list[float] = []
        previous_time, _, previous_on = samples[0]
        for sample_time, _, is_on in samples[1:]:
            if is_on != previous_on:
                edge_times.append((previous_time + sample_time) * 0.5)
            previous_time = sample_time
            previous_on = is_on
        if len(edge_times) < 4:
            return 0.0

        interval_count = 0
        regular_credit = 0.0
        for first, second in zip(edge_times, edge_times[1:]):
            units = (second - first) / symbol
            if units > 4.6:
                continue
            nearest = max(1, min(int(round(units)), 4))
            error = abs(units - nearest)
            interval_count += 1
            if error <= 0.30:
                regular_credit += 1.0
            else:
                regular_credit += max(0.0, 1.0 - (error - 0.30) / 0.30)
        if interval_count < 4:
            return 0.0

        regularity = regular_credit / interval_count
        edge_density = min(1.0, len(edge_times) / 12.0)
        decoder = track.decoder
        gap_evidence = (
            min(1.0, decoder.gap_count / 2.0) if decoder is not None else 0.0
        )
        valid_evidence = (
            min(1.0, decoder.valid_count / 2.0)
            if decoder is not None
            else 0.0
        )
        failure_ratio = 0.0
        if decoder is not None and decoder.attempt_count:
            failure_ratio = 1.0 - min(
                1.0,
                decoder.valid_count / decoder.attempt_count,
            )

        quality = (
            regularity * 0.60
            + edge_density * 0.15
            + gap_evidence * 0.15
            + valid_evidence * 0.10
            - failure_ratio * 0.20
        )
        return max(0.0, min(1.0, quality))

    @staticmethod
    def _roi_score(
        gray: np.ndarray,
        bbox: tuple[int, int, int, int],
    ) -> float:
        x, y, w, h = bbox
        pad_x = max(2, int(w * 0.15))
        pad_y = max(2, int(h * 0.15))
        height, width = gray.shape[:2]
        x0 = max(0, x - pad_x)
        y0 = max(0, y - pad_y)
        x1 = min(width, x + w + pad_x)
        y1 = min(height, y + h + pad_y)
        if x1 <= x0 or y1 <= y0:
            return 0.0
        values = gray[y0:y1, x0:x1].reshape(-1)
        if values.size == 0:
            return 0.0
        count = max(3, min(16, values.size // 10 or 3))
        top = np.partition(values, values.size - count)[-count:]
        return float(np.mean(top))

    def _observe_decoder(self, track: LightTrack) -> None:
        decoder = track.decoder
        if decoder is None:
            return
        gap_delta = decoder.gap_count - track.reported_gaps
        if gap_delta > 0:
            self.gap_count += gap_delta
            track.reported_gaps = decoder.gap_count

        valid_delta = decoder.valid_count - track.reported_valid
        if valid_delta > 0:
            self.valid_frames += valid_delta
            track.reported_valid = decoder.valid_count

        attempt_delta = decoder.attempt_count - track.reported_attempts
        if attempt_delta > 0:
            self.frame_attempts += attempt_delta
            track.reported_attempts = decoder.attempt_count
            attempt = decoder.last_attempt
            if attempt is not None:
                reason = str(attempt.get("reason", ""))
                if reason:
                    self.failure_counts[reason] = (
                        self.failure_counts.get(reason, 0) + attempt_delta
                    )
                    failure = {
                        **attempt,
                        "track_id": track.track_id,
                    }
                    self.last_failure = failure
                    track.last_failure = failure

    def _store(self, track: LightTrack, result: DecodedFrame) -> None:
        result.track_id = track.track_id
        track.signal_quality = self._protocol_quality(
            track,
            result.timestamp,
        )
        result.signal_quality = track.signal_quality
        if result.valid and track.tracking_time_ms is None:
            track.tracking_time_ms = max(
                0,
                round((result.timestamp - track.first_seen) * 1000),
            )
        result.tracking_time_ms = track.tracking_time_ms
        result.track_age_ms = max(
            0,
            round((result.timestamp - track.first_seen) * 1000),
        )
        if self.recognition_started_at is not None:
            result.camera_start_to_result_ms = max(
                0,
                round(
                    (result.timestamp - self.recognition_started_at)
                    * 1000
                ),
            )
        if track.modulation_qualified_at is not None:
            modulation_start = (
                self.recognition_started_at
                if self.recognition_started_at is not None
                else track.first_seen
            )
            result.modulation_wait_ms = max(
                0,
                round(
                    (track.modulation_qualified_at - modulation_start)
                    * 1000
                ),
            )
        track.last_result = result
        self.results[track.track_id] = result
        if len(self.results) > 4:
            oldest = min(
                self.results,
                key=lambda key: self.results[key].timestamp,
            )
            del self.results[oldest]

    def diagnostics_snapshot(self, now: float) -> dict[str, object]:
        tracks: list[dict[str, object]] = []
        for track in sorted(
            self.tracks.values(),
            key=lambda item: item.track_id,
        ):
            waveform = [
                {
                    "age_ms": round((sample_time - now) * 1000.0, 1),
                    "level": level,
                    "on": is_on,
                }
                for sample_time, level, is_on in track.waveform
            ]
            decoder = track.decoder
            tracks.append(
                {
                    "track_id": track.track_id,
                    "on": track.is_on,
                    "level": round(track.brightness_score, 1),
                    "bbox": list(track.bbox),
                    "age_ms": round((now - track.first_seen) * 1000.0),
                    "unchanged_ms": round(
                        (now - track.last_state_change) * 1000.0
                    ),
                    "decoder_active": bool(decoder and decoder.active),
                    "modulation_ready": track.modulation_qualified,
                    "gaps": decoder.gap_count if decoder else 0,
                    "attempts": decoder.attempt_count if decoder else 0,
                    "valid_frames": decoder.valid_count if decoder else 0,
                    "signal_quality": round(track.signal_quality, 3),
                    "last_failure": track.last_failure,
                    "waveform": waveform,
                }
            )
        return {
            "time": datetime.now().isoformat(timespec="milliseconds"),
            "counters": {
                "gap_count": self.gap_count,
                "frame_attempts": self.frame_attempts,
                "valid_frames": self.valid_frames,
                "track_recreated_count": self.track_recreated_count,
                "suppressed_regions": len(self.suppressed_regions),
                "suppression_refresh_count": self.suppression_refresh_count,
                "failures": dict(sorted(self.failure_counts.items())),
            },
            "last_failure": self.last_failure,
            "tracks": tracks,
        }


def detect_lights(
    gray: np.ndarray,
    brightness_threshold: int,
    min_area: int,
) -> list[dict[str, object]]:
    _, mask = cv2.threshold(
        gray, brightness_threshold, 255, cv2.THRESH_BINARY
    )
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    lights: list[dict[str, object]] = []
    for contour in contours:
        if cv2.contourArea(contour) < min_area:
            continue
        x, y, w, h = cv2.boundingRect(contour)
        lights.append(
            {
                "center": (x + w // 2, y + h // 2),
                "bbox": (x, y, w, h),
                "area": float(cv2.contourArea(contour)),
            }
        )
    return lights


def annotate(
    frame: np.ndarray,
    tracker: LightTracker,
    fps: float,
    brightness_threshold: int,
    off_brightness_threshold: int,
) -> np.ndarray:
    output = frame.copy()
    for track in tracker.tracks.values():
        x, y, w, h = track.bbox
        color = (0, 230, 255) if track.is_on else (150, 150, 150)
        cv2.rectangle(output, (x, y), (x + w, y + h), color, 2)
        cv2.putText(
            output,
            (
                f"L{track.track_id} {'ON' if track.is_on else 'OFF'} "
                f"P95={track.brightness_score:.0f} "
                f"SQ={track.signal_quality:.2f}"
            ),
            (x, max(20, y - 6)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.45,
            color,
            2,
            cv2.LINE_AA,
        )
        if track.last_result is not None:
            result = track.last_result
            rs_text = (
                f" RS:{result.corrected_symbols}/{result.erasure_count}"
                if result.protocol == PROTOCOL_V4B
                else ""
            )
            text = (
                f"{result.protocol.upper()} U{result.drone_id + 1} "
                f"{result.type_name} code={result.code} "
                f"CRC:{'OK' if result.crc_ok else 'ERR'}{rs_text} "
                f"phase={result.decode_phase_ms:+.1f}ms"
            )
            cv2.putText(
                output,
                text,
                (x, min(output.shape[0] - 10, y + h + 22)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                (0, 255, 0) if result.valid else (0, 165, 255),
                2,
                cv2.LINE_AA,
            )
        failure = track.last_failure
        if failure is not None:
            cv2.putText(
                output,
                f"L{track.track_id} FAIL:{failure.get('reason', '?')}",
                (x, min(output.shape[0] - 10, y + h + 42)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.43,
                (80, 80, 255),
                1,
                cv2.LINE_AA,
            )

    candidates = [
        track
        for track in tracker.tracks.values()
        if track.decoder is not None and track.decoder.active
    ]
    selected = (
        max(candidates, key=lambda item: item.brightness_score)
        if candidates
        else (
            max(
                tracker.tracks.values(),
                key=lambda item: item.brightness_score,
            )
            if tracker.tracks
            else None
        )
    )
    if selected is not None and len(selected.waveform) >= 2:
        panel_x = max(8, output.shape[1] - 260)
        panel_y = max(8, output.shape[0] - 92)
        panel_w = min(250, output.shape[1] - panel_x - 8)
        panel_h = 82
        cv2.rectangle(
            output,
            (panel_x, panel_y),
            (panel_x + panel_w, panel_y + panel_h),
            (20, 20, 20),
            -1,
        )
        cv2.line(
            output,
            (panel_x, panel_y + 45),
            (panel_x + panel_w, panel_y + 45),
            (80, 80, 80),
            1,
        )
        samples = list(selected.waveform)[-150:]
        points: list[tuple[int, int]] = []
        for index, (_, level, is_on) in enumerate(samples):
            px = panel_x + int(
                index * max(1, panel_w - 8) / max(1, len(samples) - 1)
            )
            py = panel_y + panel_h - 8 - int(
                max(0.0, min(255.0, level)) / 255.0 * (panel_h - 16)
            )
            points.append((px, py))
            if is_on:
                cv2.circle(output, (px, py), 1, (0, 230, 0), -1)
        if len(points) >= 2:
            cv2.polylines(
                output,
                [np.asarray(points, dtype=np.int32)],
                False,
                (0, 230, 255),
                1,
            )
        cv2.putText(
            output,
            (
                f"L{selected.track_id} waveform  "
                f"ON>{brightness_threshold} OFF<{off_brightness_threshold}"
            ),
            (panel_x + 5, panel_y + 15),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.39,
            (220, 220, 220),
            1,
            cv2.LINE_AA,
        )
    cv2.putText(
        output,
        f"PI RECOGNIZER {fps:4.1f} FPS",
        (12, 28),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.7,
        (0, 255, 255),
        2,
        cv2.LINE_AA,
    )
    return output


class SharedState:
    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.boot_id = uuid.uuid4().hex
        self.jpeg = b""
        self.version = 0
        self.sequence = 0
        self.recognition_paused = False
        self.recognition_mode = RECOGNITION_MODE_NORMAL
        self.test_repetitions = DEFAULT_TEST_REPETITIONS
        self.test_session_id = 0
        self.test_count = 0
        self.test_misrecognitions = 0
        self.test_target_key: tuple[int, int, int] | None = None
        self.test_target_label = ""
        self.test_completed = False
        self.test_started_at: float | None = None
        self.test_results: deque[dict[str, object]] = deque(
            maxlen=TEST_RESULTS_MAXLEN
        )
        self.resume_requested = False
        self.resume_started_at: float | None = None
        self.continue_to_result_ms: int | None = None
        self.latest_performance: dict[str, object] = {}
        self.locked_result: dict[str, object] | None = None
        self.result: dict[str, object] = {
            "boot_id": self.boot_id,
            "sequence": 0,
            "valid": False,
            "message": "waiting for frame",
        }
        self.events: deque[dict[str, object]] = deque(
            maxlen=EVENT_HISTORY_MAXLEN
        )
        self.diagnostics: dict[str, object] = {
            "counters": {},
            "tracks": [],
        }
        self.status: dict[str, object] = {
            "recognizer_fps": 0.0,
            "tracked_lights": 0,
            "camera_fps_request": CAMERA_FPS,
            "protocol_version": PROTOCOL_VERSION,
            "protocol_symbol_ms": round(PHYSICAL_SYMBOL_MS, 3),
            "protocol_block_ms": round(V4B_BLOCK_MS, 3),
            "exposure_us": EXPOSURE_US,
            "analogue_gain": ANALOGUE_GAIN,
            "frame_gap_ms": FRAME_GAP_MS,
            "recognition_paused": False,
            "recognition_mode": RECOGNITION_MODE_NORMAL,
            "latest_continue_to_result_ms": None,
            "test": {
                "mode": RECOGNITION_MODE_NORMAL,
                "active": False,
                "completed": False,
                "count": 0,
                "repetitions": DEFAULT_TEST_REPETITIONS,
                "target_matches": 0,
                "misrecognitions": 0,
            },
        }

    def _clear_test_locked(self) -> None:
        self.test_count = 0
        self.test_misrecognitions = 0
        self.test_target_key = None
        self.test_target_label = ""
        self.test_completed = False
        self.test_started_at = None
        self.test_results.clear()
        self.locked_result = None

    def _begin_test_locked(self) -> None:
        self._clear_test_locked()
        self.test_session_id += 1
        self.test_started_at = time.monotonic()

    def configure_recognition(
        self,
        mode: object,
        repetitions: object,
    ) -> bool:
        normalized = normalize_recognition_mode(mode)
        try:
            target_count = int(repetitions)
        except (TypeError, ValueError):
            target_count = DEFAULT_TEST_REPETITIONS
        target_count = max(1, min(TEST_RESULTS_MAXLEN, target_count))

        with self.lock:
            if (
                normalized == self.recognition_mode
                and target_count == self.test_repetitions
            ):
                return False
            self.recognition_mode = normalized
            self.test_repetitions = target_count
            self.locked_result = None
            self.continue_to_result_ms = None
            self.resume_started_at = None
            self.resume_requested = True

            if normalized == RECOGNITION_MODE_NORMAL:
                self._clear_test_locked()
                self.recognition_paused = False
            else:
                self._begin_test_locked()
                self.recognition_paused = (
                    normalized == RECOGNITION_MODE_SINGLE
                )
                if normalized == RECOGNITION_MODE_CONTINUOUS:
                    self.resume_started_at = time.monotonic()
            return True

    def request_resume(self) -> bool:
        with self.lock:
            if self.recognition_mode == RECOGNITION_MODE_NORMAL:
                return False
            if not self.recognition_paused:
                return False
            if not (
                self.recognition_mode == RECOGNITION_MODE_SINGLE
                and self.test_count == 0
                and not self.test_completed
            ):
                self._begin_test_locked()
            self.recognition_paused = False
            self.resume_requested = True
            self.resume_started_at = time.monotonic()
            self.continue_to_result_ms = None
            return True

    def consume_resume_request(self) -> bool:
        with self.lock:
            requested = self.resume_requested
            self.resume_requested = False
            return requested

    def _complete_resume_timing_locked(self) -> int | None:
        if self.resume_started_at is None:
            return None
        elapsed_ms = max(
            0,
            round((time.monotonic() - self.resume_started_at) * 1000.0),
        )
        self.resume_started_at = None
        self.continue_to_result_ms = elapsed_ms
        return elapsed_ms

    def complete_resume_timing(self) -> int | None:
        with self.lock:
            return self._complete_resume_timing_locked()

    def continue_timing_snapshot(self) -> int | None:
        with self.lock:
            return self.continue_to_result_ms

    def is_recognition_paused(self) -> bool:
        with self.lock:
            return self.recognition_paused

    def process_command(self, result: DecodedFrame) -> None:
        with self.lock:
            result.recognition_mode = self.recognition_mode
            result.continue_to_result_ms = None
            if self.recognition_mode == RECOGNITION_MODE_NORMAL:
                return

            result.continue_to_result_ms = (
                self._complete_resume_timing_locked()
            )
            result.test_session_id = self.test_session_id
            result.test_index = self.test_count + 1
            result.test_repetitions = (
                1
                if self.recognition_mode == RECOGNITION_MODE_SINGLE
                else self.test_repetitions
            )

            result_key = (
                result.drone_id,
                result.message_type,
                result.code,
            )
            if self.test_target_key is None:
                self.test_target_key = result_key
                self.test_target_label = (
                    f"无人机{result.drone_id + 1} {result.content_name}"
                )
            result.test_target = self.test_target_label
            result.test_match = result_key == self.test_target_key
            if not result.test_match:
                self.test_misrecognitions += 1

            self.test_count += 1
            result.test_misrecognitions = self.test_misrecognitions
            result.test_completed = (
                self.test_count
                >= (
                    1
                    if self.recognition_mode == RECOGNITION_MODE_SINGLE
                    else self.test_repetitions
                )
            )
            result.test_index = self.test_count
            self.test_results.append(
                {
                    "test_index": self.test_count,
                    "test_match": result.test_match,
                    "tracking_time_ms": result.tracking_time_ms,
                    "continue_to_result_ms": result.continue_to_result_ms,
                    "camera_start_to_result_ms": (
                        result.camera_start_to_result_ms
                    ),
                    "first_block_to_result_ms": (
                        result.first_block_to_result_ms
                    ),
                    "first_block_success": result.first_block_success,
                    "decode_cpu_ms": result.decode_cpu_ms,
                }
            )
            self.test_completed = bool(result.test_completed)

            if self.test_completed:
                self.recognition_paused = True
                self.resume_requested = False
                self.locked_result = result.as_dict()
            else:
                self.resume_requested = True
                self.resume_started_at = time.monotonic()

    @staticmethod
    def _number_stats(values: list[float | int]) -> dict[str, object]:
        if not values:
            return {"average": None, "minimum": None, "maximum": None}
        return {
            "average": round(sum(values) / len(values), 1),
            "minimum": min(values),
            "maximum": max(values),
        }

    def _test_summary_locked(self) -> dict[str, object]:
        matched = [
            item for item in self.test_results
            if item.get("test_match") is True
        ]

        def values(key: str) -> list[float | int]:
            return [
                value
                for item in matched
                if isinstance((value := item.get(key)), (int, float))
                and not isinstance(value, bool)
            ]

        first_block_values = [
            item.get("first_block_success")
            for item in matched
            if isinstance(item.get("first_block_success"), bool)
        ]
        repetitions = (
            1
            if self.recognition_mode == RECOGNITION_MODE_SINGLE
            else self.test_repetitions
        )
        active = self.recognition_mode != RECOGNITION_MODE_NORMAL
        return {
            "mode": self.recognition_mode,
            "session_id": self.test_session_id or None,
            "active": active,
            "completed": self.test_completed,
            "count": self.test_count,
            "repetitions": repetitions,
            "remaining": max(0, repetitions - self.test_count),
            "target_matches": len(matched),
            "misrecognitions": self.test_misrecognitions,
            "target": self.test_target_label or None,
            "tracking_time": self._number_stats(
                values("tracking_time_ms")
            ),
            "continue_to_result": self._number_stats(
                values("continue_to_result_ms")
            ),
            "camera_start_to_result": self._number_stats(
                values("camera_start_to_result_ms")
            ),
            "first_block_to_result": self._number_stats(
                values("first_block_to_result_ms")
            ),
            "first_block_success_rate": (
                round(
                    sum(1 for value in first_block_values if value)
                    / len(first_block_values),
                    3,
                )
                if first_block_values
                else None
            ),
        }

    def test_summary(self) -> dict[str, object]:
        with self.lock:
            return json.loads(
                json.dumps(
                    self._test_summary_locked(),
                    ensure_ascii=False,
                )
            )

    def set_frame(
        self,
        jpeg: bytes,
    ) -> None:
        with self.lock:
            self.jpeg = jpeg
            self.version += 1

    def publish_event(self, result: dict[str, object]) -> None:
        with self.lock:
            self.sequence += 1
            event = dict(result)
            event["boot_id"] = self.boot_id
            event["sequence"] = self.sequence
            self.result = event
            self.events.append(event)
            self.latest_performance = {
                key: event.get(key)
                for key in (
                    "recognition_mode",
                    "tracking_time_ms",
                    "continue_to_result_ms",
                    "camera_start_to_result_ms",
                    "first_block_to_result_ms",
                    "first_block_success",
                    "attempts_to_result",
                    "decode_cpu_ms",
                    "decode_total_cpu_ms",
                    "modulation_wait_ms",
                    "frame_drops_to_result",
                    "decode_failures",
                    "test_session_id",
                    "test_index",
                    "test_repetitions",
                    "test_target",
                    "test_match",
                    "test_misrecognitions",
                    "test_completed",
                )
            }

    def frame_snapshot(self) -> tuple[bytes, int]:
        with self.lock:
            return self.jpeg, self.version

    def result_snapshot(
        self,
        after: int | None,
    ) -> dict[str, object]:
        with self.lock:
            result = dict(self.result)
            result["recognition_paused"] = self.recognition_paused
            result["recognition_mode"] = self.recognition_mode
            result["test"] = self._test_summary_locked()
            if self.locked_result is not None:
                result["locked_result"] = dict(self.locked_result)
            if after is None:
                return result
            return {
                "current_sequence": self.sequence,
                "result": result,
                "events": [
                    dict(event)
                    for event in self.events
                    if int(event.get("sequence", 0)) > after
                ],
            }

    def set_status(self, status: dict[str, object]) -> None:
        with self.lock:
            self.status = status

    def status_snapshot(self) -> dict[str, object]:
        with self.lock:
            status = dict(self.status)
            status["recognition_mode"] = self.recognition_mode
            status["test"] = self._test_summary_locked()
            status["latest_performance"] = json.loads(
                json.dumps(self.latest_performance, ensure_ascii=False)
            )
            return status

    def set_diagnostics(self, diagnostics: dict[str, object]) -> None:
        with self.lock:
            self.diagnostics = diagnostics

    def diagnostics_snapshot(self) -> dict[str, object]:
        with self.lock:
            return json.loads(
                json.dumps(self.diagnostics, ensure_ascii=False)
            )

    def diagnostics_csv(self) -> bytes:
        with self.lock:
            diagnostics = json.loads(
                json.dumps(self.diagnostics, ensure_ascii=False)
            )
        lines = ["track_id,age_ms,level,on"]
        for track in diagnostics.get("tracks", []):
            track_id = track.get("track_id", "")
            for point in track.get("waveform", []):
                lines.append(
                    f"{track_id},{point.get('age_ms', '')},"
                    f"{point.get('level', '')},{int(bool(point.get('on')))}"
                )
        return ("\n".join(lines) + "\n").encode("utf-8")


class Handler(BaseHTTPRequestHandler):
    state: SharedState
    tuning: RuntimeTuning

    def _send_json(
        self,
        payload: dict[str, object],
        status: int = 200,
    ) -> None:
        body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Cache-Control", "no-cache")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self) -> None:
        parsed = urlparse(self.path)
        path = parsed.path
        query = parse_qs(parsed.query)

        if path == "/":
            body = """<!doctype html><meta charset="utf-8">
<title>Pi Camera Recognition</title>
<style>
:root{color-scheme:dark}*{box-sizing:border-box}
body{margin:0;background:#0d1117;color:#e6edf3;
font:14px system-ui,"Microsoft YaHei",sans-serif}
main{display:grid;grid-template-columns:minmax(0,1fr) 330px;
gap:14px;padding:14px;min-height:100vh}
.preview{--preview-size:72%;min-width:0}.preview img{display:block;
width:var(--preview-size);max-width:100%;max-height:78vh;object-fit:contain;
margin:0 auto;background:#000;border:1px solid #30363d}
.size-control{display:grid;grid-template-columns:auto minmax(100px,1fr) 46px;
align-items:center;gap:10px;margin:10px 0}.size-control input{padding:0}
.size-control output{text-align:right;color:#8b949e}
.panel,.results{background:#161b22;border:1px solid #30363d;
border-radius:8px;padding:14px}.panel{height:max-content}
h1{font-size:18px;margin:0 0 10px}.sub{color:#8b949e;margin-bottom:12px}
label{display:grid;grid-template-columns:1fr 110px;align-items:center;
gap:10px;margin:8px 0}input,select{width:100%;background:#0d1117;color:#e6edf3;
border:1px solid #484f58;border-radius:5px;padding:6px 8px}
button{width:100%;border:0;border-radius:5px;padding:9px;
font-weight:600;cursor:pointer;margin-top:8px}
.apply{background:#238636;color:#fff}
.continue{background:#1f6feb;color:#fff}
.message{min-height:38px;margin-top:10px;color:#c9d1d9;font-size:12px}
.stats{display:grid;grid-template-columns:1fr 1fr;gap:8px;margin-bottom:12px}
.stat{background:#0d1117;border-radius:5px;padding:8px}
.stat b{display:block;font-size:18px;color:#58a6ff}
.advanced{background:#0d1117;border:1px solid #30363d;border-radius:6px;
padding:8px;margin-bottom:12px}.advanced summary{cursor:pointer;
font-weight:600;color:#c9d1d9}.perf-grid{display:grid;
grid-template-columns:1fr 1fr;gap:8px;margin-top:10px}
.perf-item{background:#161b22;border-radius:5px;padding:7px;font-size:12px}
.perf-item b{display:block;font-size:15px;color:#79c0ff;margin-top:3px}
.perf-wide{grid-column:1/-1;word-break:break-all}
.results{margin-top:14px}.results pre{white-space:pre-wrap;font-size:13px;
max-height:260px;overflow:auto;margin:0}
.wave{margin-top:14px;background:#161b22;border:1px solid #30363d;
border-radius:8px;padding:14px}.wave canvas{display:block;width:100%;
height:190px;background:#090c10;border:1px solid #30363d;margin-top:8px}
.wave pre{white-space:pre-wrap;font-size:12px;color:#c9d1d9;
max-height:120px;overflow:auto;margin:8px 0 0}
@media(max-width:850px){main{grid-template-columns:1fr}
.preview img{max-height:60vh}}
</style>
<main>
<section class="preview">
<h1>Raspberry Pi 黑白灯光识别</h1>
<div class="size-control">
<span>画面大小</span>
<input id="preview_size" type="range" min="30" max="100" value="72">
<output id="preview_size_value">72%</output>
</div>
<img src="/video" alt="实时图像">
<section class="wave">
<b>实时 ROI 亮度波形与失败原因</b>
<canvas id="waveform"></canvas>
<pre id="diagnostics">等待诊断数据...</pre>
<a href="/diagnostics.csv">下载当前跟踪目标的最近 10 秒波形 CSV</a>
</section>
<section class="results"><b>最新结果</b><pre id="result">等待结果...</pre></section>
</section>
<aside class="panel">
<h1>调参与运行状态</h1>
<button class="continue" id="continue" type="button">继续识别（Enter）</button>
<div class="stats">
<div class="stat">识别帧率<b id="fps">--</b></div>
<div class="stat">跟踪灯数<b id="lights">--</b></div>
<div class="stat">识别状态<b id="recognition_state">--</b></div>
<div class="stat">本次追踪耗时<b id="tracking_time">--</b></div>
<div class="stat">继续至结果耗时<b id="continue_time">--</b></div>
<div class="stat">测试进度<b id="test_progress">--</b></div>
<div class="stat">测试目标<b id="test_target">--</b></div>
<div class="stat">误识次数<b id="test_misrecognitions">--</b></div>
<div class="stat">目标平均追踪<b id="test_average_tracking">--</b></div>
<div class="stat">目标继续平均<b id="test_average_continue">--</b></div>
</div>
<details class="advanced">
<summary>识别程序性能诊断</summary>
<div class="perf-grid">
<div class="perf-item">相机开始至结果<b id="camera_result_time">--</b></div>
<div class="perf-item">首完整块至结果<b id="block_result_time">--</b></div>
<div class="perf-item">首块一次成功<b id="first_block_success">--</b></div>
<div class="perf-item">本轮尝试次数<b id="attempts_to_result">--</b></div>
<div class="perf-item">成功解码CPU<b id="decode_cpu_time">--</b></div>
<div class="perf-item">累计解码CPU<b id="decode_total_cpu_time">--</b></div>
<div class="perf-item">调制筛选耗时<b id="modulation_wait">--</b></div>
<div class="perf-item">本轮相机丢帧<b id="frame_drops">--</b></div>
<div class="perf-item perf-wide">本轮失败阶段<b id="decode_failures">--</b></div>
</div>
</details>
<form id="settings">
<label>识别模式<select id="recognition_mode">
<option value="normal">常态模式：持续识别，不重置</option>
<option value="single">测试模式：单次识别</option>
<option value="continuous">测试模式：持续识别</option>
</select></label>
<label>测试目标次数 x<input id="test_repetitions" type="number" min="1" max="10000" step="1"></label>
<label>协议版本<select id="protocol_mode">
<option value="v4b">V4-B：4B5B + RS(6,4) + CRC-8</option>
<option value="v3">V3：4B5B + CRC-8</option>
<option value="v5">V5：BCH(16,5)，原始亮灭码元</option>
</select></label>
<label>目标帧率 FPS<input id="camera_fps" type="number" min="120" max="120" step="1"></label>
<label>曝光 μs<input id="exposure_us" type="number" min="100" step="10"></label>
<label>模拟增益<input id="analogue_gain" type="number" min="0.1" max="32" step="0.1"></label>
<label>开灯亮度阈值<input id="brightness_threshold" type="number" min="1" max="255" step="1"></label>
<label>灭灯亮度阈值<input id="off_brightness_threshold" type="number" min="1" max="255" step="1"></label>
<label>最小面积<input id="min_area" type="number" min="1" max="1000000" step="1"></label>
<label>帧间灭灯阈值 ms<input id="frame_gap_ms" type="number" min="1" max="5000" step="1"></label>
<label>图像流开关<input id="stream_enabled" type="checkbox"></label>
<label>图像流 FPS<input id="stream_fps" type="number" min="1" max="60" step="1"></label>
<button class="apply" type="submit">应用参数 / 开始或重置测试</button>
</form>
<div class="message" id="message">
参数会立即应用并保存。改变识别模式或测试次数会开始一组新测试。
</div>
</aside>
</main>
<script>
const fields=["camera_fps","exposure_us","analogue_gain",
"brightness_threshold","off_brightness_threshold","min_area",
"frame_gap_ms","stream_fps","test_repetitions"];
const byId=id=>document.getElementById(id);
function showMessage(text){byId("message").textContent=text}
function setPreviewSize(size){
 const value=Math.max(30,Math.min(100,Number(size)||72));
 document.querySelector(".preview").style.setProperty("--preview-size",value+"%");
 byId("preview_size").value=value;
 byId("preview_size_value").textContent=value+"%";
 localStorage.setItem("pi-camera-preview-size",String(value));
}
function updateExposureLimit(){
 const fps=Math.max(1,Number(byId("camera_fps").value)||1);
 const maxExposure=Math.max(100,Math.floor(1000000/fps)-100);
 byId("exposure_us").max=maxExposure;
}
async function loadSettings(){
 try{
  const response=await fetch("/settings",{cache:"no-store"});
  const data=await response.json();
  for(const key of fields){byId(key).value=data.values[key]}
  byId("protocol_mode").value=data.values.protocol_mode||"v4b";
  byId("recognition_mode").value=data.values.recognition_mode||"normal";
  byId("stream_enabled").checked=data.values.stream_enabled===true;
  updateExposureLimit();
  if(data.save_warning){showMessage(data.save_warning)}
 }catch(error){showMessage("读取参数失败："+error)}
}
byId("camera_fps").addEventListener("input",updateExposureLimit);
byId("settings").addEventListener("submit",async event=>{
 event.preventDefault();
 const values={};
 for(const key of fields){values[key]=Number(byId(key).value)}
 values.stream_enabled=byId("stream_enabled").checked;
 values.protocol_mode=byId("protocol_mode").value;
 values.recognition_mode=byId("recognition_mode").value;
 const response=await fetch("/settings",{method:"POST",
  headers:{"Content-Type":"application/json"},
  body:JSON.stringify(values)});
 const data=await response.json();
 if(data.ok){
  showMessage("参数已应用并保存。相机参数生效可能需要一两秒。");
  await loadSettings();
 }else{
  showMessage("参数错误："+data.errors.join("；"));
 }
});
byId("continue").addEventListener("click",async()=>{
 try{
  const response=await fetch("/continue",{method:"POST"});
  const data=await response.json();
  if(data.ok){showMessage(data.message||"识别已继续。");await updatePage()}
  else{showMessage(data.message||"当前模式不需要继续识别。")}
 }catch(error){showMessage("继续识别失败："+error)}
});
document.addEventListener("keydown",event=>{
 if(event.key!=="Enter"||event.repeat||event.isComposing){
  return;
 }
 const continueButton=byId("continue");
 if(continueButton.disabled){
  return;
 }
 event.preventDefault();
 continueButton.click();
});
function drawWaveform(data){
 const canvas=byId("waveform");
 const ratio=window.devicePixelRatio||1;
 const width=Math.max(300,canvas.clientWidth);
 const height=190;
 canvas.width=Math.floor(width*ratio);
 canvas.height=Math.floor(height*ratio);
 const ctx=canvas.getContext("2d");
 ctx.setTransform(ratio,0,0,ratio,0,0);
 ctx.clearRect(0,0,width,height);
 const colors=["#58a6ff","#3fb950","#f0883e","#db61a2","#a371f7","#39c5cf"];
 const yFor=v=>height-12-Math.max(0,Math.min(255,v))/255*(height-24);
 ctx.strokeStyle="#30363d";
 ctx.fillStyle="#8b949e";
 ctx.font="11px system-ui";
 for(const level of [0,64,128,192,255]){
  const y=yFor(level);
  ctx.beginPath();ctx.moveTo(34,y);ctx.lineTo(width-8,y);ctx.stroke();
  ctx.fillText(String(level),4,y+4);
 }
 const high=Number(byId("brightness_threshold").value)||180;
 const low=Number(byId("off_brightness_threshold").value)||145;
 ctx.setLineDash([6,4]);
 for(const [level,color,label] of [[high,"#f85149","ON+"],[low,"#d29922","OFF-"]]){
  const y=yFor(level);
  ctx.strokeStyle=color;ctx.beginPath();ctx.moveTo(34,y);
  ctx.lineTo(width-8,y);ctx.stroke();ctx.fillText(label,width-48,y-3);
 }
 ctx.setLineDash([]);
 const tracks=(data.tracks||[]).slice(-6);
 tracks.forEach((track,index)=>{
  const samples=track.waveform||[];
  if(samples.length<2)return;
  const color=colors[index%colors.length];
  const startAge=Math.min(samples[0].age_ms,-100);
  const plotWidth=width-42;
  ctx.strokeStyle=color;ctx.lineWidth=1.5;ctx.beginPath();
  samples.forEach((point,pointIndex)=>{
   const x=34+(point.age_ms-startAge)/(0-startAge)*plotWidth;
   const y=yFor(point.level);
   if(pointIndex===0)ctx.moveTo(x,y);else ctx.lineTo(x,y);
  });
  ctx.stroke();
  ctx.fillStyle=color;
  ctx.fillText(
   `L${track.track_id} ${track.on?"ON":"OFF"} ${track.level}`,
   40+index*90,
   13
  );
 });
 const counters=data.counters||{};
 const failures=counters.failures||{};
 const failureText=Object.entries(failures).map(
  ([key,value])=>`${key}=${value}`
 ).join(" ");
 const latest=data.last_failure;
 const latestText=latest
  ?`${latest.reason} L${latest.track_id} phase=${latest.phase_ms}ms ${latest.bits||""}`
  :"none";
 const capture=data.capture||{};
 const interval=capture.interval||{};
 byId("diagnostics").textContent=
  `采集=${capture.timestamp_source||"?"} FPS=${capture.recognizer_fps||0} `+
  `p95=${interval.p95_ms||0}ms p99=${interval.p99_ms||0}ms\n`+
  `调制候选=${counters.modulation_ready||0}  灭灯触发=${counters.gap_count||0}  `+
  `解码尝试=${counters.frame_attempts||0}  `+
  `有效帧=${counters.valid_frames||0}  新跟踪=${counters.track_recreated_count||0}\n`+
  `失败：${failureText||"none"}\n最后一次：${latestText}`;
}
async function updatePage(){
 try{
  const status=await fetch("/status",{cache:"no-store"}).then(r=>r.json());
  byId("fps").textContent=Number(status.recognizer_fps||0).toFixed(1);
  byId("lights").textContent=status.tracked_lights??"--";
  const paused=status.recognition_paused===true;
  const mode=status.recognition_mode||"normal";
  const test=status.test||{};
  const testCompleted=test.completed===true;
  byId("recognition_state").textContent=
    mode==="normal"?"常态识别中":
    paused&&testCompleted?"测试已完成":
    paused?"等待继续":
    mode==="single"?"单次识别中":"持续测试中";
  const continueButton=byId("continue");
  continueButton.disabled=!(paused&&mode!=="normal");
  continueButton.textContent=
    mode==="single"?"继续识别（Enter）":
    testCompleted?"重新开始持续测试（Enter）":
    "继续识别（Enter）";
  const testActive=test.active===true;
  byId("test_progress").textContent=testActive
    ?`${test.count||0} / ${test.repetitions||0}`:"--";
  byId("test_target").textContent=test.target||"--";
  byId("test_misrecognitions").textContent=testActive
    ?String(test.misrecognitions||0):"--";
  const trackingStats=test.tracking_time||{};
  const continueStats=test.continue_to_result||{};
  byId("test_average_tracking").textContent=
    Number.isFinite(trackingStats.average)
      ?`${Number(trackingStats.average).toFixed(0)} ms`:"--";
  byId("test_average_continue").textContent=
    Number.isFinite(continueStats.average)
      ?`${Number(continueStats.average).toFixed(0)} ms`:"--";
  const tracking=status.latest_tracking_time_ms;
  byId("tracking_time").textContent=Number.isFinite(tracking)
    ?Number(tracking).toFixed(0)+" ms":"--";
  const continueTime=status.latest_continue_to_result_ms;
  byId("continue_time").textContent=Number.isFinite(continueTime)
    ?Number(continueTime).toFixed(0)+" ms":"--";
  const perf=status.latest_performance||{};
  const msText=value=>Number.isFinite(value)
    ?Number(value).toFixed(1)+" ms":"--";
  byId("camera_result_time").textContent=msText(
    perf.camera_start_to_result_ms);
  byId("block_result_time").textContent=msText(
    perf.first_block_to_result_ms);
  byId("first_block_success").textContent=
    perf.first_block_success===true?"是":
    perf.first_block_success===false?"否":"--";
  byId("attempts_to_result").textContent=
    Number.isFinite(perf.attempts_to_result)
      ?String(perf.attempts_to_result):"--";
  byId("decode_cpu_time").textContent=msText(perf.decode_cpu_ms);
  byId("decode_total_cpu_time").textContent=msText(
    perf.decode_total_cpu_ms);
  byId("modulation_wait").textContent=msText(perf.modulation_wait_ms);
  byId("frame_drops").textContent=
    Number.isFinite(perf.frame_drops_to_result)
      ?String(perf.frame_drops_to_result):"--";
  const failureEntries=Object.entries(perf.decode_failures||{});
  byId("decode_failures").textContent=failureEntries.length
    ?failureEntries.map(([key,value])=>`${key}=${value}`).join(" ")
    :"none";
 }catch(error){}
 try{
  const result=await fetch("/result",{cache:"no-store"}).then(r=>r.json());
  byId("result").textContent=JSON.stringify(result,null,2);
 }catch(error){byId("result").textContent=String(error)}
 try{
  const diagnostics=await fetch(
   "/diagnostics",{cache:"no-store"}).then(r=>r.json());
  drawWaveform(diagnostics);
 }catch(error){byId("diagnostics").textContent=String(error)}
}
byId("preview_size").addEventListener("input",event=>setPreviewSize(event.target.value));
setPreviewSize(localStorage.getItem("pi-camera-preview-size")||72);
loadSettings();
updatePage();
setInterval(updatePage,500);
</script>""".encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return
        if path == "/settings":
            self._send_json(self.tuning.snapshot())
            return
        if path in ("/result", "/api/latest", "/api/events"):
            after_text = query.get("after", [None])[0]
            try:
                after = int(after_text) if after_text is not None else None
            except ValueError:
                after = None
            result = self.state.result_snapshot(after)
            body = json.dumps(result, ensure_ascii=False).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Cache-Control", "no-cache")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return
        if path == "/status":
            body = json.dumps(
                self.state.status_snapshot(), ensure_ascii=False
            ).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Cache-Control", "no-cache")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return
        if path == "/diagnostics":
            self._send_json(self.state.diagnostics_snapshot())
            return
        if path == "/diagnostics.csv":
            body = self.state.diagnostics_csv()
            self.send_response(200)
            self.send_header("Content-Type", "text/csv; charset=utf-8")
            self.send_header(
                "Content-Disposition",
                'attachment; filename="light-waveform.csv"',
            )
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return
        if path != "/video":
            self.send_error(404)
            return

        self.send_response(200)
        self.send_header("Age", "0")
        self.send_header("Cache-Control", "no-cache, private")
        self.send_header("Pragma", "no-cache")
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.end_headers()
        last_version = -1
        try:
            while True:
                values = self.tuning.snapshot()["values"]
                if not bool(values["stream_enabled"]):
                    time.sleep(0.2)
                    continue
                jpeg, version = self.state.frame_snapshot()
                if jpeg and version != last_version:
                    self.wfile.write(b"--frame\r\n")
                    self.wfile.write(b"Content-Type: image/jpeg\r\n")
                    self.wfile.write(
                        f"Content-Length: {len(jpeg)}\r\n\r\n".encode("ascii")
                    )
                    self.wfile.write(jpeg)
                    self.wfile.write(b"\r\n")
                    last_version = version
                time.sleep(1.0 / int(values["stream_fps"]))
        except (BrokenPipeError, ConnectionResetError):
            pass

    def do_POST(self) -> None:
        path = urlparse(self.path).path
        if path in ("/continue", "/api/continue"):
            started = self.state.request_resume()
            self._send_json(
                {
                    "ok": started,
                    "recognition_paused": (
                        not started
                        and self.state.is_recognition_paused()
                    ),
                    "message": (
                        "识别已继续"
                        if started
                        else "常态模式正在持续识别，或当前测试尚未完成"
                    ),
                },
                200 if started else 409,
            )
            return
        if path != "/settings":
            self.send_error(404)
            return
        try:
            length = int(self.headers.get("Content-Length", "0"))
        except ValueError:
            length = 0
        if length <= 0 or length > 8192:
            self._send_json({"ok": False, "errors": ["无效的请求长度"]}, 400)
            return
        try:
            updates = json.loads(self.rfile.read(length).decode("utf-8"))
            if not isinstance(updates, dict):
                raise ValueError("设置内容必须是 JSON 对象")
        except (ValueError, UnicodeDecodeError) as exc:
            self._send_json(
                {"ok": False, "errors": [str(exc)]},
                400,
            )
            return
        result = self.tuning.update(updates)
        self._send_json(result, 200 if result.get("ok") else 400)

    def log_message(self, format: str, *args: object) -> None:
        return


def capture_rgb_with_timestamp(
    camera: object,
) -> tuple[np.ndarray, float, float, str]:
    try:
        request = camera.capture_request()
        try:
            rgb = request.make_array("main")
            metadata = request.get_metadata()
        finally:
            request.release()
        sensor_timestamp = metadata.get("SensorTimestamp")
        if sensor_timestamp is not None:
            arrival = time.perf_counter()
            return (
                rgb,
                float(sensor_timestamp) / 1_000_000_000.0,
                arrival,
                "sensor",
            )
    except (
        AttributeError,
        KeyError,
        RuntimeError,
        TypeError,
        ValueError,
    ):
        pass
    rgb = camera.capture_array()
    arrival = time.perf_counter()
    return rgb, arrival, arrival, "arrival"


def interval_summary(intervals: deque[float]) -> dict[str, float | int]:
    values = sorted(intervals)
    if not values:
        return {
            "count": 0,
            "p50_ms": 0.0,
            "p95_ms": 0.0,
            "p99_ms": 0.0,
            "max_ms": 0.0,
        }

    def percentile(fraction: float) -> float:
        index = min(
            len(values) - 1,
            max(0, int(len(values) * fraction) - 1),
        )
        return round(values[index] * 1000.0, 2)

    return {
        "count": len(values),
        "p50_ms": percentile(0.50),
        "p95_ms": percentile(0.95),
        "p99_ms": percentile(0.99),
        "max_ms": round(values[-1] * 1000.0, 2),
    }


def main() -> None:
    from picamera2 import Picamera2

    tuning = RuntimeTuning()
    initial = tuning.snapshot()["values"]
    initial_fps = int(initial["camera_fps"])
    initial_exposure = int(initial["exposure_us"])
    initial_gain = float(initial["analogue_gain"])
    initial_frame_gap_ms = float(initial["frame_gap_ms"])
    initial_protocol_mode = normalize_protocol_mode(initial["protocol_mode"])
    camera = Picamera2()
    initial_controls_applied = True
    try:
        config = camera.create_video_configuration(
            main={"size": (WIDTH, HEIGHT), "format": "RGB888"},
            controls={
                "FrameRate": initial_fps,
                "FrameDurationLimits": (
                    int(1_000_000 / initial_fps),
                    int(1_000_000 / initial_fps),
                ),
                "ExposureTime": initial_exposure,
                "AnalogueGain": initial_gain,
                "AeEnable": False,
            },
        )
    except RuntimeError:
        initial_controls_applied = False
        config = camera.create_video_configuration(
            main={"size": (WIDTH, HEIGHT), "format": "RGB888"}
        )
    camera.configure(config)
    camera.start()

    state = SharedState()
    Handler.state = state
    Handler.tuning = tuning
    server = ThreadingHTTPServer(("0.0.0.0", PORT), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()

    tracker_frame_gap_ms = initial_frame_gap_ms
    tracker_protocol_mode = initial_protocol_mode
    tracker = LightTracker(
        PHYSICAL_SYMBOL_MS / 1000.0,
        tracker_frame_gap_ms / 1000.0,
        tracker_protocol_mode,
    )
    initial_camera_key = (
        initial_fps,
        initial_exposure,
        initial_gain,
    )
    applied_camera_key = (
        initial_camera_key if initial_controls_applied else None
    )
    attempted_camera_key: tuple[int, int, float] | None = None
    camera_retry_at = 0.0
    camera_apply_error = ""
    previous_capture_time: float | None = None
    previous_arrival = time.perf_counter()
    recognition_frame_drops = 0
    fps = 0.0
    processing_fps = 0.0
    encoded_at = 0.0
    diagnostics_at = 0.0
    interval_stats_at = 0.0
    interval_stats: dict[str, float | int] = interval_summary(
        deque()
    )
    capture_intervals: deque[float] = deque(maxlen=240)
    capture_timestamp_source = "unknown"
    last_event_key: tuple[int, int] | None = None
    print(f"Open http://<Raspberry-Pi-IP>:{PORT}/ on the PC")

    try:
        while True:
            (
                rgb,
                capture_now,
                arrival,
                capture_timestamp_source,
            ) = capture_rgb_with_timestamp(camera)
            if previous_capture_time is not None:
                delta = capture_now - previous_capture_time
                if delta > 0:
                    capture_intervals.append(delta)
                    fps = 0.9 * fps + 0.1 / delta
                    expected_interval = 1.0 / CAMERA_FPS
                    if delta > expected_interval * 1.5:
                        recognition_frame_drops += max(
                            1,
                            round(delta / expected_interval) - 1,
                        )
            previous_capture_time = capture_now
            arrival_delta = arrival - previous_arrival
            previous_arrival = arrival
            if arrival_delta > 0:
                processing_fps = (
                    0.9 * processing_fps + 0.1 / arrival_delta
                )

            tuning_snapshot = tuning.snapshot()
            values = tuning_snapshot["values"]
            camera_fps = int(values["camera_fps"])
            exposure_us = int(values["exposure_us"])
            analogue_gain = float(values["analogue_gain"])
            frame_gap_ms = float(values["frame_gap_ms"])
            protocol_mode = normalize_protocol_mode(values["protocol_mode"])
            recognition_mode = normalize_recognition_mode(
                values["recognition_mode"]
            )
            test_repetitions = int(values["test_repetitions"])
            state.configure_recognition(
                recognition_mode,
                test_repetitions,
            )
            camera_key = (camera_fps, exposure_us, analogue_gain)
            if (
                camera_key != applied_camera_key
                and (
                    camera_key != attempted_camera_key
                    or arrival >= camera_retry_at
                )
            ):
                attempted_camera_key = camera_key
                frame_duration = int(1_000_000 / camera_fps)
                try:
                    camera.set_controls(
                        {
                            "FrameRate": camera_fps,
                            "FrameDurationLimits": (
                                frame_duration,
                                frame_duration,
                            ),
                            "ExposureTime": exposure_us,
                            "AnalogueGain": analogue_gain,
                            "AeEnable": False,
                        }
                    )
                    applied_camera_key = camera_key
                    attempted_camera_key = camera_key
                    camera_apply_error = ""
                except Exception as exc:
                    camera_apply_error = (
                        f"camera settings apply failed: {exc}"
                    )
                    camera_retry_at = arrival + 2.0
            if (
                frame_gap_ms != tracker_frame_gap_ms
                or protocol_mode != tracker_protocol_mode
            ):
                tracker = LightTracker(
                    PHYSICAL_SYMBOL_MS / 1000.0,
                    frame_gap_ms / 1000.0,
                    protocol_mode,
                    capture_now,
                )
                tracker_frame_gap_ms = frame_gap_ms
                tracker_protocol_mode = protocol_mode
                recognition_frame_drops = 0

            if state.consume_resume_request():
                tracker = LightTracker(
                    PHYSICAL_SYMBOL_MS / 1000.0,
                    frame_gap_ms / 1000.0,
                    protocol_mode,
                    capture_now,
                )
                recognition_frame_drops = 0

            gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
            new_results: list[DecodedFrame] = []
            if not state.is_recognition_paused():
                new_results = tracker.update(
                    gray,
                    detect_lights(
                        gray,
                        int(values["brightness_threshold"]),
                        int(values["min_area"]),
                    ),
                    capture_now,
                    int(values["brightness_threshold"]),
                    int(values["off_brightness_threshold"]),
                )
                command_candidates = [
                    result
                    for result in new_results
                    if result.valid and result.message_type == 0
                ]
                command_result = (
                    max(
                        command_candidates,
                        key=lambda item: (
                            item.signal_quality,
                            -abs(item.decode_phase_ms),
                        ),
                    )
                    if command_candidates
                    else None
                )
                if command_result is not None:
                    command_result.frame_drops_to_result = (
                        recognition_frame_drops
                    )
                    state.process_command(command_result)
            warnings = []
            if fps > 0 and fps < 110.0:
                warnings.append("low_fps")
            if camera_apply_error:
                warnings.append("settings_apply_failed")
            completed_tracks = [
                track
                for track in tracker.tracks.values()
                if track.tracking_time_ms is not None
            ]
            latest_completed_track = (
                max(
                    completed_tracks,
                    key=lambda track: (
                        (
                            track.last_result.timestamp,
                            track.last_result.signal_quality,
                        )
                        if track.last_result is not None
                        else (0.0, 0.0)
                    ),
                )
                if completed_tracks
                else None
            )
            if capture_now - interval_stats_at >= 0.25:
                interval_stats = interval_summary(capture_intervals)
                interval_stats_at = capture_now
            state.set_status(
                {
                    "recognizer_fps": round(fps, 1),
                    "processing_fps": round(processing_fps, 1),
                    "tracked_lights": len(tracker.tracks),
                    "latest_tracking_time_ms": (
                        latest_completed_track.tracking_time_ms
                        if latest_completed_track is not None
                        else None
                    ),
                    "camera_fps_request": camera_fps,
                    "protocol_version": tracker_protocol_mode,
                    "protocol_mode": tracker_protocol_mode,
                    "protocol_name": PROTOCOLS[tracker_protocol_mode].name,
                    "protocol_symbol_ms": round(PHYSICAL_SYMBOL_MS, 3),
                    "protocol_block_ms": round(
                        PROTOCOLS[tracker_protocol_mode].block_ms,
                        3,
                    ),
                    "frame_gap_ms": frame_gap_ms,
                    "exposure_us": exposure_us,
                    "analogue_gain": analogue_gain,
                    "recognition_paused": state.is_recognition_paused(),
                    "recognition_mode": recognition_mode,
                    "latest_continue_to_result_ms": (
                        state.continue_timing_snapshot()
                    ),
                    "test": state.test_summary(),
                    "brightness_threshold": int(
                        values["brightness_threshold"]
                    ),
                    "off_brightness_threshold": int(
                        values["off_brightness_threshold"]
                    ),
                    "min_area": int(values["min_area"]),
                    "stream_enabled": bool(values["stream_enabled"]),
                    "stream_fps": int(values["stream_fps"]),
                    "capture_timestamp_source": capture_timestamp_source,
                    "frame_interval": interval_stats,
                    "diagnostics": {
                        "gaps": tracker.gap_count,
                        "attempts": tracker.frame_attempts,
                        "valid_frames": tracker.valid_frames,
                        "modulation_ready": sum(
                            1
                            for track in tracker.tracks.values()
                            if track.modulation_qualified
                        ),
                        "track_recreated": tracker.track_recreated_count,
                        "suppression_refresh": tracker.suppression_refresh_count,
                        "failures": dict(tracker.failure_counts),
                    },
                    "warning": ",".join(warnings),
                    "settings_error": camera_apply_error,
                    "settings_saved": not bool(
                        tuning_snapshot["save_warning"]
                    ),
                }
            )

            results = sorted(
                tracker.results.values(),
                key=lambda item: (item.timestamp, item.signal_quality),
                reverse=True,
            )
            result_payload: dict[str, object]
            if results:
                result_payload = results[0].as_dict()
                continue_to_result_ms = state.continue_timing_snapshot()
                if continue_to_result_ms is not None:
                    result_payload["continue_to_result_ms"] = (
                        continue_to_result_ms
                    )
            else:
                result_payload = {
                    "valid": False,
                    "message": "waiting for black-white frame",
                }

            if results:
                latest = results[0]
                event_key = (
                    latest.track_id,
                    int(latest.timestamp * 1_000_000),
                )
                if event_key != last_event_key:
                    last_event_key = event_key
                    state.publish_event(result_payload)

            if capture_now - diagnostics_at >= 0.1:
                diagnostics = tracker.diagnostics_snapshot(capture_now)
                diagnostics["capture"] = {
                    "timestamp_source": capture_timestamp_source,
                    "recognizer_fps": round(fps, 1),
                    "processing_fps": round(processing_fps, 1),
                    "interval": interval_stats,
                    "camera_fps_request": camera_fps,
                    "protocol_version": tracker_protocol_mode,
                    "protocol_name": PROTOCOLS[tracker_protocol_mode].name,
                    "protocol_symbol_ms": round(PHYSICAL_SYMBOL_MS, 3),
                    "protocol_block_ms": round(
                        PROTOCOLS[tracker_protocol_mode].block_ms,
                        3,
                    ),
                    "exposure_us": exposure_us,
                    "analogue_gain": analogue_gain,
                    "brightness_threshold": int(
                        values["brightness_threshold"]
                    ),
                    "off_brightness_threshold": int(
                        values["off_brightness_threshold"]
                    ),
                }
                state.set_diagnostics(diagnostics)
                diagnostics_at = capture_now

            stream_fps = int(values["stream_fps"])
            if (
                bool(values["stream_enabled"])
                and arrival - encoded_at >= 1.0 / stream_fps
            ):
                bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
                marked = annotate(
                    bgr,
                    tracker,
                    fps,
                    int(values["brightness_threshold"]),
                    int(values["off_brightness_threshold"]),
                )
                ok, encoded = cv2.imencode(
                    ".jpg",
                    marked,
                    [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY],
                )
                if ok:
                    state.set_frame(encoded.tobytes())
                    encoded_at = arrival
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        camera.stop()
        camera.close()


if __name__ == "__main__":
    main()
