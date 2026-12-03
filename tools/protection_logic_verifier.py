"""Python verification model mirroring PROD_PM2230_V19 Modbus RTU and 5-parameter trip logic."""

from dataclasses import dataclass
from enum import Enum
import math
import struct


class SystemState(str, Enum):
    INIT_SAFE = "INIT_SAFE"
    NORMAL = "NORMAL"
    WARNING = "WARNING"
    TRIPPED = "TRIPPED"
    SENSOR_ERROR = "SENSOR_ERROR"


@dataclass(frozen=True)
class ThresholdConfig:
    undervolt_v: float = 342.0
    overvolt_v: float = 399.0
    overcurrent_a: float = 29.49
    overload_w: float = 16500.0
    overheat_c: float = 100.0
    fault_validation_ms: int = 7000
    sensor_stale_ms: int = 3000


@dataclass(frozen=True)
class TelemetrySample:
    v_rs: float
    v_st: float
    v_tr: float
    i_r: float
    i_s: float
    i_t: float
    power_w: float
    temp_c: float
    meter_ok: bool = True
    pt100_ok: bool = True


def modbus_crc16(payload: bytes) -> int:
    """Compute Modbus RTU CRC-16 (polynomial 0xA001, initial value 0xFFFF)."""
    crc = 0xFFFF
    for byte in payload:
        crc ^= byte
        for _ in range(8):
            if crc & 1:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc


def build_read_holding_request(slave: int, start_reg: int, count: int) -> bytes:
    """Build a valid 8-byte Modbus RTU Read Holding Registers (0x03) frame."""
    header = bytes([
        slave & 0xFF,
        0x03,
        (start_reg >> 8) & 0xFF,
        start_reg & 0xFF,
        (count >> 8) & 0xFF,
        count & 0xFF,
    ])
    crc = modbus_crc16(header)
    return header + bytes([crc & 0xFF, (crc >> 8) & 0xFF])


def decode_float32(w1: int, w2: int, word_swap: bool = False) -> float:
    """Decode IEEE-754 32-bit float from two 16-bit Modbus words (ABCD or CDAB)."""
    hi = w2 if word_swap else w1
    lo = w1 if word_swap else w2
    raw = ((hi & 0xFFFF) << 16) | (lo & 0xFFFF)
    return struct.unpack(">f", raw.to_bytes(4, "big"))[0]


def encode_float32_words(val: float, word_swap: bool = False) -> tuple[int, int]:
    """Encode float into two 16-bit Modbus registers for round-trip verification."""
    raw = int.from_bytes(struct.pack(">f", val), "big")
    hi = (raw >> 16) & 0xFFFF
    lo = raw & 0xFFFF
    return (lo, hi) if word_swap else (hi, lo)


def decode_energy_kwh(regs: tuple[int, int, int, int]) -> float:
    """Decode 64-bit unsigned Wh energy register across 4 words into kWh."""
    wh = ((regs[0] & 0xFFFF) << 48) | ((regs[1] & 0xFFFF) << 32) | ((regs[2] & 0xFFFF) << 16) | (regs[3] & 0xFFFF)
    return wh / 1000.0


def evaluate_fault(sample: TelemetrySample, cfg: ThresholdConfig = ThresholdConfig()) -> tuple[bool, str]:
    """Evaluate 5-parameter trip priority matching PROD_PM2230_V19 firmware."""
    vals = (sample.v_rs, sample.v_st, sample.v_tr, sample.i_r, sample.i_s, sample.i_t, sample.power_w, sample.temp_c)
    if any(not math.isfinite(v) for v in vals):
        return True, "INVALID_MEASUREMENT"
    if not sample.meter_ok:
        return True, "METER_SENSOR_ERROR"
    if not sample.pt100_ok:
        return True, "PT100_SENSOR_ERROR"

    oc_r = sample.i_r >= cfg.overcurrent_a
    oc_s = sample.i_s >= cfg.overcurrent_a
    oc_t = sample.i_t >= cfg.overcurrent_a
    if oc_r or oc_s or oc_t:
        phases = "".join(p for flag, p in ((oc_r, "R"), (oc_s, "S"), (oc_t, "T")) if flag)
        return True, f"OC-{phases}"

    if sample.temp_c >= cfg.overheat_c:
        return True, "OVERHEAT"
    if sample.power_w >= cfg.overload_w:
        return True, "OVERLOAD"

    uv_phases = "".join(
        p for v, p in ((sample.v_rs, "R"), (sample.v_st, "S"), (sample.v_tr, "T")) if v < cfg.undervolt_v
    )
    if uv_phases:
        tag = "RST" if len(uv_phases) == 3 else "-".join(uv_phases) if len(uv_phases) == 2 else uv_phases
        return True, f"UNDERVOLTAGE-{tag}"

    ov_phases = "".join(
        p for v, p in ((sample.v_rs, "R"), (sample.v_st, "S"), (sample.v_tr, "T")) if v > cfg.overvolt_v
    )
    if ov_phases:
        tag = "RST" if len(ov_phases) == 3 else "-".join(ov_phases) if len(ov_phases) == 2 else ov_phases
        return True, f"OVERVOLTAGE-{tag}"

    return False, "NONE"


class ProtectionStateMachine:
    """Deterministic state machine with 7.0 s startup/fault debounce and NVS latch."""

    def __init__(self, cfg: ThresholdConfig = ThresholdConfig()) -> None:
        self.cfg = cfg
        self.state = SystemState.NORMAL
        self.contactor_closed = True
        self.latched_fault = ""
        self.fault_started_ms: int | None = None

    def step(self, sample: TelemetrySample, timestamp_ms: int) -> SystemState:
        if self.state == SystemState.TRIPPED:
            self.contactor_closed = False
            return self.state

        has_fault, code = evaluate_fault(sample, self.cfg)
        if not has_fault:
            self.fault_started_ms = None
            self.state = SystemState.NORMAL
            self.contactor_closed = True
            return self.state

        if self.fault_started_ms is None:
            self.fault_started_ms = timestamp_ms
            self.state = SystemState.WARNING
            self.contactor_closed = True
            return self.state

        if timestamp_ms - self.fault_started_ms >= self.cfg.fault_validation_ms:
            self.latched_fault = code
            self.state = (
                SystemState.SENSOR_ERROR
                if code in ("METER_SENSOR_ERROR", "PT100_SENSOR_ERROR")
                else SystemState.TRIPPED
            )
            self.contactor_closed = False
            return self.state

        self.state = SystemState.WARNING
        return self.state

    def reset_latch(self, sample: TelemetrySample) -> bool:
        """Allow manual reset only after live telemetry returns within nominal limits."""
        has_fault, _ = evaluate_fault(sample, self.cfg)
        if has_fault:
            return False
        self.state = SystemState.NORMAL
        self.latched_fault = ""
        self.fault_started_ms = None
        self.contactor_closed = True
        return True
