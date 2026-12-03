import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

from protection_logic_verifier import (  # noqa: E402
    ProtectionStateMachine,
    SystemState,
    TelemetrySample,
    build_read_holding_request,
    decode_energy_kwh,
    decode_float32,
    encode_float32_words,
    evaluate_fault,
    modbus_crc16,
)


class MotorProtectionVerificationTests(unittest.TestCase):
    def test_modbus_crc_and_pm2230_frame(self):
        frame = build_read_holding_request(slave=1, start_reg=3019, count=6)
        self.assertEqual(len(frame), 8)
        self.assertEqual(frame[:2], b"\x01\x03")
        rx_crc = frame[6] | (frame[7] << 8)
        self.assertEqual(rx_crc, modbus_crc16(frame[:6]))

    def test_float32_abcd_and_cdab_decoding(self):
        w1, w2 = encode_float32_words(380.25, word_swap=False)
        self.assertAlmostEqual(decode_float32(w1, w2, word_swap=False), 380.25, places=4)
        s1, s2 = encode_float32_words(25.64, word_swap=True)
        self.assertAlmostEqual(decode_float32(s1, s2, word_swap=True), 25.64, places=4)

    def test_64bit_energy_decoding_kwh(self):
        # 18,143,197 Wh = 18,143.197 kWh encoded across 4 big-endian words
        wh = 18143197
        regs = ((wh >> 48) & 0xFFFF, (wh >> 32) & 0xFFFF, (wh >> 16) & 0xFFFF, wh & 0xFFFF)
        self.assertAlmostEqual(decode_energy_kwh(regs), 18143.197, places=3)

    def test_dol_startup_inrush_rides_through_within_7_seconds(self):
        fsm = ProtectionStateMachine()
        inrush = TelemetrySample(378.0, 379.0, 377.0, 175.0, 172.0, 174.0, 14500.0, 48.0)
        nominal = TelemetrySample(380.0, 380.0, 380.0, 25.64, 25.60, 25.62, 14800.0, 52.0)

        self.assertEqual(fsm.step(inrush, 0), SystemState.WARNING)
        self.assertTrue(fsm.contactor_closed)
        self.assertEqual(fsm.step(inrush, 4500), SystemState.WARNING)
        self.assertTrue(fsm.contactor_closed)

        # Inrush settles before 7.0 s -> returns to NORMAL without nuisance trip
        self.assertEqual(fsm.step(nominal, 5000), SystemState.NORMAL)
        self.assertEqual(fsm.latched_fault, "")

    def test_sustained_overcurrent_trips_and_latches_nvs(self):
        fsm = ProtectionStateMachine()
        fault = TelemetrySample(380.0, 380.0, 380.0, 31.50, 25.60, 25.60, 15200.0, 58.0)
        nominal = TelemetrySample(380.0, 380.0, 380.0, 25.64, 25.60, 25.62, 14800.0, 58.0)

        self.assertEqual(fsm.step(fault, 1000), SystemState.WARNING)
        self.assertEqual(fsm.step(fault, 8000), SystemState.TRIPPED)
        self.assertFalse(fsm.contactor_closed)
        self.assertEqual(fsm.latched_fault, "OC-R")

        # Cannot auto-reset even if current drops back until operator resets when healthy
        self.assertEqual(fsm.step(nominal, 9000), SystemState.TRIPPED)
        self.assertFalse(fsm.reset_latch(fault))
        self.assertTrue(fsm.reset_latch(nominal))
        self.assertEqual(fsm.state, SystemState.NORMAL)
        self.assertTrue(fsm.contactor_closed)

    def test_five_parameter_priority_thresholds(self):
        self.assertEqual(
            evaluate_fault(TelemetrySample(380, 380, 380, 25.0, 25.0, 25.0, 14000, 100.5)),
            (True, "OVERHEAT"),
        )
        self.assertEqual(
            evaluate_fault(TelemetrySample(380, 380, 380, 25.0, 25.0, 25.0, 16500, 65.0)),
            (True, "OVERLOAD"),
        )
        self.assertEqual(
            evaluate_fault(TelemetrySample(341.0, 380, 380, 24.0, 24.0, 24.0, 14000, 65.0)),
            (True, "UNDERVOLTAGE-R"),
        )
        self.assertEqual(
            evaluate_fault(TelemetrySample(400.0, 400.0, 400.0, 24.0, 24.0, 24.0, 14000, 65.0)),
            (True, "OVERVOLTAGE-RST"),
        )


if __name__ == "__main__":
    unittest.main()
