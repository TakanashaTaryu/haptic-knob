"""
Standalone Hardware Test for ESP32-S2 Haptic Knob (without CoppeliaSim)
-----------------------------------------------------------------------
Use this script to verify:
  1. AS5600 I2C magnetic encoder readings (angle, velocity, raw 12-bit counts)
  2. L298N 12V DC motor torque response via virtual spring around 0 deg

Usage:
  python test_hardware.py --port COM5
"""

import argparse
import time
from haptic_bridge import KnobState, SerialKnobClient, clamp


def main() -> None:
    parser = argparse.ArgumentParser(description="Test ESP32-S2 encoder and L298N motor")
    parser.add_argument("--port", required=True, help="Serial port (e.g. COM5)")
    parser.add_argument("--baud", type=int, default=115200, help="Baud rate (default: 115200)")
    parser.add_argument("--stiffness", type=float, default=0.005, help="Virtual spring gain (torque/deg, default: 0.005)")
    parser.add_argument("--damping", type=float, default=0.0004, help="Velocity damping gain (default: 0.0004)")
    parser.add_argument("--deadband", type=float, default=5.0, help="Center deadband in degrees (default: 5.0)")
    parser.add_argument("--max-torque", type=float, default=0.25, help="Max normalized torque 0..1 (default: 0.25)")
    parser.add_argument("--invert-motor", action="store_true", help="Invert motor polarity (use if motor runs away)")
    args = parser.parse_args()

    knob = SerialKnobClient(args.port, args.baud, mock=False)
    knob.zero()
    state = KnobState()

    print("Hardware test running (virtual centering spring). Press Ctrl+C to stop.")
    try:
        while True:
            if knob.read_latest_state(state):
                if abs(state.angle_deg) <= args.deadband:
                    err_deg = 0.0
                else:
                    err_deg = state.angle_deg - (args.deadband if state.angle_deg > 0 else -args.deadband)

                torque = clamp(
                    (-args.stiffness * err_deg) - (args.damping * state.velocity_dps),
                    -args.max_torque,
                    args.max_torque,
                )
                if args.invert_motor:
                    torque = -torque
                knob.send_torque(torque)
                print(
                    f"\rangle={state.angle_deg:8.2f} deg | vel={state.velocity_dps:7.1f} dps | "
                    f"raw={state.raw_counts:4d} | torque={torque:+.2f}",
                    end="",
                    flush=True,
                )
            time.sleep(0.01)
    except KeyboardInterrupt:
        print("\nStopping motor...")
    finally:
        knob.close()


if __name__ == "__main__":
    main()
