"""
Bidirectional Haptic Knob Bridge: ESP32-S2 <-> CoppeliaSim (ZeroMQ Remote API)
------------------------------------------------------------------------------
Reads knob angle and angular velocity from ESP32-S2 over USB Serial,
commands a CoppeliaSim joint, and feeds simulated contact/resistance torque
back to the L298N motor driver on the ESP32-S2.

Usage examples:
  python haptic_bridge.py --list-ports
  python haptic_bridge.py --port COM5 --joint /Revolute_joint
  python haptic_bridge.py --port COM5 --joint /Revolute_joint --mode physics
  python haptic_bridge.py --mock-serial --mock-sim --mode spring
"""

from __future__ import annotations

import argparse
import math
import signal
import sys
import time
from dataclasses import dataclass
from typing import Optional


@dataclass
class KnobState:
    angle_deg: float = 0.0
    velocity_dps: float = 0.0
    raw_counts: int = 0
    timestamp: float = 0.0


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def list_serial_ports() -> None:
    try:
        from serial.tools import list_ports
    except ImportError:
        print("pyserial is not installed. Run: pip install -r requirements.txt")
        return

    ports = list(list_ports.comports())
    if not ports:
        print("No serial ports found.")
        return
    print("Available serial ports:")
    for p in ports:
        print(f"  {p.device:10s} - {p.description}")


class SerialKnobClient:
    """Handles non-blocking line-based serial communication with ESP32-S2."""

    def __init__(self, port: str, baud: int, mock: bool = False) -> None:
        self.mock = mock
        self._ser = None
        self._mock_angle = 0.0
        self._mock_vel = 0.0
        self._last_torque = 0.0

        if not self.mock:
            import serial

            self._ser = serial.Serial(port, baud, timeout=0.01)
            time.sleep(0.5)
            self._ser.reset_input_buffer()

    def zero(self) -> None:
        if not self.mock and self._ser is not None:
            self._ser.write(b"Z\n")

    def send_torque(self, torque_norm: float) -> None:
        torque_norm = clamp(torque_norm, -1.0, 1.0)
        self._last_torque = torque_norm
        if not self.mock and self._ser is not None:
            cmd = f"T,{torque_norm:.3f}\n".encode("ascii")
            self._ser.write(cmd)

    def stop_motor(self) -> None:
        self._last_torque = 0.0
        if not self.mock and self._ser is not None:
            try:
                self._ser.write(b"S\n")
            except Exception:
                pass

    def read_latest_state(self, state: KnobState) -> bool:
        """Drains serial buffer and updates `state` with the newest `K,...` frame."""
        if self.mock:
            # Simple mock dynamics for offline testing
            dt = 0.01
            self._mock_vel = (self._mock_vel * 0.92) + (self._last_torque * 120.0 * dt)
            self._mock_angle += self._mock_vel * dt
            state.angle_deg = self._mock_angle
            state.velocity_dps = self._mock_vel
            state.raw_counts = int((self._mock_angle % 360.0) / 360.0 * 4096)
            state.timestamp = time.monotonic()
            return True

        if self._ser is None:
            return False

        updated = False
        while self._ser.in_waiting > 0:
            raw_line = self._ser.readline()
            if not raw_line:
                break
            line = raw_line.decode("ascii", errors="ignore").strip()
            if not line.startswith("K,"):
                continue
            parts = line.split(",")
            if len(parts) < 4:
                continue
            try:
                state.angle_deg = float(parts[1])
                state.velocity_dps = float(parts[2])
                state.raw_counts = int(parts[3])
                state.timestamp = time.monotonic()
                updated = True
            except ValueError:
                continue
        return updated

    def close(self) -> None:
        self.stop_motor()
        if self._ser is not None:
            self._ser.close()


def list_coppeliasim_joints(host: str, port: int) -> None:
    from coppeliasim_zmqremoteapi_client import RemoteAPIClient

    client = RemoteAPIClient(host=host, port=port)
    sim = client.require("sim")
    handles = sim.getObjectsInTree(sim.handle_scene, sim.object_joint_type, 0)
    if not handles:
        print("No joints found in the current CoppeliaSim scene.")
        print("Add a Revolute Joint in CoppeliaSim (Add -> Joint -> Revolute) first.")
        return
    print("Joints in current CoppeliaSim scene:")
    for h in handles:
        alias = sim.getObjectAlias(h, 1)
        print(f"  {alias}")


class CoppeliaSimBridge:
    """Wraps CoppeliaSim ZeroMQ Remote API calls for a single revolute joint."""

    def __init__(self, host: str, port: int, joint_path: str, mock: bool = False) -> None:
        self.mock = mock
        self.joint_path = joint_path
        self._sim = None
        self._joint_handle = -1
        self._mock_actual_rad = 0.0
        self._mock_target_rad = 0.0

        if not self.mock:
            from coppeliasim_zmqremoteapi_client import RemoteAPIClient

            client = RemoteAPIClient(host=host, port=port)
            self._sim = client.require("sim")
            self._is_kinematic = False
            try:
                self._joint_handle = self._sim.getObject(joint_path)
            except Exception as exc:
                print(f"\nError: Joint '{joint_path}' not found in CoppeliaSim scene ({exc}).")
                list_coppeliasim_joints(host, port)
                raise

            mode, _ = self._sim.getJointMode(self._joint_handle)
            if mode == self._sim.jointmode_kinematic:
                self._is_kinematic = True
            else:
                # Ensure dynamic motor + position control loop are enabled so setJointTargetPosition works
                motor_on = self._sim.getObjectInt32Param(self._joint_handle, self._sim.jointintparam_motor_enabled)
                ctrl_on = self._sim.getObjectInt32Param(self._joint_handle, self._sim.jointintparam_ctrl_enabled)
                if not motor_on or not ctrl_on:
                    print(f"Enabling Motor & Position Control Loop on '{joint_path}'...")
                    self._sim.setObjectInt32Param(self._joint_handle, self._sim.jointintparam_motor_enabled, 1)
                    self._sim.setObjectInt32Param(self._joint_handle, self._sim.jointintparam_ctrl_enabled, 1)

            children = self._sim.getObjectsInTree(self._joint_handle, self._sim.handle_all, 1)
            if not children:
                print(
                    f"Warning: '{joint_path}' has no child object attached. "
                    "Attach a dynamic Cuboid/Shape under it in CoppeliaSim so you can see rotation and collisions."
                )

            # Start simulation if it is currently stopped
            sim_state = self._sim.getSimulationState()
            if sim_state == self._sim.simulation_stopped:
                self._sim.startSimulation()
                time.sleep(0.2)

    def step(self, target_rad: float) -> tuple[float, float]:
        """
        Commands the CoppeliaSim joint to `target_rad` and returns
        (actual_rad, joint_force_nm).
        """
        if self.mock:
            self._mock_target_rad = target_rad
            # Simulate a virtual obstacle wall at +1.0 rad (~57.3 deg)
            wall_rad = 1.0
            if target_rad > wall_rad:
                self._mock_actual_rad = wall_rad
                penetration = target_rad - wall_rad
                return self._mock_actual_rad, -penetration * 2.5
            self._mock_actual_rad = target_rad
            return self._mock_actual_rad, 0.0

        assert self._sim is not None
        if self._is_kinematic:
            self._sim.setJointPosition(self._joint_handle, target_rad)
        else:
            self._sim.setJointTargetPosition(self._joint_handle, target_rad)
        actual_rad = float(self._sim.getJointPosition(self._joint_handle))
        try:
            joint_force = float(self._sim.getJointForce(self._joint_handle))
        except Exception:
            joint_force = 0.0
        return actual_rad, joint_force


def compute_haptic_torque(
    mode: str,
    state: KnobState,
    target_rad: float,
    actual_rad: float,
    joint_force: float,
    force_gain: float,
    error_gain: float,
    damping_gain: float,
    error_deadband_deg: float,
    max_torque: float,
) -> float:
    """Computes normalized motor torque [-max_torque, max_torque] for the chosen haptic mode."""
    vel_rad = math.radians(state.velocity_dps)
    damping = -damping_gain * vel_rad

    if mode == "physics":
        # Ignore small tracking lag below error_deadband_deg so free rotation feels smooth
        raw_error_rad = actual_rad - target_rad
        deadband_rad = math.radians(max(0.0, error_deadband_deg))
        if abs(raw_error_rad) <= deadband_rad:
            error_rad = 0.0
        else:
            error_rad = math.copysign(abs(raw_error_rad) - deadband_rad, raw_error_rad)
        torque = (error_gain * error_rad) + (force_gain * joint_force) + damping
    elif mode == "spring":
        # Virtual centering spring around 0 deg
        torque = (-0.25 * target_rad) + damping
    elif mode == "wall":
        # Virtual hard stops at +/- 90 deg
        limit_rad = math.radians(90.0)
        if target_rad > limit_rad:
            torque = -0.8 * (target_rad - limit_rad) + damping
        elif target_rad < -limit_rad:
            torque = -0.8 * (target_rad + limit_rad) + damping
        else:
            torque = damping
    elif mode == "detent":
        # Virtual rotary clicks every 30 deg
        step_rad = math.radians(30.0)
        nearest = round(target_rad / step_rad) * step_rad
        torque = 0.5 * (nearest - target_rad) + damping
    else:
        torque = 0.0

    limit = clamp(max_torque, 0.0, 1.0)
    return clamp(torque, -limit, limit)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Bidirectional Haptic Knob <-> CoppeliaSim ZeroMQ Bridge"
    )
    parser.add_argument("--list-ports", action="store_true", help="List available serial ports and exit")
    parser.add_argument("--list-joints", action="store_true", help="List joint paths in the active CoppeliaSim scene and exit")
    parser.add_argument("--port", default="COM3", help="Serial port for ESP32-S3 (e.g. COM8 or /dev/ttyACM0)")
    parser.add_argument("--baud", type=int, default=115200, help="Serial baud rate (default: 115200)")
    parser.add_argument("--host", default="localhost", help="CoppeliaSim ZeroMQ host (default: localhost)")
    parser.add_argument("--sim-port", type=int, default=23000, help="CoppeliaSim ZeroMQ port (default: 23000)")
    parser.add_argument("--joint", default="/Revolute_joint", help="CoppeliaSim joint path (default: /Revolute_joint)")
    parser.add_argument("--scale", type=float, default=1.0, help="Gear ratio from knob angle to sim joint angle")
    parser.add_argument(
        "--mode",
        choices=["physics", "spring", "wall", "detent"],
        default="physics",
        help="Haptic feedback mode (default: physics)",
    )
    parser.add_argument("--force-gain", type=float, default=0.03, help="Gain on CoppeliaSim getJointForce (default: 0.03)")
    parser.add_argument("--error-gain", type=float, default=0.45, help="Gain on (actual - target) joint error (default: 0.45)")
    parser.add_argument("--damping-gain", type=float, default=0.015, help="Viscous damping gain (default: 0.015)")
    parser.add_argument("--error-deadband", type=float, default=3.0, help="Deadband in degrees before error torque engages (default: 3.0)")
    parser.add_argument("--max-torque", type=float, default=0.45, help="Maximum normalized motor torque 0..1 (default: 0.45)")
    parser.add_argument("--smoothing", type=float, default=0.35, help="Torque low-pass filter alpha 0..1 (default: 0.35)")
    parser.add_argument("--invert-motor", action="store_true", help="Invert motor torque polarity (use if motor runs away)")
    parser.add_argument("--hz", type=float, default=100.0, help="Control loop rate in Hz (default: 100)")
    parser.add_argument("--mock-serial", action="store_true", help="Run without physical ESP32-S2")
    parser.add_argument("--mock-sim", action="store_true", help="Run without CoppeliaSim")
    parser.add_argument("--max-steps", type=int, default=0, help="Stop after N loops (0 = run forever)")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    if args.list_ports:
        list_serial_ports()
        return 0
    if args.list_joints:
        list_coppeliasim_joints(args.host, args.sim_port)
        return 0

    running = True

    def handle_sigint(_sig: int, _frame: object) -> None:
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, handle_sigint)

    print(f"Connecting to ESP32-S3 on {args.port} @ {args.baud} (mock={args.mock_serial})...")
    knob = SerialKnobClient(args.port, args.baud, mock=args.mock_serial)

    try:
        print(f"Connecting to CoppeliaSim at {args.host}:{args.sim_port}, joint='{args.joint}' (mock={args.mock_sim})...")
        sim_bridge = CoppeliaSimBridge(args.host, args.sim_port, args.joint, mock=args.mock_sim)
    except Exception:
        knob.close()
        return 1

    knob.zero()
    state = KnobState()
    period = 1.0 / max(args.hz, 1.0)
    step_count = 0
    last_print = time.monotonic()
    filtered_torque = 0.0
    alpha = clamp(args.smoothing, 0.05, 1.0)

    print("Bridge active. Press Ctrl+C to stop.")
    try:
        while running:
            loop_start = time.monotonic()

            knob.read_latest_state(state)
            target_rad = math.radians(state.angle_deg * args.scale)

            actual_rad, joint_force = sim_bridge.step(target_rad)

            raw_torque = compute_haptic_torque(
                mode=args.mode,
                state=state,
                target_rad=target_rad,
                actual_rad=actual_rad,
                joint_force=joint_force,
                force_gain=args.force_gain,
                error_gain=args.error_gain,
                damping_gain=args.damping_gain,
                error_deadband_deg=args.error_deadband,
                max_torque=args.max_torque,
            )
            if args.invert_motor:
                raw_torque = -raw_torque
            filtered_torque = (1.0 - alpha) * filtered_torque + alpha * raw_torque
            knob.send_torque(filtered_torque)

            if loop_start - last_print >= 0.25:
                last_print = loop_start
                print(
                    f"knob={state.angle_deg:7.2f} deg | "
                    f"sim_actual={math.degrees(actual_rad):7.2f} deg | "
                    f"force={joint_force:6.3f} | "
                    f"cmd_torque={filtered_torque:+.3f}"
                )

            step_count += 1
            if args.max_steps > 0 and step_count >= args.max_steps:
                break

            elapsed = time.monotonic() - loop_start
            if elapsed < period:
                time.sleep(period - elapsed)
    finally:
        knob.close()
        print("Motor stopped and serial connection closed.")

    return 0


if __name__ == "__main__":
    sys.exit(main())
