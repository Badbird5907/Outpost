#!/usr/bin/env python3
"""Test the ESP32 servo and dual-motor controller over TCP.

Examples:
    python servo_test.py 192.168.1.50 ping
    python servo_test.py 192.168.1.50 cw 40
    python servo_test.py 192.168.1.50 ccw 75 --duration 2
    python servo_test.py 192.168.1.50 stop
    python servo_test.py 192.168.1.50 motors-start 25 --duration 5
    python servo_test.py 192.168.1.50 motors-stop
    python servo_test.py 192.168.1.50
"""

from __future__ import annotations

import argparse
import socket
import sys
import time
from dataclasses import dataclass


DEFAULT_PORT = 4242
DEFAULT_TIMEOUT_SECONDS = 3.0
DEFAULT_MOVE_DURATION_SECONDS = 1.0
DEFAULT_MOTOR_DURATION_SECONDS = 5.0
MAX_RESPONSE_BYTES = 256
SERVO_MIN_SPEED_PERCENT = 0
SERVO_MAX_SPEED_PERCENT = 100
SERVO_SLEW_RATE_PERCENT_PER_SECOND = 200
MOTOR_MIN_THROTTLE_PERCENT = 0
MOTOR_MAX_THROTTLE_PERCENT = 35


class ControllerTestError(RuntimeError):
    """Raised when the connection or protocol cannot complete a test."""


@dataclass
class ControllerClient:
    host: str
    port: int = DEFAULT_PORT
    timeout: float = DEFAULT_TIMEOUT_SECONDS

    def __post_init__(self) -> None:
        self._socket: socket.socket | None = None
        self._reader = None

    def connect(self) -> str:
        self._socket = socket.create_connection(
            (self.host, self.port), timeout=self.timeout
        )
        self._socket.settimeout(self.timeout)
        self._reader = self._socket.makefile("rb")

        banner = self._read_line()
        if banner != "OK READY 3":
            self.close()
            raise ControllerTestError(f"server rejected connection: {banner}")
        return banner

    def close(self) -> None:
        if self._reader is not None:
            self._reader.close()
            self._reader = None
        if self._socket is not None:
            self._socket.close()
            self._socket = None

    def __enter__(self) -> ControllerClient:
        self.connect()
        return self

    def __exit__(self, exc_type, exc_value, traceback) -> None:
        self.close()

    def command(self, command: str) -> str:
        if self._socket is None:
            raise ControllerTestError("client is not connected")
        if "\r" in command or "\n" in command:
            raise ValueError("command must not contain a line terminator")

        try:
            self._socket.sendall(command.encode("ascii") + b"\n")
            return self._read_line()
        except (OSError, UnicodeError) as error:
            raise ControllerTestError(f"command failed: {error}") from error

    def move(self, direction: str, speed: int) -> str:
        return self.command(f"SERVO MOVE {direction.upper()} {speed}")

    def servo_stop(self) -> str:
        return self.command("SERVO STOP")

    def motors_start(self, throttle: int) -> str:
        return self.command(f"MOTORS START {throttle}")

    def motors_stop(self) -> str:
        return self.command("MOTORS STOP")

    def _read_line(self) -> str:
        if self._reader is None:
            raise ControllerTestError("client is not connected")

        try:
            data = self._reader.readline(MAX_RESPONSE_BYTES + 1)
        except OSError as error:
            raise ControllerTestError(f"failed to read response: {error}") from error

        if not data:
            raise ControllerTestError("server closed the connection")
        if len(data) > MAX_RESPONSE_BYTES or not data.endswith(b"\n"):
            raise ControllerTestError("server response was too long or incomplete")

        try:
            return data.rstrip(b"\r\n").decode("ascii")
        except UnicodeDecodeError as error:
            raise ControllerTestError("server response was not ASCII") from error


def servo_speed(value: str) -> int:
    speed = int(value)
    if not SERVO_MIN_SPEED_PERCENT <= speed <= SERVO_MAX_SPEED_PERCENT:
        raise argparse.ArgumentTypeError(
            f"speed must be {SERVO_MIN_SPEED_PERCENT} through "
            f"{SERVO_MAX_SPEED_PERCENT}"
        )
    return speed


def motor_throttle(value: str) -> int:
    throttle = int(value)
    if not MOTOR_MIN_THROTTLE_PERCENT <= throttle <= MOTOR_MAX_THROTTLE_PERCENT:
        raise argparse.ArgumentTypeError(
            f"throttle must be {MOTOR_MIN_THROTTLE_PERCENT} through "
            f"{MOTOR_MAX_THROTTLE_PERCENT}"
        )
    return throttle


def nonnegative_float(value: str) -> float:
    parsed = float(value)
    if parsed < 0:
        raise argparse.ArgumentTypeError("value must be zero or greater")
    return parsed


def require_ok(response: str) -> str:
    if response.startswith("ERR "):
        raise ControllerTestError(f"ESP32 returned {response}")
    if not response.startswith("OK "):
        raise ControllerTestError(f"unexpected response: {response}")
    return response


def stop_settle_seconds(speed: int) -> float:
    return speed / SERVO_SLEW_RATE_PERCENT_PER_SECOND + 0.05


def run_timed_move(
    client: ControllerClient, direction: str, speed: int, duration: float
) -> None:
    print(require_ok(client.move(direction, speed)))
    try:
        time.sleep(duration)
    finally:
        print(require_ok(client.servo_stop()))
        # Keep the connection open long enough for the firmware's normal stop
        # ramp to finish. Disconnecting earlier invokes its immediate safety stop.
        time.sleep(stop_settle_seconds(speed))


def run_timed_motors(
    client: ControllerClient, throttle: int, duration: float
) -> None:
    print(require_ok(client.motors_start(throttle)))
    try:
        time.sleep(duration)
    finally:
        print(require_ok(client.motors_stop()))


def print_interactive_help() -> None:
    print("Commands:")
    print("  cw Z             rotate clockwise at speed Z (0..100)")
    print("  ccw Z            rotate counterclockwise at speed Z (0..100)")
    print("  stop             slew smoothly to a stop")
    print("  motors Z         ramp both motors to throttle Z (0..35)")
    print("  motors-stop      stop both motors immediately")
    print("  ping             check the connection")
    print("  help             show this command list")
    print("  quit             stop and close the connection")


def run_interactive(client: ControllerClient) -> None:
    print_interactive_help()

    while True:
        try:
            text = input("controller> ").strip()
        except EOFError:
            print()
            text = "quit"

        if not text:
            continue

        parts = text.split()
        action = parts[0].lower()

        try:
            if action in {"quit", "exit"} and len(parts) == 1:
                print(require_ok(client.motors_stop()))
                print(require_ok(client.servo_stop()))
                time.sleep(stop_settle_seconds(SERVO_MAX_SPEED_PERCENT))
                return
            if action in {"help", "?"} and len(parts) == 1:
                print_interactive_help()
                continue
            if action == "ping" and len(parts) == 1:
                print(require_ok(client.command("PING")))
                continue
            if action == "stop" and len(parts) == 1:
                print(require_ok(client.servo_stop()))
                continue
            if action in {"cw", "ccw"} and len(parts) == 2:
                print(require_ok(client.move(action, servo_speed(parts[1]))))
                continue
            if action == "motors" and len(parts) == 2:
                print(require_ok(client.motors_start(motor_throttle(parts[1]))))
                continue
            if action == "motors-stop" and len(parts) == 1:
                print(require_ok(client.motors_stop()))
                continue

            print("Invalid command. Type 'help' for the command list.")
        except (ControllerTestError, ValueError, argparse.ArgumentTypeError) as error:
            print(f"Error: {error}")


def add_move_parser(commands, direction: str) -> None:
    move_parser = commands.add_parser(
        direction, help=f"rotate {direction} at the requested speed"
    )
    move_parser.add_argument("speed", type=servo_speed)
    move_parser.add_argument(
        "--duration",
        type=nonnegative_float,
        default=DEFAULT_MOVE_DURATION_SECONDS,
        help="movement duration in seconds before stopping (default: 1)",
    )


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Test the ESP32 TCP servo and dual-motor controller."
    )
    parser.add_argument("host", help="ESP32 IP address or hostname")
    parser.add_argument(
        "--port", type=int, default=DEFAULT_PORT, help="TCP port (default: 4242)"
    )
    parser.add_argument(
        "--timeout",
        type=nonnegative_float,
        default=DEFAULT_TIMEOUT_SECONDS,
        help="socket timeout in seconds (default: 3)",
    )

    commands = parser.add_subparsers(dest="action")
    commands.add_parser("ping", help="send PING")
    add_move_parser(commands, "cw")
    add_move_parser(commands, "ccw")
    commands.add_parser("stop", help="command a smooth stop")
    motors_start_parser = commands.add_parser(
        "motors-start", help="ramp both motors to the requested throttle"
    )
    motors_start_parser.add_argument("throttle", type=motor_throttle)
    motors_start_parser.add_argument(
        "--duration",
        type=nonnegative_float,
        default=DEFAULT_MOTOR_DURATION_SECONDS,
        help="run duration before an immediate motor stop (default: 5)",
    )
    commands.add_parser("motors-stop", help="stop both motors immediately")
    commands.add_parser("interactive", help="open the interactive command prompt")
    return parser


def main() -> int:
    args = build_parser().parse_args()

    try:
        with ControllerClient(args.host, args.port, args.timeout) as client:
            print(f"Connected to {args.host}:{args.port} (protocol v3)")

            if args.action == "ping":
                print(require_ok(client.command("PING")))
            elif args.action in {"cw", "ccw"}:
                run_timed_move(client, args.action, args.speed, args.duration)
            elif args.action == "stop":
                print(require_ok(client.servo_stop()))
            elif args.action == "motors-start":
                run_timed_motors(client, args.throttle, args.duration)
            elif args.action == "motors-stop":
                print(require_ok(client.motors_stop()))
            else:
                run_interactive(client)
    except (OSError, ControllerTestError) as error:
        print(f"Error: {error}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print(
            "\nInterrupted; connection closed for immediate servo and motor stop.",
            file=sys.stderr,
        )
        return 130

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
