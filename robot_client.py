"""Asynchronous client for the ESP32 robot controller protocol."""

from __future__ import annotations

import asyncio
from dataclasses import dataclass, field


PROTOCOL_BANNER = "OK READY 4"
DEFAULT_ROBOT_PORT = 4242
DEFAULT_TIMEOUT_SECONDS = 3.0
MAX_RESPONSE_BYTES = 256


class RobotClientError(RuntimeError):
    """Base error raised by the asynchronous robot client."""


class RobotUnavailableError(RobotClientError):
    """Raised when a command is attempted without a live connection."""


class RobotProtocolError(RobotClientError):
    """Raised when the controller returns an invalid protocol response."""


class RobotCommandError(RobotClientError):
    """Raised when the controller rejects a validly framed command."""


@dataclass
class AsyncRobotClient:
    host: str
    port: int = DEFAULT_ROBOT_PORT
    timeout: float = DEFAULT_TIMEOUT_SECONDS
    _reader: asyncio.StreamReader | None = field(default=None, init=False)
    _writer: asyncio.StreamWriter | None = field(default=None, init=False)
    _command_lock: asyncio.Lock = field(default_factory=asyncio.Lock, init=False)
    _connect_lock: asyncio.Lock = field(default_factory=asyncio.Lock, init=False)

    @property
    def connected(self) -> bool:
        return self._writer is not None and not self._writer.is_closing()

    async def connect(self) -> str:
        async with self._connect_lock:
            if self.connected:
                return PROTOCOL_BANNER

            await self.close()
            try:
                reader, writer = await asyncio.wait_for(
                    asyncio.open_connection(self.host, self.port),
                    timeout=self.timeout,
                )
            except (OSError, TimeoutError) as error:
                raise RobotUnavailableError(
                    f"failed to connect to {self.host}:{self.port}: {error}"
                ) from error

            self._reader = reader
            self._writer = writer
            try:
                banner = await self._read_line(reader)
            except RobotClientError:
                await self.close()
                raise

            if banner != PROTOCOL_BANNER:
                await self.close()
                raise RobotProtocolError(
                    f"expected {PROTOCOL_BANNER!r}, received {banner!r}"
                )
            return banner

    async def close(self) -> None:
        writer = self._writer
        self._reader = None
        self._writer = None
        if writer is None:
            return

        writer.close()
        try:
            await writer.wait_closed()
        except (ConnectionError, OSError):
            pass

    async def command(self, command: str) -> str:
        if "\r" in command or "\n" in command:
            raise ValueError("command must not contain a line terminator")

        try:
            encoded = command.encode("ascii")
        except UnicodeEncodeError as error:
            raise ValueError("command must contain ASCII characters only") from error

        async with self._command_lock:
            reader = self._reader
            writer = self._writer
            if reader is None or writer is None or writer.is_closing():
                raise RobotUnavailableError("robot controller is not connected")

            try:
                writer.write(encoded + b"\n")
                await asyncio.wait_for(writer.drain(), timeout=self.timeout)
                response = await self._read_line(reader)
            except (OSError, ConnectionError, TimeoutError) as error:
                await self.close()
                raise RobotUnavailableError(f"robot command failed: {error}") from error
            except RobotClientError:
                await self.close()
                raise

        if response.startswith("ERR "):
            raise RobotCommandError(response)
        if not response.startswith("OK "):
            raise RobotProtocolError(f"unexpected response: {response!r}")
        return response

    async def ping(self) -> str:
        return await self._expect("PING", "OK PONG")

    async def move_servo(self, direction: str, speed: int) -> str:
        normalized = direction.upper()
        if normalized not in {"CW", "CCW"}:
            raise ValueError("servo direction must be CW or CCW")
        if not 0 <= speed <= 100:
            raise ValueError("servo speed must be between 0 and 100")

        expected = "OK SERVO STOP" if speed == 0 else f"OK SERVO {normalized} {speed}"
        return await self._expect(
            f"SERVO MOVE {normalized} {speed}",
            expected,
        )

    async def stop_servo(self) -> str:
        return await self._expect("SERVO STOP", "OK SERVO STOP")

    async def start_motor(self, motor: int, throttle: int) -> str:
        if motor not in {1, 2}:
            raise ValueError("motor number must be 1 or 2")
        if not 0 <= throttle <= 35:
            raise ValueError("motor throttle must be between 0 and 35")

        expected = (
            f"OK MOTOR {motor} STOP"
            if throttle == 0
            else f"OK MOTOR {motor} START {throttle}"
        )
        return await self._expect(f"MOTOR {motor} START {throttle}", expected)

    async def stop_motor(self, motor: int) -> str:
        if motor not in {1, 2}:
            raise ValueError("motor number must be 1 or 2")
        return await self._expect(f"MOTOR {motor} STOP", f"OK MOTOR {motor} STOP")

    async def stop_motors(self) -> str:
        return await self._expect("MOTORS STOP", "OK MOTORS STOP")

    async def _expect(self, command: str, expected: str) -> str:
        response = await self.command(command)
        if response != expected:
            raise RobotProtocolError(
                f"command {command!r} expected {expected!r}, received {response!r}"
            )
        return response

    async def _read_line(self, reader: asyncio.StreamReader) -> str:
        try:
            data = await asyncio.wait_for(
                reader.readline(),
                timeout=self.timeout,
            )
        except (OSError, ConnectionError, TimeoutError) as error:
            raise RobotUnavailableError(
                f"failed to read robot response: {error}"
            ) from error

        if not data:
            raise RobotUnavailableError("robot controller closed the connection")
        if len(data) > MAX_RESPONSE_BYTES or not data.endswith(b"\n"):
            raise RobotProtocolError("robot response was too long or incomplete")

        try:
            return data.rstrip(b"\r\n").decode("ascii")
        except UnicodeDecodeError as error:
            raise RobotProtocolError("robot response was not ASCII") from error
