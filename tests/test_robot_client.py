from __future__ import annotations

import asyncio
import unittest

from robot_client import (
    AsyncRobotClient,
    RobotCommandError,
    RobotProtocolError,
)


class RobotClientTests(unittest.IsolatedAsyncioTestCase):
    async def test_protocol_v3_commands(self) -> None:
        received: list[str] = []
        responses = {
            "PING": "OK PONG",
            "SERVO MOVE CCW 40": "OK SERVO CCW 40",
            "SERVO STOP": "OK SERVO STOP",
            "MOTOR 1 START 18": "OK MOTOR 1 START 18",
            "MOTOR 1 STOP": "OK MOTOR 1 STOP",
            "MOTOR 2 START 18": "OK MOTOR 2 START 18",
            "MOTORS STOP": "OK MOTORS STOP",
        }

        async def handle(
            reader: asyncio.StreamReader,
            writer: asyncio.StreamWriter,
        ) -> None:
            writer.write(b"OK READY 4\n")
            await writer.drain()
            while data := await reader.readline():
                command = data.rstrip(b"\r\n").decode("ascii")
                received.append(command)
                writer.write(responses[command].encode("ascii") + b"\n")
                await writer.drain()
            writer.close()
            await writer.wait_closed()

        server = await asyncio.start_server(handle, "127.0.0.1", 0)
        port = server.sockets[0].getsockname()[1]
        client = AsyncRobotClient("127.0.0.1", port, timeout=1.0)

        async with server:
            self.assertEqual(await client.connect(), "OK READY 4")
            self.assertEqual(await client.ping(), "OK PONG")
            self.assertEqual(
                await client.move_servo("CCW", 40),
                "OK SERVO CCW 40",
            )
            self.assertEqual(await client.stop_servo(), "OK SERVO STOP")
            self.assertEqual(
                await client.start_motor(1, 18),
                "OK MOTOR 1 START 18",
            )
            self.assertEqual(await client.stop_motor(1), "OK MOTOR 1 STOP")
            self.assertEqual(
                await client.start_motor(2, 18),
                "OK MOTOR 2 START 18",
            )
            self.assertEqual(await client.stop_motors(), "OK MOTORS STOP")
            await client.close()

        self.assertEqual(
            received,
            [
                "PING",
                "SERVO MOVE CCW 40",
                "SERVO STOP",
                "MOTOR 1 START 18",
                "MOTOR 1 STOP",
                "MOTOR 2 START 18",
                "MOTORS STOP",
            ],
        )

    async def test_rejects_wrong_banner(self) -> None:
        async def handle(
            _reader: asyncio.StreamReader,
            writer: asyncio.StreamWriter,
        ) -> None:
            writer.write(b"OK READY 3\n")
            await writer.drain()
            writer.close()
            await writer.wait_closed()

        server = await asyncio.start_server(handle, "127.0.0.1", 0)
        port = server.sockets[0].getsockname()[1]
        client = AsyncRobotClient("127.0.0.1", port, timeout=1.0)

        async with server:
            with self.assertRaises(RobotProtocolError):
                await client.connect()

        self.assertFalse(client.connected)

    async def test_surfaces_controller_error(self) -> None:
        async def handle(
            reader: asyncio.StreamReader,
            writer: asyncio.StreamWriter,
        ) -> None:
            writer.write(b"OK READY 4\n")
            await writer.drain()
            await reader.readline()
            writer.write(b"ERR HARDWARE\n")
            await writer.drain()
            writer.close()
            await writer.wait_closed()

        server = await asyncio.start_server(handle, "127.0.0.1", 0)
        port = server.sockets[0].getsockname()[1]
        client = AsyncRobotClient("127.0.0.1", port, timeout=1.0)

        async with server:
            await client.connect()
            with self.assertRaisesRegex(RobotCommandError, "ERR HARDWARE"):
                await client.start_motor(1, 18)
            await client.close()


if __name__ == "__main__":
    unittest.main()
