from __future__ import annotations

import asyncio
import unittest
from datetime import UTC, datetime
from pathlib import Path

from twitch_robot_bot import (
    ActionKind,
    BotConfig,
    RecentMessageIds,
    RobotRuntime,
    is_emergency_authorized,
    parse_chat_command,
    should_ignore_bot_message,
)
from robot_client import RobotUnavailableError


class FakeRobotClient:
    def __init__(self) -> None:
        self.connected = False
        self.calls: list[tuple[object, ...]] = []
        self.close_count = 0

    async def connect(self) -> str:
        self.connected = True
        self.calls.append(("connect",))
        return "OK READY 4"

    async def close(self) -> None:
        self.connected = False
        self.close_count += 1
        self.calls.append(("close",))

    async def ping(self) -> str:
        self.calls.append(("ping",))
        return "OK PONG"

    async def move_servo(self, direction: str, speed: int) -> str:
        self.calls.append(("move_servo", direction, speed))
        return f"OK SERVO {direction} {speed}"

    async def stop_servo(self) -> str:
        self.calls.append(("stop_servo",))
        return "OK SERVO STOP"

    async def start_motor(self, motor: int, throttle: int) -> str:
        self.calls.append(("start_motor", motor, throttle))
        return f"OK MOTOR {motor} START {throttle}"

    async def stop_motor(self, motor: int) -> str:
        self.calls.append(("stop_motor", motor))
        return f"OK MOTOR {motor} STOP"

    async def stop_motors(self) -> str:
        self.calls.append(("stop_motors",))
        return "OK MOTORS STOP"


class FailingMoveRobotClient(FakeRobotClient):
    def __init__(self) -> None:
        super().__init__()
        self.failed = False

    async def move_servo(self, direction: str, speed: int) -> str:
        self.calls.append(("move_servo", direction, speed))
        if not self.failed:
            self.failed = True
            self.connected = False
            raise RobotUnavailableError("simulated connection loss")
        return f"OK SERVO {direction} {speed}"


class FailingBaselineRobotClient(FakeRobotClient):
    def __init__(self) -> None:
        super().__init__()
        self.failed = False

    async def start_motor(self, motor: int, throttle: int) -> str:
        self.calls.append(("start_motor", motor, throttle))
        if motor == 2 and not self.failed:
            self.failed = True
            self.connected = False
            raise RobotUnavailableError("simulated motor 2 startup failure")
        return f"OK MOTOR {motor} START {throttle}"


def make_config() -> BotConfig:
    return BotConfig(
        twitch_client_id="client",
        twitch_client_secret="secret",
        twitch_bot_id="100",
        twitch_broadcaster_id="200",
        twitch_redirect_uri="http://localhost:4343/oauth/callback",
        twitch_token_file=Path(".test.tokens.json"),
        robot_host="127.0.0.1",
        robot_healthcheck_seconds=60.0,
    )


class CommandParsingTests(unittest.TestCase):
    def test_command_aliases_are_exact_and_case_insensitive(self) -> None:
        for text in ("left", " L ", "!LEFT", "!l"):
            self.assertIs(parse_chat_command(text), ActionKind.LEFT)
        for text in ("right", "R", "!Right", "!r"):
            self.assertIs(parse_chat_command(text), ActionKind.RIGHT)
        for text in ("shoot", "s", "!SHOOT", "!s"):
            self.assertIs(parse_chat_command(text), ActionKind.SHOOT)
        self.assertIs(parse_chat_command("!stop"), ActionKind.EMERGENCY_STOP)
        self.assertIsNone(parse_chat_command("go left"))
        self.assertIsNone(parse_chat_command("left please"))
        self.assertIsNone(parse_chat_command("stop"))

    def test_emergency_authorization(self) -> None:
        self.assertTrue(
            is_emergency_authorized(
                user_id="200",
                broadcaster_id="200",
                is_broadcaster=False,
                is_moderator=False,
            )
        )
        self.assertTrue(
            is_emergency_authorized(
                user_id="300",
                broadcaster_id="200",
                is_broadcaster=False,
                is_moderator=True,
            )
        )
        self.assertFalse(
            is_emergency_authorized(
                user_id="300",
                broadcaster_id="200",
                is_broadcaster=False,
                is_moderator=False,
            )
        )

    def test_bot_account_message_gate(self) -> None:
        self.assertTrue(
            should_ignore_bot_message(
                chatter_id="100",
                bot_id="100",
                allow_bot_account_commands=False,
            )
        )
        self.assertFalse(
            should_ignore_bot_message(
                chatter_id="100",
                bot_id="100",
                allow_bot_account_commands=True,
            )
        )
        self.assertFalse(
            should_ignore_bot_message(
                chatter_id="200",
                bot_id="100",
                allow_bot_account_commands=False,
            )
        )

    def test_duplicate_message_ids_expire(self) -> None:
        now = 100.0

        def clock() -> float:
            return now

        cache = RecentMessageIds(retention_seconds=10.0, clock=clock)
        self.assertFalse(cache.is_duplicate("message-1"))
        self.assertTrue(cache.is_duplicate("message-1"))
        now = 111.0
        self.assertFalse(cache.is_duplicate("message-1"))


class RobotRuntimeTests(unittest.IsolatedAsyncioTestCase):
    async def test_fifo_execution_for_multiple_viewers(self) -> None:
        client = FakeRobotClient()
        sleeps: list[float] = []

        async def sleeper(duration: float) -> None:
            sleeps.append(duration)

        runtime = RobotRuntime(
            make_config(),
            client=client,  # type: ignore[arg-type]
            sleeper=sleeper,
        )
        await runtime.start()
        await asyncio.wait_for(runtime.ready.wait(), timeout=1.5)

        timestamp = datetime.now(UTC)
        runtime.enqueue(
            ActionKind.LEFT,
            user_id="viewer-1",
            user_login="one",
            message_id="m1",
            received_at=timestamp,
        )
        runtime.enqueue(
            ActionKind.RIGHT,
            user_id="viewer-2",
            user_login="two",
            message_id="m2",
            received_at=timestamp,
        )
        runtime.enqueue(
            ActionKind.SHOOT,
            user_id="viewer-3",
            user_login="three",
            message_id="m3",
            received_at=timestamp,
        )
        await asyncio.wait_for(runtime.wait_idle(), timeout=1.0)
        await runtime.stop()

        physical_calls = [
            call
            for call in client.calls
            if call[0]
            in {
                "move_servo",
                "stop_servo",
                "start_motor",
                "stop_motor",
            }
        ]
        self.assertEqual(
            physical_calls,
            [
                ("start_motor", 2, 18),
                ("move_servo", "CCW", 40),
                ("stop_servo",),
                ("move_servo", "CW", 40),
                ("stop_servo",),
                ("start_motor", 1, 18),
                ("stop_motor", 1),
            ],
        )
        self.assertEqual(
            sleeps,
            [1.8, 0.5, 0.25, 0.5, 0.25, 0.9, 2.0],
        )

    async def test_queue_drops_oldest_waiting_action_at_fifteen(self) -> None:
        client = FakeRobotClient()
        client.connected = True
        runtime = RobotRuntime(make_config(), client=client)  # type: ignore[arg-type]
        runtime.ready.set()
        timestamp = datetime.now(UTC)

        last_result = None
        for number in range(1, 17):
            last_result = runtime.enqueue(
                ActionKind.LEFT,
                user_id=str(number),
                user_login=f"viewer-{number}",
                message_id=f"m{number}",
                received_at=timestamp,
            )

        assert last_result is not None
        self.assertEqual(runtime.queue.qsize(), 15)
        self.assertIsNotNone(last_result.dropped)
        assert last_result.dropped is not None
        self.assertEqual(last_result.dropped.sequence, 1)

        remaining = []
        while not runtime.queue.empty():
            remaining.append(runtime.queue.get_nowait().sequence)
            runtime.queue.task_done()
        self.assertEqual(remaining, list(range(2, 17)))

    async def test_offline_commands_are_discarded(self) -> None:
        runtime = RobotRuntime(
            make_config(),
            client=FakeRobotClient(),  # type: ignore[arg-type]
        )
        result = runtime.enqueue(
            ActionKind.SHOOT,
            user_id="viewer",
            user_login="viewer",
            message_id="offline",
            received_at=datetime.now(UTC),
        )
        self.assertFalse(result.accepted)
        self.assertEqual(result.reason, "robot offline")

    async def test_emergency_stop_clears_and_cancels(self) -> None:
        client = FakeRobotClient()
        client.connected = True
        statuses: list[str] = []

        async def status(message: str) -> None:
            statuses.append(message)

        runtime = RobotRuntime(
            make_config(),
            client=client,  # type: ignore[arg-type]
            status_callback=status,
        )
        runtime.ready.set()
        timestamp = datetime.now(UTC)
        for number in range(3):
            runtime.enqueue(
                ActionKind.RIGHT,
                user_id=str(number),
                user_login=f"viewer-{number}",
                message_id=f"queued-{number}",
                received_at=timestamp,
            )

        blocker = asyncio.create_task(asyncio.Event().wait())
        runtime._current_action_task = blocker
        await runtime.emergency_stop()

        self.assertTrue(blocker.cancelled())
        self.assertEqual(runtime.queue.qsize(), 0)
        self.assertFalse(runtime.ready.is_set())
        self.assertFalse(client.connected)
        self.assertFalse(runtime._reconnect_allowed.is_set())
        self.assertIn(
            "Emergency stop latched; restart the bot to resume controls.",
            statuses,
        )

    async def test_robot_failure_clears_pending_actions_and_reconnects(self) -> None:
        client = FailingMoveRobotClient()
        config = make_config()

        async def no_sleep(_duration: float) -> None:
            return

        runtime = RobotRuntime(
            config,
            client=client,  # type: ignore[arg-type]
            sleeper=no_sleep,
        )
        await runtime.start()
        await asyncio.wait_for(runtime.ready.wait(), timeout=1.0)

        timestamp = datetime.now(UTC)
        runtime.enqueue(
            ActionKind.LEFT,
            user_id="viewer-1",
            user_login="one",
            message_id="failure-1",
            received_at=timestamp,
        )
        runtime.enqueue(
            ActionKind.RIGHT,
            user_id="viewer-2",
            user_login="two",
            message_id="failure-2",
            received_at=timestamp,
        )

        async def reconnected() -> bool:
            for _ in range(100):
                if client.failed and client.connected and runtime.ready.is_set():
                    return True
                await asyncio.sleep(0.01)
            return False

        self.assertTrue(await reconnected())
        self.assertEqual(runtime.queue.qsize(), 0)
        moves = [call for call in client.calls if call[0] == "move_servo"]
        self.assertEqual(moves, [("move_servo", "CCW", 40)])
        await runtime.stop()

    async def test_motor_2_baseline_failure_reconnects_before_ready(self) -> None:
        client = FailingBaselineRobotClient()

        async def no_sleep(_duration: float) -> None:
            return

        runtime = RobotRuntime(
            make_config(),
            client=client,  # type: ignore[arg-type]
            sleeper=no_sleep,
        )
        await runtime.start()
        await asyncio.wait_for(runtime.ready.wait(), timeout=1.5)

        starts = [call for call in client.calls if call[0] == "start_motor"]
        self.assertEqual(
            starts,
            [("start_motor", 2, 18), ("start_motor", 2, 18)],
        )
        self.assertTrue(client.connected)
        await runtime.stop()


if __name__ == "__main__":
    unittest.main()
