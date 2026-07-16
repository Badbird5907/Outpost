#!/usr/bin/env python3
"""Let Twitch chat control the ESP32 servo and paired brushless motors."""

from __future__ import annotations

import asyncio
import itertools
import logging
import os
import time
from collections import OrderedDict
from collections.abc import Awaitable, Callable
from dataclasses import dataclass
from datetime import UTC, datetime
from enum import Enum
from pathlib import Path
from urllib.parse import urlparse

import twitchio
from dotenv import load_dotenv
from twitchio import eventsub
from twitchio.ext import commands
from twitchio.web import AiohttpAdapter

from robot_client import AsyncRobotClient, RobotClientError


LOGGER = logging.getLogger("twitch_robot")


class ActionKind(str, Enum):
    LEFT = "left"
    RIGHT = "right"
    SHOOT = "shoot"
    EMERGENCY_STOP = "emergency_stop"


COMMAND_ALIASES = {
    "left": ActionKind.LEFT,
    "l": ActionKind.LEFT,
    "!left": ActionKind.LEFT,
    "!l": ActionKind.LEFT,
    "right": ActionKind.RIGHT,
    "r": ActionKind.RIGHT,
    "!right": ActionKind.RIGHT,
    "!r": ActionKind.RIGHT,
    "shoot": ActionKind.SHOOT,
    "s": ActionKind.SHOOT,
    "!shoot": ActionKind.SHOOT,
    "!s": ActionKind.SHOOT,
    "!stop": ActionKind.EMERGENCY_STOP,
}


@dataclass(frozen=True)
class BotConfig:
    twitch_client_id: str
    twitch_client_secret: str
    twitch_bot_id: str
    twitch_broadcaster_id: str
    twitch_redirect_uri: str
    twitch_token_file: Path
    robot_host: str
    allow_bot_account_commands: bool = False
    robot_port: int = 4242
    robot_timeout_seconds: float = 3.0
    queue_size: int = 15
    servo_speed_percent: int = 40
    servo_move_seconds: float = 0.5
    servo_settle_seconds: float = 0.25
    shoot_throttle_percent: int = 18
    shoot_hold_seconds: float = 2.0
    motor_1_ramp_percent_per_second: float = 20.0
    motor_2_base_throttle_percent: int = 18
    motor_2_ramp_percent_per_second: float = 10.0
    robot_healthcheck_seconds: float = 5.0

    @classmethod
    def from_env(cls) -> BotConfig:
        config = cls(
            twitch_client_id=_required_env("TWITCH_CLIENT_ID"),
            twitch_client_secret=_required_env("TWITCH_CLIENT_SECRET"),
            twitch_bot_id=_required_env("TWITCH_BOT_ID"),
            twitch_broadcaster_id=_required_env("TWITCH_BROADCASTER_ID"),
            twitch_redirect_uri=os.getenv(
                "TWITCH_REDIRECT_URI",
                "http://localhost:4343/oauth/callback",
            ),
            twitch_token_file=Path(os.getenv("TWITCH_TOKEN_FILE", ".tio.tokens.json")),
            robot_host=_required_env("ROBOT_HOST"),
            allow_bot_account_commands=_env_bool("ALLOW_BOT_ACCOUNT_COMMANDS", False),
            robot_port=_env_int("ROBOT_PORT", 4242),
            robot_timeout_seconds=_env_float("ROBOT_TIMEOUT_SECONDS", 3.0),
            queue_size=_env_int("ROBOT_QUEUE_SIZE", 15),
            servo_speed_percent=_env_int("SERVO_SPEED_PERCENT", 40),
            servo_move_seconds=_env_float("SERVO_MOVE_SECONDS", 0.5),
            servo_settle_seconds=_env_float("SERVO_SETTLE_SECONDS", 0.25),
            shoot_throttle_percent=_env_int("SHOOT_THROTTLE_PERCENT", 18),
            shoot_hold_seconds=_env_float("SHOOT_HOLD_SECONDS", 2.0),
            motor_1_ramp_percent_per_second=_env_float(
                "MOTOR_1_RAMP_PERCENT_PER_SECOND", 20.0
            ),
            motor_2_base_throttle_percent=_env_int("MOTOR_2_BASE_THROTTLE_PERCENT", 18),
            motor_2_ramp_percent_per_second=_env_float(
                "MOTOR_2_RAMP_PERCENT_PER_SECOND", 10.0
            ),
            robot_healthcheck_seconds=_env_float("ROBOT_HEALTHCHECK_SECONDS", 5.0),
        )
        config.validate()
        return config

    def validate(self) -> None:
        parsed_redirect = urlparse(self.twitch_redirect_uri)
        if parsed_redirect.scheme != "http" or not parsed_redirect.hostname:
            raise ValueError("TWITCH_REDIRECT_URI must be a local http:// URL")
        if parsed_redirect.path.rstrip("/") != "/oauth/callback":
            raise ValueError("TWITCH_REDIRECT_URI path must be /oauth/callback")
        if self.queue_size != 15:
            raise ValueError("ROBOT_QUEUE_SIZE must remain 15")
        if not 0 <= self.servo_speed_percent <= 100:
            raise ValueError("SERVO_SPEED_PERCENT must be between 0 and 100")
        if not 0 <= self.shoot_throttle_percent <= 35:
            raise ValueError("SHOOT_THROTTLE_PERCENT must be between 0 and 35")
        if not 0 <= self.motor_2_base_throttle_percent <= 35:
            raise ValueError("MOTOR_2_BASE_THROTTLE_PERCENT must be between 0 and 35")

        positive_values = {
            "ROBOT_TIMEOUT_SECONDS": self.robot_timeout_seconds,
            "SERVO_MOVE_SECONDS": self.servo_move_seconds,
            "SERVO_SETTLE_SECONDS": self.servo_settle_seconds,
            "SHOOT_HOLD_SECONDS": self.shoot_hold_seconds,
        }
        for name, value in positive_values.items():
            if value < 0:
                raise ValueError(f"{name} must be zero or greater")
        strictly_positive_values = {
            "ROBOT_TIMEOUT_SECONDS": self.robot_timeout_seconds,
            "MOTOR_1_RAMP_PERCENT_PER_SECOND": (self.motor_1_ramp_percent_per_second),
            "MOTOR_2_RAMP_PERCENT_PER_SECOND": (self.motor_2_ramp_percent_per_second),
            "ROBOT_HEALTHCHECK_SECONDS": self.robot_healthcheck_seconds,
        }
        for name, value in strictly_positive_values.items():
            if value <= 0:
                raise ValueError(f"{name} must be greater than zero")
        if not 1 <= self.robot_port <= 65535:
            raise ValueError("ROBOT_PORT must be between 1 and 65535")

    @property
    def shoot_spinup_seconds(self) -> float:
        return self.shoot_throttle_percent / self.motor_1_ramp_percent_per_second

    @property
    def motor_2_spinup_seconds(self) -> float:
        return self.motor_2_base_throttle_percent / self.motor_2_ramp_percent_per_second


@dataclass(frozen=True)
class RobotAction:
    sequence: int
    kind: ActionKind
    user_id: str
    user_login: str
    message_id: str
    received_at: datetime


@dataclass(frozen=True)
class EnqueueResult:
    accepted: bool
    action: RobotAction | None = None
    dropped: RobotAction | None = None
    reason: str | None = None


class RecentMessageIds:
    def __init__(
        self,
        *,
        retention_seconds: float = 600.0,
        max_entries: int = 5000,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self.retention_seconds = retention_seconds
        self.max_entries = max_entries
        self.clock = clock
        self._entries: OrderedDict[str, float] = OrderedDict()

    def is_duplicate(self, message_id: str) -> bool:
        now = self.clock()
        cutoff = now - self.retention_seconds
        while self._entries:
            _, timestamp = next(iter(self._entries.items()))
            if timestamp >= cutoff:
                break
            self._entries.popitem(last=False)

        if message_id in self._entries:
            return True

        self._entries[message_id] = now
        while len(self._entries) > self.max_entries:
            self._entries.popitem(last=False)
        return False


def parse_chat_command(text: str) -> ActionKind | None:
    return COMMAND_ALIASES.get(text.strip().lower())


def is_emergency_authorized(
    *,
    user_id: str,
    broadcaster_id: str,
    is_broadcaster: bool,
    is_moderator: bool,
) -> bool:
    return user_id == broadcaster_id or is_broadcaster or is_moderator


def should_ignore_bot_message(
    *,
    chatter_id: str,
    bot_id: str,
    allow_bot_account_commands: bool,
) -> bool:
    return chatter_id == bot_id and not allow_bot_account_commands


class RobotRuntime:
    """Own the robot connection and execute at most one physical action."""

    def __init__(
        self,
        config: BotConfig,
        *,
        client: AsyncRobotClient | None = None,
        status_callback: Callable[[str], Awaitable[None]] | None = None,
        sleeper: Callable[[float], Awaitable[None]] = asyncio.sleep,
    ) -> None:
        self.config = config
        self.client = client or AsyncRobotClient(
            config.robot_host,
            config.robot_port,
            config.robot_timeout_seconds,
        )
        self.status_callback = status_callback
        self.sleeper = sleeper
        self.queue: asyncio.Queue[RobotAction] = asyncio.Queue(
            maxsize=config.queue_size
        )
        self.ready = asyncio.Event()
        self._closing = asyncio.Event()
        self._reconnect_allowed = asyncio.Event()
        self._reconnect_allowed.set()
        self._connection_wakeup = asyncio.Event()
        self._lifecycle_lock = asyncio.Lock()
        self._sequence = itertools.count(1)
        self._connection_task: asyncio.Task[None] | None = None
        self._worker_task: asyncio.Task[None] | None = None
        self._current_action_task: asyncio.Task[None] | None = None
        self._last_status: str | None = None

    async def start(self) -> None:
        if self._connection_task is not None:
            return
        self._connection_task = asyncio.create_task(
            self._connection_loop(), name="robot-connection"
        )
        self._worker_task = asyncio.create_task(
            self._worker_loop(), name="robot-actions"
        )

    async def stop(self) -> None:
        if self._closing.is_set():
            return

        self._closing.set()
        self._reconnect_allowed.clear()
        self.ready.clear()
        self.clear_queue()
        self._connection_wakeup.set()

        async with self._lifecycle_lock:
            await self.client.close()

        current = self._current_action_task
        if current is not None and not current.done():
            current.cancel()
            await asyncio.gather(current, return_exceptions=True)

        tasks = [
            task
            for task in (self._worker_task, self._connection_task)
            if task is not None
        ]
        for task in tasks:
            task.cancel()
        await asyncio.gather(*tasks, return_exceptions=True)
        self._worker_task = None
        self._connection_task = None

    def enqueue(
        self,
        kind: ActionKind,
        *,
        user_id: str,
        user_login: str,
        message_id: str,
        received_at: datetime,
    ) -> EnqueueResult:
        if not self.ready.is_set() or not self.client.connected:
            return EnqueueResult(accepted=False, reason="robot offline")

        action = RobotAction(
            sequence=next(self._sequence),
            kind=kind,
            user_id=user_id,
            user_login=user_login,
            message_id=message_id,
            received_at=received_at,
        )

        dropped = None
        if self.queue.full():
            dropped = self.queue.get_nowait()
            self.queue.task_done()
        self.queue.put_nowait(action)
        return EnqueueResult(accepted=True, action=action, dropped=dropped)

    def clear_queue(self) -> int:
        cleared = 0
        while True:
            try:
                self.queue.get_nowait()
            except asyncio.QueueEmpty:
                return cleared
            self.queue.task_done()
            cleared += 1

    async def wait_idle(self) -> None:
        await self.queue.join()

    async def emergency_stop(self, *, reconnect: bool = False) -> None:
        self._reconnect_allowed.clear()
        self.ready.clear()
        cleared = self.clear_queue()
        LOGGER.warning("Emergency stop requested; cleared %d queued actions", cleared)

        async with self._lifecycle_lock:
            # Closing the protocol-v3 connection is the firmware's immediate
            # stop path for both the servo and motors.
            await self.client.close()

        current = self._current_action_task
        if current is not None and not current.done():
            current.cancel()
            await asyncio.gather(current, return_exceptions=True)

        if reconnect:
            message = "Safety stop activated; robot controls are reconnecting."
        else:
            message = "Emergency stop latched; restart the bot to resume controls."
        await self._publish_status(message)
        if reconnect:
            self._reconnect_allowed.set()
            self._connection_wakeup.set()

    async def _connection_loop(self) -> None:
        retry_seconds = 1.0
        while not self._closing.is_set():
            await self._reconnect_allowed.wait()

            if self.client.connected:
                try:
                    await self.client.ping()
                except RobotClientError as error:
                    LOGGER.warning("Robot health check failed: %s", error)
                    await self._mark_disconnected()
                    continue

                await self._wait_for_connection_wakeup(
                    self.config.robot_healthcheck_seconds
                )
                continue

            try:
                async with self._lifecycle_lock:
                    if not self._reconnect_allowed.is_set():
                        continue
                    await self.client.connect()
                    await self.client.start_motor(
                        2, self.config.motor_2_base_throttle_percent
                    )
                await self.sleeper(self.config.motor_2_spinup_seconds)
                if not self._reconnect_allowed.is_set() or not self.client.connected:
                    continue
                await self.client.ping()
            except RobotClientError as error:
                self.ready.clear()
                self.clear_queue()
                async with self._lifecycle_lock:
                    await self.client.close()
                LOGGER.warning("Robot connection failed: %s", error)
                await self._publish_status(
                    "Robot controller offline; chat commands are paused."
                )
                await self._wait_for_connection_wakeup(retry_seconds)
                retry_seconds = min(retry_seconds * 2.0, 30.0)
                continue

            retry_seconds = 1.0
            self.ready.set()
            LOGGER.info(
                "Connected to robot controller at %s:%d",
                self.config.robot_host,
                self.config.robot_port,
            )
            await self._publish_status("Robot controller online and ready.")

    async def _worker_loop(self) -> None:
        while not self._closing.is_set():
            action = await self.queue.get()
            try:
                if not self.ready.is_set() or not self.client.connected:
                    LOGGER.info(
                        "Discarded action %d because the robot is offline",
                        action.sequence,
                    )
                    continue

                LOGGER.info(
                    "Executing action=%s sequence=%d user=%s message=%s",
                    action.kind.value,
                    action.sequence,
                    action.user_login,
                    action.message_id,
                )
                task = asyncio.create_task(
                    self._execute_action(action),
                    name=f"robot-action-{action.sequence}",
                )
                self._current_action_task = task
                try:
                    await task
                except asyncio.CancelledError:
                    if self._closing.is_set():
                        raise
                    LOGGER.warning("Action %d was cancelled", action.sequence)
                except RobotClientError as error:
                    LOGGER.error("Action %d failed: %s", action.sequence, error)
                    await self._mark_disconnected()
                finally:
                    if self._current_action_task is task:
                        self._current_action_task = None
            finally:
                self.queue.task_done()

    async def _execute_action(self, action: RobotAction) -> None:
        if action.kind is ActionKind.LEFT:
            await self._execute_servo("CCW")
        elif action.kind is ActionKind.RIGHT:
            await self._execute_servo("CW")
        elif action.kind is ActionKind.SHOOT:
            await self._execute_shoot()

    async def _execute_servo(self, direction: str) -> None:
        started = False
        try:
            await self.client.move_servo(
                direction,
                self.config.servo_speed_percent,
            )
            started = True
            await self.sleeper(self.config.servo_move_seconds)
        finally:
            if started and self.client.connected:
                await self.client.stop_servo()
                await self.sleeper(self.config.servo_settle_seconds)

    async def _execute_shoot(self) -> None:
        started = False
        try:
            await self.client.start_motor(1, self.config.shoot_throttle_percent)
            started = True
            await self.sleeper(self.config.shoot_spinup_seconds)
            await self.sleeper(self.config.shoot_hold_seconds)
        finally:
            if started and self.client.connected:
                await self.client.stop_motor(1)

    async def _mark_disconnected(self) -> None:
        self.ready.clear()
        cleared = self.clear_queue()
        if cleared:
            LOGGER.warning("Cleared %d actions after robot failure", cleared)
        async with self._lifecycle_lock:
            await self.client.close()
        await self._publish_status(
            "Robot controller offline; chat commands are paused."
        )
        self._connection_wakeup.set()

    async def _wait_for_connection_wakeup(self, timeout: float) -> None:
        if self._connection_wakeup.is_set():
            self._connection_wakeup.clear()
            return
        try:
            await asyncio.wait_for(
                self._connection_wakeup.wait(),
                timeout=timeout,
            )
        except TimeoutError:
            pass
        finally:
            self._connection_wakeup.clear()

    async def _publish_status(self, message: str) -> None:
        if message == self._last_status:
            return
        self._last_status = message
        LOGGER.info("Status: %s", message)
        if self.status_callback is not None:
            try:
                await self.status_callback(message)
            except Exception:
                LOGGER.exception("Failed to publish Twitch status message")


class RobotChatComponent(commands.Component):
    def __init__(self, bot: TwitchRobotBot) -> None:
        self.bot = bot

    @commands.Component.listener()
    async def event_message(self, payload: twitchio.ChatMessage) -> None:
        if should_ignore_bot_message(
            chatter_id=payload.chatter.id,
            bot_id=self.bot.config.twitch_bot_id,
            allow_bot_account_commands=(self.bot.config.allow_bot_account_commands),
        ):
            return

        kind = parse_chat_command(payload.text)
        if kind is None:
            return
        if self.bot.recent_message_ids.is_duplicate(payload.id):
            LOGGER.info("Ignored duplicate Twitch message %s", payload.id)
            return

        user_login = payload.chatter.name or payload.chatter.id
        received_at = payload.timestamp or datetime.now(UTC)

        if kind is ActionKind.EMERGENCY_STOP:
            is_authorized = is_emergency_authorized(
                user_id=payload.chatter.id,
                broadcaster_id=self.bot.config.twitch_broadcaster_id,
                is_broadcaster=payload.chatter.broadcaster,
                is_moderator=payload.chatter.moderator,
            )
            if not is_authorized:
                LOGGER.warning(
                    "Denied emergency stop from user=%s id=%s",
                    user_login,
                    payload.chatter.id,
                )
                return

            LOGGER.warning("Emergency stop authorized for user=%s", user_login)
            await self.bot.runtime.emergency_stop()
            return

        result = self.bot.runtime.enqueue(
            kind,
            user_id=payload.chatter.id,
            user_login=user_login,
            message_id=payload.id,
            received_at=received_at,
        )
        if not result.accepted:
            LOGGER.info(
                "Discarded command=%s user=%s reason=%s",
                kind.value,
                user_login,
                result.reason,
            )
            return

        assert result.action is not None
        if result.dropped is not None:
            LOGGER.warning(
                "Queue full: dropped sequence=%d action=%s for new sequence=%d",
                result.dropped.sequence,
                result.dropped.kind.value,
                result.action.sequence,
            )
        LOGGER.info(
            "Queued action=%s sequence=%d user=%s depth=%d",
            kind.value,
            result.action.sequence,
            user_login,
            self.bot.runtime.queue.qsize(),
        )


class TwitchRobotBot(commands.Bot):
    def __init__(self, config: BotConfig) -> None:
        self.config = config
        self.recent_message_ids = RecentMessageIds()
        self._authorized_user_ids: set[str] = set()
        self._subscribed = False
        self._subscription_retry_task: asyncio.Task[None] | None = None
        self._twitch_ready = False
        self._bot_closing = False
        self._status_lock = asyncio.Lock()
        self._last_chat_status: str | None = None

        parsed_redirect = urlparse(config.twitch_redirect_uri)
        adapter = AiohttpAdapter(
            host=parsed_redirect.hostname,
            port=parsed_redirect.port or 80,
            redirect_path=parsed_redirect.path,
        )
        scopes = twitchio.Scopes(
            user_read_chat=True,
            user_write_chat=True,
            user_bot=True,
        )
        super().__init__(
            client_id=config.twitch_client_id,
            client_secret=config.twitch_client_secret,
            bot_id=config.twitch_bot_id,
            owner_id=config.twitch_broadcaster_id,
            prefix="!",
            redirect_uri=config.twitch_redirect_uri,
            scopes=scopes,
            adapter=adapter,
        )

        self.runtime = RobotRuntime(
            config,
            status_callback=self.report_status,
        )

    async def setup_hook(self) -> None:
        await self.add_component(RobotChatComponent(self))
        await self.runtime.start()
        if self.config.twitch_bot_id in self._authorized_user_ids:
            await self._subscribe_to_chat()
        else:
            LOGGER.warning(
                "Bot account is not authorized. Visit %s while logged into "
                "the bot account.",
                self.oauth_url,
            )

    async def event_ready(self) -> None:
        self._twitch_ready = True
        LOGGER.info(
            "Twitch bot ready. bot_id=%s broadcaster_id=%s",
            self.config.twitch_bot_id,
            self.config.twitch_broadcaster_id,
        )
        if self.runtime.ready.is_set():
            await self.report_status("Robot controller online and ready.")
        else:
            await self.report_status(
                "Robot controller offline; chat commands are paused."
            )

    async def event_oauth_authorized(
        self, payload: twitchio.authentication.UserTokenPayload
    ) -> None:
        if payload.user_id != self.config.twitch_bot_id:
            LOGGER.warning(
                "Ignored authorization for Twitch user %s; log into the "
                "dedicated bot account %s.",
                payload.user_id,
                self.config.twitch_bot_id,
            )
            return

        validation = await self.add_token(
            payload.access_token,
            payload.refresh_token,
        )
        await self.save_tokens()
        if validation.user_id != self.config.twitch_bot_id:
            raise RuntimeError("Twitch validated an unexpected bot user ID")
        await self._subscribe_to_chat()
        if self.runtime.ready.is_set():
            await self.report_status("Robot controller online and ready.")
        else:
            await self.report_status(
                "Robot controller offline; chat commands are paused."
            )

    async def event_websocket_closed(self, payload: object) -> None:
        if self._bot_closing:
            return
        LOGGER.warning("Twitch EventSub WebSocket closed: %r", payload)
        self._subscribed = False
        await self.runtime.emergency_stop(reconnect=True)
        self._start_subscription_retry()

    async def event_subscription_revoked(self, payload: object) -> None:
        if self._bot_closing:
            return
        LOGGER.error("Twitch chat subscription revoked: %r", payload)
        self._subscribed = False
        subscription_task = self._subscription_retry_task
        if subscription_task is not None and not subscription_task.done():
            subscription_task.cancel()
            await asyncio.gather(subscription_task, return_exceptions=True)
        self._subscription_retry_task = None
        await self.runtime.emergency_stop()
        await self.report_status(
            "Twitch chat authorization was revoked; robot commands are disabled."
        )

    async def add_token(
        self, token: str, refresh: str
    ) -> twitchio.authentication.ValidateTokenPayload:
        validation = await super().add_token(token, refresh)
        if validation.user_id:
            self._authorized_user_ids.add(validation.user_id)
        return validation

    async def load_tokens(self, path: str | None = None) -> None:
        token_path = Path(path) if path else self.config.twitch_token_file
        if token_path.exists():
            await super().load_tokens(str(token_path))

    async def save_tokens(self, path: str | None = None) -> None:
        token_path = Path(path) if path else self.config.twitch_token_file
        token_path.parent.mkdir(parents=True, exist_ok=True)
        await super().save_tokens(str(token_path))

    async def close(self, **options: object) -> None:
        self._bot_closing = True
        subscription_task = self._subscription_retry_task
        if subscription_task is not None:
            subscription_task.cancel()
            await asyncio.gather(subscription_task, return_exceptions=True)
            self._subscription_retry_task = None
        await self.runtime.stop()
        await super().close(**options)

    @property
    def oauth_url(self) -> str:
        parsed = urlparse(self.config.twitch_redirect_uri)
        port = f":{parsed.port}" if parsed.port else ""
        return f"{parsed.scheme}://{parsed.hostname}{port}/oauth"

    async def report_status(self, message: str) -> None:
        LOGGER.info("Twitch status: %s", message)
        if (
            not self._twitch_ready
            or self.config.twitch_bot_id not in self._authorized_user_ids
            or message == self._last_chat_status
        ):
            return

        async with self._status_lock:
            if message == self._last_chat_status:
                return
            channel = self.create_partialuser(self.config.twitch_broadcaster_id)
            try:
                await channel.send_message(
                    message,
                    sender=self.config.twitch_bot_id,
                    token_for=self.config.twitch_bot_id,
                )
            except Exception:
                LOGGER.exception("Failed to send Twitch status message")
                return
            self._last_chat_status = message

    async def _subscribe_to_chat(self) -> None:
        if self._subscribed:
            return
        payload = eventsub.ChatMessageSubscription(
            broadcaster_user_id=self.config.twitch_broadcaster_id,
            user_id=self.config.twitch_bot_id,
        )
        try:
            response = await self.subscribe_websocket(payload, as_bot=True)
        except Exception:
            LOGGER.exception("Failed to subscribe to Twitch chat; retrying")
            self._start_subscription_retry()
            return
        if response is None:
            LOGGER.warning(
                "Twitch chat subscription already exists; waiting before retry"
            )
            self._start_subscription_retry()
            return
        self._subscribed = True
        LOGGER.info("Subscribed to Twitch channel chat messages")

    def _start_subscription_retry(self) -> None:
        task = self._subscription_retry_task
        if task is not None and not task.done():
            return
        self._subscription_retry_task = asyncio.create_task(
            self._subscription_retry_loop(),
            name="twitch-subscription-retry",
        )

    async def _subscription_retry_loop(self) -> None:
        while not self._subscribed:
            await asyncio.sleep(10.0)
            await self._subscribe_to_chat()


def _required_env(name: str) -> str:
    value = os.getenv(name, "").strip()
    if not value:
        raise ValueError(f"missing required environment variable: {name}")
    return value


def _env_int(name: str, default: int) -> int:
    value = os.getenv(name)
    return default if value is None else int(value)


def _env_float(name: str, default: float) -> float:
    value = os.getenv(name)
    return default if value is None else float(value)


def _env_bool(name: str, default: bool) -> bool:
    value = os.getenv(name)
    if value is None:
        return default

    normalized = value.strip().lower()
    if normalized in {"1", "true", "yes", "on"}:
        return True
    if normalized in {"0", "false", "no", "off"}:
        return False
    raise ValueError(f"{name} must be one of: true, false, 1, 0, yes, no, on, off")


async def async_main() -> None:
    load_dotenv()
    config = BotConfig.from_env()
    twitchio.utils.setup_logging(level=logging.INFO)
    async with TwitchRobotBot(config) as bot:
        await bot.start()


def main() -> int:
    try:
        asyncio.run(async_main())
    except KeyboardInterrupt:
        LOGGER.warning("Interrupted; robot connection closed for safety stop")
        return 130
    except (OSError, ValueError, RobotClientError) as error:
        LOGGER.error("Unable to start Twitch robot bot: %s", error)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
