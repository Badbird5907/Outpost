# Twitch Chat Robot Bot

The Python bot listens to one Twitch channel and translates viewer messages
into protocol-v4 commands for `wifi_controller`.

## Viewer Commands

Commands are case-insensitive and must be the complete chat message.

| Chat message | Robot action |
| --- | --- |
| `left`, `l`, `!left`, `!l` | Servo counterclockwise at 40% for 0.5 seconds |
| `right`, `r`, `!right`, `!r` | Servo clockwise at 40% for 0.5 seconds |
| `shoot`, `s`, `!shoot`, `!s` | Motor 1 ramps to 18%, holds for 2 seconds, then stops |
| `!stop` | Broadcaster/moderator emergency stop |

The bot runs one physical action at a time. Up to 15 additional actions wait in
Twitch arrival order. If the queue is full, the oldest waiting action is
discarded for the newest command. There are no per-viewer cooldowns.

Whenever the bot establishes a controller connection, it ramps motor 2 to 18%
and waits for the 1.8-second spin-up before viewer actions are accepted. Motor 2
continues at 18% while the connection remains healthy.

Spin-up times are calculated from the configured throttle and per-motor ramp
rates. The defaults match firmware: motor 1 uses 20 percentage points per second
and motor 2 uses 10 percentage points per second.

`!stop` clears the queue and closes the robot TCP connection. Connection loss
is the firmware's immediate stop path for the servo and both motors. Emergency
stop is latched; restart the bot to reconnect and resume motor 2.

By default, messages authored by `TWITCH_BOT_ID` are ignored. If the broadcaster
account is also being used as the bot account, set this in `.env` so its commands
and `!stop` are parsed:

```env
ALLOW_BOT_ACCOUNT_COMMANDS=true
```

Leave the setting false when using a separate bot account.

## Twitch Setup

1. Create a separate Twitch account for the bot.
2. Register an application in the Twitch Developer Console.
3. Add `http://localhost:4343/oauth/callback` as an OAuth redirect URL.
4. Copy `.env.example` to `.env` and fill in the client ID, client secret, bot
   user ID, broadcaster user ID, and ESP32 address.
5. Install the locked environment:

   ```powershell
   uv sync
   ```

   TwitchIO is pinned because the bot uses its EventSub WebSocket-close event
   as a hardware safety signal. Review that behavior before upgrading TwitchIO.

6. Start the bot:

   ```powershell
   uv run twitch-robot
   ```

7. On first run, open `http://localhost:4343/oauth` in a browser and log in as
   the dedicated bot account. Grant the requested chat scopes. TwitchIO stores
   the resulting refreshable token in `.tio.tokens.json`.

The bot account needs permission to speak in the broadcaster's channel. Making
it a moderator is recommended for predictable chat access, though emergency
authorization is determined from the viewer who sends `!stop`, not from the bot
account's role.

## Development Commands

```powershell
uv run python -m unittest discover -s tests -v
uv run ruff check robot_client.py twitch_robot_bot.py tests
uv run ruff format --check robot_client.py twitch_robot_bot.py tests
```

`pyproject.toml` is the dependency source of truth and `uv.lock` is committed so
every machine resolves the same versions. Use `uv add <package>` for runtime
dependencies and `uv add --dev <package>` for development tools.

## Runtime Safety

- Chat commands are ignored until the ESP32 returns `OK READY 4` and motor 2
  reaches its 18% baseline target.
- Twitch EventSub duplicate message IDs are executed only once.
- Robot failures clear the queue and pause commands until reconnection.
- TCP reconnection uses exponential backoff up to 30 seconds.
- Bot shutdown, Twitch shutdown, and moderator `!stop` close the robot socket,
  triggering the firmware's immediate safety stop.
- Chat output is limited to online/offline and emergency-stop status messages.

Run the bot with the mechanism unloaded for the first integration test. Verify
left/right orientation and shoot timing before operating the loaded robot.
