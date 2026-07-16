# ESP32 Continuous-Servo Command Protocol

## Version 2

The ESP32-S3 joins an existing Wi-Fi network and exposes a TCP command server
for one continuous-rotation servo. Version 2 replaces positional angle commands
with direction and speed commands.

## Network Transport

- Transport: IPv4 TCP
- Server port: `4242`
- Active clients: one
- Authentication: none
- Encryption: none

This protocol is intended for a trusted local network. Any host that can reach
TCP port `4242` can command the servo.

When a client connects successfully, the ESP32 sends:

```text
OK READY 2
```

If another client connects while a control client is active, the ESP32 sends
`ERR BUSY` and closes the new connection.

## Framing and Encoding

- Commands and responses are ASCII text lines.
- A line feed (`LF`, byte `0x0A`) terminates a packet.
- `CRLF` input is accepted; carriage returns are ignored.
- A command may contain at most 64 bytes, excluding `CR` and `LF`.
- Keywords are case-insensitive. Responses use uppercase keywords.
- Arguments are separated by spaces or horizontal tabs.
- Empty or whitespace-only lines are ignored without a response.
- Every other complete command receives exactly one response.

If a command exceeds 64 bytes, the ESP32 discards bytes through the next line
feed and responds with `ERR LINE_TOO_LONG`.

## Continuous-Servo Model

The servo is controlled by direction and speed, not position. Speed is an
integer percentage from 0 through 100. A speed of 0 is equivalent to `STOP`.

Default PWM and smoothing configuration:

| Setting | Value |
| --- | ---: |
| Signal GPIO | 5 |
| PWM frequency | 50 Hz |
| Minimum pulse | 1000 us |
| Stop pulse | 1500 us |
| Maximum pulse | 2000 us |
| Slew rate | 200 percentage points/second |

The sketch linearly maps speed between the stop pulse and the appropriate pulse
endpoint. On the current mechanism, the minimum pulse is clockwise and the
maximum pulse is counterclockwise. Set `SERVO_REVERSE_DIRECTION` to `true` if
those directions are reversed on the hardware.

The slew limiter operates on signed speed. It ramps through zero during a
direction reversal, so changing from full-speed clockwise to full-speed
counterclockwise takes approximately one second at the default slew rate. A
normal stop from full speed takes approximately half a second.

## Commands

### Move Clockwise

```text
SERVO MOVE CW <speed>
```

`<speed>` is an integer from 0 through 100.

Successful response:

```text
OK SERVO CW <speed>
```

A speed of 0 returns the canonical stopped response:

```text
OK SERVO STOP
```

### Move Counterclockwise

```text
SERVO MOVE CCW <speed>
```

`<speed>` is an integer from 0 through 100.

Successful response:

```text
OK SERVO CCW <speed>
```

### Stop

```text
SERVO STOP
```

Response:

```text
OK SERVO STOP
```

`STOP` sets the target speed to zero. The slew limiter decelerates the servo
smoothly to the configured stop pulse.

### Connectivity Check

```text
PING
```

Response:

```text
OK PONG
```

`PING` does not change servo state.

## Errors

| Response | Meaning |
| --- | --- |
| `ERR BAD_COMMAND` | The command or servo operation keyword is unknown. |
| `ERR BAD_ARGUMENT` | An argument is missing, malformed, or unexpected. |
| `ERR RANGE` | Speed is outside 0 through 100. |
| `ERR LINE_TOO_LONG` | The command exceeded the 64-byte limit. |
| `ERR BUSY` | Another control client is already connected. |
| `ERR HARDWARE` | The servo PWM output could not be attached. |

After a command error, the connection remains open except for `ERR BUSY`, which
is followed by connection closure.

## Startup and Connection Loss

At startup, the ESP32 holds GPIO5 low and leaves servo PWM inactive. The first
non-zero move command attaches PWM at the stop pulse, then the slew limiter
ramps toward the requested speed. A `STOP` received before the first move does
not activate PWM.

Closing the active TCP connection or losing Wi-Fi forces the stop pulse
immediately. This safety stop intentionally bypasses the slew limiter. The next
move command starts at zero speed and ramps normally.

There is no command inactivity timeout. A connected client may remain idle and
the servo continues at the last requested speed.

## Example Session

```text
ESP32 -> OK READY 2
Client -> PING
ESP32 -> OK PONG
Client -> SERVO MOVE CW 40
ESP32 -> OK SERVO CW 40
Client -> SERVO MOVE CCW 75
ESP32 -> OK SERVO CCW 75
Client -> SERVO STOP
ESP32 -> OK SERVO STOP
Client -> SERVO MOVE CW 101
ESP32 -> ERR RANGE
```

The `Client ->` and `ESP32 ->` prefixes illustrate direction and are not
transmitted.

## Electrical Requirements

- GPIO5 is the servo signal only; do not power the servo from that GPIO.
- Power the servo from a supply appropriate for its voltage and stall current.
- Connect the external servo supply ground to ESP32 ground.
- Confirm that the selected GPIO is available on the specific ESP32-S3 board.
- Calibrate the stop and full-speed pulse values before operating a loaded
  mechanism.
