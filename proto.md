# ESP32 Servo and Independent-Motor Command Protocol

## Version 4

The ESP32-S3 exposes a TCP command server for one continuous-rotation servo and
two independently controlled ESC motors. Version 4 replaces the paired motor
start command with per-motor commands.

## Network Transport

- Transport: IPv4 TCP
- Server port: `4242`
- Active clients: one
- Authentication: none
- Encryption: none

When a client connects successfully, the ESP32 sends:

```text
OK READY 4
```

An additional connection receives `ERR BUSY` and is closed.

## Framing

- Commands and responses are ASCII lines terminated by `LF`.
- `CRLF` is accepted.
- Keywords are case-insensitive.
- Arguments are separated by spaces or horizontal tabs.
- A command may contain at most 64 bytes before the line terminator.
- Empty lines are ignored; every other complete command receives one response.

Oversized lines receive `ERR LINE_TOO_LONG` after the terminating `LF`.

## Servo

| Setting | Value |
| --- | ---: |
| Signal GPIO | 6 |
| PWM frequency | 50 Hz |
| Minimum pulse | 1000 us |
| Stop pulse | 1500 us |
| Maximum pulse | 2000 us |
| Slew rate | 200 percentage points/second |

The minimum pulse is currently clockwise and the maximum pulse is
counterclockwise. `SERVO STOP` decelerates through the normal slew limiter.

### Move Servo

```text
SERVO MOVE CW <speed>
SERVO MOVE CCW <speed>
```

`<speed>` is an integer from 0 through 100. Successful responses are:

```text
OK SERVO CW <speed>
OK SERVO CCW <speed>
```

A speed of zero returns `OK SERVO STOP`.

### Stop Servo

```text
SERVO STOP
```

Response: `OK SERVO STOP`.

## Independent Motors

| Setting | Motor 1 / top | Motor 2 / bottom |
| --- | ---: | ---: |
| Signal GPIO | 4 | 5 |
| PWM frequency | 50 Hz | 50 Hz |
| Zero-throttle pulse | 1000 us | 1000 us |
| Full-scale pulse | 2000 us | 2000 us |
| Maximum allowed throttle | 35% | 35% |
| Maximum allowed pulse | 1350 us | 1350 us |
| Ramp-up rate | 200 us/s (20%/s) | 100 us/s (10%/s) |
| Ramp-down rate | 250 us/s | 250 us/s |

Each motor has independent target, applied pulse, fractional slew progress, and
stall protection. A write failure on either motor stops both outputs and marks
the motor subsystem unavailable.

The Twitch bot starts motor 2 at 18% whenever it establishes a fresh controller
connection. It waits approximately 1.8 seconds for motor 2 to reach that target
before accepting viewer actions. This is bot policy rather than automatic
firmware startup behavior.

### Start One Motor

```text
MOTOR <number> START <throttle>
```

- `<number>` is `1` or `2`.
- `<throttle>` is an integer from 0 through 35.
- Zero immediately stops the selected motor.

Successful responses:

```text
OK MOTOR <number> START <throttle>
OK MOTOR <number> STOP
```

### Stop One Motor

```text
MOTOR <number> STOP
```

Response: `OK MOTOR <number> STOP`.

### Stop Both Motors

```text
MOTORS STOP
```

Response: `OK MOTORS STOP`.

All explicit motor stop commands immediately write the 1000 us zero-throttle
pulse and bypass ramp-down.

## Connectivity Check

`PING` returns `OK PONG` without changing actuator state.

## Errors

| Response | Meaning |
| --- | --- |
| `ERR BAD_COMMAND` | The command or operation keyword is unknown. |
| `ERR BAD_ARGUMENT` | An argument is missing, malformed, or unexpected. |
| `ERR RANGE` | Motor number, motor throttle, or servo speed is out of range. |
| `ERR LINE_TOO_LONG` | The command exceeded 64 bytes. |
| `ERR BUSY` | Another control client is connected. |
| `ERR HARDWARE` | A required PWM output is unavailable. |

## Startup and Safety Stops

At firmware startup, GPIO6 is held low and servo PWM remains inactive until the
first non-zero servo move. Motor PWM is attached on GPIO4 and GPIO5 at the 1000
us zero-throttle pulse so both ESCs can arm.

TCP connection loss or Wi-Fi loss immediately forces the servo stop pulse and
zero throttle on both motors. The Twitch bot uses this connection-loss behavior
for emergency stops. A moderator `!stop` is latched: it closes the connection,
clears queued actions, and does not reconnect until the bot is restarted.

## Example

```text
ESP32 -> OK READY 4
Client -> MOTOR 2 START 18
ESP32 -> OK MOTOR 2 START 18
Client -> MOTOR 1 START 18
ESP32 -> OK MOTOR 1 START 18
Client -> MOTOR 1 STOP
ESP32 -> OK MOTOR 1 STOP
Client -> SERVO MOVE CW 40
ESP32 -> OK SERVO CW 40
Client -> MOTORS STOP
ESP32 -> OK MOTORS STOP
```

The direction prefixes illustrate traffic direction and are not transmitted.

## Electrical Requirements

- GPIO4 is the motor 1/top ESC signal.
- GPIO5 is the motor 2/bottom ESC signal.
- GPIO6 is the continuous-rotation servo signal.
- Do not power a servo or ESC from a GPIO.
- Use appropriate external supplies and connect all grounds to ESP32 ground.
- Use external pull-downs where needed to keep signals safe during reset.
- Bench-test unloaded before operating the complete mechanism.
