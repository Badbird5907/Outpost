# ESP32 Servo and Dual-Motor Command Protocol

## Version 3

The ESP32-S3 joins an existing Wi-Fi network and exposes a TCP command server
for one continuous-rotation servo and two ESC-driven motors. Version 3 adds
simultaneous top/bottom motor start and stop commands while retaining the
version 2 servo commands.

## Network Transport

- Transport: IPv4 TCP
- Server port: `4242`
- Active clients: one
- Authentication: none
- Encryption: none

This protocol is intended for a trusted local network. Any host that can reach
TCP port `4242` can command the servo and both motors.

When a client connects successfully, the ESP32 sends:

```text
OK READY 3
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

Default servo PWM and smoothing configuration:

| Setting | Value |
| --- | ---: |
| Signal GPIO | 6 |
| PWM frequency | 50 Hz |
| Minimum pulse | 1000 us |
| Stop pulse | 1500 us |
| Maximum pulse | 2000 us |
| Slew rate | 200 percentage points/second |

The firmware linearly maps speed between the stop pulse and the appropriate
pulse endpoint. On the current mechanism, the minimum pulse is clockwise and
the maximum pulse is counterclockwise. Set `SERVO_REVERSE_DIRECTION` to `true`
if those directions are reversed on the hardware.

The servo slew limiter operates on signed speed. It ramps through zero during a
direction reversal. A normal `SERVO STOP` uses this slew limiter.

## Dual-Motor Model

The top and bottom motors are controlled as one pair. There are no protocol
commands for running only one motor. Both motors always receive the same target
pulse and the same slew-limited pulse update in one controller loop.

Default motor PWM and safety configuration:

| Setting | Top motor | Bottom motor |
| --- | ---: | ---: |
| Signal GPIO | 4 | 5 |
| PWM frequency | 50 Hz | 50 Hz |
| Zero-throttle pulse | 1000 us | 1000 us |
| Full-scale pulse | 2000 us | 2000 us |
| Maximum allowed throttle | 35% | 35% |
| Maximum allowed pulse | 1350 us | 1350 us |

The motor ramp-up rate is 100 us/second, so a start from 0% to the 35% safety
limit takes approximately 3.5 seconds. Non-emergency target reductions use a
250 us/second ramp-down rate. The timing calculation preserves fractional
progress and caps elapsed time after a controller stall so it cannot produce a
large catch-up throttle jump.

`MOTORS STOP`, a TCP connection loss, or a Wi-Fi loss immediately writes the
1000 us zero-throttle pulse to both motors. These safety stops bypass the normal
ramp-down behavior.

## Commands

### Move Servo Clockwise

```text
SERVO MOVE CW <speed>
```

`<speed>` is an integer from 0 through 100.

Successful response:

```text
OK SERVO CW <speed>
```

A speed of 0 returns:

```text
OK SERVO STOP
```

### Move Servo Counterclockwise

```text
SERVO MOVE CCW <speed>
```

`<speed>` is an integer from 0 through 100.

Successful response:

```text
OK SERVO CCW <speed>
```

### Stop Servo

```text
SERVO STOP
```

Response:

```text
OK SERVO STOP
```

The servo decelerates smoothly to its configured stop pulse.

### Start Both Motors

```text
MOTORS START <throttle>
```

`<throttle>` is an integer from 0 through 35. Both motors ramp toward the
requested throttle together. A throttle of 0 is treated as an immediate motor
stop.

Successful response for a non-zero target:

```text
OK MOTORS START <throttle>
```

A throttle of 0 returns:

```text
OK MOTORS STOP
```

### Stop Both Motors

```text
MOTORS STOP
```

Response:

```text
OK MOTORS STOP
```

Both motor outputs are set to their zero-throttle pulse immediately.

### Connectivity Check

```text
PING
```

Response:

```text
OK PONG
```

`PING` does not change servo or motor state.

## Errors

| Response | Meaning |
| --- | --- |
| `ERR BAD_COMMAND` | The command or operation keyword is unknown. |
| `ERR BAD_ARGUMENT` | An argument is missing, malformed, or unexpected. |
| `ERR RANGE` | Servo speed or motor throttle is outside its allowed range. |
| `ERR LINE_TOO_LONG` | The command exceeded the 64-byte limit. |
| `ERR BUSY` | Another control client is already connected. |
| `ERR HARDWARE` | A required servo or motor PWM output is unavailable. |

After a command error, the connection remains open except for `ERR BUSY`, which
is followed by connection closure.

## Startup and Connection Loss

At startup, GPIO6 is held low and servo PWM remains inactive. The first non-zero
servo move command attaches servo PWM at the stop pulse, then ramps toward the
requested speed. A `SERVO STOP` received before the first move does not activate
servo PWM.

Motor PWM is attached during startup on GPIO4 and GPIO5. Both outputs
continuously send the 1000 us zero-throttle pulse so the ESCs can arm before a
motor start command is accepted.

Closing the active TCP connection or losing Wi-Fi immediately stops the servo
and both motors. The next accepted commands start from stopped state and ramp
normally.

There is no command inactivity timeout. While a client remains connected, the
servo and motors continue toward or hold their most recent targets.

## Example Session

```text
ESP32 -> OK READY 3
Client -> PING
ESP32 -> OK PONG
Client -> MOTORS START 25
ESP32 -> OK MOTORS START 25
Client -> SERVO MOVE CW 40
ESP32 -> OK SERVO CW 40
Client -> MOTORS STOP
ESP32 -> OK MOTORS STOP
Client -> SERVO STOP
ESP32 -> OK SERVO STOP
Client -> MOTORS START 36
ESP32 -> ERR RANGE
```

The `Client ->` and `ESP32 ->` prefixes illustrate direction and are not
transmitted.

## Electrical Requirements

- GPIO4 is the top motor ESC signal.
- GPIO5 is the bottom motor ESC signal.
- GPIO6 is the continuous-rotation servo signal.
- Do not power a servo or ESC from a GPIO pin.
- Power the motors, ESCs, and servo from supplies appropriate for their voltage
  and current requirements.
- Connect all external supply grounds to ESP32 ground.
- Use external pull-down resistors where required to keep signal lines safe
  while the ESP32 is in reset.
- Confirm that GPIO4, GPIO5, and GPIO6 are available on the specific ESP32-S3
  board.
- Calibrate stop and throttle pulse values before operating a loaded mechanism.
