# Spectral-BLDC

**Python library for the Spectral Micro and STEPFOC motor drivers, over CAN.** Send commands to every driver on the
bus and read its encoder, current, temperature, voltage and errors; it also drives the SSG-48 and MSG grippers.

[Documentation](https://docs.source-robotics.com/Spectral-BLDC-docs/latest/06-operation/can/) ·
[PyPI](https://pypi.org/project/Spectral-BLDC/) ·
[Examples](https://github.com/Source-Robotics/Spectral-BLDC-Python/tree/main/examples) ·
[Discord](https://discord.com/invite/prjUvjmGpZ)

[![PyPI](https://img.shields.io/pypi/v/Spectral-BLDC?style=flat-square&color=143952&label=pypi)](https://pypi.org/project/Spectral-BLDC/)
[![Python](https://img.shields.io/badge/python-3.10_%7C_3.11-143952?style=flat-square)](https://pypi.org/project/Spectral-BLDC/)
[![License](https://img.shields.io/badge/license-MIT-143952?style=flat-square)](https://github.com/Source-Robotics/Spectral-BLDC-Python/blob/main/LICENSE)
[![Discord](https://img.shields.io/discord/1072498136284667955?style=flat-square&logo=discord&logoColor=white&label=discord&color=292B37)](https://discord.com/invite/prjUvjmGpZ)

## Install

```
pip install Spectral-BLDC
```

You need a CAN adapter that speaks slcan, such as the
[CANvas USB-to-CAN adapter](https://source-robotics.com/products/canvas-usb-to-can-adapter).

## Quick start

```python
import Spectral_BLDC as Spectral
import time


Communication1 = Spectral.CanCommunication(bustype='slcan', channel='COM41', bitrate=1000000)
Motor1 = Spectral.SpectralCAN(node_id=0, communication=Communication1)

while True:

    Motor1.Send_Respond_Encoder_data()

    message, UnpackedMessageID = Communication1.receive_can_messages(timeout=0.2)

    if message is not None:

        Motor1.UnpackData(message,UnpackedMessageID)
        print(f"Motor position is: {Motor1.position}")
        print(f"Motor speed is: {Motor1.speed}")

    else:
        print("No message after timeout period!")
    print("")
    time.sleep(1 )
```

Every command and its fields: the [CAN reference](https://docs.source-robotics.com/Spectral-BLDC-docs/latest/06-operation/can/)
in the Spectral Micro manual, and the same for [STEPFOC](https://docs.source-robotics.com/STEPFOC-docs/latest/06-operation/can/).

## Helpers

`Spectral_BLDC.helpers` sends a request and waits for the drive's answer, so reading a value takes one line
instead of a receive loop:

```python
import Spectral_BLDC as Spectral
from Spectral_BLDC import helpers

Communication1 = Spectral.CanCommunication(bustype='slcan', channel='COM41', bitrate=1000000)
Motor1 = Spectral.SpectralCAN(node_id=0, communication=Communication1)

print(helpers.read_identity(Motor1))                      # product, firmware, tool id, pole pairs, ...
print(helpers.get_parameter(Motor1, Motor1.PARAM_KPV))    # the velocity gain in force
print(helpers.set_parameter(Motor1, Motor1.PARAM_SOUND_LIMIT_MV, 2500))   # True: the drive took it
print(helpers.read_position(Motor1))                      # encoder ticks, 16384 per turn
```

A helper returns `None` when the drive does not answer within its timeout, or does not know a parameter. The
helpers read the bus themselves: use them to set up, diagnose, calibrate and play sound, not inside a fast control
loop or while another thread receives from the same bus. They are tested offline against a simulated drive:
`python -m unittest discover -s tests`.

<details>
<summary>Every helper</summary>

| Helper | What it does |
|---|---|
| `get_parameter`, `get_parameters`, `set_parameter` | read one parameter or many; write one and read it back (`True` taken, `False` clamped or refused) |
| `read_identity`, `read_telemetry`, `errors`, `read_position`, `features`, `loop_rate` | what the drive is; temperature, voltage, current and the flags in one snapshot; the error flags; the encoder position; parameter 79 in words; the control loop rate |
| `calibrate_motor` | calibrates the motor over CAN and follows it to the end; **the motor spins** (firmware 111) |
| `calibrate_encoder_table` | measures the encoder's error from the back-EMF and gives the drive a table for it; **the motor turns** (firmware 112) |
| `measure_encoder_error`, `histogram_means`, `backemf_encoder_error`, `encoder_table_from_error`, `write_encoder_table` | the steps of that, for a machine that moves the motor itself: measure, read the drive's histogram, work out the error, make the table, write it (firmware 112) |
| `hold` | holds the shaft in position mode where it is, sending the command again so a watchdog stays fed |
| `wait_for_state` | follows a run on the drive (encoder table, anti-cogging, offset check, capture) until it ends |
| `read_buffer` | reads the capture, histogram, anti-cogging and encoder-table buffers, asking again for lost frames |
| `capture`, `start_capture`, `wait_capture`, `read_capture`, `unwrap16` | records three signals on the drive and reads them back |
| `play_events`, `stream_samples` | plays queued notes on one drive or several, topping the queue up; streams samples such as speech. With `hold=True` (the default) the drive holds its position while it plays |
| `wait_reply`, `drain`, `flush` | the receive steps the others are built on |

</details>

## Works with

| Product | Firmware | Library | Repository |
|---|---|---|---|
| Spectral Micro BLDC controller | 112 | 1.24 or newer (1.23 works; it has no names for 102-104 and no encoder table helpers) | [Spectral-Micro-BLDC-controller](https://github.com/Source-Robotics/Spectral-Micro-BLDC-controller) |
| STEPFOC stepper controller | 112 | 1.24 or newer (1.23 works; it has no names for 102-104 and no encoder table helpers) | [STEPFOC-stepper-controller](https://github.com/Source-Robotics/STEPFOC-stepper-controller) |
| SSG-48 adaptive electric gripper | Spectral Micro firmware | as for Spectral Micro | [SSG-48-adaptive-electric-gripper](https://github.com/Source-Robotics/SSG-48-adaptive-electric-gripper) |
| MSG compliant AI stepper gripper | STEPFOC firmware | as for STEPFOC | [MSG-compliant-AI-stepper-gripper](https://github.com/Source-Robotics/MSG-compliant-AI-stepper-gripper) |

Older firmware: the compatibility pages of the
[Spectral Micro](https://docs.source-robotics.com/Spectral-BLDC-docs/latest/appendix/compatibility/) and
[STEPFOC](https://docs.source-robotics.com/STEPFOC-docs/latest/appendix/compatibility/) manuals.

## Firmware 112

Firmware 112 takes an encoder table from a host, adds a speed threshold that stops a motor that runs away, and a d
current that grows with the load. The library has names for all three and helpers for the table from 1.24.

**An encoder table measured from the back-EMF.** The encoder reads the shaft angle with an error that repeats every
turn, and the drive corrects it with a table of 128 entries. Until now only the drive could measure that table
(`PARAM_ENCAL`). With 112 a host can write one, and this library measures it more finely: from the motor's back-EMF
while it turns at a steady speed, once in each direction. On a 40 mm stepper on our bench the error was 3.6 degrees
electrical rms without a table, 0.9 with the drive's own table and 0.1 to 0.2 with this one.

On a free motor one call does all of it. **The motor turns at one turn a second for about a minute and a half: keep the
shaft free, and never run it on an assembled robot or gripper.**

```python
result = helpers.calibrate_encoder_table(Motor1, on_progress=print)
print(result.message)       # the table is in force, in RAM: 3.63 degrees electrical before, 0.17 now ...
```

The table is then in force, in RAM. The drive switched its anti-cogging off, because that was identified with the
other table: identify it again if you use it (`Send_Cogging_Calibrate()`), then `Send_Save_config()`.

A machine that cannot let the shaft turn freely moves the motor itself, at a steady speed through four or more whole
motor turns in each direction, and uses the steps the call above is made of:

```python
def one_way():                                  # call it while the motor turns steadily one way
    means = {}
    for key, signal in (('ud', 'ud_applied'), ('uq', 'uq_applied'), ('iq', 'iq')):
        Motor1.Send_Histogram('encoder', signal)
        ...                                     # keep turning: four or more whole motor turns
        Motor1.Send_Histogram('off')
        means[key] = helpers.histogram_means(Motor1)      # 256 means per motor turn
    return means

# forward = one_way() at +16384 ticks/s, backward = one_way() at -16384 ticks/s
error = helpers.backemf_encoder_error(forward, backward, speed=16384, pole_pairs=50,
                                      resistance_ohm=1.5, inductance_h=0.003)
table, mean = helpers.encoder_table_from_error(error.error, pole_pairs=50)
result = helpers.write_encoder_table(Motor1, table)       # writes it, reads it back, has the drive take it
```

- A load that is the same in both directions, such as gravity, is allowed for. The two speeds have to be equal.
- One pass leaves 5 to 10 % of the error. For a second pass measure again with the table in force and give
  `encoder_table_from_error` the first table as `base=`.
- The drive checks a table before it takes it: all 128 entries written, none beyond 30 degrees electrical, no more
  than 4 degrees of the shaft from the lowest to the highest, no mean beyond 2 degrees electrical, no calibration
  running. If it refuses, the table that was in force still is and `result.message` says why
  (`PARAM_ENCODER_TABLE_TAKE`, 102).
- The position the drive reports moves by a few ticks when a table is taken. The drive keeps that out of its own
  position loop; if your controller commands positions, take a table while the motor stands.
- `PARAM_ENCAL_USE` (53) switches the table off and on. The drive's own measurement (`PARAM_ENCAL`) replaces it.
- The mean of the error is not for the table: it belongs to the electrical offset (`PARAM_OFFSET_CHECK`).

**The speed threshold, the d current and the anti-windup.** All 0 (off) until you set them.

| Parameter | What it does | Kept by `Send_Save_config()` |
|---|---|---|
| `PARAM_OVERSPEED` (103) | the drive stops with a speed error when the motor turns faster than this for 1 ms while the drive drives it (not while it is idle); in ticks/s, 2000 to 2,000,000. Set it above the fastest speed you use: it ends a runaway, it does not prevent one. **The motor then no longer holds:** it brakes or coasts as on any error (a Spectral Micro coasts), until `Send_Clear_Error()` | yes |
| `PARAM_ID_FOLLOW` (104) | a d current that grows with the load: mA of d current per A of the q current the drive asks for, 0 to 500, on top of `PARAM_ID_SETPOINT` (58). A d current makes no torque: it pulls the rotor into line with the field, as a stepper's holding current does, and can steady a motor that works at its current limit or is driven from outside against it. A fixed one heats the motor all the time; this one is there only under load (at 200, a motor at 2 A carries 0.4 A in d as well: 4 % more heat). In position, velocity, torque and PD mode; low-passed (5 ms on a STEPFOC, 6.4 ms on a Spectral Micro); taken back as the voltage nears its limit, from 85 % of the limit to none at the limit. While it is on, the control loop takes about 3.5 µs longer (of the STEPFOC's 160) | yes |
| `PARAM_VEL_ANTI_WINDUP` (105) | 1: the speed loop's integral stops growing while the drive is already at its current limit. A motor held off its position by a hand or a collision fills the integral while it is held and gives that back when let go, so it returns past its position; with 105 the integral stops growing once the drive is at the limit, so it goes less far past (what it gathered before the limit stays). Motion that never reaches the current limit is unchanged. On a bare 60 mm stepper a speed step at the current limit overshot 4.2-4.4 % instead of 5.8-7.1 %. Position and velocity mode | yes |

## Firmware 111

Firmware 111 calibrates the motor over CAN and adds four settings for robots and other machines. The library has names
for them from 1.23.

**Calibrate over CAN.** It does what `#Cal` does over UART, including the save. **The motor spins several turns both
ways for about two minutes: keep the shaft free, and never run it on an assembled robot or gripper.**

```python
result = helpers.calibrate_motor(Motor1, on_change=lambda t, s: print(f"{t:.0f} s: {Motor1.CALIBRATE_STATES[s]}"))
print(result.message)
```

The drive starts only when it is idle, has no error other than "not calibrated" and is not in gripper mode; otherwise
`result.message` says what is in the way. Ctrl+C stops the motor. After a calibration that failed or was stopped,
nothing is saved: restart the drive to go back to the saved one.

**The new settings.** All four are 0 (off) until you set them.

| Parameter | What it does | Kept by `Send_Save_config()` |
|---|---|---|
| `PARAM_SETPOINT_FORWARD_MS` (94) | smoother motion between position commands: in position and PD modes the drive keeps moving at the speed you sent, for at most this many ms (up to 100). Use about 1.5 times your sending period: 6 if you send every 4 ms. The speed has to match the motion | no, set it after every start |
| `PARAM_COGGING_PD_TORQUE` (95) | 1: anti-cogging works in PD and torque modes too. It needs an anti-cogging set, which a calibration makes | yes |
| `PARAM_OVERCURRENT_MA` (96) | the drive stops with an error when the motor current stays above this for 2.5 ms (up to 3200 mA). Set it above the current limit. **The motor then no longer holds:** do not use it on a joint that would fall | no, set it after every start |
| `PARAM_SPEED_CAP` (101) | a speed limit for torque and PD modes, in ticks/s, at least 2000. It uses the velocity gains, and a motor can pass it for a moment: it is not a safety function | yes |

A drive does not answer a write, so it refuses a value silently. `helpers.set_parameter` reads the value back and
returns `False` when that happened.

**Also new:**

- The electrical offset, `PARAM_THETA_OFFSET` (61), can be written: at most 30 degrees electrical from the saved offset
  and from the one in use. `Send_Save_config()` keeps it.
- `PARAM_OFFSET_CHECK` (98) checks that offset: 1 measures, 2 also corrects it, 0 stops. **The motor spins here too.**
  `PARAM_OFFSET_FOUND` (99) and `PARAM_OFFSET_LEFT` (100) give the result in 0.1 degrees electrical.
- A gripper's `gripper_calibrated` reads 0 from the start of a gripper calibration until it has ended well.

## Firmware 110

Firmware 110 adds four parameters, named from 1.22: `PARAM_RSTINT` (90, `#Rstint`), `PARAM_THERMISTOR` (91, `#Term`),
`PARAM_GRIPPER_MODE` (92, `#Gripper`, written only while the drive is idle), each 0 or 1 and kept by
`Send_Save_config()`, and `PARAM_GRIPPER_STROKE` (93, read only: the gripper's stroke in ticks, 0 until calibrated).
Brake or coast when idle (parameter 18) is kept by a save from 110 on. A 109 drive answers 90-93 as unknown.

## Firmware 109

Firmware 109 is the release from which the STEPFOC and the Spectral Micro share their version numbers. The library
speaks everything it adds, from 1.21:

- **Parameters.** One numbered list of settings and read-outs behind a single set and get command: the gains and
  limits in force, the watchdog fallback, the tool id, the motor's resistance, inductance and pole pairs, and more.
- **Identity and telemetry.** One frame says what the drive is: product, firmware, hardware, tool, pole pairs,
  calibrated or not. Another gives the temperature, the bus voltage, the current and every error flag from the same
  moment.
- **Watchdog actions.** When the host goes silent, the drive can hold its position, brake, coast or let a load down
  slowly, instead of only stopping. Hold and let-down run for a set time, then the drive brakes or coasts.
- **Capture.** A three-channel recorder inside the drive, 1024 samples per channel, started at once, on an error or
  when a signal crosses a level: step responses and faults, seen from the control loop.
- **Calibration on the drive.** The drive measures its encoder's error and its motor's cogging by itself, a turn each
  way, corrects both and saves them. Parameter 79 says what is in force and what is running.
- **Sound.** The motor plays tones, chords of up to four notes, melodies from a queue, and streamed samples such as
  speech, while it holds or moves.

Most of these need firmware 109 on the drive: older firmware does not answer the new requests, and the helpers
return `None`. Every command and parameter is on the manuals' CAN pages:
[STEPFOC](https://docs.source-robotics.com/STEPFOC-docs/latest/06-operation/can/) and
[Spectral Micro](https://docs.source-robotics.com/Spectral-BLDC-docs/latest/06-operation/can/).

## Examples

In [examples](https://github.com/Source-Robotics/Spectral-BLDC-Python/tree/main/examples):

| Example | What it does |
|---|---|
| `Send_respond_1.py` | goes through the commands: settings, gains, limits, the gripper commands, and reads the answers |
| `Get_encoder_data.py` | reads the encoder position and speed |
| `SSG48_gripper_test.py` | clears the errors, calibrates and moves the SSG-48 gripper |
| `parameters_and_status.py` | identity, telemetry, what is in force (parameter 79) and every parameter; reads only (firmware 109) |
| `capture.py` | a step response recorded on the drive, saved as CSV; **moves the motor** 1000 ticks (`--step 0` does not move it) (firmware 109) |
| `calibration_features.py` | the encoder table and anti-cogging: what is in force and the results; with `--run` **the motor turns** for about a minute and the drive saves the results (firmware 109) |
| `calibrate_motor.py` | calibrates the motor over CAN; with `--run` **the motor spins** for about two minutes and the drive saves the result (firmware 111) |
| `encoder_table.py` | the encoder table: what is in force; with `--run` **the motor turns** for about a minute and a half and the drive gets a table measured from the back-EMF, with `--save` it is saved (firmware 112) |
| `watchdog.py` | the watchdog actions and fallback, set, read back and put back; with `--trip` **the drive holds, then acts** when the script goes silent (firmware 109) |
| `sound.py` | a tone, a chord, a ringtone and a WAV file through the motor; **the motor is energised and holds its position** while it plays (firmware 109) |
| `Advanced/Bilateral teleop 2DOF` | bilateral teleoperation with two motors, also over UDP with a Raspberry Pi |
| `Advanced/Gravity compensation` | a single link that holds itself against gravity, with its BOM, STL files and setup guide |
| `Advanced/SSG48 gripper bilateral teleop` | bilateral teleoperation with the SSG-48 gripper |

## Community

Ask in [Discussions](https://github.com/orgs/Source-Robotics/discussions), chat on
[Discord](https://discord.com/invite/prjUvjmGpZ), report a bug in
[Issues](https://github.com/Source-Robotics/Spectral-BLDC-Python/issues). Follow Source Robotics:

[![Discord](https://img.shields.io/discord/1072498136284667955?style=flat-square&logo=discord&logoColor=white&label=discord&color=143952)](https://discord.com/invite/prjUvjmGpZ)
[![Discussions](https://img.shields.io/badge/discussions-ask_a_question-143952?style=flat-square&logo=github&logoColor=white)](https://github.com/orgs/Source-Robotics/discussions)
[![YouTube](https://img.shields.io/badge/youtube-%40source--robotics-143952?style=flat-square&logo=youtube&logoColor=white)](https://www.youtube.com/@source-robotics)
[![Instagram](https://img.shields.io/badge/instagram-%40source__robotics-143952?style=flat-square&logo=instagram&logoColor=white)](https://www.instagram.com/source_robotics/)
[![X](https://img.shields.io/badge/x-%40SourceRobotics-143952?style=flat-square&logo=x&logoColor=white)](https://x.com/SourceRobotics)
[![LinkedIn](https://img.shields.io/badge/linkedin-Source_Robotics-143952?style=flat-square&logo=data%3Aimage%2Fsvg%2Bxml%3Bbase64%2CPHN2ZyB4bWxucz0iaHR0cDovL3d3dy53My5vcmcvMjAwMC9zdmciIHZpZXdCb3g9IjAgMCAyNCAyNCI%2BPHBhdGggZmlsbD0id2hpdGUiIGQ9Ik0yMC40NDcgMjAuNDUyaC0zLjU1NHYtNS41NjljMC0xLjMyOC0uMDI3LTMuMDM3LTEuODUyLTMuMDM3LTEuODUzIDAtMi4xMzYgMS40NDUtMi4xMzYgMi45Mzl2NS42NjdIOS4zNTFWOWgzLjQxNHYxLjU2MWguMDQ2Yy40NzctLjkgMS42MzctMS44NSAzLjM3LTEuODUgMy42MDEgMCA0LjI2NyAyLjM3IDQuMjY3IDUuNDU1djYuMjg2ek01LjMzNyA3LjQzM2MtMS4xNDQgMC0yLjA2My0uOTI2LTIuMDYzLTIuMDY1IDAtMS4xMzguOTItMi4wNjMgMi4wNjMtMi4wNjMgMS4xNCAwIDIuMDY0LjkyNSAyLjA2NCAyLjA2MyAwIDEuMTM5LS45MjUgMi4wNjUtMi4wNjQgMi4wNjV6bTEuNzgyIDEzLjAxOUgzLjU1NVY5aDMuNTY0djExLjQ1MnpNMjIuMjI1IDBIMS43NzFDLjc5MiAwIDAgLjc3NCAwIDEuNzI5djIwLjU0MkMwIDIzLjIyNy43OTIgMjQgMS43NzEgMjRoMjAuNDUxQzIzLjIgMjQgMjQgMjMuMjI3IDI0IDIyLjI3MVYxLjcyOUMyNCAuNzc0IDIzLjIgMCAyMi4yMjIgMGguMDAzeiIvPjwvc3ZnPg%3D%3D)](https://www.linkedin.com/company/source-robotics/)
[![Blog](https://img.shields.io/badge/blog-source--robotics.com-143952?style=flat-square&logo=rss&logoColor=white)](https://source-robotics.com/blogs/blog)

## Licensing

The library is under the [MIT License](https://github.com/Source-Robotics/Spectral-BLDC-Python/blob/main/LICENSE).
