"""Blocking request-and-answer helpers for the STEPFOC and Spectral Micro drives (firmware 109 and later).

SpectralCAN sends one frame per call, and an answer is only decoded when you pass it to UnpackData, so reading a
value means writing a receive loop. These functions are that loop: each sends a request, receives until the drive's
answer arrives or a timeout passes, and returns the value.

    import Spectral_BLDC as Spectral
    from Spectral_BLDC import helpers

    comm = Spectral.CanCommunication(bustype='slcan', channel='COM41', bitrate=1000000)
    motor = Spectral.SpectralCAN(node_id=0, communication=comm)

    print(helpers.read_identity(motor))                     # product, firmware, tool, pole pairs, ...
    print(helpers.get_parameter(motor, motor.PARAM_KPV))     # the velocity gain in force (a float)
    helpers.set_parameter(motor, motor.PARAM_SOUND_LIMIT_MV, 2500)   # True: the drive took it

Good to know:

- None means no answer within the timeout, or a parameter this firmware does not know. Most of what is here needs
  firmware 109: older firmware does not answer a parameter request at all.
- The helpers receive from the bus themselves. Every frame from the motor's node is unpacked into the motor object
  as it arrives; frames from other nodes are dropped, unless their SpectralCAN objects are passed as `others`, in
  which case they are unpacked into those. Do not call a helper while another thread receives from the same bus.
- They wait for answers, so they are for setting up, diagnostics, calibration and sound, not for the inside of a
  fast control loop.
- Values travel in the drive's units: encoder ticks (16384 per motor turn), ticks/s, mA, mV, ms.
"""

import math
import struct
import time
from typing import NamedTuple, Optional

from .Spectral_BLDC import SpectralCAN

TICKS_PER_TURN = 16384
LOOP_RATES = {1: 6250, 2: 5000}  # control loop rate in Hz by product id (1 STEPFOC, 2 Spectral Micro)

# Parameters a write starts or stops something with; reading them gives a state, not the value written
ACTION_PARAMETERS = frozenset({SpectralCAN.PARAM_CAPTURE_TRIGGER, SpectralCAN.PARAM_COGCAL, SpectralCAN.PARAM_ENCAL,
                               SpectralCAN.PARAM_CALIBRATE, SpectralCAN.PARAM_OFFSET_CHECK,
                               SpectralCAN.PARAM_ENCODER_TABLE_TAKE})

# The states of a run that mean "still going", by the parameter that reports them
BUSY_STATES = {
    SpectralCAN.PARAM_ENCAL: (1, 2),             # turning forward, turning backward
    SpectralCAN.PARAM_COGCAL: (1, 2, 7),         # turning forward, backward, measuring the encoder table first
    SpectralCAN.PARAM_CAPTURE_STATE: (1, 2),     # armed, recording
    SpectralCAN.PARAM_CALIBRATE: (1, 2, 3, 4),   # the motor, the encoder table, the offset check, the anti-cogging
    SpectralCAN.PARAM_OFFSET_CHECK: (1,),        # running
}

_HOLD_PERIOD = 0.2  # seconds between position-hold frames while sound plays


# --- receiving ---------------------------------------------------------------------------------------------------

def _route(motor, others):
    """{node_id: SpectralCAN} of the motors whose frames are unpacked."""
    nodes = {m.node_id: m for m in others}
    nodes[motor.node_id] = motor
    return nodes


def _unpack(nodes, message, unpacked):
    target = nodes.get(unpacked.node_id)
    if target is not None:
        target.UnpackData(message, unpacked)
    return target


def wait_reply(motor, command_id, timeout=0.2, others=()):
    """Receive until a frame with `command_id` arrives from the motor's node; return that frame, or None after
    `timeout` seconds.

    Every frame from the motor's node is unpacked into `motor` on the way (a heartbeat too), so right after this
    returns, the motor's attributes hold what the answer said. Frames from the nodes of `others` are unpacked into
    those objects; the rest are dropped.
    """
    nodes = _route(motor, others)
    comm = motor.communication
    deadline = time.perf_counter() + timeout
    while True:
        left = deadline - time.perf_counter()
        if left <= 0:
            return None
        message, unpacked = comm.receive_can_messages(timeout=left)
        if message is None:
            return None
        if _unpack(nodes, message, unpacked) is motor and unpacked.command_id == command_id:
            return message


def drain(motor, seconds, others=()):
    """Receive and unpack every frame for `seconds` (keeps the adapter's queue short while the drive answers
    motion commands)."""
    nodes = _route(motor, others)
    comm = motor.communication
    deadline = time.perf_counter() + seconds
    while True:
        left = deadline - time.perf_counter()
        if left <= 0:
            return
        message, unpacked = comm.receive_can_messages(timeout=left)
        if message is None:
            return
        _unpack(nodes, message, unpacked)


def flush(motor, others=(), limit=1000):
    """Unpack the frames already waiting in the adapter and return at once, so a late answer to an earlier request
    is not taken for the answer to the next one. Returns how many frames were read."""
    nodes = _route(motor, others)
    comm = motor.communication
    for n in range(limit):
        message, unpacked = comm.receive_can_messages(timeout=0)
        if message is None:
            return n
        _unpack(nodes, message, unpacked)
    return limit


# --- parameters ---------------------------------------------------------------------------------------------------

def get_parameter(motor, number, timeout=0.3, retries=1, others=()):
    """The value of parameter `number` (motor.PARAM_*) in force on the drive, or None.

    A float for the gains and limits (motor.FLOAT_PARAMETERS), an int otherwise. None when the drive does not know
    the number (it says so at once) or did not answer within `timeout` seconds, after `retries` more requests. The
    value also stays in motor.parameters[number].
    """
    flush(motor, others)
    for _ in range(retries + 1):
        motor.parameters.pop(number, None)
        motor.unknown_parameter = None
        motor.Send_Get_Parameter(number)
        deadline = time.perf_counter() + timeout
        while True:
            if number in motor.parameters:
                return motor.parameters[number]
            if motor.unknown_parameter == number:
                return None
            left = deadline - time.perf_counter()
            if left <= 0 or wait_reply(motor, motor.RESPOND_PARAMETER_ID, left, others) is None:
                break
    return None


def get_parameters(motor, numbers=None, timeout=0.3):
    """Several parameters, one request each: {number: value} of those the drive answered.

    `numbers` defaults to every parameter the library has a name for (motor.PARAMETER_NAMES, and the STEPFOC's
    loop profile 66-70), which gives a listing like the UART's #Par. Unknown numbers are left out.
    """
    if numbers is None:
        numbers = sorted(set(motor.PARAMETER_NAMES) | set(motor.PARAM_PROFILE))
    values = {}
    for n in numbers:
        v = get_parameter(motor, n, timeout=timeout)
        if v is not None:
            values[n] = v
    return values


def set_parameter(motor, number, value, check=True, timeout=0.3, others=()):
    """Write parameter `number` and, with check=True, read it back.

    Returns True when the drive holds `value` afterwards, False when it answered with another value (it clamped
    the value, refused it in this state, or the parameter is read-only), None when it did not answer (or does not
    know the number), and None with check=False. What the drive holds is in motor.parameters[number].

    The parameters that start something (ACTION_PARAMETERS: the capture trigger 28, the anti-cogging run 43, the
    encoder table 52, the calibration 97, the offset check 98, taking a host's encoder table 102) read back a state,
    not the value written: they are written and not checked; follow them with wait_for_state() or wait_capture(), and
    use calibrate_motor() for 97 and write_encoder_table() for 102.
    The electrical offset (61) reads back as 0 to 360 degrees: -5 degrees counts as taken when 355 comes back.
    The float parameters (the gains and limits, motor.FLOAT_PARAMETERS) travel as their bit pattern; firmware 109 builds
    from 572a4ad (STEPFOC) / acaed1a (Spectral) accept them, older ones refuse them (False): set them there with their
    own commands (Send_Position_Gains, Send_Limits, ...).

    A written value is in RAM until motor.Send_Save_config(); some, such as 94 and 96, are never saved.
    """
    if number in motor.FLOAT_PARAMETERS:
        want = struct.unpack('>f', struct.pack('>f', float(value)))[0]       # as the drive will hold it
        motor.Send_Parameter(number, want)
        if not check:
            return None
        got = get_parameter(motor, number, timeout=timeout, others=others)
        if got is None:
            return None
        return abs(got - want) <= 1e-6 * max(1.0, abs(want))
    if int(value) != value:
        raise ValueError(f"parameter {number} takes an integer, not {value!r}")
    motor.Send_Parameter(number, int(value))
    if not check or number in ACTION_PARAMETERS:
        return None
    got = get_parameter(motor, number, timeout=timeout, others=others)
    if got is None:
        return None
    if number == motor.PARAM_THETA_OFFSET:                                   # an angle: -50 reads back as 3550
        return (got - int(value)) % 3600 == 0
    return got == int(value)


# --- state --------------------------------------------------------------------------------------------------------

def _flags(motor):
    names = ('error', 'temperature_error', 'encoder_error', 'vbus_error', 'driver_error', 'velocity_error',
             'current_error', 'estop_error', 'watchdog_error', 'wrong_product', 'calibrated', 'activated')
    return {n: bool(getattr(motor, n)) for n in names}


def read_identity(motor, timeout=0.3, retries=1):
    """What the drive is (firmware 109), or None.

    {'product_id': 1 STEPFOC or 2 Spectral Micro, 'product': its name, 'firmware_version': 109, 'hardware_version',
    'tool_id', 'pole_pairs', 'calibrated': bool, 'flags': {'gripper', 'brake_on_idle', 'commutation_reversed',
    'settings_block2', 'wrong_product', 'sense_zero_measured', 'anti_cogging_saved', 'sense_zero_switching'}}.
    The same values stay in the motor's attributes (product_id, product_name, firmware_version, ...).
    """
    flush(motor)
    for _ in range(retries + 1):
        motor.Send_Respond_Identity()
        if wait_reply(motor, motor.SEND_RESPOND_IDENTITY_ID, timeout) is not None:
            return {'product_id': motor.product_id, 'product': motor.product_name,
                    'firmware_version': motor.firmware_version, 'hardware_version': motor.identity_hardware_version,
                    'tool_id': motor.tool_id, 'pole_pairs': motor.pole_pairs,
                    'calibrated': bool(motor.identity_calibrated), 'flags': dict(motor.identity_flags)}
    return None


def read_telemetry(motor, timeout=0.2):
    """One snapshot (firmware 109): {'temperature': deg C, 'voltage': bus mV, 'current': Iq mA} and the flags of
    errors(), all from the same moment. None if no answer."""
    flush(motor)
    motor.Send_Respond_Telemetry()
    if wait_reply(motor, motor.SEND_RESPOND_TELEMETRY_ID, timeout) is None:
        return None
    out = {'temperature': motor.temperature, 'voltage': motor.voltage, 'current': motor.current}
    out.update(_flags(motor))
    return out


def errors(motor, timeout=0.2):
    """The error and state flags as bools, or None: 'error' (any error), 'temperature_error', 'encoder_error',
    'vbus_error', 'driver_error', 'velocity_error', 'current_error', 'estop_error', 'watchdog_error',
    'wrong_product' (this firmware is on the other product's board; firmware 109), 'calibrated', 'activated'.
    Works with older firmware too."""
    flush(motor)
    motor.Send_Respond_State_of_Errors()
    if wait_reply(motor, motor.SEND_RESPOND_STATE_OF_ERRORS_ID, timeout) is None:
        return None
    return _flags(motor)


def read_position(motor, timeout=0.2, others=()):
    """The encoder position in ticks (16384 per motor turn, multi-turn), or None. The speed of the same answer is in
    motor.speed (ticks/s). Works with older firmware too."""
    flush(motor, others)
    motor.Send_Respond_Encoder_data()
    if wait_reply(motor, motor.SEND_RESPOND_ENCODER_DATA_ID, timeout, others) is None:
        return None
    return motor.position


def features(motor, timeout=0.3):
    """Parameter 79 decoded: what is in force and what runs, or None (firmware before 109).

    {name: bool} for every motor.FEATURES name ('calibrated', 'encoder table in use', 'anti-cogging on',
    'calibration running', 'sound playing', ...). The raw bits stay in motor.parameters[79].
    """
    value = get_parameter(motor, motor.PARAM_FEATURES, timeout=timeout)
    if value is None:
        return None
    return {name: bool(value >> bit & 1) for bit, name in motor.FEATURES.items()}


def loop_rate(motor):
    """The drive's control loop rate in Hz (6250 STEPFOC, 5000 Spectral Micro), from its identity; None if unknown."""
    if motor.product_id is None:
        read_identity(motor)
    return LOOP_RATES.get(motor.product_id)


def hold(motor, seconds=0.0, position=None, period=0.1):
    """Hold the shaft in position mode at `position` (default: where it is now), for `seconds`.

    The drive goes into position mode with zero speed and current feed-forward: the motor is energised and resists
    being turned, and it moves to `position` if that is not where it is. The frame is sent again every `period`
    seconds while this waits (so a watchdog stays fed); with seconds=0 it is sent once. The drive keeps holding
    afterwards until it gets another command (motor.Send_Idle() to let go). Returns the position held, or None if
    the drive did not answer the position request.
    """
    if position is None:
        position = read_position(motor)
        if position is None:
            return None
    end = time.perf_counter() + seconds
    while True:
        motor.Send_data_pack_1(Position=int(position), Speed=0, Current=0)
        left = end - time.perf_counter()
        if left <= 0:
            return position
        drain(motor, min(period, left))


def wait_for_state(motor, param, busy_states=None, timeout=120.0, poll=0.4, on_change=None, silent_limit=15.0):
    """Follow a run on the drive until its state parameter leaves `busy_states`; return that state.

    For the encoder table (param motor.PARAM_ENCAL, 52), the anti-cogging identification or a combined run
    (motor.PARAM_COGCAL, 43), the capture (motor.PARAM_CAPTURE_STATE, 31), the calibration (motor.PARAM_CALIBRATE, 97)
    and the offset check (motor.PARAM_OFFSET_CHECK, 98) `busy_states` has a default (BUSY_STATES); map the result with
    motor.ENCAL_STATES, motor.COGCAL_STATES, motor.CAPTURE_STATES, motor.CALIBRATE_STATES or
    motor.OFFSET_CHECK_STATES. The state is asked every `poll` seconds; on_change(seconds, state) is called whenever it
    changes. A start the drive refused leaves the state of the run before, which this takes for the end of a new one.

    While the drive saves to its EEPROM it may not answer for a moment: that is waited out for up to `silent_limit`
    seconds. When `timeout` (or that silence) runs out, the last state seen is returned (still busy, or None if
    the drive never answered).
    """
    if busy_states is None:
        if param not in BUSY_STATES:
            raise ValueError(f"no default busy states for parameter {param}: pass busy_states")
        busy_states = BUSY_STATES[param]
    t0 = time.perf_counter()
    last = state = None
    silent_since = None
    while time.perf_counter() - t0 < timeout:
        drain(motor, poll)
        state = get_parameter(motor, param)
        now = time.perf_counter()
        if state is None:
            state = last
            silent_since = silent_since or now
            if now - silent_since > silent_limit:
                break
            continue
        silent_since = None
        if state != last:
            if on_change is not None:
                on_change(now - t0, state)
            last = state
        if state not in busy_states:
            break
    return state


# --- the calibration ----------------------------------------------------------------------------------------------

class CalibrationResult(NamedTuple):
    """How a calibration ended. It counts as true only when the calibration finished: `if calibrate_motor(motor):`."""
    ok: bool                    # it ran to its end
    saved: bool                 # and the drive saved it
    calibrated: Optional[bool]  # the drive is calibrated now, with this calibration or another; None if it did not say
    state: Optional[int]        # what parameter 97 reads (motor.CALIBRATE_STATES); None if the drive did not say
    message: str                # what happened, in words

    def __bool__(self):
        return self.ok


_CALIBRATION_ERRORS = {'temperature_error': 'temperature', 'encoder_error': 'encoder', 'vbus_error': 'supply voltage',
                       'driver_error': 'driver', 'velocity_error': 'velocity', 'current_error': 'current',
                       'estop_error': 'E-stop', 'watchdog_error': 'watchdog'}


def _ask_twice(ask):
    """ask(), and once more if the drive did not answer."""
    answer = ask()
    return ask() if answer is None else answer


def _why_not_calibrate(motor, state):
    """Why a calibration cannot start now, or None. `state`: what parameter 97 reads, None if nothing came back."""
    if state is None:
        if motor.unknown_parameter == motor.PARAM_CALIBRATE:
            return 'the drive does not know this command: it needs firmware 111'
        return 'no answer from the drive'
    running = _ask_twice(lambda: features(motor))
    flags = _ask_twice(lambda: errors(motor))
    gripper = get_parameter(motor, motor.PARAM_GRIPPER_MODE)
    if running is None or flags is None or gripper is None:
        return 'no answer from the drive'
    if state in BUSY_STATES[motor.PARAM_CALIBRATE] or any(
            running[motor.FEATURES[bit]] for bit in (20, 21, 22, 23, 26)):
        return 'a calibration, or a part of one, is running already'
    if gripper:
        return 'gripper mode is on, and the motor would drive the jaws into their stops'
    if flags['wrong_product']:
        return "the firmware is the other product's"
    latched = [name for flag, name in _CALIBRATION_ERRORS.items() if flags[flag]]
    if latched:
        return f"the drive is in error ({', '.join(latched)}): remove the cause, then motor.Send_Clear_Error()"
    return None


def _stop_calibration(motor, seconds=3.0):
    """Stop it; return the state that leaves, or the last one seen if the drive does not confirm within `seconds`."""
    end = time.perf_counter() + seconds
    state = None
    while True:
        motor.Send_Parameter(motor.PARAM_CALIBRATE, 0)
        drain(motor, 0.2)
        now_reads = get_parameter(motor, motor.PARAM_CALIBRATE, retries=0)
        if now_reads is not None:
            state = now_reads
            if state not in BUSY_STATES[motor.PARAM_CALIBRATE]:
                return state
        if time.perf_counter() >= end:
            return state


def calibrate_motor(motor, only=False, on_change=None, timeout=300.0, poll=0.4, silent_limit=15.0):
    """Calibrate the motor over CAN, as #Cal does, and follow it to its end (firmware 111). Returns a CalibrationResult.

    THE MOTOR SPINS several turns both ways, for about two minutes. The shaft must be free: never on an
    assembled robot or gripper. (A gripper's own calibration is motor.Send_gripper_calibrate().)

        result = helpers.calibrate_motor(motor, on_change=lambda t, s: print(f"{t:.0f} s: {motor.CALIBRATE_STATES[s]}"))
        print(result.message)

    The drive calibrates, measures the encoder table, checks its electrical offset, identifies the anti-cogging and
    saves everything. With only=True it does what #Calonly does: the calibration alone, not saved
    (motor.Send_Save_config() keeps it).

    It starts only when the drive is idle, has no error other than "not calibrated", and gripper mode is off. This
    function does not put the drive in idle or clear its errors: a motor that holds something must not let go because
    of a wrong node id. Do both before if you mean to (motor.Send_Idle(), motor.Send_Clear_Error()). When it did not
    start, result.message says why.

    on_change(seconds, state) is called when the state changes (motor.CALIBRATE_STATES). The state is asked every `poll`
    seconds; a drive that saves may not answer for a moment, and silent_limit is how long that is waited out. Ctrl+C,
    an exception in on_change, `timeout` seconds and that silence all stop the calibration. Do not command the drive
    meanwhile: that ends it too.

    After a calibration that failed or was stopped nothing is saved, and a restart brings the last saved calibration
    back. Until then the drive may or may not be calibrated, depending on how far it got: see result.calibrated. At the
    end the motor may be holding; motor.Send_Idle() lets go.
    """
    param, busy = motor.PARAM_CALIBRATE, BUSY_STATES[motor.PARAM_CALIBRATE]
    before = get_parameter(motor, param)
    why = _why_not_calibrate(motor, before)
    if why is not None:
        calibrated = None if before is None else _calibrated(motor)
        return CalibrationResult(False, False, calibrated, before, f'Not started: {why}.')

    seen = []

    def changed(seconds, state):
        if not seen and state == before:
            return                             # still the run before: this one was refused
        seen.append(state)
        if on_change is not None:
            on_change(seconds, state)

    gave_up = False
    try:
        motor.Send_Parameter(param, motor.CALIBRATE_ONLY if only else motor.CALIBRATE_ALL)
        state = wait_for_state(motor, param, timeout=timeout, poll=poll, on_change=changed, silent_limit=silent_limit)
        if state is None or state in busy:
            gave_up = True
            state = _stop_calibration(motor)
    except BaseException:                      # Ctrl+C too: the motor must not go on spinning without its program
        _stop_calibration(motor)
        raise
    return _calibration_result(motor, state, before, started=bool(seen), gave_up=gave_up)


def _calibrated(motor):
    """Whether the drive says it is calibrated; None if it does not answer."""
    flags = _ask_twice(lambda: errors(motor))
    return None if flags is None else flags['calibrated']


def _calibration_result(motor, state, before, started, gave_up):
    names = motor.CALIBRATE_STATES
    if state is None or state in BUSY_STATES[motor.PARAM_CALIBRATE]:
        return CalibrationResult(False, False, None, state, 'The drive stopped answering, or did not stop when told to: '
                                                            'the motor may still be turning. Switch the power off.')
    calibrated = _calibrated(motor)
    if not started and state == before:
        why = 'Not started: the drive was not idle, or the command did not reach it.'
        if state in (11, 12, 13):              # these are found at once, so the same one again looks like no start
            why = f'Not started, or failed at once as the last time ({names[state]}). Is the drive idle?'
        return CalibrationResult(False, False, calibrated, state, why)
    if state in (5, 6):
        return CalibrationResult(True, state == 5, calibrated, state, f'The calibration is {names[state]}.')
    if state == 0:
        text = 'The drive restarted during the calibration'
    else:
        text = f'The calibration was not finished: {names.get(state, state)}'
        detail = {20: (motor.PARAM_ENCAL, motor.ENCAL_STATES), 21: (motor.PARAM_OFFSET_CHECK, motor.OFFSET_CHECK_STATES),
                  22: (motor.PARAM_COGCAL, motor.COGCAL_STATES)}.get(state)
        if detail is not None:
            number, words = detail
            value = get_parameter(motor, number)
            if value is not None:
                text += f' ({words.get(value, value)})'
        if gave_up:
            text += '; it took too long, or the drive did not answer'
    if state == 0:
        after = 'nothing new was saved'
    elif calibrated is None:
        after = 'nothing was saved'
    elif calibrated:
        after = 'nothing was saved, and the drive uses the new calibration until it restarts'
    else:
        after = 'nothing was saved, and the drive is not calibrated until it restarts (the saved calibration is then ' \
                'back) or is calibrated again'
    return CalibrationResult(False, False, calibrated, state, f'{text}. {after[0].upper()}{after[1:]}.')


# --- buffers and the capture --------------------------------------------------------------------------------------

def read_buffer(motor, kind, first=0, count=None, chunk=64, retries=3):
    """Entries of a buffer on the drive (firmware 109): {index: value}, oldest first.

    kind: motor.BUFFER_CAPTURE (value: (A, B, C)), BUFFER_HISTOGRAM ((count, sum)), BUFFER_COGGING_HARMONICS
    ((harmonic, a mA, b mA)), BUFFER_COGGING_TABLE (mA), BUFFER_ENCODER_TABLE or BUFFER_ENCODER_STAGED (1/16 count; the
    table in force, and the one a host is writing, firmware 112). The drive sends one
    frame per entry (the tables: one per three) as fast as the bus takes them; asking in chunks of `chunk` frames
    keeps a slow USB adapter from losing frames, and entries still missing are asked for again, up to `retries`
    times. An entry that never arrived is missing from the result.
    """
    store = {motor.BUFFER_CAPTURE: motor.capture, motor.BUFFER_HISTOGRAM: motor.histogram,
             motor.BUFFER_COGGING_HARMONICS: motor.cogging_harmonics, motor.BUFFER_COGGING_TABLE: motor.cogging_table,
             motor.BUFFER_ENCODER_TABLE: motor.encoder_table,
             motor.BUFFER_ENCODER_STAGED: motor.encoder_staged}[kind]
    if count is None:
        count = motor.BUFFER_LENGTHS[kind] - first
    comm = motor.communication
    flush(motor)
    store.clear()
    wanted = range(first, first + count)
    step = 3 if kind in (motor.BUFFER_COGGING_TABLE, motor.BUFFER_ENCODER_TABLE, motor.BUFFER_ENCODER_STAGED) else 1
    for _ in range(retries + 1):
        missing = [i for i in wanted if i not in store]
        if not missing:
            break
        i = 0
        while i < len(missing):
            start = end = missing[i]
            while i < len(missing) and missing[i] - start < chunk * step:
                end = missing[i]
                i += 1
            n = end - start + 1
            motor.Send_Buffer_Read(kind, start, n)
            deadline = time.perf_counter() + 0.05 + 0.002 * n
            while time.perf_counter() < deadline and any(j not in store for j in range(start, end + 1)):
                message, unpacked = comm.receive_can_messages(timeout=0.02)
                if message is not None and unpacked.node_id == motor.node_id:
                    motor.UnpackData(message, unpacked)
    return {i: store[i] for i in wanted if i in store}


class CaptureResult(NamedTuple):
    """A capture read back from the drive."""
    signals: tuple                  # the three signal names (channels A, B, C), as in motor.SIGNALS
    channels: tuple                 # three lists of values (int16, the signal's units), oldest first
    trigger_index: int              # the sample the trigger fired at, -1 if it did not
    sample_period: Optional[float]  # seconds between samples (divider / loop rate); None if the product is unknown


def unwrap16(values):
    """A 16-bit signal that wraps (the 'position' signal: the position's low 16 bits) as a continuous one."""
    out, offset, prev = [], 0, None
    for v in values:
        if prev is not None:
            d = v - prev
            if d > 32767:
                offset -= 65536
            elif d < -32768:
                offset += 65536
        out.append(v + offset)
        prev = v
    return out


def _signal_name(motor, s):
    if isinstance(s, str):
        return s
    names = {v: k for k, v in motor.SIGNALS.items()}
    return names.get(s, str(s))


def start_capture(motor, signals=('velocity', 'iq', 'electrical_angle'), divider=1, trigger='now', level=0,
                  pretrigger=0):
    """Set up the drive's three-channel capture and arm it (firmware 109).

    signals: up to three names of motor.SIGNALS (or numbers); channel A is also the trigger channel. divider:
    control loops per sample (1 = every loop: 1024 samples last 0.16 s on a STEPFOC, 0.2 s on a Spectral Micro).
    trigger: 'now', 'error' (when an error rises; the watchdog's too), 'rising' or 'falling' (channel A through
    `level`, in its units). pretrigger: samples kept from before the trigger.
    """
    motor.Send_Capture_Setup(*_three(signals), divider=divider, pretrigger=pretrigger, level=level)
    motor.Send_Capture_Trigger(trigger)


def _three(signals):
    signals = list(signals) + ['none'] * (3 - len(signals))
    if len(signals) != 3:
        raise ValueError('a capture has three channels')
    return signals


def wait_capture(motor, timeout=5.0, while_waiting=None, period=0.01):
    """Wait until the armed capture is done; True if it is, False after `timeout` seconds.

    while_waiting(seconds), if given, is called about every `period` seconds while this waits, for instance to
    send the motion commands whose response is being captured. The drive's answers to them are unpacked.
    """
    t0 = time.perf_counter()
    next_poll = t0
    while True:
        now = time.perf_counter()
        if while_waiting is not None:
            while_waiting(now - t0)
        if now >= next_poll:
            if get_parameter(motor, motor.PARAM_CAPTURE_STATE, timeout=0.1, retries=0) == 3:
                return True
            next_poll = time.perf_counter() + 0.05
        if time.perf_counter() - t0 >= timeout:
            return False
        drain(motor, period)


def read_capture(motor, signals=None, max_missing=0.1):
    """Read the finished capture back: a CaptureResult, or None if nothing was recorded (or too much was lost).

    signals: the names to label the channels with; default: asked from the drive. A sample lost on the way (after
    the retries of read_buffer) is filled with the one before it; more than `max_missing` of them lost gives None.
    """
    count = get_parameter(motor, motor.PARAM_CAPTURE_COUNT)
    if not count:
        return None
    trigger = get_parameter(motor, motor.PARAM_CAPTURE_TRIGGER_INDEX)
    if signals is None:
        signals = [get_parameter(motor, n) for n in (motor.PARAM_CAPTURE_SOURCE_A, motor.PARAM_CAPTURE_SOURCE_B,
                                                     motor.PARAM_CAPTURE_SOURCE_C)]
    signals = tuple(_signal_name(motor, s) for s in signals)
    divider = get_parameter(motor, motor.PARAM_CAPTURE_DIVIDER)
    rate = loop_rate(motor)
    data = read_buffer(motor, motor.BUFFER_CAPTURE, 0, count)
    rows = [data.get(i) for i in range(count)]
    missing = sum(r is None for r in rows)
    if missing == count or missing > max_missing * count:
        return None
    if missing:
        last = next(r for r in rows if r is not None)
        for i, r in enumerate(rows):
            if r is None:
                rows[i] = last
            last = rows[i]
    channels = tuple([r[k] for r in rows] for k in range(3))
    period = divider / rate if divider and rate else None
    return CaptureResult(signals, channels, trigger if trigger is not None else -1, period)


def capture(motor, signals=('velocity', 'iq', 'electrical_angle'), divider=1, trigger='now', level=0, pretrigger=0,
            timeout=5.0, while_waiting=None):
    """Record three signals on the drive and read them back: start_capture, wait_capture and read_capture in one.

    Returns a CaptureResult, or None if the capture was not done within `timeout` seconds; it is then left armed:
    motor.Send_Capture_Trigger('stop') ends it, read_capture(motor) reads what it holds. See start_capture for the
    arguments and wait_capture for while_waiting.
    """
    signals = _three(signals)
    start_capture(motor, signals, divider, trigger, level, pretrigger)
    if not wait_capture(motor, timeout, while_waiting):
        return None
    return read_capture(motor, signals)


# --- an encoder table measured from the back-EMF (firmware 112) --------------------------------------------------
# The drive's encoder reads the shaft angle with an error that repeats every turn. The drive can measure it itself
# (PARAM_ENCAL: one turn each way, open loop). Firmware 112 also takes a table from a host, which can measure the
# error where the drive cannot, and more finely: from the back-EMF of the motor while it turns at a steady speed,
# once in each direction. The drive averages Ud, Uq and Iq per 1/256 of a turn (its histogram), the two directions
# cancel what is not the encoder's, and what is left is the angle the drive commutates with minus the rotor's.
#
#   on a free motor:  calibrate_encoder_table(motor)                    measures, writes, measures again; THE MOTOR TURNS
#   in a machine that moves the motor itself:  histogram_means() for 'ud_applied', 'uq_applied' and 'iq' in each
#       direction, then backemf_encoder_error(), encoder_table_from_error(), write_encoder_table()

ENCODER_TABLE_LEN = 128          # entries per shaft turn; entry i is at raw encoder count 128 * i
HISTOGRAM_BINS = 256             # bins per shaft turn; bin i covers raw counts 64 * i to 64 * i + 63


class EncoderTableResult(NamedTuple):
    """What write_encoder_table() did."""
    ok: bool                    # True: the table is in force
    state: Optional[int]        # parameter 102 afterwards (motor.ENCODER_TABLE_TAKE_STATES); None: no answer
    message: str


class EncoderError(NamedTuple):
    """The encoder's error over one shaft turn, degrees electrical."""
    error: list                 # 256 values: the angle the drive commutates with minus the rotor's, per 1/256 turn
    mean: float                 # its mean: an error of the electrical offset (parameter 61), not of the table
    rms_table: float            # rms of its harmonics 1 to 12 per turn: what a table can take away
    rms: float                  # rms of all of it, the mean taken out (includes the motor's own back-EMF shape)


class EncoderCalibration(NamedTuple):
    """What calibrate_encoder_table() did."""
    ok: bool
    message: str
    before: Optional[EncoderError]      # measured with no table in use
    passes: list                        # EncoderError after each pass, measured with that pass's table in force
    table: Optional[list]               # the 128 entries in force, 1/16 count


def encoder_table_units(pole_pairs):
    """Table units (1/16 encoder count of the shaft) in one degree electrical: 14.56 for 50 pole pairs."""
    return 16.0 * TICKS_PER_TURN / 360.0 / pole_pairs


def _harmonics(values, count):
    """(a, b) for k = 1..count of values spread evenly over one turn (value i at the middle of part i), mean out."""
    n = len(values)
    mean = sum(values) / n
    out = []
    for k in range(1, count + 1):
        a = b = 0.0
        for i, v in enumerate(values):
            t = 2.0 * math.pi * k * (i + 0.5) / n
            a += (v - mean) * math.cos(t)
            b += (v - mean) * math.sin(t)
        out.append((2.0 * a / n, 2.0 * b / n))
    return out


def _encoder_error(error):
    n = len(error)
    mean = sum(error) / n
    low = _harmonics(error, min(12, (n - 1) // 2))
    return EncoderError(list(error), mean, math.sqrt(sum(a * a + b * b for a, b in low) / 2.0),
                        math.sqrt(sum((v - mean) ** 2 for v in error) / n))


def backemf_encoder_error(forward, backward, speed, pole_pairs, resistance_ohm=0.0, inductance_h=0.0):
    """The encoder's error within one shaft turn, from the back-EMF of the turning motor. Returns an EncoderError.

    forward, backward: the motor at +speed and at -speed ticks/s. Each is a dict with 'ud' and 'uq' (mV) and 'iq' (mA):
    256 means per shaft turn of the signals 'ud_applied', 'uq_applied' and 'iq', as histogram_means() reads them from
    the drive's histogram over 'encoder'. The speeds have to be steady and equal in size; a load that is the same in
    both directions (gravity) is allowed for. resistance_ohm and inductance_h are the motor's (parameters 76 and 77,
    in milliohm and microhenry there); they matter little at low current.

    The error is positive where the drive's angle is ahead of the rotor's. At about one turn a second the reading
    comes out 5 to 10 % smaller than the error is, so a table made from it leaves that much: measure again with the
    table in force and add the rest (encoder_table_from_error with base=).
    """
    if not speed or pole_pairs <= 0:
        raise ValueError("speed and pole_pairs must not be 0")
    n = len(forward['ud'])
    if any(len(leg[k]) != n for leg in (forward, backward) for k in ('ud', 'uq', 'iq')):
        raise ValueError("forward and backward need 'ud', 'uq' and 'iq' of the same length")
    we = 2.0 * math.pi * pole_pairs * abs(speed) / TICKS_PER_TURN
    out = []
    for i in range(n):
        odd_ud = (forward['ud'][i] - backward['ud'][i]) * 0.5e-3
        odd_uq = (forward['uq'][i] - backward['uq'][i]) * 0.5e-3
        odd_iq = (forward['iq'][i] - backward['iq'][i]) * 0.5e-3
        even_iq = (forward['iq'][i] + backward['iq'][i]) * 0.5e-3
        out.append(math.degrees(math.atan2(odd_ud / we + inductance_h * even_iq,
                                           (odd_uq - resistance_ohm * odd_iq) / we)))
    return _encoder_error(out)


def encoder_table_from_error(error, pole_pairs, harmonics=12, base=None):
    """The 128 table entries that take an encoder error away: (table, mean).

    error: degrees electrical over one shaft turn in equal parts, part i centred at (i + 0.5) / n of a turn, positive
    where the drive's angle is ahead of the rotor's: the `error` of an EncoderError, or your own measurement (25 parts
    or more). Its harmonics 1 to `harmonics` per turn go into the table (12 is enough for an encoder; what is above
    is mostly the motor). Its mean does not: a mean is an error of the electrical offset (parameter 61 has to go down
    by ten times the mean, or run PARAM_OFFSET_CHECK), and the drive refuses a table with a mean beyond 2 degrees.

    base: the table that was in force while the error was measured (128 entries). The result is then base plus the
    correction: the second pass.
    """
    n = len(error)
    if harmonics < 1 or 2 * harmonics + 1 > n:
        raise ValueError(f"{n} values carry at most {(n - 1) // 2} harmonics")
    if base is not None and len(base) != ENCODER_TABLE_LEN:
        raise ValueError("base has to be a table of 128 entries")
    mean = sum(error) / n
    h = _harmonics(error, harmonics)
    units = encoder_table_units(pole_pairs)
    table = []
    for i in range(ENCODER_TABLE_LEN):
        t = 2.0 * math.pi * i / ENCODER_TABLE_LEN
        e = sum(a * math.cos((k + 1) * t) + b * math.sin((k + 1) * t) for k, (a, b) in enumerate(h))
        table.append(int(round(e * units)) + (int(base[i]) if base is not None else 0))
    shift = int(round(sum(table) / ENCODER_TABLE_LEN))       # what rounding left of a mean
    return [v - shift for v in table], mean


def write_encoder_table(motor, table, timeout=0.3):
    """Give the drive an encoder table (firmware 112): write it, read it back, have the drive take it.

    table: 128 entries in 1/16 encoder count, entry i = how far the encoder reads ahead of the shaft at raw count
    128 * i (encoder_table_from_error makes one). The drive checks it and corrects its encoder with it from the next
    control loop, in any mode. Returns an EncoderTableResult; when ok is False the table that was in force still is,
    and the message says why (motor.ENCODER_TABLE_TAKE_STATES).

    - The position the drive reports moves by the table's value at that angle, at most a few ticks. The drive keeps
      this out of its own position loop; a host that commands positions should take a table while the motor stands.
    - The table is in RAM: Send_Save_config() keeps it, a restart without it brings the saved one back.
      PARAM_ENCAL_USE (53) switches it off and on. The drive's own measurement (PARAM_ENCAL) replaces it.
    - The drive switches its anti-cogging off, because that was found with another table: identify it again
      (PARAM_COGCAL) if you use it.
    """
    table = [int(round(v)) for v in table]
    if len(table) != ENCODER_TABLE_LEN:
        raise ValueError("an encoder table has 128 entries")
    take = motor.PARAM_ENCODER_TABLE_TAKE
    if get_parameter(motor, take, timeout=timeout) is None:
        return EncoderTableResult(False, None, "no answer to parameter 102: no drive there, or its firmware is older "
                                               "than 112")
    motor.Send_Parameter(take, 0)                              # forget an earlier write that was not taken
    for _ in range(2):
        for i in range(0, ENCODER_TABLE_LEN, 33):              # 43 frames, eleven at a time
            motor.Send_Encoder_Table(table[i:i + 33], first=i)
            time.sleep(0.003)                                  # a slow USB adapter loses frames sent in one burst
        back = read_buffer(motor, motor.BUFFER_ENCODER_STAGED)
        if [back.get(i) for i in range(ENCODER_TABLE_LEN)] == table:
            break
    else:
        return EncoderTableResult(False, get_parameter(motor, take, timeout=timeout),
                                  "the table did not read back as it was sent: nothing was taken")
    motor.Send_Parameter(take, 1)
    state = get_parameter(motor, take, timeout=timeout)
    if state != 1:
        why = "no answer after the take" if state is None else \
            motor.ENCODER_TABLE_TAKE_STATES.get(state, f"parameter 102 reads {state}")
        return EncoderTableResult(False, state, why)
    in_force = read_buffer(motor, motor.BUFFER_ENCODER_TABLE)
    if [in_force.get(i) for i in range(ENCODER_TABLE_LEN)] != table:
        return EncoderTableResult(False, state, "the table in force does not read as the one sent")
    return EncoderTableResult(True, state, "the table is in force, in RAM: Send_Save_config() keeps it")


def histogram_means(motor, keep_alive=None):
    """The drive's histogram as 256 means, sum / count per bin (None for a bin with no samples), or None if it could
    not be read. Start one with motor.Send_Histogram('encoder', signal), let the motor turn through whole turns at a
    steady speed, stop it with motor.Send_Histogram('off'), then call this. keep_alive, if given, is called between
    the four parts of the read: send your motion command from it, so that the motor keeps turning and a watchdog
    stays fed (each part takes up to 0.2 s)."""
    out = []
    for first in range(0, HISTOGRAM_BINS, 64):
        if keep_alive is not None:
            keep_alive()
        part = read_buffer(motor, motor.BUFFER_HISTOGRAM, first, 64)
        if len(part) != 64:
            return None
        out.extend(part[i][1] / part[i][0] if part[i][0] else None for i in range(first, first + 64))
    return out


def _turn(motor, speed, seconds):
    """Velocity mode at `speed` ticks/s for `seconds`, the command sent again every 20 ms."""
    deadline = time.perf_counter() + seconds
    while True:
        motor.Send_data_pack_1(None, int(speed), 0)
        left = deadline - time.perf_counter()
        if left <= 0:
            return
        drain(motor, min(0.02, left))


def measure_encoder_error(motor, speed=TICKS_PER_TURN, turns=4, settle=1.5, on_progress=None):
    """Measure the encoder's error from the back-EMF. THE MOTOR TURNS: `turns` shaft turns three times over, in each
    direction, at `speed` ticks/s (one turn a second by default; about 30 s in all), after `settle` seconds at that
    speed. The shaft has to turn freely and endlessly: a bare motor, never an assembled robot joint or gripper.
    Returns an EncoderError.

    It measures the table that is in force (PARAM_ENCAL_USE 0: the bare encoder). Raises RuntimeError when the drive
    does not answer, has or gets an error, or did not turn through every part of a turn; the motor is stopped and
    idle afterwards either way. The drive needs volts to spare at this speed (it must not be near its voltage limit),
    and a small motor on a Spectral Micro needs more speed than a stepper: its back-EMF should reach about a volt.
    A watchdog shorter than half a second (parameter 6) has to be off.
    """
    if abs(speed) < 2000 or turns < 1:
        raise ValueError("speed at least 2000 ticks/s, turns at least 1")
    speed = abs(int(speed))
    values = get_parameters(motor, (motor.PARAM_POLE_PAIRS, motor.PARAM_R_MOHM, motor.PARAM_L_UH))
    pole_pairs = values.get(motor.PARAM_POLE_PAIRS)
    if not pole_pairs:
        raise RuntimeError("the drive does not answer, or does not give its pole pairs (parameter 78)")
    state = errors(motor)
    if state is None or state['error']:
        raise RuntimeError("the drive does not answer" if state is None else
                           "the drive has an error (or is not calibrated): clear it first")
    legs = {}
    try:
        for direction in (1, -1):
            v = direction * speed
            _turn(motor, v, settle)
            leg = {}
            for key, signal in (('ud', 'ud_applied'), ('uq', 'uq_applied'), ('iq', 'iq')):
                if on_progress is not None:
                    on_progress(f"{'forward' if direction > 0 else 'backward'}: {signal}")
                motor.Send_Histogram('encoder', signal)
                _turn(motor, v, turns * TICKS_PER_TURN / speed)
                motor.Send_Histogram('off')
                means = histogram_means(motor, keep_alive=lambda: motor.Send_data_pack_1(None, v, 0))
                if means is None:
                    raise RuntimeError("the histogram could not be read")
                if any(m is None for m in means):
                    raise RuntimeError("the motor did not turn through every part of a turn: is the shaft free?")
                leg[key] = means
            legs[direction] = leg
            _turn(motor, 0, min(0.4, settle))
            state = errors(motor)
            if state is None or state['error']:
                raise RuntimeError("the drive stopped answering" if state is None else
                                   "the drive went into an error while turning")
    finally:
        motor.Send_Histogram('off')
        motor.Send_data_pack_1(None, 0, 0)
        time.sleep(0.05)
        motor.Send_Idle()
    return backemf_encoder_error(legs[1], legs[-1], speed, pole_pairs,
                                 (values.get(motor.PARAM_R_MOHM) or 0) / 1000.0,
                                 (values.get(motor.PARAM_L_UH) or 0) / 1e6)


def calibrate_encoder_table(motor, passes=2, speed=TICKS_PER_TURN, turns=4, harmonics=12, settle=1.5,
                            on_progress=None):
    """Measure the encoder's error from the back-EMF and give the drive a table for it (firmware 112). THE MOTOR TURNS
    for about 30 s per measurement, passes + 1 times: the shaft has to turn freely and endlessly (see
    measure_encoder_error). Returns an EncoderCalibration.

    It switches the anti-cogging and the table in use off, measures, writes a table of the error's harmonics 1 to
    `harmonics`, measures again with it in force, and with passes=2 adds what is left and measures once more. Two
    passes are worth it: one leaves 5 to 10 % of the error. Afterwards the table is in force, in RAM: identify the
    anti-cogging again if you use it (PARAM_COGCAL), then Send_Save_config(). If it fails before the first table was
    taken, the table and the anti-cogging are switched on again as they were; after that, a restart brings the saved
    ones back. The mean of the error (`before.mean`) is the electrical offset's part and is left alone:
    PARAM_OFFSET_CHECK corrects that.
    """
    if passes < 1:
        raise ValueError("passes at least 1")
    say = on_progress if on_progress is not None else (lambda text: None)

    def failed(message):
        motor.Send_Idle()
        if table is None:                                      # nothing was taken: as it was
            if in_use:
                set_parameter(motor, motor.PARAM_ENCAL_USE, 1)
            if cogging:
                set_parameter(motor, motor.PARAM_COGGING_MODE, cogging)
        return EncoderCalibration(False, message, before, done, table)

    before, done, table, in_use, cogging = None, [], None, 0, 0
    if get_parameter(motor, motor.PARAM_ENCODER_TABLE_TAKE) is None:
        return failed("no answer to parameter 102: no drive there, or its firmware is older than 112")
    if get_parameter(motor, motor.PARAM_GRIPPER_MODE):
        return failed("the drive is in gripper mode: the jaws would run into their stops")
    pole_pairs = get_parameter(motor, motor.PARAM_POLE_PAIRS)
    in_use = get_parameter(motor, motor.PARAM_ENCAL_USE)
    cogging = get_parameter(motor, motor.PARAM_COGGING_MODE)
    if not pole_pairs or in_use is None or cogging is None:
        in_use = cogging = 0
        return failed("the drive did not answer")
    try:
        motor.Send_Idle()
        set_parameter(motor, motor.PARAM_COGGING_MODE, 0)
        if set_parameter(motor, motor.PARAM_ENCAL_USE, 0) is not True:
            return failed("the table in use could not be switched off (is a calibration running?)")
        say("measuring without a table")
        before = measure_encoder_error(motor, speed, turns, settle, on_progress)
        for k in range(passes):
            new, _ = encoder_table_from_error((done[-1] if done else before).error, pole_pairs, harmonics, base=table)
            written = write_encoder_table(motor, new)
            if not written.ok:
                return failed(f"pass {k + 1}: {written.message}")
            table = new
            say(f"pass {k + 1}: table written, measuring with it")
            done.append(measure_encoder_error(motor, speed, turns, settle, on_progress))
    except RuntimeError as stopped:
        return failed(str(stopped))
    except KeyboardInterrupt:
        failed("stopped")
        raise
    return EncoderCalibration(True, f"the table is in force, in RAM: {before.rms_table:.2f} degrees electrical before, "
                                    f"{done[-1].rms_table:.2f} now (harmonics 1 to 12). Identify the anti-cogging again "
                                    f"if you use it, then Send_Save_config()", before, done, table)


# --- sound --------------------------------------------------------------------------------------------------------
# The drive plays sound only while it holds or moves (position, velocity, current or PD mode); idle or an error stops
# it. With hold=True the helpers put each drive in position mode at the position it has and send that again every
# 0.2 s while they play (the motor is energised and resists a hand, but does not turn). With hold=False the drive
# must already be in such a mode, and your program keeps it there (from while_playing, for instance).

def _as_list(motors):
    return [motors] if isinstance(motors, SpectralCAN) else list(motors)


def _send_events(motor, events):
    for channel, freq, current, wait in events:
        motor.Send_Sound_Event(freq, current, wait, channel=channel)


def play_events(motors, events, hold=True, timeout=None, while_playing=None, period=0.04):
    """Play queued sound events on one drive or several at once, keeping each drive's queue filled.

    events: (channel 0-3, frequency Hz or 0 for silence, loudness mA, then wait ms) tuples, as Spectral_BLDC.music
    makes them (melody_events, lines_events). For one drive a list; for several a dict {node_id: list}, or a list
    of lists in the order of `motors`. A drive's queue holds 31 events: the first 31 are loaded, all drives are
    started together, and every `period` seconds parameter 80 says how many are still queued and the queue is
    topped up (and restarted if it ran dry before the refill).

    hold: see the note above. while_playing(seconds), if given, is called every `period` seconds. Returns True
    when every drive has played to the end; False after `timeout` seconds (default: the longest event list's
    length plus 3 s), when a drive stops answering for 2 s, or when a position could not be read for the hold.
    The drives keep holding afterwards.
    """
    motors = _as_list(motors)
    if isinstance(events, dict):
        lists = [list(events.get(m.node_id, [])) for m in motors]
    elif events and isinstance(events[0][0], (list, tuple)):
        lists = [list(e) for e in events]
    else:
        lists = [list(events)] + [[] for _ in motors[1:]]
    if len(lists) != len(motors):
        raise ValueError('one event list per motor')
    pending = {m.node_id: lst for m, lst in zip(motors, lists)}
    if timeout is None:
        timeout = max((sum(ev[3] for ev in lst) for lst in lists), default=0) / 1000 + 3.0
    positions = {}
    if hold:
        for m in motors:
            positions[m.node_id] = read_position(m, others=motors)
            if positions[m.node_id] is None:
                return False

    def hold_all():
        for m in motors:
            m.Send_data_pack_1(Position=int(positions[m.node_id]), Speed=0, Current=0)

    if hold:
        hold_all()
    free_slots = SpectralCAN.SOUND_QUEUE_FREE
    for m in motors:
        m.Send_Sound_Clear()
        _send_events(m, pending[m.node_id][:free_slots])
        pending[m.node_id] = pending[m.node_id][free_slots:]
    for m in motors:
        m.Send_Sound_Play()
    t0 = next_tick = last_hold = time.perf_counter()
    silent_since = {}
    while True:
        next_tick += period
        delay = next_tick - time.perf_counter()
        if delay > 0:
            time.sleep(delay)
        now = time.perf_counter()
        if now - t0 > timeout:
            return False
        if while_playing is not None:
            while_playing(now - t0)
        if hold and now - last_hold > _HOLD_PERIOD:
            hold_all()
            last_hold = now
        done = True
        for m in motors:
            s = get_parameter(m, m.PARAM_SOUND_STATE, timeout=0.2, retries=0, others=motors)
            if s is None:
                done = False
                silent_since.setdefault(m.node_id, now)
                if now - silent_since[m.node_id] > 2.0:
                    return False
                continue
            silent_since.pop(m.node_id, None)
            queued, running = s & 0xFF, (s >> 25) & 1
            if pending[m.node_id]:
                done = False
                free = free_slots - queued
                if free > 0:
                    _send_events(m, pending[m.node_id][:free])
                    pending[m.node_id] = pending[m.node_id][free:]
                if not running:
                    m.Send_Sound_Play()       # it ran dry before the refill: go on
            elif running or queued:
                done = False
        if done:
            return True


def _sample_state(motor):
    """Parameter 80 as (buffered samples, playing, ran dry), or None."""
    s = get_parameter(motor, motor.PARAM_SOUND_STATE, timeout=0.1, retries=0)
    if s is None:
        return None
    return (s >> 8) & 0x7FF, bool((s >> 26) & 1), bool((s >> 27) & 1)


def stream_samples(motor, samples, rate, volume=1000, hold=True, while_playing=None, on_progress=None, lead=600,
                   prefill=800):
    """Stream sound samples (speech, music) to a drive while it plays them; return how often its buffer ran dry.

    samples: int8 values, as bytes (Spectral_BLDC.music.wav_samples makes them from a WAV file) or ints -128..127.
    rate: samples per second, up to the drive's loop rate (6250 STEPFOC, 5000 Spectral Micro; half of it is a good
    choice). volume: the voltage of full scale (+-127), mV; the drive limits it to parameter 81 (default 2000 mV).

    The drive's buffer holds 1023 samples. `prefill` are sent first, then playback starts, and the rest follow about
    `lead` samples ahead of where the drive plays. Every 0.5 s, and at once after this program was held up for
    more than 0.1 s, parameter 80 says how many are buffered: the estimate of where the drive plays is corrected
    from it, and if the buffer ran dry it is filled again and playback restarted. on_progress(seconds_sent,
    buffered, ran_dry) is called at each of those checks. hold and while_playing: as in play_events. Returns after
    the drive has played the last sample (or after the buffer's length plus 0.5 s); None if hold=True and the
    position could not be read. The drive keeps holding afterwards.
    """
    data = bytes(samples) if isinstance(samples, (bytes, bytearray)) else bytes(int(s) & 0xFF for s in samples)
    if not data:
        return 0
    position = None
    if hold:
        position = read_position(motor)
        if position is None:
            return None
        motor.Send_data_pack_1(Position=int(position), Speed=0, Current=0)
    prefill = min(prefill, SpectralCAN.SOUND_BUFFER)
    motor.Send_Samples_Stop()                      # an empty buffer to start from
    sent = min(prefill, len(data))
    motor.Send_Samples(data[:sent])
    motor.Send_Samples_Play(rate, volume)
    t_start = t_base = next_tick = prev = time.perf_counter()
    last_check = last_hold = t_start
    underruns = 0

    def keep_holding(now):
        nonlocal last_hold
        if hold and now - last_hold > _HOLD_PERIOD:
            motor.Send_data_pack_1(Position=int(position), Speed=0, Current=0)
            last_hold = now
        if while_playing is not None:
            while_playing(now - t_start)

    while sent < len(data):
        next_tick = max(next_tick + 0.005, time.perf_counter() - 0.005)   # no catching up after a stall
        delay = next_tick - time.perf_counter()
        if delay > 0:
            time.sleep(delay)
        now = time.perf_counter()
        if now - last_check > 0.5 or now - prev > 0.1:
            last_check = now
            state = _sample_state(motor)
            if state is not None:
                buffered, playing, dry = state
                if dry and not playing:            # it ran dry: fill it again, then go on
                    underruns += 1
                    n = min(len(data) - sent, max(0, prefill - buffered))
                    motor.Send_Samples(data[sent:sent + n])
                    sent += n
                    buffered += n
                    motor.Send_Samples_Play(rate, volume)
                t_base = time.perf_counter() - (sent - buffered) / rate    # where the drive really is
                if on_progress is not None:
                    on_progress(sent / rate, buffered, dry)
            now = time.perf_counter()
        else:
            drain(motor, 0.001)
        prev = now
        want = min(len(data), int((now - t_base) * rate) + lead)
        n = want - sent
        if want < len(data):
            n -= n % 8                             # whole frames until the last one
        if n > 0:
            motor.Send_Samples(data[sent:sent + n])
            sent += n
        keep_holding(now)
    end = time.perf_counter() + (SpectralCAN.SOUND_BUFFER / rate) + 0.5
    next_check = time.perf_counter() + 0.1
    while True:                                    # let the buffer play out
        now = time.perf_counter()
        if now >= end:
            break
        if now >= next_check:
            state = _sample_state(motor)
            if state is not None and not state[1]:
                break
            next_check = time.perf_counter() + 0.1
        keep_holding(now)
        drain(motor, max(0.0, min(0.02, end - now)))
    return underruns
