"""Offline tests of the encoder table a host writes (firmware 112): the frames, the helpers that write a table, and
the ones that measure the encoder's error from the back-EMF.

Run from the repository root:  python -m unittest discover -s tests -v
No CAN adapter is needed. Fake112 is a drive with the table write (buffer 5, parameter 102) and a motor whose
back-EMF shows an encoder error in the drive's histogram, as the real one does: a little less than is there.
"""

import math
import os
import sys
import unittest

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import Spectral_BLDC as Spectral  # noqa: E402
from Spectral_BLDC import helpers  # noqa: E402

from test_helpers import Fake111, setup  # noqa: E402
from test_wire import Wire, reply  # noqa: E402

S = Spectral.SpectralCAN
TURN = helpers.TICKS_PER_TURN
FAST = dict(speed=40 * TURN, turns=1, settle=0.02)         # a measurement that takes a fraction of a second


def an_error(t):
    """An encoder's error over one shaft turn, degrees electrical: a mean, harmonics 1, 2 and 8, and the motor's own
    50 per turn, which no table takes away."""
    return (0.4 + 3.5 * math.cos(t) + 1.2 * math.sin(2 * t + 1.0) + 0.5 * math.cos(8 * t)
            + 0.3 * math.sin(50 * t))


TABLE_RMS = math.sqrt((3.5 ** 2 + 1.2 ** 2 + 0.5 ** 2) / 2)       # what a table can take away of an_error


class Fake112(Fake111):
    """A drive with firmware 112."""

    def __init__(self, node, product=1):
        super().__init__(node, product)
        self.params.update({34: 0, 35: 0, 37: 1, 53: 1, 76: 1500, 77: 3000, 78: 50, 102: 0, 103: 0, 104: 0})
        self.params[79] = 1
        self.staged = [None] * 128         # buffer 5; None: not written
        self.table = [0] * 128             # the table in force
        self.busy = False                  # a calibration is running
        self.lose_writes = set()           # buffer 5 frames (by first entry) lost once
        self.error_of_turn = an_error
        self.shows = 0.93                  # the back-EMF shows this much of the error
        self.friction_ma, self.load_ma = 60.0, 0.0
        self.stuck = False                 # the shaft does not turn
        self.fails_when_turning = False
        self.speed = 0
        self.hist_speed = None             # the speed while the histogram ran
        self.moved = False

    def units(self):
        return 16 * 16384 / 360.0 / self.params[78]

    def take(self):
        if self.busy:
            return 13
        if any(v is None for v in self.staged):
            return 10
        if max(abs(v) for v in self.staged) > 30 * self.units() or max(self.staged) - min(self.staged) > 2912:
            return 11
        if abs(sum(self.staged) / 128.0) > 2 * self.units():
            return 12
        self.table = list(self.staged)
        self.params[53], self.params[37] = 1, 0
        self.params[79] |= 1 << 28
        return 1

    def set(self, number, value):
        if number == 102:
            self.sent_params.append((number, value))
            if value == 1:
                self.params[102] = self.take()
            elif value == 0:
                self.staged = [None] * 128
                self.params[102] = self.params[79] >> 28 & 1
        elif number == 103:
            self.sent_params.append((number, value))
            if value == 0 or 2000 <= value <= 2000000:
                self.params[103] = value
                self.params[79] = self.params[79] & ~(1 << 29) | (value != 0) << 29
        elif number == 104:
            self.sent_params.append((number, value))
            if 0 <= value <= 500:
                self.params[104] = value
                self.params[79] = self.params[79] & ~(1 << 30) | (value != 0) << 30
        elif number == 34:
            self.sent_params.append((number, value))
            self.params[34] = value
            if value:
                self.hist_speed = None
        else:
            super().set(number, value)

    def residual(self, t):
        """The error that is left with the table in force, degrees electrical."""
        if not self.params[53]:
            return self.error_of_turn(t)
        x = t / (2 * math.pi) * 128
        i, f = int(x) % 128, x - int(x)
        return self.error_of_turn(t) - (self.table[i] * (1 - f) + self.table[(i + 1) % 128] * f) / self.units()

    def bin(self, b, signal):
        """(count, sum) of one histogram bin: the motor turns at hist_speed, the encoder reads with its error."""
        if self.hist_speed is None or self.stuck:
            return 0, 0
        t = 2 * math.pi * (b + 0.5) / 256
        eps = math.radians(self.shows * self.residual(t))
        s = 1 if self.hist_speed > 0 else -1
        we = 2 * math.pi * self.params[78] * abs(self.hist_speed) / 16384
        r, l = self.params[76] / 1000.0, self.params[77] / 1e6
        iq = (s * self.friction_ma + self.load_ma) / 1000.0
        emf = 0.004 * we / 40                                             # volts; falls with the test's high speed
        value = {S.SIGNALS['ud_applied']: (s * emf * math.sin(eps) - s * we * l * iq + 0.05) * 1000,
                 S.SIGNALS['uq_applied']: (s * emf * math.cos(eps) + r * iq + 0.03) * 1000,
                 S.SIGNALS['iq']: iq * 1000}[signal]
        return 100, int(round(value * 100))

    def handle(self, cmd, data, remote, now):
        out = []
        if cmd == S.SEND_BUFFER_WRITE_ID and len(data) == 8 and data[0] >> 5 == S.BUFFER_ENCODER_STAGED:
            index = int.from_bytes(data[0:2], 'big') & 0x1FFF
            if index in self.lose_writes:
                self.lose_writes.discard(index)
                return []
            for k in range(3):
                if index + k < 128:
                    self.staged[index + k] = int.from_bytes(data[2 + 2 * k:4 + 2 * k], 'big', signed=True)
        elif cmd == S.SEND_BUFFER_READ_ID and len(data) == 5 and data[0] in (S.BUFFER_HISTOGRAM, S.BUFFER_ENCODER_TABLE,
                                                                          S.BUFFER_ENCODER_STAGED):
            kind, first, count = data[0], int.from_bytes(data[1:3], 'big'), int.from_bytes(data[3:5], 'big')
            if kind == S.BUFFER_HISTOGRAM:
                for index in range(first, min(first + count, 256)):
                    n, total = self.bin(index, self.params[35])
                    out.append(self.frame(S.RESPOND_BUFFER_DATA_ID, ((kind << 13) | index).to_bytes(2, 'big')
                                          + n.to_bytes(2, 'big') + total.to_bytes(4, 'big', signed=True)))
            else:
                values = [v or 0 for v in (self.table if kind == S.BUFFER_ENCODER_TABLE else self.staged)] + [0, 0]
                for index in range(first, min(first + count, 128), 3):
                    body = b''.join(v.to_bytes(2, 'big', signed=True) for v in values[index:index + 3])
                    out.append(self.frame(S.RESPOND_BUFFER_DATA_ID, ((kind << 13) | index).to_bytes(2, 'big') + body))
        elif cmd == S.SEND_DATA_PACK_1_ID and len(data) == 5:              # velocity mode
            self.speed = int.from_bytes(data[0:3], 'big')
            if self.speed >= 1 << 23:
                self.speed -= 1 << 24
            self.idle = False
            if self.speed:
                self.moved = True
                if self.fails_when_turning:
                    self.error_byte = 4
                if self.params[34]:
                    self.hist_speed = self.speed
            out.append(self.frame(S.RESPOND_DATA_PACK_1_ID, bytes(8)))
        elif cmd == S.SEND_IDLE_ID:
            self.idle, self.speed = True, 0
        else:
            return super().handle(cmd, data, remote, now)
        return [] if self.silent else out


def table_of(amplitude=40):
    return [int(round(amplitude * math.sin(2 * math.pi * i / 128))) for i in range(128)]


class Frames(unittest.TestCase):
    def setUp(self):
        self.wire = Wire()
        self.motor = S(node_id=4, communication=self.wire)

    def test_whole_table(self):
        self.motor.Send_Encoder_Table(list(range(-64, 64)))
        self.assertEqual(len(self.wire.sent), 43)                           # 42 frames of three, and the last two
        can_id = (4 << 7) | (S.SEND_BUFFER_WRITE_ID << 1)
        self.assertEqual(self.wire.sent[0], (can_id, bytes([0xA0, 0x00, 0xFF, 0xC0, 0xFF, 0xC1, 0xFF, 0xC2])))
        self.assertEqual(self.wire.sent[1][1][:2], bytes([0xA0, 0x03]))
        self.assertEqual(self.wire.sent[-1], (can_id, bytes([0xA0, 125, 0x00, 61, 0x00, 62, 0x00, 63])))

    def test_part_of_a_table(self):
        self.motor.Send_Encoder_Table([1, 2, 3, 4], first=10)
        self.assertEqual([f[1] for f in self.wire.sent], [bytes([0xA0, 10, 0, 1, 0, 2, 0, 3]),
                                                          bytes([0xA0, 11, 0, 2, 0, 3, 0, 4])])

    def test_refused_before_anything_is_sent(self):
        for values, first in (([0] * 129, 0), ([0] * 3, 126), ([0, 0], 0), ([0] * 3, -1)):
            with self.assertRaises(ValueError):
                self.motor.Send_Encoder_Table(values, first)
        with self.assertRaises(ValueError):
            self.motor.Send_Encoder_Table([0, 40000, 0])
        self.assertEqual(self.wire.sent, [])

    def test_reading_the_staged_table(self):
        header = ((S.BUFFER_ENCODER_STAGED << 13) | 126).to_bytes(2, 'big')
        self.motor.UnpackData(*reply(4, S.RESPOND_BUFFER_DATA_ID, header + bytes([0xFF, 0xFE, 0x00, 0x07, 0x12, 0x34])))
        self.assertEqual(self.motor.encoder_staged, {126: -2, 127: 7})      # there is no entry 128
        self.assertEqual(self.motor.encoder_table, {})

    def test_names(self):
        self.assertEqual((S.PARAM_ENCODER_TABLE_TAKE, S.PARAM_OVERSPEED, S.BUFFER_ENCODER_STAGED), (102, 103, 5))
        self.assertEqual((S.PARAM_ID_FOLLOW, S.FEATURES[30]), (104, 'd current follows the load'))
        self.assertEqual((S.PARAM_VEL_ANTI_WINDUP, S.FEATURES[31]), (105, 'speed loop anti-windup'))
        self.assertIn(105, S.PARAMETER_NAMES)
        self.assertEqual(S.BUFFER_LENGTHS[S.BUFFER_ENCODER_STAGED], 128)
        self.assertEqual(sorted(S.ENCODER_TABLE_TAKE_STATES), [0, 1, 10, 11, 12, 13])
        self.assertEqual(list(S.FEATURES), sorted(S.FEATURES))
        self.assertIn(S.PARAM_ENCODER_TABLE_TAKE, helpers.ACTION_PARAMETERS)
        self.assertIn(102, S.PARAMETER_NAMES)
        self.assertIn(103, S.PARAMETER_NAMES)
        self.assertIn(104, S.PARAMETER_NAMES)

    def test_d_current_that_follows_the_load(self):
        bus, (drive,), (motor,) = setup(Fake112(4))
        self.assertFalse(helpers.features(motor)['d current follows the load'])
        self.assertIs(helpers.set_parameter(motor, S.PARAM_ID_FOLLOW, 200), True)
        self.assertTrue(helpers.features(motor)['d current follows the load'])
        self.assertIs(helpers.set_parameter(motor, S.PARAM_ID_FOLLOW, 501), False)       # refused: 200 stays
        self.assertEqual(helpers.get_parameter(motor, S.PARAM_ID_FOLLOW), 200)
        self.assertIs(helpers.set_parameter(motor, S.PARAM_ID_FOLLOW, 0), True)
        self.assertFalse(helpers.features(motor)['d current follows the load'])


class WriteTable(unittest.TestCase):
    def test_written_and_taken(self):
        bus, (drive,), (motor,) = setup(Fake112(4))
        table = table_of()
        result = helpers.write_encoder_table(motor, table)
        self.assertEqual((result.ok, result.state), (True, 1))
        self.assertEqual(drive.table, table)
        self.assertEqual((drive.params[53], drive.params[37]), (1, 0))      # in use; the anti-cogging went off
        self.assertTrue(helpers.features(motor)['encoder table written by a host'])
        self.assertEqual(helpers.read_buffer(motor, S.BUFFER_ENCODER_STAGED)[127], table[127])

    def test_lost_frames_are_written_again(self):
        bus, (drive,), (motor,) = setup(Fake112(4))
        drive.lose_writes = {0, 63, 99, 125}
        result = helpers.write_encoder_table(motor, table_of())
        self.assertTrue(result.ok)
        self.assertEqual(drive.table, table_of())

    def test_never_arrives(self):
        bus, (drive,), (motor,) = setup(Fake112(4))
        drive.table = table_of(5)

        class Deaf(set):                                                    # the frame at entry 63 is lost every time
            def discard(self, index):
                pass
        drive.lose_writes = Deaf({63})
        result = helpers.write_encoder_table(motor, table_of())
        self.assertFalse(result.ok)
        self.assertIn("did not read back", result.message)
        self.assertEqual(drive.table, table_of(5))                          # the table in force is the old one
        self.assertNotIn((102, 1), drive.sent_params)                       # the drive was not asked to take it

    def test_refused_by_the_drive(self):
        for table, state in ((table_of(500), 11), ([v + 40 for v in table_of(20)], 12)):
            bus, (drive,), (motor,) = setup(Fake112(4))
            drive.table = table_of(5)
            result = helpers.write_encoder_table(motor, table)
            self.assertEqual((result.ok, result.state), (False, state))
            self.assertEqual(result.message, S.ENCODER_TABLE_TAKE_STATES[state])
            self.assertEqual(drive.table, table_of(5))
        bus, (drive,), (motor,) = setup(Fake112(4))
        drive.busy = True
        self.assertEqual(helpers.write_encoder_table(motor, table_of()).state, 13)

    def test_older_firmware(self):
        bus, (drive,), (motor,) = setup(Fake111(4))
        result = helpers.write_encoder_table(motor, table_of())
        self.assertEqual((result.ok, result.state), (False, None))
        self.assertIn("older than 112", result.message)
        self.assertFalse([f for f in bus.sent if f[1] == S.SEND_BUFFER_WRITE_ID])

    def test_not_a_table(self):
        bus, (drive,), (motor,) = setup(Fake112(4))
        with self.assertRaises(ValueError):
            helpers.write_encoder_table(motor, [0] * 127)

    def test_overspeed_threshold(self):
        bus, (drive,), (motor,) = setup(Fake112(4))
        self.assertTrue(helpers.set_parameter(motor, S.PARAM_OVERSPEED, 30000))
        self.assertFalse(helpers.set_parameter(motor, S.PARAM_OVERSPEED, 1999))
        self.assertTrue(helpers.features(motor)['speed error threshold set'])
        self.assertTrue(helpers.set_parameter(motor, S.PARAM_OVERSPEED, 0))


def legs(error, speed, pole_pairs, r, l, friction_ma, load_ma, emf_v=1.2):
    """What the drive's histograms hold for a motor with this encoder error, turned both ways."""
    we = 2 * math.pi * pole_pairs * speed / TURN
    out = {}
    for s in (1, -1):
        iq = (s * friction_ma + load_ma) / 1000.0
        eps = [math.radians(e) for e in error]
        out[s] = {'ud': [(s * emf_v * math.sin(e) - s * we * l * iq + 0.08) * 1000 for e in eps],
                  'uq': [(s * emf_v * math.cos(e) + r * iq - 0.05) * 1000 for e in eps],
                  'iq': [iq * 1000] * len(eps)}
    return out[1], out[-1]


class Maths(unittest.TestCase):
    def test_units(self):
        self.assertAlmostEqual(helpers.encoder_table_units(50), 14.5636, places=3)
        self.assertAlmostEqual(helpers.encoder_table_units(7), 104.0254, places=3)

    def test_backemf_gives_the_error_back(self):
        error = [an_error(2 * math.pi * (i + 0.5) / 256) for i in range(256)]
        for friction, load in ((60, 0), (150, 900), (40, -700)):            # free, and held against a load either way
            forward, backward = legs(error, TURN, 50, 1.5, 0.003, friction, load)
            got = helpers.backemf_encoder_error(forward, backward, TURN, 50, 1.5, 0.003)
            self.assertLess(max(abs(a - b) for a, b in zip(got.error, error)), 1e-6)
            self.assertAlmostEqual(got.mean, 0.4, places=6)
            self.assertAlmostEqual(got.rms_table, TABLE_RMS, places=6)
            self.assertGreater(got.rms, got.rms_table)                      # the 50 per turn is in `rms` only
        with self.assertRaises(ValueError):
            helpers.backemf_encoder_error(forward, backward, 0, 50)
        forward['iq'] = forward['iq'][:100]
        with self.assertRaises(ValueError):
            helpers.backemf_encoder_error(forward, backward, TURN, 50)

    def test_table_from_error(self):
        error = [an_error(2 * math.pi * (i + 0.5) / 256) for i in range(256)]
        table, mean = helpers.encoder_table_from_error(error, 50)
        units = helpers.encoder_table_units(50)
        self.assertEqual(len(table), 128)
        self.assertAlmostEqual(mean, 0.4, places=6)
        self.assertLessEqual(abs(sum(table)), 64)                           # no mean in the table
        for i in (0, 17, 64, 100):
            t = 2 * math.pi * i / 128
            self.assertAlmostEqual(table[i] / units, an_error(t) - 0.4 - 0.3 * math.sin(50 * t), delta=0.08)
        again, _ = helpers.encoder_table_from_error(error, 50, base=table)
        self.assertLessEqual(max(abs(a - 2 * b) for a, b in zip(again, table)), 2)       # the second pass adds
        once, _ = helpers.encoder_table_from_error(error, 50, harmonics=1)
        self.assertAlmostEqual(max(once) / units, 3.5, delta=0.05)

    def test_table_from_a_coarse_measurement(self):
        error = [2.0 * math.sin(2 * math.pi * (k + 0.5) / 25) for k in range(25)]       # 25 slices of a turn
        table, mean = helpers.encoder_table_from_error(error, 50, harmonics=8)
        self.assertAlmostEqual(table[32] / helpers.encoder_table_units(50), 2.0, delta=0.05)
        with self.assertRaises(ValueError):
            helpers.encoder_table_from_error(error, 50, harmonics=13)
        with self.assertRaises(ValueError):
            helpers.encoder_table_from_error(error, 50, base=[0] * 100)


class Measure(unittest.TestCase):
    def test_measures_what_the_backemf_shows(self):
        bus, (drive,), (motor,) = setup(Fake112(4))
        drive.params[53] = 0
        said = []
        got = helpers.measure_encoder_error(motor, on_progress=said.append, **FAST)
        self.assertAlmostEqual(got.rms_table, 0.93 * TABLE_RMS, delta=0.02)
        self.assertAlmostEqual(got.mean, 0.93 * 0.4, delta=0.02)
        self.assertEqual(len(got.error), 256)
        self.assertEqual(len(said), 6)
        self.assertTrue(drive.idle)
        self.assertEqual(drive.params[34], 0)

    def test_with_a_load(self):
        bus, (drive,), (motor,) = setup(Fake112(4))
        drive.params[53], drive.load_ma = 0, 800.0
        got = helpers.measure_encoder_error(motor, **FAST)
        self.assertAlmostEqual(got.rms_table, 0.93 * TABLE_RMS, delta=0.02)

    def test_stops_on_trouble(self):
        for trouble, text in (('stuck', 'did not turn'), ('fails_when_turning', 'error while turning')):
            bus, (drive,), (motor,) = setup(Fake112(4))
            setattr(drive, trouble, True)
            with self.assertRaises(RuntimeError) as raised:
                helpers.measure_encoder_error(motor, **FAST)
            self.assertIn(text, str(raised.exception))
            self.assertTrue(bus.sent[-1][1] == S.SEND_IDLE_ID)
        for trouble, value in (('error_byte', 2), ('silent', True)):         # it does not even start
            bus, (drive,), (motor,) = setup(Fake112(4))
            setattr(drive, trouble, value)
            with self.assertRaises(RuntimeError):
                helpers.measure_encoder_error(motor, **FAST)
            self.assertFalse(drive.moved)
        with self.assertRaises(ValueError):
            helpers.measure_encoder_error(motor, speed=1000)

    def test_histogram_means(self):
        bus, (drive,), (motor,) = setup(Fake112(4))
        self.assertEqual(helpers.histogram_means(motor), [None] * 256)       # nothing was measured
        motor.Send_Histogram('encoder', 'iq')
        motor.Send_data_pack_1(None, TURN, 0)
        motor.Send_Histogram('off')
        calls = []
        means = helpers.histogram_means(motor, keep_alive=lambda: calls.append(1))
        self.assertEqual(means, [60.0] * 256)
        self.assertEqual(len(calls), 4)
        drive.silent = True
        self.assertIsNone(helpers.histogram_means(motor))


class Calibrate(unittest.TestCase):
    def test_two_passes(self):
        bus, (drive,), (motor,) = setup(Fake112(4))
        drive.table = table_of(30)                                          # the drive's own, in use
        said = []
        result = helpers.calibrate_encoder_table(motor, on_progress=said.append, **FAST)
        self.assertTrue(result.ok, result.message)
        self.assertEqual(len([f for f in bus.sent if f[1] == S.SEND_BUFFER_WRITE_ID]), 2 * 43)
        self.assertAlmostEqual(result.before.rms_table, 0.93 * TABLE_RMS, delta=0.02)   # measured without a table
        self.assertLess(result.passes[0].rms_table, 0.25)                   # one pass leaves 7 % here
        self.assertLess(result.passes[1].rms_table, 0.04)
        self.assertEqual(drive.table, result.table)
        self.assertEqual((drive.params[53], drive.params[37], drive.params[102]), (1, 0, 1))
        self.assertTrue(drive.idle)
        self.assertIn("pass 2: table written, measuring with it", said)
        left = [drive.residual(2 * math.pi * i / 128) - 0.4 - 0.3 * math.sin(50 * 2 * math.pi * i / 128)
                for i in range(128)]
        self.assertLess(max(abs(v) for v in left), 0.1)                     # the table is the error, to a tenth of a degree

    def test_one_pass(self):
        bus, (drive,), (motor,) = setup(Fake112(4))
        result = helpers.calibrate_encoder_table(motor, passes=1, **FAST)
        self.assertTrue(result.ok)
        self.assertEqual(len(result.passes), 1)

    def test_refused(self):
        bus, (drive,), (motor,) = setup(Fake112(4))
        drive.params[92] = 1
        result = helpers.calibrate_encoder_table(motor, **FAST)
        self.assertFalse(result.ok)
        self.assertIn("gripper", result.message)
        bus, (old,), (motor,) = setup(Fake111(4))
        self.assertIn("older than 112", helpers.calibrate_encoder_table(motor, **FAST).message)
        self.assertFalse(drive.moved)

    def test_fails_before_the_first_table(self):
        bus, (drive,), (motor,) = setup(Fake112(4))
        drive.table, drive.stuck = table_of(30), True
        result = helpers.calibrate_encoder_table(motor, **FAST)
        self.assertFalse(result.ok)
        self.assertIn("did not turn", result.message)
        self.assertEqual((drive.params[53], drive.params[37]), (1, 1))      # as it was
        self.assertEqual(drive.table, table_of(30))
        self.assertIsNone(result.table)

    def test_fails_after_the_first_table(self):
        bus, (drive,), (motor,) = setup(Fake112(4))

        def stick(text):
            if text.startswith("pass 1"):
                drive.stuck = True
        result = helpers.calibrate_encoder_table(motor, on_progress=stick, **FAST)
        self.assertFalse(result.ok)
        self.assertEqual(drive.table, result.table)                         # the first table stays in force, in RAM
        self.assertEqual(len(result.passes), 0)
        self.assertIsNotNone(result.before)


if __name__ == '__main__':
    unittest.main()
