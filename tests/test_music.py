"""Offline tests of Spectral_BLDC.music: note names, ringtones (RTTTL), MIDI files, voices, queue events and WAV
samples. The MIDI and WAV files are written by the tests into a temporary directory; the expected values are worked
out by hand. No CAN adapter is needed.

Run from the repository root:  python -m unittest discover -s tests -v
"""

import os
import struct
import sys
import tempfile
import unittest
import wave

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from Spectral_BLDC import music  # noqa: E402

# examples/sound.py: Beethoven's Ode to Joy (public domain), 30 notes
ODE = "Ode:d=4,o=5,b=140:e,e,f,g,g,f,e,d,c,c,d,e,e.,8d,2d,e,e,f,g,g,f,e,d,c,c,d,e,d.,8c,2c"


def vlq(n):
    """A MIDI variable-length quantity."""
    out = [n & 0x7F]
    n >>= 7
    while n:
        out.insert(0, (n & 0x7F) | 0x80)
        n >>= 7
    return bytes(out)


def track(*events):
    """An MTrk chunk from (delta_ticks, event bytes) pairs, with the end-of-track event added."""
    body = b''.join(vlq(delta) + bytes(data) for delta, data in events) + b'\x00\xff\x2f\x00'
    return b'MTrk' + struct.pack('>I', len(body)) + body


def midi(*tracks, division=96, fmt=None):
    """A standard MIDI file; format 0 for one track, 1 for more."""
    if fmt is None:
        fmt = 0 if len(tracks) == 1 else 1
    return b'MThd' + struct.pack('>IHHH', 6, fmt, len(tracks), division) + b''.join(tracks)


def tempo(us_per_beat):
    return [0xFF, 0x51, 0x03] + list(us_per_beat.to_bytes(3, 'big'))


def int8(samples):
    return list(struct.unpack('%db' % len(samples), samples))


class TempFiles(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.dir = tmp.name

    def write(self, name, data):
        path = os.path.join(self.dir, name)
        with open(path, 'wb') as f:
            f.write(data)
        return path

    def wav(self, frames, rate, width=2, channels=1):
        """A WAV file from a flat list of sample values (interleaved when stereo), signed for both widths."""
        path = os.path.join(self.dir, 'sound.wav')
        if width == 1:
            raw = bytes(v + 128 for v in frames)
        else:
            raw = struct.pack('<%dh' % len(frames), *frames)
        with wave.open(path, 'wb') as w:
            w.setnchannels(channels)
            w.setsampwidth(width)
            w.setframerate(rate)
            w.writeframes(raw)
        return path


class NoteNames(unittest.TestCase):
    def test_a4_is_440_hz(self):
        self.assertEqual(music.midi_hz(69), 440.0)
        self.assertEqual(music.note_number('A4'), 69)
        self.assertEqual(music.note_hz('A4'), 440.0)

    def test_octaves_double_the_frequency(self):
        self.assertEqual(music.note_hz('A5'), 880.0)
        self.assertEqual(music.note_hz('A3'), 220.0)
        self.assertAlmostEqual(music.note_hz('C4'), 261.6256, places=4)
        self.assertEqual(music.note_number('C4'), 60)
        self.assertEqual(music.note_number('C-1'), 0)

    def test_sharps_and_flats(self):
        self.assertEqual(music.note_number('C#5'), 73)
        self.assertEqual(music.note_number('Db5'), 73)
        self.assertEqual(music.note_number('Eb3'), 51)
        self.assertEqual(music.note_number('Bb3'), 58)       # the b of the name is the note, the second a flat
        self.assertEqual(music.note_number('B3'), 59)
        self.assertEqual(music.note_number('H3'), 59)        # German B

    def test_octave_4_by_default_and_case_and_spaces_ignored(self):
        self.assertEqual(music.note_number('A'), 69)
        self.assertEqual(music.note_number('c#'), 61)
        self.assertEqual(music.note_number(' a4 '), 69)


class Ringtones(unittest.TestCase):
    def test_defaults_when_the_header_is_empty(self):
        # d=4, o=6, b=63: a quarter note lasts 60000 / 63 = 952 ms; C6 is 1046.5 Hz
        self.assertEqual(music.parse_rtttl('x::c,p'), ('x', [(1047, 952), (0, 952)]))

    def test_durations_octaves_dots_and_rests(self):
        # b=120: a whole note is 2000 ms
        name, melody = music.parse_rtttl('tune:d=8,o=5,b=120:c,4e,2g.,16p,1a4')
        self.assertEqual(name, 'tune')
        self.assertEqual(melody, [(523, 250), (659, 500), (784, 1500), (0, 125), (440, 2000)])

    def test_dot_before_or_after_the_octave(self):
        melody = music.parse_rtttl('x:d=8,o=5,b=120:e.6,e6.,e.')[1]
        self.assertEqual(melody, [(1319, 375), (1319, 375), (659, 375)])

    def test_sharps_upper_case_notes_h_and_spaces(self):
        melody = music.parse_rtttl('x: d=4, o=5, b=120: 8f#, a#4, C, P, h')[1]
        self.assertEqual(melody, [(740, 250), (466, 500), (523, 500), (0, 500), (988, 500)])

    def test_ode_to_joy(self):
        name, melody = music.parse_rtttl(ODE)
        self.assertEqual(name, 'Ode')
        self.assertEqual(len(melody), 30)
        # b=140: a quarter note is 429 ms, a dotted quarter 643, an eighth 214, a half 857
        e, f, g, d, c = 659, 698, 784, 587, 523
        self.assertEqual(melody[:15], [(e, 429), (e, 429), (f, 429), (g, 429), (g, 429), (f, 429), (e, 429),
                                       (d, 429), (c, 429), (c, 429), (d, 429), (e, 429), (e, 643), (d, 214),
                                       (d, 857)])
        self.assertEqual(melody[-3:], [(d, 643), (c, 214), (c, 857)])
        self.assertEqual(len(music.melody_events(melody)), 61)   # as examples/sound.py says


class MelodyEvents(unittest.TestCase):
    def test_gaps_rests_and_the_last_event(self):
        events = music.melody_events([(440, 100), (0, 50), (523, 10)], current_mA=250, channel=2, gap_ms=15)
        self.assertEqual(events, [
            (2, 440, 250, 85), (2, 0, 0, 15),    # the note, then a gap so a repeated note is heard twice
            (2, 0, 0, 50),                       # a rest
            (2, 0, 0, 10),                       # a note no longer than the gap is a rest
            (2, 0, 0, 0),                        # the channel ends silent
        ])

    def test_defaults(self):
        self.assertEqual(music.melody_events([(440.4, 215)]), [(0, 440, 200, 200), (0, 0, 0, 15), (0, 0, 0, 0)])


class MidiFiles(TempFiles):
    # 96 ticks to a beat; 120 bpm (500000 us a beat) until a tempo event says otherwise: 1 tick = 1/192 s

    def read(self, data):
        return music.read_midi(self.write('song.mid', data))

    def test_running_status_and_note_on_velocity_0_as_note_off(self):
        notes = self.read(midi(track(
            (0, [0x90, 60, 100]),
            (96, [60, 0]),             # running status, velocity 0: note off
            (0, [64, 80]),
            (48, [0x80, 64, 64]),
        )))
        self.assertEqual(notes, [(0.0, 0.5, 60, 100, 0), (0.5, 0.75, 64, 80, 0)])

    def test_tempo_change_mid_song(self):
        notes = self.read(midi(track(
            (0, [0x90, 60, 100]),
            (96, [0x80, 60, 0]),
            (0, tempo(1000000)),       # 60 bpm from beat 1 on
            (0, [0x90, 62, 100]),
            (96, [0x80, 62, 0]),
        )))
        self.assertEqual(notes, [(0.0, 0.5, 60, 100, 0), (0.5, 1.5, 62, 100, 0)])

    def test_tempo_at_tick_0_replaces_the_default(self):
        for us, end in ((250000, 0.25), (1000000, 1.0)):
            notes = self.read(midi(track((0, tempo(us)), (0, [0x90, 69, 90]), (96, [0x80, 69, 0]))))
            self.assertEqual(notes, [(0.0, end, 69, 90, 0)])

    def test_format_1_with_the_tempo_in_track_0_and_drums_left_out(self):
        notes = self.read(midi(
            track((0, tempo(1000000))),
            track((0, [0x90, 60, 100]), (96, [0x80, 60, 0])),
            track(
                (0, [0x99, 36, 120]),          # channel 10: drums
                (48, [0x91, 67, 90]),
                (48, [0x89, 36, 0]),
                (48, [0x81, 67, 0]),
            ),
        ))
        self.assertEqual(notes, [(0.0, 1.0, 60, 100, 1), (0.5, 1.5, 67, 90, 2)])

    def test_other_events_are_skipped(self):
        notes = self.read(midi(track(
            (0, [0xFF, 0x03, 4, *b'Lead']),                   # track name
            (0, [0xF0, 3, 0x7E, 0x09, 0xF7]),                 # sysex
            (0, [0xC0, 5]),                                   # program change: one data byte
            (0, [0xB0, 7, 100]),                              # control change
            (0, [0xD0, 40]),                                  # channel pressure: one data byte
            (0, [0xE0, 0, 64]),                               # pitch bend
            (0, [0x90, 72, 100]),
            (96, [0xA0, 72, 50]),                             # aftertouch
            (96, [0x80, 72, 0]),
        )))
        self.assertEqual(notes, [(0.0, 1.0, 72, 100, 0)])

    def test_the_same_note_twice_pairs_first_in_first_out(self):
        notes = self.read(midi(track(
            (0, [0x90, 60, 100]),
            (48, [0x90, 60, 50]),
            (48, [0x80, 60, 0]),
            (48, [0x80, 60, 0]),
        )))
        self.assertEqual(notes, [(0.0, 0.5, 60, 100, 0), (0.25, 0.75, 60, 50, 0)])

    def test_smpte_division_and_other_files_are_refused(self):
        with self.assertRaises(ValueError):
            self.read(midi(track((0, [0x90, 60, 100]), (40, [0x80, 60, 0])), division=0xE728))   # 25 fps
        with self.assertRaises(ValueError):
            self.read(b'RIFF\x24\x00\x00\x00WAVEfmt ')


class Voices(unittest.TestCase):
    def test_a_free_line_is_used_first(self):
        notes = [(0.0, 1.0, 60, 100, 0), (0.0, 1.0, 64, 100, 0), (1.0, 2.0, 62, 100, 0)]
        self.assertEqual(music.split_voices(notes, 2), [[(0.0, 1.0, 64), (1.0, 2.0, 62)], [(0.0, 1.0, 60)]])

    def test_without_a_free_line_the_one_that_frees_first_is_cut_short(self):
        notes = [(0.0, 3.0, 60), (0.0, 1.0, 64), (0.5, 2.0, 67)]
        self.assertEqual(music.split_voices(notes, 2), [[(0.0, 0.5, 64), (0.5, 2.0, 67)], [(0.0, 3.0, 60)]])

    def test_a_clash_at_the_same_start_keeps_the_higher_note(self):
        notes = [(0.0, 2.0, 60), (0.0, 1.0, 64)]
        self.assertEqual(music.split_voices(notes, 1), [[(0.0, 1.0, 64)]])


class LinesEvents(unittest.TestCase):
    def test_two_channels_in_time_order(self):
        lines = [[(0.0, 0.5, 69), (0.5, 1.0, 81)], [(0.25, 0.75, 60)]]
        self.assertEqual(music.lines_events(lines, current_mA=300), [
            (0, 440, 300, 250),
            (1, 262, 300, 240),
            (0, 0, 0, 10),       # 10 ms before the next note on the same channel
            (0, 880, 300, 240),
            (1, 0, 0, 250),
            (0, 0, 0, 0),
        ])

    def test_at_the_same_moment_a_note_ends_before_the_next_starts(self):
        lines = [[(0.0, 0.5, 69)], [(0.5, 1.0, 72)]]
        self.assertEqual(music.lines_events(lines, gap_ms=0),
                         [(0, 440, 200, 500), (0, 0, 0, 0), (1, 523, 200, 500), (1, 0, 0, 0)])

    def test_a_note_no_longer_than_the_gap_is_left_out(self):
        # a 5 ms note, and a 0 ms one (note on and off at the same tick): their silence would sort before their
        # start and leave the channel sounding until its next note, or after the end
        lines = [[(0.0, 1.0, 69), (1.0, 1.005, 72), (2.0, 3.0, 74)], [(0.5, 0.5, 60)]]
        self.assertEqual(music.lines_events(lines),
                         [(0, 440, 200, 990), (0, 0, 0, 1010), (0, 587, 200, 990), (0, 0, 0, 0)])

    def test_several_drives_stay_together(self):
        # the song starts at 2 s; the second drive has nothing to play until 6 s
        first, second = [[(2.0, 7.0, 69)]], [[(6.0, 7.0, 81)]]
        self.assertEqual(music.lines_events(first, start_s=2.0), [(0, 440, 200, 4990), (0, 0, 0, 0)])
        self.assertEqual(music.lines_events(second, start_s=2.0),
                         [(0, 0, 0, 4000), (0, 880, 200, 990), (0, 0, 0, 0)])
        self.assertEqual(music.lines_events(second), [(0, 880, 200, 990), (0, 0, 0, 0)])    # by itself: at once
        self.assertEqual(music.lines_events([[], []], start_s=2.0), [])

    def test_waits_longer_than_one_event_holds(self):
        events = music.lines_events([[(100.0, 101.0, 69), (301.0, 401.0, 81)]], start_s=0.0)
        self.assertEqual(events, [
            (0, 0, 0, 65535), (0, 0, 0, 34465),                           # 100 s
            (0, 440, 200, 990),
            (0, 0, 0, 65535), (0, 0, 0, 65535), (0, 0, 0, 65535), (0, 0, 0, 3405),    # 200.01 s
            (0, 880, 200, 65535), (0, 880, 200, 34455),                   # 99.99 s, sounding on
            (0, 0, 0, 0),
        ])

    def test_rounding_does_not_add_up(self):
        line = [(k * 0.1234, (k + 1) * 0.1234, 60 + k % 2) for k in range(2000)]
        self.assertEqual(sum(e[3] for e in music.lines_events([line])), 246790)      # 2000 * 123.4 - 10


class WavSamples(TempFiles):
    # 2000 Hz read at 1000 Hz takes every second frame, so the picked frames are the ones at even indexes

    def test_16_bit_scaled_to_the_peak(self):
        path = self.wav([1270, 9, -500, 9, 0, 9, -1270, 9], 2000)
        self.assertEqual(int8(music.wav_samples(path, 1000)), [127, -50, 0, -127])

    def test_8_bit(self):
        path = self.wav([100, 9, -50, 9, 0, 9, -127, 9], 2000, width=1)
        self.assertEqual(int8(music.wav_samples(path, 1000)), [100, -50, 0, -127])

    def test_stereo_is_mixed_down(self):
        left = [2540, 0, -1000, 0, 0, 0, 0, 0]
        right = [0, 0, 0, 0, 0, 0, -2540, 0]
        path = self.wav([v for pair in zip(left, right) for v in pair], 2000, channels=2)
        self.assertEqual(int8(music.wav_samples(path, 1000)), [127, -50, 0, -127])

    def test_resampling_interpolates_and_keeps_the_duration(self):
        path = self.wav([20, 1020, 2540, -460], 1000)
        self.assertEqual(int8(music.wav_samples(path, 2000))[:5], [1, 26, 51, 89, 127])   # 2540 = 127 * 20
        path = self.wav([0] * 8000, 8000)
        self.assertEqual(music.wav_samples(path, 4000), bytes(4000))            # one second; silence stays 0

    def test_clip_percentile_levels_quiet_sound_up(self):
        path = self.wav([0, 50, 100, -100, 200, 1000, 0], 1000)
        self.assertEqual(int8(music.wav_samples(path, 1000)), [0, 6, 13, -13, 25, 127])
        # the median magnitude (100) becomes full scale, through tanh(1.5 x) / tanh(1.5); above it, clipped
        self.assertEqual(int8(music.wav_samples(path, 1000, clip_percentile=0.5)), [0, 89, 127, -127, 127, 127])

    def test_coil_tau_boosts_the_changes(self):
        path = self.wav([0, 100, 100, 0, 0], 1000)
        self.assertEqual(int8(music.wav_samples(path, 1000)), [0, 127, 127, 0])
        # y = x + tau dx/dt with tau = 0.5 ms at 1000 Hz: [0, 150, 100, -50]
        self.assertEqual(int8(music.wav_samples(path, 1000, coil_tau_s=0.0005)), [0, 127, 85, -42])

    def test_only_8_and_16_bit(self):
        path = os.path.join(self.dir, 'deep.wav')
        with wave.open(path, 'wb') as w:
            w.setnchannels(1)
            w.setsampwidth(3)
            w.setframerate(1000)
            w.writeframes(bytes(30))
        with self.assertRaises(ValueError):
            music.wav_samples(path, 1000)


if __name__ == '__main__':
    unittest.main()
