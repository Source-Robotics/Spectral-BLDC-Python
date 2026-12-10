"""The encoder table (firmware 112): what is in force, and with --run a table measured from the motor's back-EMF,
with Spectral_BLDC.helpers.calibrate_encoder_table.

Without --run it only reads: the motor does not move.

With --run THE MOTOR TURNS at one turn a second, both ways, for about a minute and a half. The shaft must be free to
turn endlessly: nothing attached, never on an assembled robot or gripper. The motor must be calibrated, without
errors, and not in gripper mode; if it is not, the script says so. Ctrl+C stops the motor.

The new table is in force afterwards, in RAM, and the drive has switched its anti-cogging off. With --save the script
identifies the anti-cogging again (one more turn each way) if it was on, and saves both. Without --save a restart of
the drive brings the saved table back.

Usage:  python encoder_table.py --bustype slcan --channel COM41 --node 0 [--run [--save]]
"""

import argparse
import time

import Spectral_BLDC as Spectral
from Spectral_BLDC import helpers


def show(motor):
    ident = helpers.read_identity(motor)
    if ident is None:
        print("No answer from the drive.")
        return False
    print(f"{ident['product']}, firmware {ident['firmware_version']}, {ident['pole_pairs']} pole pairs, "
          f"{'calibrated' if ident['calibrated'] else 'NOT calibrated'}")
    in_use = helpers.get_parameter(motor, motor.PARAM_ENCAL_USE)
    whose = helpers.get_parameter(motor, motor.PARAM_ENCODER_TABLE_TAKE)
    if whose is None:
        print("  this firmware does not take a table from a host (older than 112)")
        return False
    table = helpers.read_buffer(motor, motor.BUFFER_ENCODER_TABLE)
    if len(table) == helpers.ENCODER_TABLE_LEN:
        span = (max(table.values()) - min(table.values())) / helpers.encoder_table_units(ident['pole_pairs'])
        whose = "written by a host" if whose == 1 else "the drive's own, or none"
        print(f"  encoder table: {whose}, {'in use' if in_use else 'NOT in use'}, "
              f"{span:.1f} degrees electrical from lowest to highest")
    print(f"  anti-cogging mode: {helpers.get_parameter(motor, motor.PARAM_COGGING_MODE)}")
    return True


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--bustype", default="slcan", help="python-can interface: slcan, pcan, socketcan, ...")
    p.add_argument("--channel", default="COM41", help="adapter port or channel, e.g. COM41, PCAN_USBBUS1, can0")
    p.add_argument("--bitrate", type=int, default=1000000)
    p.add_argument("--node", type=int, default=0, help="CAN id of the drive")
    p.add_argument("--run", action="store_true", help="measure and write a table (THE MOTOR TURNS, the shaft must be free)")
    p.add_argument("--save", action="store_true", help="with --run: identify the anti-cogging again if it was on, and save")
    args = p.parse_args()

    comm = Spectral.CanCommunication(bustype=args.bustype, channel=args.channel, bitrate=args.bitrate)
    motor = Spectral.SpectralCAN(node_id=args.node, communication=comm)
    try:
        if show(motor) and args.run:
            cogging = helpers.get_parameter(motor, motor.PARAM_COGGING_MODE)
            print("\nMeasuring. Ctrl+C stops the motor.")
            result = helpers.calibrate_encoder_table(motor, on_progress=lambda text: print(" ", text))
            print(result.message + "\n")
            if result.ok:
                for k, e in enumerate([result.before] + result.passes):
                    print(f"  {'without a table' if k == 0 else f'after pass {k}':16s} {e.rms_table:5.2f} degrees electrical rms")
                if args.save:
                    if cogging:
                        print("\nIdentifying the anti-cogging again and saving.")
                        motor.Send_Cogging_Calibrate(save=True)
                        state = helpers.wait_for_state(motor, motor.PARAM_COGCAL, timeout=60)
                        print(f"  {motor.COGCAL_STATES.get(state, state)}")
                    else:
                        motor.Send_Save_config()
                        time.sleep(1.0)                          # the drive is silent while it writes
                        print("\nSaved.")
                print()
                show(motor)
    except KeyboardInterrupt:
        print("\nStopped. Restart the drive to go back to the saved table.")
    finally:
        motor.Send_Idle()
        comm.bus.shutdown()


if __name__ == "__main__":
    main()
