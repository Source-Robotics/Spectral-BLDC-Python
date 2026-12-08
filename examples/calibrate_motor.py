"""Calibrate a motor over CAN, as #Cal does over UART (firmware 111), with Spectral_BLDC.helpers.calibrate_motor.

Without --run it only reads what the drive is and whether it is calibrated: the motor does not move.

With --run THE MOTOR SPINS several turns both ways, for about two minutes, and the drive saves the new calibration.
The shaft must be free: nothing attached, never on an assembled robot or gripper. The motor's pole pairs, and on a
STEPFOC its resistance and inductance, must be set before. The drive must be idle, without errors, and not in gripper
mode; if it is not, the script says so and nothing moves. Ctrl+C stops the motor; nothing is saved then.

Usage:  python calibrate_motor.py --bustype slcan --channel COM41 --node 0 [--run]
"""

import argparse

import Spectral_BLDC as Spectral
from Spectral_BLDC import helpers


def show(motor):
    ident = helpers.read_identity(motor)
    if ident is None:
        print("No answer from the drive.")
        return False
    print(f"{ident['product']}, firmware {ident['firmware_version']}, {ident['pole_pairs']} pole pairs, "
          f"{'calibrated' if ident['calibrated'] else 'NOT calibrated'}")
    offset = helpers.get_parameter(motor, motor.PARAM_THETA_OFFSET)
    left = helpers.get_parameter(motor, motor.PARAM_OFFSET_LEFT)
    if offset is not None:
        print(f"  electrical offset {offset / 10:.1f} deg")
    if left is not None and helpers.get_parameter(motor, motor.PARAM_OFFSET_CHECK) == 3:
        print(f"  error left after the last offset check {left / 10:.1f} deg electrical")
    return True


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--bustype", default="slcan", help="python-can interface: slcan, pcan, socketcan, ...")
    p.add_argument("--channel", default="COM41", help="adapter port or channel, e.g. COM41, PCAN_USBBUS1, can0")
    p.add_argument("--bitrate", type=int, default=1000000)
    p.add_argument("--node", type=int, default=0, help="CAN id of the drive")
    p.add_argument("--run", action="store_true", help="calibrate and save (THE MOTOR SPINS, the shaft must be free)")
    args = p.parse_args()

    comm = Spectral.CanCommunication(bustype=args.bustype, channel=args.channel, bitrate=args.bitrate)
    motor = Spectral.SpectralCAN(node_id=args.node, communication=comm)
    try:
        if show(motor) and args.run:
            print("\nCalibrating. Ctrl+C stops the motor.")
            result = helpers.calibrate_motor(
                motor, on_change=lambda t, s: print(f"  {t:5.1f} s: {motor.CALIBRATE_STATES.get(s, s)}"))
            print(result.message + "\n")
            if result:
                motor.Send_Idle()                        # the motor holds at the end: let go
                show(motor)
    except KeyboardInterrupt:
        print("\nStopped. If it had not finished, nothing was saved: restart the drive for the saved calibration.")
    finally:
        comm.bus.shutdown()


if __name__ == "__main__":
    main()
