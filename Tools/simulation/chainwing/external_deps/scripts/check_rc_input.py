#!/usr/bin/env python3
"""Display C0's received pilot input and motor cutoff for a 10-second bench check."""
import argparse
import math
from pathlib import Path
import time

from stage5_telemetry import MODES, Telemetry


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run-dir', type=Path, required=True)
    parser.add_argument('--seconds', type=float, default=10.)
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error('duration must be positive')
    link = Telemetry(args.run_dir)
    until = time.monotonic() + args.seconds
    seen = False
    try:
        while time.monotonic() < until:
            row = link.sample().get(0)
            if row is None or not link.fresh(0) or not row['input_valid']:
                print('Waiting for valid input at C0', flush=True)
            else:
                seen = True
                throttle = row['throttle']
                print(f"roll {row['roll']:+.3f} pitch {row['pitch']:+.3f} yaw {row['yaw']:+.3f} "
                      f"throttle {throttle:.3f}   {MODES[row['mode']]} nav={row['nav_state']} "
                      f"armed={row['armed']} source={row['input_source']} "
                      + ('HARD CUT 0.0' if throttle <= .03 else ''), flush=True)
            time.sleep(.2)
    finally:
        link.close()
    raise SystemExit(int(not seen))


if __name__ == '__main__':
    main()

