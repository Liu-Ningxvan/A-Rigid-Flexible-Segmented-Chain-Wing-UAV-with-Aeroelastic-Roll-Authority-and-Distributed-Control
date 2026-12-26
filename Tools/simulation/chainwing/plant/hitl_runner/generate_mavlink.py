"""Generate C headers from the installed pymavlink dialect in standalone builds."""
import argparse
from pymavlink.generator import mavgen

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True)
    parser.add_argument("xml")
    args = parser.parse_args()
    options = mavgen.Opts(args.output, wire_protocol="2.0", language="C")
    if not mavgen.mavgen(options, [args.xml]):
        raise SystemExit("MAVLink C header generation failed")
