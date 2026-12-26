"""Exercise CLI rejection paths in dry mode without opening any network socket."""
import subprocess
import sys


def check(runner):
    cases = {
        '--seconds': ('0', '-1', 'nan', 'inf', '0.00001', '0.5s', '86401'),
        '--port': ('-1', '0', '1023', '65432', '1234.5', '1200a'),
        '--aero': ('unavailable',),
    }
    checked = 0
    for option, values in cases.items():
        for value in values:
            result = subprocess.run([runner, '--dry-run', option, value], capture_output=True,
                                    timeout=5, text=True, check=False)
            if result.returncode != 1 or 'hitl_realtime_runner:' not in result.stderr:
                raise RuntimeError(f'Unexpected response to {option} {value}: {result}')
            checked += 1
    print(f'Rejected {checked} malformed or unsupported dry-run arguments')


if __name__ == '__main__':
    check(sys.argv[1])
