#!/usr/bin/env python3
"""Xin2 telemetry console. The keys operate on the selected Gazebo SITL session."""
import argparse
import curses
import json
import math
import os
from pathlib import Path
import time

from stage5_telemetry import BOARDS, FIELDS, MODES, WATCHDOG, Telemetry

ACTIONS = {'1': 'cut_can1', '2': 'drop_2ticks', '3': 'cut_both_perm',
           '4': 'cut_both_2s', '0': 'restore_all'}


def angle_delta(a, b):
    return (a - b + math.pi) % (2 * math.pi) - math.pi


class Dashboard:
    def __init__(self, run):
        from gz.msgs10.boolean_pb2 import Boolean
        from gz.msgs10.double_v_pb2 import Double_V
        from gz.msgs10.vector3d_pb2 import Vector3d
        from gz.transport13 import Node, NodeOptions
        self.telemetry = Telemetry(run)
        self.info = self.telemetry.info
        opts = NodeOptions()
        opts.partition = self.info['gz_partition']
        self.node = Node(opts)
        self.Boolean = Boolean
        self.Vector = Vector3d
        self.wind_pub = self.node.advertise('/chainwing/wind_cmd', Vector3d)
        self.release_pub = self.node.advertise('/chainwing/air_spawn', Boolean)
        self.node.subscribe(Double_V, '/chainwing/envelope_status', self._receive_envelope)
        self.envelope = None
        self.peak = 0.
        self.flap_peak = 0.
        self.wind = 0.
        self.eligible_since = None
        self.release_ready = False
        self.release_reason = 'waiting for sensors'
        self.status = 'Waiting for Gazebo and C0'
        self.last_proxy = None

    def _receive_envelope(self, message):
        if len(message.data) == 45:
            row = tuple(message.data)
            self.peak = max(self.peak, row[1])
            self.flap_peak = max(self.flap_peak, abs(row[2]))
            self.envelope = row, time.monotonic()

    def sample(self):
        boards = self.telemetry.sample()
        if self.info['spawn'] != 'air':
            self.release_ready = False
            self.release_reason = 'ground mode'
            return boards
        sample = self.live_envelope()
        center = boards.get(0)
        ok = (
            center is not None and sample is not None
            # The Xin2 air seed is deferred on the runway, at the shipped SDF
            # height. Preserve all other alignment, arming and stick guards.
            and abs(sample[22] - self.info['runway_height_m']) < .05 and sample[23] < .5
            and sample[1] < .8 and bool(center['input_valid']) and center['throttle'] <= .03
            and bool(center['position_ok']) and all(
                self.telemetry.fresh(i) and boards[i]['mask'] == 31 and boards[i]['armed']
                and boards[i]['ready'] and boards[i]['attitude_ok'] and not boards[i]['local_lock']
                and abs(angle_delta(boards[i]['yaw_common'], center['yaw_common'])) < math.radians(3)
                for i in range(5)
            )
        )
        if not ok:
            self.release_ready = False
            self.eligible_since = None
            self.release_reason = 'need 5 armed, healthy EKF/CAN, low throttle and stable stand'
        else:
            if self.eligible_since is None:
                self.eligible_since = sample[0]
            self.release_ready = sample[0] - self.eligible_since >= 1.
            self.release_reason = 'ready [a]' if self.release_ready else 'holding stable for 1 sim second'
        return boards

    def live_envelope(self):
        sample = self.envelope
        return sample[0] if sample and time.monotonic() - sample[1] < 1. else None

    def key(self, key):
        self.sample()
        if key in ACTIONS:
            self.last_proxy = self.telemetry.command(ACTIONS[key])
            if key == '0':
                self.send_wind(0.)
            self.status = self.last_proxy['mode']
            return self.last_proxy
        if key == '5':
            self.send_wind(6.)
            self.status = 'ENU east wind +6 m/s'
            return {'wind_east_m_s': 6.}
        if key == 'r':
            frame = self.live_envelope()
            self.peak = frame[1] if frame is not None else 0.
            self.flap_peak = abs(frame[2]) if frame is not None else 0.
            self.status = 'Peak reset'
            return {'peak': self.peak}
        if key == 'a':
            if not self.release_ready:
                raise RuntimeError(f'Air release unavailable: {self.release_reason}')
            if not self.release_pub.publish(self.Boolean(data=True)):
                raise RuntimeError('Failed to publish the air release')
            self.status = 'Air release requested'
            return {'released': True}
        return None

    def send_wind(self, east):
        if not self.wind_pub.publish(self.Vector(x=east)):
            raise RuntimeError('Failed to publish wind command')
        self.wind = east

    def snapshot(self):
        boards = self.sample()
        frame = self.live_envelope()
        live = {i: row for i, row in boards.items() if self.telemetry.fresh(i)}
        if frame is None or len(live) != 5:
            return None
        return dict(boards=live, envelope=list(frame), fields=list(FIELDS),
                    proxy=self.telemetry.command('status'))

    def close(self):
        self.telemetry.close()
        self.node.unsubscribe('/chainwing/envelope_status')


def bar(value, width, ceiling=1.):
    count = round(width * max(0., min(value / ceiling, 1.)))
    return '#' * count + '-' * (width - count)


def draw(screen, dashboard):
    curses.curs_set(0)
    screen.timeout(83)
    palette = {}
    if curses.has_colors():
        curses.start_color()
        for i, color in enumerate((curses.COLOR_GREEN, curses.COLOR_YELLOW, curses.COLOR_RED), 1):
            curses.init_pair(i, color, curses.COLOR_BLACK)
            palette[i] = curses.color_pair(i)

    def line(row, value, style=0):
        h, w = screen.getmaxyx()
        if row < h - 1 and w > 1:
            screen.addnstr(row, 0, value, w - 1, style)

    while True:
        boards = dashboard.sample()
        c0 = boards.get(0) if dashboard.telemetry.fresh(0) else None
        frame = dashboard.live_envelope()
        screen.erase()
        line(0, f"RSLS CHAINWING      {dashboard.info['spawn'].upper()}   "
                f"{dashboard.info['speed']}x   QGC {dashboard.info['qgc']}")
        mask = c0['mask'] if c0 else 0
        line(2, '  '.join(f'{name} ' + ('ON' if mask & (1 << i) and dashboard.telemetry.fresh(i) else 'OFF') +
                         ('/ARM' if dashboard.telemetry.fresh(i) and boards[i]['armed'] else '/SAFE')
                         for i, name in enumerate(BOARDS)) + f'   mask {mask:02d}',
             palette.get(1 if mask == 31 else 3, 0))
        if c0:
            link1, link2 = ('LOST' if c0['can1_lost'] else 'OK'), ('LOST' if c0['can2_lost'] else 'OK')
            line(3, f"CAN1 {link1:<4} CAN2 {link2:<4}   logical lost {c0['miss_total']} "
                    f"streak {c0['miss_streak']}  rx drops {c0['rx_drops']}",
                 palette.get(3 if 'LOST' in (link1, link2) else 1, 0))
            wd = c0['wd']
            line(4, f"{WATCHDOG[wd]} [{bar(c0['alpha'], 17)}] {c0['alpha']:.2f}    {MODES[c0['mode']]}",
                 palette.get((1, 3, 2)[wd], 0))
            valid, throttle = c0['input_valid'], c0['throttle']
            rc = (f"R {c0['roll']:+.2f} P {c0['pitch']:+.2f} Y {c0['yaw']:+.2f} T {throttle:.3f}"
                  if valid else 'waiting for C0 joystick data')
            cutoff = bool(valid and throttle <= .03)
            line(5, 'RC   ' + rc + ('    HARD CUT 0.0' if cutoff else ''),
                 palette.get(2 if cutoff else 0, 0))
            line(6, f"EKF yaw {math.degrees(c0['yaw_raw']):+.1f} deg   common "
                    f"{math.degrees(c0['yaw_common']):+.1f} deg   clips {c0['clips']} "
                    f"   aero/thr {c0['s_aero']:.2f}/{c0['s_thr']:.2f}")
        else:
            line(3, 'Waiting for C0 telemetry')
        line(7, f"Air release: {dashboard.release_reason}   Wind E {dashboard.wind:.0f} m/s")
        if frame:
            warn = frame[1] >= 1.
            style = palette.get(3 if warn else 2 if frame[1] > .8 else 1, 0)
            if warn and int(time.monotonic() * 3) % 2:
                style |= curses.A_REVERSE
            line(9, f"Envelope {frame[1]:.3f}  peak {dashboard.peak:.3f}  "
                    f"flap {frame[2]:.2f} N.m (peak {dashboard.flap_peak:.2f})  t={frame[0]:.2f}", style)
            for row in range(8):
                cells = []
                for idx in (row, row + 8):
                    val = frame[4 + idx]
                    cells.append(f'{idx+1:02d} [{bar(val, 13)}] {val:5.3f}')
                worst = max(frame[4 + row], frame[12 + row])
                line(10 + row, '   '.join(cells),
                     palette.get(3 if worst >= 1. else 2 if worst > .8 else 1, 0)
                     | (curses.A_REVERSE if worst >= 1. and int(time.monotonic()*3)%2 else 0))
        else:
            line(9, 'Waiting for /chainwing/envelope_status')
        line(19, '[1] CAN1  [2] Lose 2 ticks  [3] Both off  [4] Both 2 s')
        line(20, '[5] E wind 6  [0] Restore + wind off  [r] Clear peaks  [a] Release  [q] Quit')
        line(21, dashboard.status)
        key = screen.getch()
        if key == ord('q'):
            break
        if 0 <= key < 128:
            try:
                dashboard.key(chr(key))
            except (OSError, RuntimeError) as error:
                dashboard.status = str(error)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run-dir', type=Path, required=True)
    parser.add_argument('--self-test', action='store_true')
    args = parser.parse_args()
    os.environ.setdefault('GZ_IP', '127.0.0.1')
    dashboard = Dashboard(args.run_dir)
    try:
        if not args.self_test:
            curses.wrapper(draw, dashboard)
            return
        until = time.monotonic() + 10.
        while time.monotonic() < until:
            result = dashboard.snapshot()
            if result is not None:
                frame = result['envelope']
                print(json.dumps({'boards': len(result['boards']), 'fields': len(FIELDS),
                                  'faces': len(frame[4:20]), 'envelope': frame[1],
                                  'proxy': result['proxy']['mode']}))
                return
            time.sleep(.05)
        raise SystemExit('Timed out waiting for five-board telemetry and the Gazebo envelope')
    finally:
        dashboard.close()


if __name__ == '__main__':
    main()

