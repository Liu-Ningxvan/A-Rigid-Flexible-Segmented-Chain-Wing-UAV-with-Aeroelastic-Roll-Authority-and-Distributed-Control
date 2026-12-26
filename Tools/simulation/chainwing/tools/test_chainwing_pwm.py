#!/usr/bin/env python3
"""Exercise 40099 board defaults on the host, without a parameter server or hardware."""
from pathlib import Path
import re,sys,subprocess
root=Path(__file__).resolve().parents[1]
if not __debug__:
    raise SystemExit("PWM checks require Python assertions. Remove -O / PYTHONOPTIMIZE.")
board=root.parents[2]/'boards/cuav/7-nano'
source=board/'init/rc.board_defaults'
timer_file=board/'src/timer_config.cpp'
if not timer_file.is_file():
    raise SystemExit('Missing CUAV 7-Nano timer source')
timers=timer_file.read_text()
assert re.findall(r'initIOTimer\(Timer::Timer(\d+)',timers)[:2]==['5','4']
assert re.findall(r'initIOTimerChannel\(io_timers, \{Timer::Timer(\d+), Timer::Channel(\d+)',timers)[:6]==list(zip("555544","432123"))
stub=r"""
set -eu
declare -A val=([SYS_AUTOSTART]=$2 [RSLS_BOARD_ID]=$3 [SYS_HITL]=$4)
if [[ $5 != unset ]];then val[PWM_MAIN_TIM0]=$5;fi
safety_button() { :; }
param() {
 case "$1" in
   compare) [[ ${val[$2]:-0} == "$3" ]] ;;
   greater) (( ${val[$2]:-0} > $3 )) ;;
   set-default) if [[ -z ${val[$2]+x} ]]; then val[$2]=$3; fi ;;
   set) val[$2]=$3 ;;
   *) exit 97 ;;
 esac
}
source "$1"
for a in PWM_MAIN_TIM0 PWM_MAIN_TIM1 PWM_LEVEL_CONT PWM_MAIN_FUNC1 PWM_MAIN_FUNC2 PWM_MAIN_FUNC3 PWM_MAIN_FUNC4 PWM_MAIN_FUNC5 PWM_MAIN_FUNC6; do
 printf '%s ' "${val[$a]:-0}"
done
"""
extra = [Path(s) for s in sys.argv[1:]]
built = root/'build-7-nano/etc/init.d/rc.board_defaults'
if not extra and built.is_file():
    extra.append(built)
for f in (source, *extra):
    text=f.read_text()
    for key,value in [('PWM_MAIN_TIM0',333),('PWM_MAIN_TIM1',400),('PWM_LEVEL_CONT',1)]:
        assert re.findall(r'^\s*param set-default '+key+r' (\d+)\s*$',text,flags=re.M)==[str(value)],(f,key)
    def run(auto,i,hitl,old):
        return tuple(map(int,subprocess.check_output(['bash','-c',stub,'test',str(f),str(auto),str(i),str(hitl),str(old)]).split()))
    for i,name in enumerate(('C0','F1','F2','R1','R2')):
        for hitl in (0,1):
            for old,expect in [('unset',333),(50,333),(333,333),(200,200)]:
                assert run(40099,i,hitl,old)==(expect,400,1,201,202,0,0,101,0 if i else 102),(f,i,hitl,old)
    assert run(0,0,0,50)==(50,0,0,0,0,0,0,0,0)
    print(f'{f}  41/41 (40 board scenarios + 1 other-airframe isolation)')
print('Timer source verified: TIM5 CH4/3/2/1 M1-M4, TIM4 CH2/3 M5-M6.')
print('Defaults verified: 333/400 Hz, PWM_LEVEL_CONT=1.')
