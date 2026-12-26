#!/usr/bin/env python3
"""Inspect the CUAV 7-Nano image and all available Xin2 build metadata."""
import json
from pathlib import Path
import re
import subprocess

ROOT = Path(__file__).resolve().parents[1]
BUILD = ROOT / 'build-7-nano'
ELF = BUILD / 'cuav_7-nano_default.elf'
FLASH = 1920 * 1024  # Application region in the board linker script.
REMOVED = {
    'RSLS_V_NOM_X1', 'RSLS_Q_MIN_X1', 'RSLS_Q_MAX_X1', 'RSLS_X1_LIFT_HI',
    'RSLS_MTR_DIFF_K', 'RSLS_T2_LIMIT', 'RSLS_FY_YAW_GAIN',
}
OLD = re.compile(r'(?:xin1::(?:Controller|data::|reference::)|Xin1Data|Xin1Reference|ProfileXin1|profiles::Xin1\b)')


def require(value, message):
    if not value:
        raise SystemExit(message)


def check_metadata(folder):
    expected = json.loads((ROOT / 'plant.json').read_text())['params']
    metadata = json.loads((folder / 'parameters.json').read_text())
    rows = {p['name']: p for p in metadata['parameters']}
    arch = rows['RSLS_ARCH_MODE']
    require((arch['default'], arch['min'], arch['max']) == (2, 1, 2), 'Invalid architecture range')
    require([v['value'] for v in arch['values']] == [1, 2], 'Unexpected architecture choices')
    require(not REMOVED.intersection(rows), 'Obsolete parameter found in ' + folder.name)
    for key, value in expected.items():
        require(key in rows and abs(rows[key]['default'] - value) < 1.e-6, f'Default mismatch for {key}')
    print(f'{folder.name} default=2 modes=[1,2] retired parameters=0/{len(REMOVED)} '
          f'manifest defaults={len(expected)}/{len(expected)}')


def check_identity():
    manifest = json.loads((ROOT / 'vendor/px4_sources.json').read_text())
    commit = manifest['repos']['.']['sha']
    image = json.loads(ELF.with_suffix('.px4').read_text())
    require(image['git_hash'] == commit and image['git_identity'] == manifest['tag'],
            'Packaged image does not have the pinned Xin2 release identity.')
    for folder in (BUILD, ROOT / 'build-sitl'):
        if folder != BUILD and not (folder / 'parameters.json').exists():
            continue
        header = (folder / 'src/lib/version/build_git_version.h').read_text()
        require(f'#define PX4_GIT_VERSION_STR "{commit}"' in header and
                f'#define PX4_GIT_TAG_STR "{manifest["tag"]}"' in header,
                f'Wrong PX4 identity in {folder.name}')
        print(f"{folder.name} PX4 {manifest['tag']} {commit}")


def main():
    require(ELF.is_file(), 'Build cuav_7-nano_default in build-7-nano first.')
    check_identity()
    size = subprocess.check_output(['arm-none-eabi-size', ELF], text=True)
    text, data, bss = map(int, size.splitlines()[-1].split()[:3])
    print(size.strip())
    print(f'Flash text+data={text + data}/{FLASH} B ({100 * (text + data) / FLASH:.4f}%), '
          f'size data+bss={data + bss} B')
    require(text + data <= FLASH, 'Application region exceeded')
    nm = subprocess.check_output(['arm-none-eabi-nm', '-C', '-S', ELF], text=True)
    bad = [row for row in nm.splitlines() if OLD.search(row)]
    require(not bad, 'Obsolete symbols found\n' + '\n'.join(bad[:8]))
    for suffix, length in [('X', 20 * 27 * 27), ('U', 20 * 16 * 27), ('D', 2 * 16 * 27)]:
        name = 'rsls::profiles::Xin2' + suffix
        found = [row for row in nm.splitlines() if row.endswith(' ' + name)]
        require(len(found) == 1 and int(found[0].split()[1], 16) == 4 * length, 'Unexpected ' + name)
        print(found[0])
    require('xin1::YawFreeDecoder::update(' in nm, 'Shared decoder missing')
    print('Retired controller/data symbols=0, shared YawFreeDecoder present')
    check_metadata(BUILD)
    if (ROOT / 'build-sitl/parameters.json').is_file():
        check_metadata(ROOT / 'build-sitl')


if __name__ == '__main__':
    main()
