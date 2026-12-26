#!/usr/bin/env python3
"""Configure either supported PX4 target from the flat, version-pinned source tree.

CMake uses a thin view inside -B. All flight sources are links to the checkout.
Only build metadata is adapted there. NuttX needs a private writable work area.
"""
import argparse
import os
from pathlib import Path
import shutil
import subprocess
import sys

sys.dont_write_bytecode = True
from verify_px4_sources import LOCK, MAIN, PX, ROOT, inspect_sources  # noqa: E402

NUTTX = 'platforms/nuttx/NuttX'
OPTICAL = 'vendor/PX4-OpticalFlow'
CDR = 'vendor/Micro-CDR'
NANO = 'cuav_7-nano_default'
SITL = 'px4_sitl_default'


def write_changed(path, text):
    if path.is_symlink():
        raise SystemExit(f'Unexpected link at {path}')
    if not path.exists() or path.read_text() != text:
        temp = path.with_suffix(path.suffix + '.tmp')
        temp.write_text(text)
        temp.replace(path)


def build_metadata(tag):
    """Target only the Git/download sections of PX4 v1.16. Fail on changed anchors."""
    files = {}

    def replace(path, first, following, text):
        src = (PX / path).read_text()
        start = src.index(first)
        end = src.index(following, start + len(first))
        files[Path(path)] = src[:start] + text + '\n' + src[end:]

    replace('CMakeLists.txt', 'execute_process(\n\tCOMMAND git describe', 'message(STATUS "PX4_GIT_TAG:',
            f'set(PX4_GIT_TAG "{tag}")\n')
    replace('cmake/px4_git.cmake', '\texecute_process(\n\t\tCOMMAND Tools/check_submodules.sh', 'endfunction()',
            '''    if(NOT IS_DIRECTORY "${PX4_SOURCE_DIR}/${REL_PATH}")
        message(FATAL_ERROR "Missing vendored source: ${REL_PATH}")
    endif()
    add_custom_target(${TARGET})''')
    replace('src/lib/version/CMakeLists.txt', '# check if px4 source is a git repo', 'add_library(git_ver INTERFACE)',
            '''configure_file(${CMAKE_CURRENT_SOURCE_DIR}/chainwing_version.h
               ${CMAKE_CURRENT_BINARY_DIR}/build_git_version.h COPYONLY)
add_custom_target(ver_gen ALL)
''')
    revision = LOCK['repos'][MAIN]['sha']
    mav = LOCK['repos']['src/modules/mavlink/mavlink']['sha']
    nuttx = LOCK['repos'][NUTTX + '/nuttx']['sha']
    files[Path('src/lib/version/chainwing_version.h')] = f'''// Source revision from Tools/simulation/chainwing/vendor/px4_sources.json.
#pragma once
#define PX4_GIT_VERSION_STR "{revision}"
#define PX4_GIT_VERSION_BINARY 0x{revision[:16]}
#define PX4_GIT_TAG_STR "{tag}"
#define PX4_GIT_BRANCH_NAME "{LOCK['branch']}"
#define PX4_GIT_OEM_VERSION_STR ""
// [Chainwing Xin2] 与同一个清单中的固件分支一致，不能将本地验证包误标为 main。
#define PX4_GIT_TAG_OR_BRANCH_NAME "{LOCK['branch']}"
#define MAVLINK_LIB_GIT_VERSION_STR "{mav}"
#define MAVLINK_LIB_GIT_VERSION_BINARY 0x{mav[:16]}
#define NUTTX_GIT_VERSION_STR "{nuttx}"
#define NUTTX_GIT_VERSION_BINARY 0x{nuttx[:16]}
#define NUTTX_GIT_TAG_STR "v{LOCK['nuttx_version']}"
'''
    replace('Tools/px_mkfw.py', 'if args.git_identity != None:', 'if args.parameter_xml != None:',
            f"if args.git_identity != None:\n\tdesc['git_identity'] = '{tag}'\n\tdesc['git_hash'] = '{revision}'")
    replace('msg/CMakeLists.txt', '\t# Make sure that CycloneDDS has been checkout out',
            '\t# CycloneDDS-tools', '\t# CycloneDDS is part of the pinned source distribution.')
    replace('src/modules/uxrce_dds_client/Micro-XRCE-DDS-Client/cmake/SuperBuild.cmake',
            '        GIT_REPOSITORY\n            https://github.com/eProsima/Micro-CDR.git',
            '        PREFIX', f'        SOURCE_DIR "{ROOT / CDR}"')
    replace('src/modules/simulation/gz_plugins/optical_flow/optical_flow.cmake',
            '        GIT_REPOSITORY https://github.com/PX4/PX4-OpticalFlow.git',
            '        PREFIX', f'        SOURCE_DIR "{ROOT / OPTICAL}"')
    return files


def prepare_view(view, target, files):
    # Split only paths with a build-specific file or a directory modified by the RTOS build.
    writable = set()
    if target == NANO:
        writable.update(Path(NUTTX) / d for d in ('nuttx', 'apps'))
        writable.add(Path('boards/cuav/7-nano/nuttx-config'))
    split = {p for f in [*files, *writable] for p in f.parents}
    # PX4 configures IDE files in its source directory. Keep them local to -B.
    split.update(map(Path, ('.vscode', 'Tools', 'Tools/simulation')))
    # Never link the build directory back into its own source view.
    omit = {Path('build'), ROOT.relative_to(PX)}
    # The optional PX4 GTest configuration generates commands next to its templates.
    test_scripts = Path('posix-configs/SITL/init/test')
    split.update([test_scripts, *test_scripts.parents])
    for folder in sorted(split):
        here = view / folder
        if here.is_symlink():
            raise SystemExit(f'Use an empty build directory, found {here}')
        here.mkdir(exist_ok=True, parents=True)
        for source in (PX / folder).iterdir():
            rel, dest = source.relative_to(PX), here / source.name
            if rel in omit or rel in split or rel in files or source.name in ('.git', '__pycache__'):
                continue
            if folder == Path('.vscode') and source.name in ('c_cpp_properties.json', 'launch.json'):
                continue
            if folder == test_scripts and source.name.endswith('_generated'):
                continue
            if rel in writable:
                if dest.is_symlink():
                    raise SystemExit(f'Unsafe writable target: {dest}')
                # Preserve source times for incremental NuttX builds. No generated
                # file is copied back into the repository.
                subprocess.run(['rsync', '-a', '--exclude=.git', str(source) + '/', str(dest) + '/'],
                               check=True)
            elif not dest.is_symlink():
                dest.symlink_to(source)
            elif dest.readlink() != source:
                raise SystemExit(f'Build directory was moved. Reconfigure in an empty directory: {view}')
    for rel, text in files.items():
        write_changed(view / rel, text)
    if target == NANO:
        nuttx = view / NUTTX / 'nuttx'
        revision = LOCK['repos'][NUTTX + '/nuttx']['sha']
        subprocess.run(['bash', 'tools/version.sh', '-v', LOCK['nuttx_version'],
                        '-b', revision[:10], '.version'], cwd=nuttx, check=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('-B', type=Path, required=True, help='out-of-tree CMake build directory')
    parser.add_argument('--config', choices=[NANO, SITL], required=True)
    args = parser.parse_args()
    build = args.B.resolve()
    view = build / 'px4-source'
    # The two local output locations are ignored by Git and omitted from the view.
    local_output = (PX / 'build' in build.parents or
                    (build.parent == ROOT and build.name.startswith('build-')))
    if (view.is_symlink() or build == PX or build in PX.parents or
            (PX in build.parents and not local_output)):
        parser.error('Choose build/<target>, a chainwing/build-* directory or an external path.')
    if any(c.isspace() for c in str(build) + str(ROOT)):
        parser.error('PX4 requires workspace and build paths without whitespace.')
    if (build / 'CMakeCache.txt').is_file() and not (view / 'CMakeLists.txt').exists():
        parser.error('CMake cache belongs to another layout. Use a fresh directory.')
    marker = build / '.chainwing-target'
    if view.exists() and not marker.is_file():
        parser.error('Build view already exists without a marker. Choose an empty directory.')
    if marker.exists() and marker.read_text() != args.config:
        parser.error('Use a separate directory for each board.')
    build.mkdir(parents=True, exist_ok=True)
    write_changed(marker, args.config)
    os.environ.update(GIT_SUBMODULES_ARE_EVIL='1', PYTHONDONTWRITEBYTECODE='1')
    changed = inspect_sources()
    if changed:
        print('Modified source trees, using a dirty tag:', *changed, file=sys.stderr)
    tag = LOCK['tag'] + ('-dirty' if changed else '')
    prepare_view(view, args.config, build_metadata(tag))
    cmd = ['cmake', '-S', view, '-B', build, '-G', 'Ninja', '-DCONFIG=' + args.config]
    if args.config == SITL:
        cmd.append('-DEXTERNAL_MODULES_LOCATION=' + str(ROOT / 'modules-sim'))
    subprocess.run(cmd, check=True)


if __name__ == '__main__':
    main()
