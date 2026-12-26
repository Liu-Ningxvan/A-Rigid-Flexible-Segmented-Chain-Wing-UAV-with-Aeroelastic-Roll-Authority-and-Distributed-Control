"""Check the packaged Xin2 world, model, plugin and contact recorder as a unit."""
import ctypes
from hashlib import sha256
import json
import math
from pathlib import Path
import sys
from xml.etree import ElementTree

ROOT = Path(__file__).resolve().parents[1]
ASSETS = ROOT / 'assets'


def check(ok, message):
    if not ok:
        raise RuntimeError(message)


def verify(lib):
    spec = json.loads((ROOT / 'plant.json').read_text())
    stance = json.loads((ROOT / 'runway-stance.json').read_text())
    table = ROOT / spec['runtime_model']
    check(sha256(table.read_bytes()).hexdigest() == spec['runtime_model_sha256'], 'CFD header digest')
    world = ElementTree.parse(ASSETS / 'worlds/xin0_payload_2.sdf').find('world')
    check(world.get('name') == 'chainwing_ground_takeoff', 'world name')
    check(world.findtext('include/uri') == 'model://xin0_legacy_payload_2', 'model URI')
    check(world.findtext('include/name') == 'chainwing_5seg', 'model instance')
    check(float(world.findtext('physics/max_step_size')) == .000125, 'physics step')
    model = ElementTree.parse(ASSETS / 'models/xin0_legacy_payload_2/model.sdf').find('model')
    plugin = model.find("plugin[@name='xin0::LegacyGround']")
    check(plugin is not None and plugin.get('filename') == lib.name, 'SDF plugin filename')
    ctypes.CDLL(str(lib))  # immediate dynamic symbol resolution, no simulation or device I/O
    check(int(plugin.findtext('payload_kg')) == spec['payload_kg'] == 2, 'payload')
    check(float(plugin.findtext('air_speed')) == spec['params']['RSLS_V_NOM_NEW'] == 15, 'air seed')
    meshes = {u.text for u in model.iter('uri')}
    for uri in meshes:
        path = ASSETS / 'models' / uri.removeprefix('model://')
        check(uri.startswith('model://') and path.is_file() and path.stat().st_size > 0, uri)
    check(len(meshes) == 19, 'airframe and control surface meshes')
    check(len([j for j in model.findall('joint') if j.get('name').startswith('servo_')]) == 10, 'servos')
    links = {l.get('name'): l for l in model.findall('link')}
    wheels = [n for n in links if n.startswith('ground_') and n.endswith('_wheel')]
    check(len(wheels) == stance['wheel_count'] == 15, 'wheel count')
    angles = stance['body_roll_pitch_deg']
    check(len(angles) == 9, 'five panels and four connectors')
    for name, target in angles.items():
        pose = list(map(float, links[name].findtext('pose').split()))
        for rad, deg in zip(pose[3:5], target, strict=True):
            check(abs(math.degrees(rad) - deg) < 1e-8 and deg == 0, f'initial attitude {name}')
    topics = [t.text for t in model.iter('topic')]
    panels = ('c0', 'f1', 'f2', 'r1', 'r2')
    imu = {f'/model/chainwing_{p}/imu' for p in panels}
    check(imu == {t for t in topics if t.endswith('/imu')}, 'board IMUs')
    sys.path.insert(0, str(ROOT / 'external_deps/ground_takeoff_sim'))
    from record_contacts import WHEEL_TOPICS, SCRAPE_TOPICS
    check(set(WHEEL_TOPICS) == {t for t in topics if '/wheel/' in t}, 'wheel witnesses')
    expected = set(SCRAPE_TOPICS) | {f'/chainwing/ground/{p}/scrape' for p in ('lf1','lf2','rf1','rf2')}
    check(expected == {t for t in topics if t.endswith('/scrape')}, 'scrape witnesses')
    print('Loaded', lib.name, 'with 19 meshes, 5 IMUs, 10 servos, 15 wheels, 7 wheel and 9 scrape topics')


if __name__ == '__main__':
    verify(Path(sys.argv[1]).resolve(strict=True))
