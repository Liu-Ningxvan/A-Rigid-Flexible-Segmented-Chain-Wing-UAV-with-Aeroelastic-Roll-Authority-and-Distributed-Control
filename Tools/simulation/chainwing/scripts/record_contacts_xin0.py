"""Xin2 contact recorder. Keep the filename used by earlier runway scripts."""
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "external_deps/ground_takeoff_sim"))
import record_contacts
record_contacts.SCRAPE_TOPICS.update(
    {f'/chainwing/ground/{beam}/scrape':(beam,'') for beam in ('lf1','lf2','rf1','rf2')})
output,ready,option,wheels=sys.argv[1:]
if option != '--wheel-output':
    raise SystemExit('Expected --wheel-output')
record_contacts.main(Path(output),Path(ready),Path(wheels))
