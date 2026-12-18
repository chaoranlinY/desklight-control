"""Offline JSON-lines bridge for the browser smoke test. No serial/network I/O."""
from pathlib import Path
import json
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from test_v3 import Fixture

f = Fixture()
for line in sys.stdin:
    action = json.loads(line)
    if 'cmd' in action:
        result = f.submit(action)
    else:
        if action.get('key'):
            f.lamp.Button().preset()
        if action.get('restart'):
            f.link.offline()
            f.ctl.service(f.now)
            f.online('new-session')
        f.advance(action.get('advance', 2000))
        result = f.ctl.snapshot(f.now)
    print(json.dumps(result), flush=True)
