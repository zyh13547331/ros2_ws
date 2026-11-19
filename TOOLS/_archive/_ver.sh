#!/usr/bin/env bash
set +e
python3 - <<'PY'
import websockets, sys
print('websockets', websockets.__version__, 'python', sys.version.split()[0])
PY
python3 -m pip --version 2>&1 | head -1
