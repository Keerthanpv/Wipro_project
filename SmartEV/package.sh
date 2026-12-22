#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")"
DIST="dist"
ZIP_FILE="$DIST/SmartEV-submission.zip"
STAGE_ROOT="$(mktemp -d)"
STAGE="$STAGE_ROOT/SmartEV-submission"
ZIP_PATH="$STAGE_ROOT/SmartEV-submission.zip"
OUTPUT_ZIP="$PWD/$ZIP_FILE"
trap 'rm -rf "$STAGE_ROOT"' EXIT
rm -f "$ZIP_FILE"
rm -rf "$DIST/SmartEV-submission"
mkdir -p "$DIST" "$STAGE/include" "$STAGE/src" "$STAGE/tests" "$STAGE/logs" "$STAGE/ui"

cp Makefile README.md REPORT.md VIVA.md run.sh scenario.conf package.sh "$STAGE/"
cp include/smartev.h "$STAGE/include/"
cp src/main.c src/smartev.c "$STAGE/src/"
cp tests/smoke_test.sh tests/telemetry_test.sh tests/live_control_test.sh tests/bridge_live_test.sh tests/invalid_scenario.conf tests/reachable_scenario.conf tests/unreachable_scenario.conf tests/priority_conflict.conf "$STAGE/tests/"
cp logs/smartev.log logs/gps.csv logs/telemetry.jsonl "$STAGE/logs/"
cp ui/index.html ui/styles.css ui/mission.css ui/app.js ui/bridge_server.py ui/start_ui.sh ui/start_ui.ps1 "$STAGE/ui/"
chmod +x "$STAGE/run.sh" "$STAGE/tests/smoke_test.sh" "$STAGE/tests/telemetry_test.sh" "$STAGE/tests/live_control_test.sh" "$STAGE/tests/bridge_live_test.sh" "$STAGE/ui/start_ui.sh"

if command -v zip >/dev/null; then
  (cd "$STAGE_ROOT" && zip -qr "$ZIP_PATH" "$(basename "$STAGE")")
elif command -v python3 >/dev/null; then
  python3 - "$STAGE_ROOT" "$ZIP_PATH" <<'PY'
import os
import stat
import sys
import zipfile

root, output = sys.argv[1:]
folder = os.path.basename(os.path.join(root, "SmartEV-submission"))
with zipfile.ZipFile(output, "w", compression=zipfile.ZIP_DEFLATED) as archive:
    for current, directories, files in os.walk(os.path.join(root, folder)):
        for name in directories + files:
            path = os.path.join(current, name)
            relative = os.path.relpath(path, root)
            info = zipfile.ZipInfo.from_file(path, relative)
            mode = stat.S_IMODE(os.stat(path).st_mode)
            info.external_attr = ((stat.S_IFDIR if os.path.isdir(path) else stat.S_IFREG) | mode) << 16
            if os.path.isdir(path):
                info.filename += "/"
                archive.writestr(info, b"")
            else:
                with open(path, "rb") as stream:
                    archive.writestr(info, stream.read())
PY
elif command -v jar >/dev/null; then
  (cd "$STAGE_ROOT" && jar --create --file "$ZIP_PATH" "$(basename "$STAGE")")
else
  echo "zip or jar is required to create the submission archive." >&2
  exit 1
fi
cp "$ZIP_PATH" "$OUTPUT_ZIP"
echo "Created $ZIP_FILE with final logs only; bin/ and historical logs are excluded."
