#!/usr/bin/env bash
set -euo pipefail

qemu_source="${1:?usage: install-qemu-device.sh QEMU_SOURCE_DIR}"
script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
device_source="$script_dir/wasserverteiler_valve.c"
model_dir="$script_dir/../valve_model"
device_target="$qemu_source/backends/gartennode_wasserverteiler_valve.c"
model_target="$qemu_source/backends/gartennode_valve_model.c"
model_header_target="$qemu_source/backends/valve_model.h"
meson_file="$qemu_source/backends/meson.build"
qom_schema="$qemu_source/qapi/qom.json"

[[ -f "$qemu_source/meson.build" && -f "$meson_file" && -f "$qom_schema" ]] || {
  echo "Not a QEMU source tree: $qemu_source" >&2
  exit 1
}

cp "$device_source" "$device_target"
cp "$model_dir/valve_model.c" "$model_target"
cp "$model_dir/valve_model.h" "$model_header_target"
for source in gartennode_valve_model.c gartennode_wasserverteiler_valve.c; do
  if ! grep -q "$source" "$meson_file"; then
    sed -i "/^), numa])/a system_ss.add(files('$source'))" "$meson_file"
  fi
done

python3 - "$qom_schema" <<'PY'
from pathlib import Path
import sys

path = Path(sys.argv[1])
text = path.read_text(encoding="utf-8")
if "'gartennode-wasserverteiler-valve'," not in text:
    marker = "    'filter-buffer',"
    if marker not in text:
        raise SystemExit(f"QEMU ObjectType enum layout not recognized: {path}")
    text = text.replace(
        marker, "    'gartennode-wasserverteiler-valve',\n" + marker, 1
    )
if "'gartennode-wasserverteiler-valve':" not in text:
    marker = "      'filter-buffer':"
    if marker not in text:
        raise SystemExit(f"QEMU QOM schema layout not recognized: {path}")
    text = text.replace(
        marker,
        "      'gartennode-wasserverteiler-valve': "
        "'GartenNodeWasserverteilerValveProperties',\n" + marker,
        1,
    )
marker = "##\n# @ObjectOptions:"
definition = """##
# @GartenNodeWasserverteilerValveProperties:
#
# Configuration for one Wasserverteiler valve behavior object.
#
# @node-configuration: JSON node configuration forwarded to this valve
#     instance.
##
{ 'struct': 'GartenNodeWasserverteilerValveProperties',
  'data': {
      '*node-configuration': 'str'
  } }

##
# @GartenNodePressureSensorProperties:
#
# Configuration for a GartenNode pressure sensor model.
#
# @node-configuration: JSON node configuration forwarded to the sensor
##
{ 'struct': 'GartenNodePressureSensorProperties',
  'data': {
      '*node-configuration': 'str'
  } }

##
# @GartenNodePoolmoduleBehaviorProperties:
#
# Configuration for the GartenNode pool module behavior model.
#
# @node-configuration: JSON node configuration forwarded to the model
##
{ 'struct': 'GartenNodePoolmoduleBehaviorProperties',
  'data': {
      '*node-configuration': 'str'
  } }

##
# @GartenNodeIOModulRelayBankProperties:
#
# Configuration for a GartenNode I/O module relay bank.
#
# @error-configuration: JSON relay fault configuration
##
{ 'struct': 'GartenNodeIOModulRelayBankProperties',
  'data': {
      '*error-configuration': 'str'
  } }

##
# @GartenNodeRelaismodulRelayBankProperties:
#
# Configuration for a GartenNode relay module relay bank.
#
# @error-configuration: JSON relay fault configuration
##
{ 'struct': 'GartenNodeRelaismodulRelayBankProperties',
  'data': {
      '*error-configuration': 'str'
  } }

"""
if marker not in text:
    raise SystemExit(f"QEMU ObjectOptions marker not found: {path}")
begin = text.find("##\n# @GartenNodeWasserverteilerValveProperties:")
if begin >= 0:
    end = text.index(marker, begin)
    text = text[:begin] + definition + text[end:]
else:
    text = text.replace(marker, definition + marker, 1)
path.write_text(text, encoding="utf-8")
PY
