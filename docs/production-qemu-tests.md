# Production firmware tests under GartenNode QEMU

See the [Wasserverteiler QEMU and native-sim setup diagram](wasserverteiler-qemu-test-environment.svg)
for the current input/output interfaces and supported simulation ranges.

The production acceptance tests live in `testbed/qemu_tests` and run the
GartenNode-target firmware image. They cover sensor readback and position
validation, retained valve position and explicit invalidation, valve/relay
actuation including failed-movement feedback, and touch input.

Build the production image in the Zephyr development container. Mount the
private signing key at the workspace location expected by the app; do not
commit the key:

```sh
docker run --rm \
  -v "$PWD:/workspace/application" \
  -v /path/to/gartennode.pem:/workspace/bootloader/mcuboot/gartennode.pem:ro \
  -w /workspace ghcr.io/jaster-prj/devcontainer-zephyr:latest \
  /opt/venv/bin/west build -b gartennode application \
    --build-dir application/build/gartennode-qemu-prod
```

Run only the production tests:

```sh
QEMU_SYSTEM_ARM=../zephyr_gartennode_qemu/build/qemu-system-arm \
GARTENNODE_FIRMWARE="$PWD/build/gartennode-qemu-prod/zephyr/zephyr.elf" \
python3 -m unittest discover -s testbed/qemu_tests \
  -p 'test_production*.py' -v
```

The default CANopen node ID is 14 and the default production boot-vector offset
is `0x10400`. The QEMU GPIO `input-state` property is used to drive external
input levels through the GPIO peripheral model.
