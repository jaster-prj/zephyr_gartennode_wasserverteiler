# Wasserverteiler QEMU valve devices

The Wasserverteiler creates two instances of
`gartennode-wasserverteiler-valve`: `home_supply` and `cistern_supply`.
Each instance owns one valve's angle, travel timing, magnet positions, and
single Hall output. Relay GPIO snapshots are forwarded as that valve's
`relay-open` and `relay-close` inputs; QEMU advances the valve and drives its
Hall GPIO.

Both instances receive the unchanged `node-configuration` JSON. The bridge
maps its per-valve settings (initial angle, magnet positions, Hall pin and
polarity, tolerance, and travel time) onto device properties.

The device also accepts `ERROR-configuration` as a JSON object keyed by relay
ID (`relay1` through `relay4`). A relay may be `"none"`, `"stays_open"`, or
`"stays_closed"`; the selected defect overrides that relay's GPIO command.
Each valve instance receives the complete error object and applies the two
relay entries mapped to it.

Build QEMU with `GARTENNODE_QEMU_DEVICE_DIR` set to this directory. The
installer registers the QOM source and its `object-add` QAPI type.
