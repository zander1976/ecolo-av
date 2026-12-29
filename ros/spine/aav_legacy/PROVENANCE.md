# Provenance

Ported for `ecolo-av` on 2026-11-17: a Rust rewrite of our own Python node and modules
(Ben's code): `ros/spine/aav_legacy_py`'s `legacy_uart_bridge.py`, `legacy_protocol.py`
(the mapping and the uplink parser), `uart_relay.py`, `speed_control.py`,
`uplink_reader.py` and `link_report.py`, at commit `3cd39dc8`. No outside code: nothing new
for `docs/acknowledgements.md` (the smooth stop's idea is Autoware's, already credited
there for `speed_control.py`). The frames are `firmware/spine/crates/legacy-link`'s
(ours), reused, not copied. The Python stayed as the fall-back (`legacy_impl:=python`)
until 15 Dec, and the node itself until 17 Dec (below).

| Part | From the Python |
|---|---|
| `crates/legacy-bridge/src/mapping.rs` | `LegacyMapping`, `to_legacy`, `from_pedals`, `stop_command`, `clamp1` |
| `crates/legacy-bridge/src/relay.rs` | `uart_relay.py`: `Relay`, `programs_locked`; versions, places and refusals are enums |
| `crates/legacy-bridge/src/speed.rs` | `speed_control.py`: `SpeedControl`, `SpeedControlConfig`, `Pedals` |
| `crates/legacy-bridge/src/uplink.rs` | `UplinkParser`, `uplink_reader.py`'s reader and fields, `CAL_STATES`' words |
| `crates/legacy-bridge/src/link.rs` | `link_report.py`: `LinkReport`, `frame_fields` |
| `crates/legacy-node` | `legacy_uart_bridge.py`: the same node name, topics, QoS and parameters; `params.rs` is `aav_watchdog`'s, with whole numbers |
| `gen_vectors.py` | new: the Python modules' answers, for `tests/vectors.rs` |

Changed in `legacy-link` for this: `DriveMode::to_byte` and `ModeSwitch::to_byte` are public.

## Where it differs

| What | Python | Rust |
|---|---|---|
| a calibration request with an unknown mode | its callback raised: the node stopped | logged, dropped |
| port URLs | any pyserial URL | a device, or `socket://host:port` |
| a write that can't finish | blocks (pyserial, no write timeout) | 50 ms, then counted as failed and the port reopened |
| a pseudo-terminal on macOS | pyserial sets its speed | serialport can't: opened with its speed left alone |

**13 Dec 2026 (Ben: "the final cleanup for real"):** moved from `ros/can_bridge/aav_legacy_rs` to `ros/spine/aav_legacy` (the folders by the car's parts), and renamed `aav_legacy_rs` → `aav_legacy` (the Rust node takes the plain name). No code changed.

## encoder_udp (2026-12-17)

Ben, 15 Dec: Python off the car (0.6, item 3). `aav_legacy_py`'s `encoder_udp.py` and the
encoder parts of `legacy_protocol.py` (`encoder_counts`, `metres_per_count`,
`EncoderSpeed`) were ported and then removed (tag `save/legacy-py-2026-12-17`).

| Part | From the Python |
|---|---|
| `crates/legacy-bridge/src/encoder.rs` | the three encoder helpers, and `encoder_udp.py`'s covariances with `aav_description`'s `standstill_covariance`; `test_legacy_protocol.py`'s encoder cases |
| `crates/legacy-node/src/bin/encoder_udp.rs` | `encoder_udp.py`: the node name, parameters, topic, QoS and timers (20 ms read, 100 ms publish) |
| `test/test_encoder_udp_node.py` | new: the process, UDP in, `/vehicle/odom` out |

The same answers; a packet error is logged at most every 5 s, as before.

## aav_legacy_py folded in (2026-12-17, TODO 2b)

Ben, 15 Dec: one path, Python out of the stack. `aav_legacy_py` (ours, Ben's code) was
folded into this package; its Python `legacy_uart_bridge.py` node, `setup.py` and package
files were removed (tag `save/legacy-py-2026-12-17b`).

| Here now | Was | Changed |
|---|---|---|
| `launch/legacy.launch.py` | `aav_legacy_py/launch/` | its package name; the `*_impl` switches went on 29 Dec |
| `config/legacy.yaml` | `aav_legacy_py/config/` | nothing (`steering_sign` as it was) |
| `aav_legacy/*.py` (the yardstick, not installed) | `aav_legacy_py/aav_legacy_py/` | the import name `aav_legacy_py` → `aav_legacy` |
| `test/` (the yardstick's tests, the chain tests) | `aav_legacy_py/test/` | the chain tests run the Rust bridge only |
| `gen_vectors.py` | here | reads the modules beside it; `vectors.json`'s note only |
