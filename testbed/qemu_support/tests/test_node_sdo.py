import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[3]
QEMU_REPO = ROOT.parent / "zephyr_gartennode_qemu"
sys.path.insert(0, str(QEMU_REPO / "tools"))
sys.path.insert(0, str(ROOT / "testbed/qemu_support"))

from node import WasserverteilerNode  # noqa: E402
from udp_can_protocol import CanFrame, encode  # noqa: E402


class FakeCanPeer:
    def __init__(self, packets):
        self.packets = iter(packets)
        self.sent = []

    def sendto(self, packet, address):
        self.sent.append((packet, address))

    def recvfrom(self, _size):
        return next(self.packets), ("127.0.0.1", 39000)


class WasserverteilerSdoTests(unittest.TestCase):
    def test_unrelated_can_traffic_does_not_retransmit_sdo_request(self):
        index = 0x2109
        subindex = 1
        peer = FakeCanPeer([
            encode(CanFrame(0x70E, 1, 0, b"\0")),
            encode(CanFrame(
                0x58E, 8, 0,
                bytes((0x60, index & 0xFF, index >> 8, subindex, 0, 0, 0, 0)),
            )),
        ])
        node = WasserverteilerNode.__new__(WasserverteilerNode)
        node.can_peer = peer
        node.local_port = 39001
        node.node_id = 14
        node.environment = SimpleNamespace(tick=lambda: None)

        node.download(index, subindex, 1)

        self.assertEqual(len(peer.sent), 1)
        self.assertEqual(peer.sent[0][1], ("127.0.0.1", 39001))


if __name__ == "__main__":
    unittest.main()
