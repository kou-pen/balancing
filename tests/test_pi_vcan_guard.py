#!/usr/bin/env python3
"""vcan結合試験が物理CANや通常の名前空間を開かないための境界試験。"""
import unittest
from test_pi_vcan_integration import validate_links


def link(name, kind=None, up=True):
    return {"ifname": name, "flags": ["UP"] if up else [],
            "linkinfo": {"info_kind": kind}}


class TestVcanGuard(unittest.TestCase):
    def test_isolated_vcan_only(self):
        validate_links([link("lo"), link("vcanbaltest", "vcan")])

    def test_physical_can_rejected(self):
        # vcanと同じ名前を付けた物理CANも許可しない。
        with self.assertRaises(RuntimeError):
            validate_links([link("lo"), link("vcanbaltest", "can")])
        with self.assertRaises(RuntimeError):
            validate_links([link("lo"), link("can0", "can")])

    def test_additional_links_rejected(self):
        for extra in (link("can0", "can"), link("ens33"), link("veth0", "veth")):
            with self.subTest(extra=extra), self.assertRaises(RuntimeError):
                validate_links([link("lo"), link("vcanbaltest", "vcan"), extra])

    def test_down_missing_or_unknown_kind_rejected(self):
        for links in ([link("lo")], [link("lo"), link("vcanbaltest")],
                      [link("lo"), link("vcanbaltest", "vcan", False)],
                      [link("lo", up=False), link("vcanbaltest", "vcan")]):
            with self.subTest(links=links), self.assertRaises(RuntimeError):
                validate_links(links)


if __name__ == "__main__":
    unittest.main(verbosity=2)
