import subprocess
import threading
import unittest
from unittest.mock import patch

from hotspot import HotspotMonitor, hotspot_connected


@patch("hotspot.sys.platform", "linux")
class HotspotTests(unittest.TestCase):
    @patch("hotspot.Path.read_text", return_value="up\n")
    @patch("hotspot._output")
    def test_association_uses_exact_ssid_including_unicode(self, output, _read):
        output.return_value = b"Connected to aa:bb:cc:dd:ee:ff (on wlan0)\n\tSSID: B\\xc3\\xbcro: Pi\n"
        self.assertTrue(hotspot_connected("wlan0", "Büro: Pi"))
        self.assertFalse(hotspot_connected("wlan0", "Gast"))
        self.assertTrue(hotspot_connected("wlan0", None))
        output.assert_called_with(["iw", "dev", "wlan0", "link"])

    @patch("hotspot.Path.read_text", return_value="unknown\n")
    @patch("hotspot._output", return_value=b"Not connected.\n")
    def test_unassociated_wifi(self, _output, _read):
        self.assertFalse(hotspot_connected("wlan0", "Clanki"))

    @patch("hotspot.Path.read_text", return_value="down\n")
    @patch("hotspot._output")
    def test_interface_down(self, output, _read):
        self.assertFalse(hotspot_connected("wlan0", "Clanki"))
        output.assert_not_called()

    @patch("hotspot.Path.read_text", side_effect=FileNotFoundError)
    @patch("hotspot.Path.read_bytes", side_effect=[b"Raspberry Pi 5", FileNotFoundError()])
    def test_missing_interface_on_pi_and_on_development_machine(self, _model, _read):
        self.assertFalse(hotspot_connected("wlan0", "Clanki"))
        self.assertIsNone(hotspot_connected("wlan0", "Clanki"))

    @patch("hotspot.Path.read_text", return_value="up\n")
    @patch("hotspot._output", side_effect=[None, b"no:Nachbar\nyes:Clanki: Pi\n"])
    def test_networkmanager_fallback_uses_active_access_point(self, output, _read):
        self.assertTrue(hotspot_connected("wlan1", "Clanki: Pi"))
        self.assertEqual(output.call_args.args[0][-4:], ["ifname", "wlan1", "--rescan", "no"])

    @patch("hotspot.Path.read_text", return_value="unknown\n")
    @patch("hotspot._output")
    def test_networkmanager_disconnected_and_unmanaged(self, output, _read):
        for state, expected in ((b"30 (disconnected)\n", False), (b"10 (unmanaged)\n", None)):
            with self.subTest(state=state):
                output.side_effect = [None, b"no:Nachbar\n", state]
                self.assertIs(hotspot_connected("wlan0", "Clanki"), expected)

    @patch("hotspot.Path.read_text", return_value="up\n")
    @patch("hotspot.subprocess.run", side_effect=[FileNotFoundError(), subprocess.TimeoutExpired("nmcli", 1)])
    def test_missing_commands_and_timeout_are_unknown(self, _run, _read):
        self.assertIsNone(hotspot_connected("wlan0", "Clanki"))

    @patch("hotspot.POLL_SECONDS", 0.001)
    @patch.dict("hotspot.os.environ", {"CLANKI_WIFI_INTERFACE": "wlan1", "CLANKI_HOTSPOT_SSID": "Werkstatt"})
    def test_monitor_rechecks_until_reconnect_and_stops(self):
        readings = iter([False, None, True])
        monitor = HotspotMonitor()
        samples = []
        reconnected = threading.Event()

        def sample(interface, ssid):
            samples.append((interface, ssid, monitor.connected))
            if len(samples) >= 4:
                reconnected.set()
            return next(readings, None)

        with patch("hotspot.hotspot_connected", side_effect=sample):
            with monitor:
                self.assertTrue(reconnected.wait(1))
                self.assertIs(monitor.connected, True)
        self.assertEqual([status for _, _, status in samples[:4]], [None, False, False, True])
        self.assertTrue(all((interface, ssid) == ("wlan1", "Werkstatt") for interface, ssid, _ in samples))
        self.assertIsNone(monitor._thread)


if __name__ == "__main__":
    unittest.main()
