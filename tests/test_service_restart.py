import json
import threading
import unittest
from contextlib import closing
from http.client import HTTPConnection
from types import SimpleNamespace
from unittest.mock import Mock, patch

from brain import Brain
from real_robot import ARMCAL, serve
from robot import FakeRobot


CONFIRMED = b'{"confirm":true}'


class ServiceRestartTests(unittest.TestCase):
    def setUp(self):
        self.robot = FakeRobot()
        self.brain = Brain(self.robot)

    def start_server(self, **kwargs):
        server = serve(self.robot, 0, host="::1", brain=self.brain, **kwargs)
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        return server

    def request(self, server, method="POST", path="/restart", body=CONFIRMED, mime="application/json"):
        headers = {"Content-Type": mime} if mime is not None else {}
        with closing(HTTPConnection("::1", server.server_port, timeout=3)) as connection:
            connection.request(method, path, body, headers)
            with connection.getresponse() as response:
                return response.status, json.load(response)

    def test_acknowledges_post_before_restart_finishes_and_deduplicates(self):
        entered = threading.Event()
        proceed = threading.Event()

        def delayed_restart():
            entered.set()
            proceed.wait(10)

        restart = Mock(side_effect=delayed_restart)
        server = self.start_server(restart=restart)
        try:
            status, body = self.request(server)
            self.assertEqual(status, 200)
            self.assertIs(body["ok"], True)
            self.assertIsInstance(body["message"], str)
            self.assertTrue(body["message"])
            self.assertTrue(entered.wait(2), "Bestätigter Neustart hat den Callback nicht erreicht")
            status, body = self.request(server)
            self.assertEqual(status, 409)
            self.assertTrue(body["error"])
            restart.assert_called_once_with()
        finally:
            proceed.set()

    def test_only_accepts_explicit_json_confirmation(self):
        restart = Mock()
        server = self.start_server(restart=restart)
        for mime, data in (
            (None, CONFIRMED), ("text/plain", CONFIRMED),
            ("application/x-www-form-urlencoded", b"confirm=true"),
            ("application/json", b""), ("application/json", b"{"), ("application/json", b"[]"),
            ("application/json", b"{}"), ("application/json", b'{"confirm":false}'),
            ("application/json", b'{"confirm":1}'), ("application/json", b'{"confirm":"true"}'),
            ("application/json", b'{"confirm":true,"force":true}'),
        ):
            with self.subTest(mime=mime, data=data):
                status, body = self.request(server, body=data, mime=mime)
                self.assertIn(status, (400, 415))
                self.assertTrue(body["error"])
        restart.assert_not_called()

    def test_refuses_active_or_unsafe_robot_states(self):
        restart = Mock()
        server = self.start_server(restart=restart)
        for target, name, value in (
            (self.brain, "state", "FOLLOW"),
            (self.robot, "base", SimpleNamespace(moving=True)),
            (self.robot, "busy", lambda: True),
            (self.robot, "arm", "holding"),
            (self.robot, "holding", "pliers"),
            (self.robot, "manual_grip", True),
        ):
            with self.subTest(name=name), patch.object(target, name, value, create=True):
                status, body = self.request(server)
                self.assertEqual(status, 409)
                self.assertTrue(body["error"])

        with patch.dict(ARMCAL, loose=True):
            status, body = self.request(server)
            self.assertEqual(status, 409)
            self.assertTrue(body["error"])

        self.brain.q.put(("come", None))
        try:
            status, body = self.request(server)
            self.assertEqual(status, 409)
            self.assertTrue(body["error"])
        finally:
            self.brain.q.get_nowait()

        restart.assert_not_called()

    def test_unmanaged_server_rejects_restart(self):
        status, body = self.request(self.start_server())
        self.assertEqual(status, 503)
        self.assertTrue(body["error"])

    def test_status_id_is_stable_until_a_new_server(self):
        first = self.start_server()
        second = self.start_server()

        def instance(server):
            status, body = self.request(server, "GET", "/status", None)
            self.assertEqual(status, 200)
            self.assertIsInstance(body["instance"], str)
            self.assertTrue(body["instance"])
            return body["instance"]

        first_id = instance(first)
        self.assertEqual(instance(first), first_id)
        self.assertNotEqual(instance(second), first_id)


if __name__ == "__main__":
    unittest.main()
