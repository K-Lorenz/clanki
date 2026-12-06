from queue import Queue
import unittest

from motor_hub import BusHub


class FakeWorker:
    def __init__(self):
        self.commands = []
        self.events = Queue()

    def submit(self, action, *args):
        self.commands.append((action, args))


class BusHubTests(unittest.TestCase):
    def setUp(self):
        self.workers = []

        def create_worker():
            worker = FakeWorker()
            self.workers.append(worker)
            return worker

        self.hub = BusHub(create_worker)

    def test_routes_the_same_motor_id_on_two_adapters(self):
        self.assertTrue(self.hub.ensure("COM7"))
        self.assertTrue(self.hub.ensure("COM9"))
        self.assertTrue(self.hub.ensure("COM7"))
        self.assertEqual(self.hub.ports, ("COM7", "COM9"))
        self.assertFalse(self.hub.submit("COM8", "stop", 1))
        self.assertTrue(self.hub.submit("COM7", "move", 1, "degrees", 5))
        self.assertTrue(self.hub.submit("COM9", "stop", 1))

        front, rear = self.workers
        self.assertEqual(front.commands, [("move", (1, "degrees", 5))])
        self.assertEqual(rear.commands, [("stop", (1,))])
        front.events.put(("active", ({1},)))
        rear.events.put(("done", ("stop", 1)))
        self.assertEqual(list(self.hub.drain()), [
            ("COM7", "active", ({1},)),
            ("COM9", "done", ("stop", 1)),
        ])

    def test_retiring_port_can_reopen_only_after_close_is_observed(self):
        self.hub.ensure("COM7")
        self.hub.ensure("COM9")
        front, rear = self.workers
        self.hub.retire("COM7")
        self.hub.retire("COM7")

        self.assertTrue(self.hub.has_workers)
        self.assertEqual(self.hub.ports, ("COM9",))
        self.assertFalse(self.hub.ensure("COM7"))
        self.assertFalse(self.hub.submit("COM7", "move", 1))
        self.assertTrue(self.hub.submit("COM9", "stop", 1))
        self.assertEqual(front.commands, [("close", ())])
        self.assertEqual(rear.commands, [("stop", (1,))])

        front.events.put(("error", ("close failed", None)))
        self.assertEqual(list(self.hub.drain()), [("COM7", "error", ("close failed", None))])
        self.assertFalse(self.hub.ensure("COM7"))
        front.events.put(("done", ("close", None)))
        self.assertEqual(list(self.hub.drain()), [("COM7", "done", ("close", None))])
        self.assertTrue(self.hub.ensure("COM7"))
        self.assertEqual(len(self.workers), 3)
        self.assertEqual(self.hub.ports, ("COM9", "COM7"))

    def test_close_retires_each_worker_once_and_waits_for_all_close_events(self):
        self.hub.ensure("COM7")
        self.hub.ensure("COM9")
        self.hub.close()
        self.hub.close()
        self.assertEqual(self.hub.ports, ())
        self.assertTrue(self.hub.has_workers)

        for index, port in enumerate(("COM7", "COM9")):
            worker = self.workers[index]
            self.assertEqual(worker.commands, [("close", ())])
            worker.events.put(("done", ("close", None)))
            self.assertEqual(list(self.hub.drain()), [(port, "done", ("close", None))])
            self.assertEqual(self.hub.has_workers, index == 0)
