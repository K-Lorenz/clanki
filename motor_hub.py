"""Route controller events and commands by serial port."""

from queue import Empty


class BusHub:
    """Manage one worker per adapter from the controller thread."""

    def __init__(self, worker_factory):
        self._worker_factory = worker_factory
        self._workers = {}
        self._retiring = set()

    @property
    def ports(self):
        return tuple(port for port in self._workers if port not in self._retiring)

    @property
    def has_workers(self):
        return bool(self._workers)

    def ensure(self, port):
        if port in self._retiring:
            return False
        if port not in self._workers:
            self._workers[port] = self._worker_factory()
        return True

    def submit(self, port, action, *args):
        worker = self._workers.get(port)
        if worker is None or port in self._retiring:
            return False
        worker.submit(action, *args)
        return True

    def retire(self, port):
        if self.submit(port, "close"):
            self._retiring.add(port)

    def close(self):
        for port in self.ports:
            self.retire(port)

    def drain(self):
        for port, worker in tuple(self._workers.items()):
            while True:
                try:
                    event, args = worker.events.get_nowait()
                except Empty:
                    break
                if port in self._retiring and (event, args) == ("done", ("close", None)):
                    del self._workers[port]
                    self._retiring.remove(port)
                    yield port, event, args
                    break
                yield port, event, args
