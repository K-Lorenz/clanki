import threading
import unittest
from concurrent.futures import ThreadPoolExecutor
from unittest.mock import Mock, patch

import cv2
import numpy as np

from real_robot import JpegStream, STREAM_FPS, STREAM_WIDTH


class SharedStreamTest(unittest.TestCase):
    def test_viewers_share_one_encoded_frame_and_get_the_next_update(self):
        image = np.zeros((480, 960, 3), dtype=np.uint8)
        render = Mock(return_value=image)
        stream = JpegStream(render, object())
        render.assert_not_called()
        barrier = threading.Barrier(2)

        def watch():
            barrier.wait(timeout=2)
            return stream.frame()

        with patch("real_robot.time.monotonic", return_value=10) as clock:
            with ThreadPoolExecutor(max_workers=2) as pool:
                viewers = [pool.submit(watch) for _ in range(2)]
                first, second = [v.result(timeout=3) for v in viewers]
            self.assertIs(first, second)
            render.assert_called_once()
            header, data = first.split(b"\r\n\r\n", 1)
            self.assertIn(b"Content-Length: %d" % len(data[:-2]), header)
            decoded = cv2.imdecode(np.frombuffer(data[:-2], dtype=np.uint8), cv2.IMREAD_COLOR)
            self.assertEqual(decoded.shape[1], STREAM_WIDTH)
            clock.return_value += 1
            image.fill(255)
            self.assertNotEqual(stream.frame(), first)
            self.assertEqual(render.call_count, 2)

    def test_snapshot_and_legacy_viewers_share_latest_payload_without_history(self):
        image = np.zeros((24, 32, 3), dtype=np.uint8)
        render = Mock(return_value=image)
        stream = JpegStream(render, object())

        with patch("real_robot.time.monotonic", return_value=10.0) as clock:
            snapshot = stream.jpeg()
            legacy = stream.frame()
            self.assertTrue(snapshot.startswith(b"\xff\xd8"))
            self.assertTrue(snapshot.endswith(b"\xff\xd9"))
            head, payload = legacy.split(b"\r\n\r\n", 1)
            self.assertTrue(head.startswith(b"--frame\r\n"))
            self.assertIn(b"Content-Length: %d" % len(snapshot), head)
            self.assertEqual(payload, snapshot + b"\r\n")
            render.assert_called_once()

            clock.return_value += .5 / STREAM_FPS
            image.fill(100)
            self.assertIs(stream.jpeg(), snapshot)
            self.assertIs(stream.frame(), legacy)
            render.assert_called_once()

            # An idle client skips unseen intermediate captures rather than receiving a backlog.
            clock.return_value += 4 / STREAM_FPS
            image.fill(255)
            latest_legacy = stream.frame()
            latest_snapshot = stream.jpeg()
            self.assertIs(stream.jpeg(), latest_snapshot)
            self.assertIs(stream.frame(), latest_legacy)
            self.assertEqual(latest_legacy.split(b"\r\n\r\n", 1)[1], latest_snapshot + b"\r\n")
            decoded = cv2.imdecode(np.frombuffer(latest_snapshot, dtype=np.uint8), cv2.IMREAD_COLOR)
            self.assertTrue(np.all(decoded == 255))
            self.assertEqual(render.call_count, 2)
