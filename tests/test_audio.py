"""Local PulseAudio doubles keep automated tests off the user's devices."""

from contextlib import nullcontext
from threading import Event
from time import monotonic
from unittest import TestCase
from unittest.mock import Mock, patch

import numpy as np

from turtlebot_adapter import audio


class AudioTests(TestCase):
    def setUp(self):
        self.sink = Mock()
        patcher = patch.object(audio, "playback", return_value=nullcontext(self.sink))
        patcher.start()
        self.addCleanup(patcher.stop)

    def test_finish_waits_for_drain_and_counts_only_supplied_frames(self):
        draining, released = Event(), Event()

        def drain():
            draining.set()
            released.wait(2)

        self.sink.drain.side_effect = drain
        op = audio.Playback()
        self.addCleanup(op.cancel)
        self.addCleanup(released.set)
        op.append(np.zeros(800, dtype=np.float32))
        op.finish()
        self.assertTrue(draining.wait(1))
        self.assertEqual(op.poll()["status"], "running")
        with self.assertRaises(RuntimeError):
            op.append(np.zeros(1, dtype=np.float32))
        released.set()
        op.worker.join(1)
        self.assertEqual(op.poll(), dict(status="completed", result={}, available_frames=0,
                                         queued_frames=0, rendered_frames=800))

    def test_flush_cancel_and_replacement_are_scoped(self):
        provider = audio.AudioProvider()
        old = provider.start("stream_audio", {})
        old.flush()
        self.sink.flush.assert_called_once()
        current = provider.start("stream_audio", {})
        self.addCleanup(current.cancel)
        old.cancel()
        self.assertEqual(old.poll()["status"], "cancelled")
        self.assertEqual(current.poll()["status"], "running")
        with self.assertRaises(BufferError):
            current.append(np.zeros(audio.CAPACITY + 1, dtype=np.float32))
        clip = provider.start("play_audio", {"samples": np.ones(200, dtype=np.float32)})
        clip.worker.join(1)
        self.assertEqual(current.poll()["status"], "cancelled")
        self.assertEqual(clip.poll()["status"], "completed")

    def test_device_failure_is_reported(self):
        self.sink.write.side_effect = OSError("disconnected")
        op = audio.Playback(np.ones(10, dtype=np.float32))
        op.worker.join(1)
        with self.assertRaisesRegex(RuntimeError, "disconnected"):
            op.poll()

    def test_ordered_cursors_are_independent_and_detect_loss(self):
        mic = audio.Microphone()
        mic.sequence = 20
        for v in (1, 2, 3):
            mic.blocks.append((monotonic(), v))
        self.assertEqual(mic.read_since(None), (20, ()))
        self.assertEqual(mic.read_since(20), (20, ()))
        self.assertEqual(mic.read_since(17), (20, (1, 2, 3)))
        self.assertEqual(mic.read_since(19), (20, (3,)))
        with self.assertRaisesRegex(RuntimeError, "overrun"):
            mic.read_since(16)

    def test_capture_only_while_open_and_reopen_after_failure(self):
        provider = audio.AudioProvider()
        with patch.object(audio, "capture", side_effect=OSError("muted")) as capture:
            provider.describe()
            capture.assert_not_called()
            with self.assertRaisesRegex(RuntimeError, "muted"):
                with provider.open():
                    self.fail()
        source = Mock()

        def read(size):
            provider.mic.stop.wait(.01)
            return bytes(size)

        source.read.side_effect = read
        with patch.object(audio, "capture", return_value=nullcontext(source)):
            with provider.open() as session:
                sample = session.latest("audio.input")[1]
                self.assertEqual(sample.size, audio.BLOCK)
                self.assertFalse(sample.flags.writeable)
                self.assertEqual(session.read_since("audio.input", None)[1], ())
                with self.assertRaisesRegex(RuntimeError, "already in use"):
                    with provider.open():
                        self.fail()
        self.assertFalse(provider.mic.worker.is_alive())
        self.assertFalse(provider.mic.blocks)
