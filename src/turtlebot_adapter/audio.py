"""System audio for the TurtleBot service, using PulseAudio (including WSLg)."""

from collections import deque
from contextlib import contextmanager
from threading import Condition, Event, Lock, Thread
from time import monotonic

import numpy as np

from behavior_adapter import schemas

from .provider import ROBOT

RATE = 24000
BLOCK = RATE // 50  # 20 ms of float32 mono
CAPACITY = 5 * RATE


def capture():
    from pasimple import PA_SAMPLE_FLOAT32LE, PA_STREAM_RECORD, PaSimple

    return PaSimple(PA_STREAM_RECORD, PA_SAMPLE_FLOAT32LE, 1, RATE,
                    app_name="TurtleBot microphone", fragsize=BLOCK * 4)


def playback():
    from pasimple import PA_SAMPLE_FLOAT32LE, PA_STREAM_PLAYBACK, PaSimple

    return PaSimple(PA_STREAM_PLAYBACK, PA_SAMPLE_FLOAT32LE, 1, RATE,
                    app_name="TurtleBot speaker", tlength=BLOCK * 4 * 4, prebuf=4)


class Microphone:
    def __init__(self):
        self.lock = Lock()
        self.blocks = deque(maxlen=50)
        self.sequence = 0
        self.error = None
        self.first = Event()
        self.stop = Event()
        self.worker = Thread(target=self.record, name="turtlebot-mic", daemon=True)

    def record(self):
        try:
            with capture() as source:
                while not self.stop.is_set():
                    samples = np.frombuffer(source.read(BLOCK * 4), dtype="<f4")
                    samples = np.clip(samples, -1, 1)
                    samples.flags.writeable = False
                    with self.lock:
                        self.sequence += 1
                        self.blocks.append((monotonic(), samples))
                    self.first.set()
        except Exception as exc:
            self.error = exc
            self.first.set()

    def latest(self):
        if self.error:
            raise RuntimeError(f"Microphone failed: {self.error}") from self.error
        if not self.blocks or monotonic() - self.blocks[-1][0] > 1:
            raise RuntimeError("No recent microphone samples")
        return self.blocks[-1]

    def read_since(self, cursor):
        with self.lock:
            self.latest()
            if cursor is None:
                return self.sequence, ()
            if type(cursor) is not int or not 0 <= cursor <= self.sequence:
                raise ValueError("Invalid microphone cursor")
            count = self.sequence - cursor
            if count > len(self.blocks):
                raise RuntimeError("Microphone buffer overrun")
            return self.sequence, tuple(block for _, block in list(self.blocks)[-count:]) if count else ()

    def close(self):
        self.stop.set()
        self.worker.join(2)
        if self.worker.is_alive():
            raise TimeoutError("Microphone did not close")
        with self.lock:
            self.blocks.clear()


class Playback:
    """One writer thread owns all blocking PulseAudio calls, including flush and drain."""

    def __init__(self, samples=None):
        self.condition = Condition()
        self.queue = deque()
        self.queued = self.rendered = 0
        self.sealed = samples is not None
        self.stopping = self.flushing = False
        self.error = None
        self.status = "running"
        if samples is not None:
            self.enqueue(samples)
        self.worker = Thread(target=self.run, name="turtlebot-speaker", daemon=True)
        self.worker.start()

    def enqueue(self, samples):
        for index in range(0, len(samples), BLOCK):
            self.queue.append(samples[index:index + BLOCK].tobytes())
        self.queued += len(samples)

    def check_open(self):
        if self.error:
            raise RuntimeError(f"Speaker failed: {self.error}") from self.error
        if self.sealed or self.stopping or self.status != "running":
            raise RuntimeError("No active audio stream")

    def append(self, samples):
        schemas.validate_samples(samples)
        with self.condition:
            self.check_open()
            if self.queued + len(samples) > CAPACITY:
                raise BufferError("Speaker buffer full")
            self.enqueue(samples)
            self.condition.notify_all()

    def finish(self):
        with self.condition:
            self.check_open()
            self.sealed = True
            self.condition.notify_all()

    def flush(self):
        with self.condition:
            self.check_open()
            self.queue.clear()
            self.flushing = True
            self.condition.notify_all()
            if not self.condition.wait_for(lambda: not self.flushing or self.error, timeout=2):
                raise TimeoutError("Speaker flush unconfirmed")
            self.check_open()

    def run(self):
        try:
            with playback() as sink:
                while True:
                    with self.condition:
                        self.condition.wait_for(lambda: self.stopping or self.flushing or self.queue or self.sealed)
                        stop, flush = self.stopping, self.flushing
                        chunk = self.queue.popleft() if self.queue and not (stop or flush) else None
                    if stop or flush:
                        sink.flush()
                        with self.condition:
                            self.queued = sum(map(len, self.queue)) // 4
                            self.flushing = False
                            self.condition.notify_all()
                        if stop:
                            break
                    elif chunk is not None:
                        sink.write(chunk)
                        with self.condition:
                            self.queued -= len(chunk) // 4
                            self.rendered += len(chunk) // 4
                    else:
                        sink.drain()
                        break
            with self.condition:
                self.status = "cancelled" if stop else "completed"
        except Exception as exc:
            with self.condition:
                self.error = exc
                self.condition.notify_all()

    def poll(self):
        with self.condition:
            if self.error:
                raise RuntimeError(f"Speaker failed: {self.error}") from self.error
            return {
                "status": self.status, "result": {},
                "queued_frames": self.queued, "rendered_frames": self.rendered,
                "available_frames": 0 if self.sealed or self.stopping else CAPACITY - self.queued,
            }

    def cancel(self):
        with self.condition:
            self.stopping = True
            self.queue.clear()
            self.condition.notify_all()
        self.worker.join(2)
        if self.worker.is_alive():
            raise TimeoutError("Speaker stop unconfirmed")


class AudioProvider:
    def __init__(self):
        self.lock = Lock()
        self.mic = self.output = None

    def describe(self):
        write = {"claims": {"audio.output": "write"}, "sample_rate": RATE}
        return {
            "version": 1, "robot_id": ROBOT, "provider": "laptop",
            "resources": ["audio.input", "audio.output"],
            "streams": {
                "audio.input": {"output": schemas.MONO_F32, "claims": {"audio.input": "read"},
                                "sample_rate": RATE, "ordered": True},
            },
            "operations": {
                "play_audio": {**write, "input": schemas.MONO_F32, "output": schemas.EMPTY},
                "stream_audio": {**write, "input": schemas.EMPTY, "output": schemas.AUDIO_STREAM,
                                 "drainable": True},
            },
        }

    @contextmanager
    def open(self):
        if not self.lock.acquire(blocking=False):
            raise RuntimeError("Laptop audio is already in use")
        try:
            if self.mic and self.mic.worker.is_alive():
                raise RuntimeError("Previous microphone session is still closing")
            self.mic = Microphone()
            self.mic.worker.start()
            try:
                if not self.mic.first.wait(5):
                    raise TimeoutError("No microphone samples. Check the PulseAudio input.")
                self.mic.latest()
                yield self
            finally:
                try:
                    self.mic.close()
                finally:
                    if self.output:
                        self.output.cancel()
        finally:
            self.lock.release()

    def latest(self, stream):
        if stream != "audio.input":
            raise KeyError(stream)
        with self.mic.lock:
            return self.mic.latest()

    def read_since(self, stream, cursor):
        if stream != "audio.input":
            raise KeyError(stream)
        return self.mic.read_since(cursor)

    def start(self, name, arguments):
        if name == "play_audio" and arguments.keys() == {"samples"}:
            samples = arguments["samples"]
            schemas.validate_samples(samples)
        elif name == "stream_audio" and not arguments:
            samples = None
        else:
            raise ValueError(f"Invalid audio operation {name}")
        if self.output:
            self.output.cancel()
        self.output = Playback(samples)
        return self.output
