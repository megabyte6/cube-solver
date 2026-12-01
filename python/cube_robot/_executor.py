"""Internal: the process and pipe layer that talks to the C++ cube executor.

Callers should use cube_robot.api instead. This module implements the Python side of the command protocol (see README.md): starts the executor as a
child process and talks to it over stdin/stdout, one line per message, strict request/response.

    with Executor("build/app/cube_solver", args=["--dry-run"]) as robot:
        robot.ping()
        robot.move("R", "U'")
        moves = robot.solve(state)
"""

from __future__ import annotations

import logging
import os
import queue
import subprocess
import threading
from dataclasses import dataclass
from pathlib import Path
from typing import IO, Iterable, List, Optional, Sequence, Union

__all__ = [
    "DEFAULT_EXECUTABLE",
    "MotorFaultError",
    "Executor",
    "RobotError",
    "RobotException",
    "RobotProcessError",
    "RobotProtocolError",
    "RobotTimeoutError",
    "Timeouts",
]

log = logging.getLogger(__name__)

# Default executable: $CUBE_SOLVER_BIN, else the CMake build output relative to the repo root.
DEFAULT_EXECUTABLE = os.environ.get(
    "CUBE_SOLVER_BIN",
    str(Path(__file__).resolve().parents[2] / "build" / "app" / "cube_solver"),
)

MAX_LINE_LENGTH = 256


class RobotException(Exception):
    """Base class for everything that can go wrong talking to the executor."""


class RobotError(RobotException):
    """The executor replied ``ERR <code> <message>``."""

    def __init__(self, code: str, message: str = ""):
        super().__init__(f"{code}: {message}" if message else code)
        self.code = code
        self.message = message


class MotorFaultError(RobotError):
    """``ERR MOTOR_FAULT``: motors stopped, cube position unknown. The run must be aborted."""


class RobotTimeoutError(RobotException):
    """No reply within the timeout. The child process has been killed."""


class RobotProcessError(RobotException):
    """The executor exited (or its pipes broke) unexpectedly."""

    def __init__(self, message: str, returncode: Optional[int] = None):
        super().__init__(message if returncode is None else f"{message} (exit code {returncode})")
        self.returncode = returncode


class RobotProtocolError(RobotException):
    """The executor sent a line that is not a valid reply."""


@dataclass
class Timeouts:
    """All timeouts in seconds."""

    startup: float = 30.0
    ping: float = 2.0
    move: float = 10.0
    move_per_move: float = 1.0
    solve: float = 120.0
    quit: float = 5.0


_EOF = object()  # queue sentinel: the child's stdout closed


class Executor:
    """Starts the executor and blocks until it reports ``READY``."""

    def __init__(
        self,
        path: Union[str, os.PathLike] = DEFAULT_EXECUTABLE,
        args: Sequence[str] = (),
        timeouts: Optional[Timeouts] = None,
        cwd: Optional[Union[str, os.PathLike]] = None,
    ):
        self.timeouts = timeouts or Timeouts()
        self._closed = False
        self._dead: Optional[RobotException] = None
        self._replies: "queue.Queue[object]" = queue.Queue()

        cmd = [os.fspath(path), *args]
        log.debug("starting %s", cmd)
        try:
            self._proc = subprocess.Popen(
                cmd,
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                cwd=cwd,
                text=True,
                encoding="ascii",
                errors="replace",
                bufsize=1,
            )
        except OSError as e:
            raise RobotProcessError(f"cannot start executor {cmd[0]}: {e}") from e

        self._threads = [
            self._start_thread(self._read_stdout, self._proc.stdout, "robot-stdout"),
            self._start_thread(self._read_stderr, self._proc.stderr, "robot-stderr"),
        ]

        try:
            line = self._read_reply(self.timeouts.startup, "startup (waiting for READY)")
            if line != "READY":
                raise RobotProtocolError(f"expected READY, got {line!r}")
        except BaseException:
            self._kill()
            raise

    # -- public API --------------------------------------------------------------------------

    def ping(self) -> None:
        self._cmd("PING", self.timeouts.ping)

    def move(self, *moves: Union[str, Iterable[str]]) -> None:
        """Run face turns in order, e.g. ``move("R", "U'")`` or ``move(["R", "U'"])``.

        Returns once the motors have fully stopped.
        """
        flat = _flatten(moves)
        if not flat:
            raise ValueError("move() needs at least one move")
        timeout = self.timeouts.move + self.timeouts.move_per_move * len(flat)
        self._cmd("MOVE " + " ".join(flat), timeout)

    def solve(self, state: Union[bytes, bytearray, str]) -> List[str]:
        """Solve the cube and run the solution.

        `state` is the 36-byte color bitmaps (see cube_robot.bitmaps), sent as hex, or a
        54-letter state string (faces U F D B L R). Returns the moves that were run (empty if the cube was
        already solved).
        """
        if isinstance(state, (bytes, bytearray)):
            state = bytes(state).hex()
        reply = self._cmd("SOLVE " + state, self.timeouts.solve)
        return reply.split()

    def close(self) -> None:
        """Send QUIT and wait for the process to exit; kill it if that fails. Idempotent."""
        if self._closed:
            return
        self._closed = True
        try:
            if self._dead is None and self._proc.poll() is None:
                self._cmd("QUIT", self.timeouts.quit)
                self._proc.wait(timeout=self.timeouts.quit)
        except (RobotException, subprocess.TimeoutExpired) as e:
            log.warning("executor did not quit cleanly (%s); killing it", e)
        finally:
            self._kill()

    @property
    def returncode(self) -> Optional[int]:
        return self._proc.poll()

    def __enter__(self) -> "Executor":
        return self

    def __exit__(self, *exc) -> None:
        self.close()

    def __del__(self) -> None:  # last resort; normally close() or the context manager runs
        proc = getattr(self, "_proc", None)
        if proc is not None and proc.poll() is None:
            proc.kill()

    # -- internals -----------------------------------------------------------------------------

    def _cmd(self, line: str, timeout: float) -> str:
        """Send one command and return the payload of its OK reply (text after "OK")."""
        if self._dead is not None:
            raise RobotProcessError(f"executor is no longer running: {self._dead}", self._proc.poll())
        if self._closed and not line.startswith("QUIT"):
            raise RobotProcessError("robot is closed")
        if "\n" in line or len(line) > MAX_LINE_LENGTH:
            raise ValueError(f"invalid command line: {line!r}")

        log.debug("> %s", line)
        try:
            self._proc.stdin.write(line + "\n")
            self._proc.stdin.flush()
        except (BrokenPipeError, OSError, ValueError) as e:
            self._fail(RobotProcessError(f"executor stdin closed while sending {line.split()[0]}",
                                         self._wait_exit()))
            raise self._dead from e

        reply = self._read_reply(timeout, line.split()[0])
        if reply == "OK":
            return ""
        if reply.startswith("OK "):
            return reply[3:]
        if reply.startswith("ERR "):
            code, _, message = reply[4:].partition(" ")
            if code == "MOTOR_FAULT":
                raise MotorFaultError(code, message)
            raise RobotError(code, message)
        raise RobotProtocolError(f"unexpected reply to {line.split()[0]}: {reply!r}")

    def _read_reply(self, timeout: float, what: str) -> str:
        try:
            item = self._replies.get(timeout=timeout)
        except queue.Empty:
            self._kill()
            err = RobotTimeoutError(f"no reply to {what} within {timeout:g} s; executor killed")
            self._fail(err)
            raise err from None
        if item is _EOF:
            err = RobotProcessError(f"executor exited during {what}", self._wait_exit())
            self._fail(err)
            raise err
        assert isinstance(item, str)
        return item

    def _fail(self, err: RobotException) -> None:
        if self._dead is None:
            self._dead = err

    def _wait_exit(self, timeout: float = 2.0) -> Optional[int]:
        try:
            return self._proc.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            return None

    def _kill(self) -> None:
        if self._proc.poll() is None:
            self._proc.kill()
        self._wait_exit()
        try:
            self._proc.stdin.close()
        except (OSError, ValueError):
            pass
        # The readers see EOF once the process is gone; then their pipes can be closed.
        for t in self._threads:
            t.join(timeout=1.0)
        for f in (self._proc.stdout, self._proc.stderr):
            if not any(t.is_alive() for t in self._threads):
                f.close()

    @staticmethod
    def _start_thread(target, stream: IO[str], name: str) -> threading.Thread:
        t = threading.Thread(target=target, args=(stream,), name=name, daemon=True)
        t.start()
        return t

    def _read_stdout(self, stream: IO[str]) -> None:
        try:
            for line in stream:
                line = line.rstrip("\r\n")
                log.debug("< %s", line)
                self._replies.put(line)
        except (OSError, ValueError):
            pass
        finally:
            self._replies.put(_EOF)

    @staticmethod
    def _read_stderr(stream: IO[str]) -> None:
        child_log = logging.getLogger(__name__ + ".executor")
        try:
            for line in stream:
                child_log.info("%s", line.rstrip("\r\n"))
        except (OSError, ValueError):
            pass


def _flatten(moves: Sequence[Union[str, Iterable[str]]]) -> List[str]:
    flat: List[str] = []
    for m in moves:
        if isinstance(m, str):
            flat.extend(m.split())
        else:
            flat.extend(_flatten(list(m)))
    return flat
