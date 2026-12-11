"""VIGILANCE Python AI worker entry point. Launched and supervised by the Node.js backend.

stdout is the binary protocol channel and must never carry anything else, so Python's text stdout is
redirected to stderr (where the backend treats lines as log output).
"""
import sys

if sys.version_info < (3, 10):
    sys.stderr.write("Python 3.10 or newer is required.\n")
    sys.exit(3)

from config.settings import Settings  # noqa: E402
from communication.worker import Worker  # noqa: E402


def main() -> int:
    protocol_out = sys.stdout.buffer
    protocol_in = sys.stdin.buffer
    sys.stdout = sys.stderr  # stray print() calls can no longer corrupt the protocol stream
    return Worker(protocol_in, protocol_out, Settings.from_env()).run()


if __name__ == "__main__":
    sys.exit(main())
