"""Run the mock sonar: python -m sonar3d_mock [--http-port 8002]"""

import argparse
import ctypes
import logging
import signal

import uvicorn

from .api import create_app


class _Server(uvicorn.Server):
    def handle_exit(self, sig, frame):
        # Ctrl-C reaches us twice under ros2 launch (terminal + launch forwarding); uvicorn
        # would treat the second as "force quit" and skip a clean shutdown.
        if self.should_exit and sig == signal.SIGINT:
            return
        super().handle_exit(sig, frame)


def exit_with_parent():
    """Get SIGTERM when the process that started us dies (a crashed ros2 launch, a closed
    terminal), so this process shuts down cleanly instead of lingering in the background."""
    try:
        ctypes.CDLL('libc.so.6', use_errno=True).prctl(1, signal.SIGTERM)  # 1 = PR_SET_PDEATHSIG
    except (OSError, AttributeError):
        pass  # not Linux: nothing to do


def main():
    exit_with_parent()
    parser = argparse.ArgumentParser(description="Mock Water Linked Sonar 3D-15")
    parser.add_argument("--host", default="0.0.0.0", help="interface for the HTTP API")
    parser.add_argument("--http-port", type=int, default=8002,
                        help="HTTP API port (the real sonar uses 80; 8000/8001 are the other mocks)")
    parser.add_argument("--serial", default="0x00000000", help="chip id to report")
    parser.add_argument("--version", default="1.7.0",
                        help="firmware version to report (wlsonar needs 1.5.1+, mode/status 1.7.0+)")
    args, _ = parser.parse_known_args()  # tolerate --ros-args when started by ros2 launch

    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(name)s: %(message)s")
    server = _Server(uvicorn.Config(create_app(serial=args.serial, version=args.version),
                                    host=args.host, port=args.http_port))
    try:
        server.run()
    except KeyboardInterrupt:  # uvicorn re-raises the Ctrl-C it handled; it already shut down
        pass


if __name__ == "__main__":
    main()
