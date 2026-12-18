#!/usr/bin/env python3

# Copyright 2026 TIER IV, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Send fault injection events with low latency.

A resident server keeps one rclpy node with a publisher of SimulationEvents alive, and takes
events over a Unix socket. Its publisher is already matched with the fault injection node, so an
event is published within milliseconds. The client does not import rclpy and creates no DDS
participant, so it returns at once and causes no discovery traffic.

  fault_injector.py start [--config FILE]           # start the server in the background
  fault_injector.py send EVENT LEVEL [EVENT LEVEL ...] [--config FILE]
                                                    # send events (starts the server if needed)
  fault_injector.py ping                            # show whether the server runs
  fault_injector.py stop                            # stop the server
  fault_injector.py serve [--config FILE]           # run the server in the foreground

EVENT is a key of event_diag_list of the fault injection node, and LEVEL is the level of the
diagnostic status to inject: 0 (OK, that is, recover), 1 (WARN), 2 (ERROR) or 3 (STALE).

With --config (a parameter file of the fault injection node), the server rejects event names that
are not in its event_diag_list. Without it, the server sends any name.

Environment variables:
  ROS_DOMAIN_ID           One server runs per user and domain.
  FAULT_INJECTOR_CONFIG   Default of --config.
  FAULT_INJECTOR_TOPIC    Topic to publish to (default: /simulation/events).
  FAULT_INJECTOR_SOCK     Socket path (default: /tmp/fault_injector_<user>_d<domain>.sock).
"""

import argparse
import getpass
import os
import socket
import subprocess
import sys
import threading
import time

DEFAULT_TOPIC = "/simulation/events"
LEVELS = ("0", "1", "2", "3")
NOT_RUNNING = "NG server is not running"


def domain():
    return os.environ.get("ROS_DOMAIN_ID", "0")


def sock_path():
    return os.environ.get(
        "FAULT_INJECTOR_SOCK", f"/tmp/fault_injector_{getpass.getuser()}_d{domain()}.sock"
    )


def log_path():
    return f"/tmp/fault_injector_{getpass.getuser()}_d{domain()}.log"


def topic():
    return os.environ.get("FAULT_INJECTOR_TOPIC", DEFAULT_TOPIC)


def load_event_names(path):
    """Return the keys of event_diag_list in a parameter file of the fault injection node."""
    import yaml

    with open(path) as f:
        data = yaml.safe_load(f)
    params = [
        v["ros__parameters"]
        for v in data.values()
        if isinstance(v, dict) and "ros__parameters" in v
    ]
    return set(params[0].get("event_diag_list", {})) if params else set()


def parse_events(tokens):
    """Parse "EVENT LEVEL [EVENT LEVEL ...]" into a list of (name, level)."""
    if not tokens or len(tokens) % 2:
        raise ValueError("usage: EVENT LEVEL [EVENT LEVEL ...]")
    invalid = [level for level in tokens[1::2] if level not in LEVELS]
    if invalid:
        raise ValueError(f"level must be 0 (OK) to 3 (STALE): {' '.join(invalid)}")
    return [(name, int(level)) for name, level in zip(tokens[0::2], tokens[1::2])]


def is_server_alive(path):
    try:
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as client:
            client.connect(path)
        return True
    except OSError:
        return False


def bind_socket(path):
    """Listen on the Unix socket, removing the socket of a server that died."""
    if os.path.exists(path) and is_server_alive(path):
        raise RuntimeError(f"already running: {path}")
    if os.path.exists(path):
        os.unlink(path)
    server = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    server.bind(path)
    os.chmod(path, 0o600)
    server.listen(8)
    return server


class Server:
    """Publish the events that clients send over the Unix socket."""

    def __init__(self, config):
        import rclpy
        from rclpy.qos import DurabilityPolicy
        from rclpy.qos import HistoryPolicy
        from rclpy.qos import QoSProfile
        from rclpy.qos import ReliabilityPolicy
        from tier4_simulation_msgs.msg import FaultInjectionEvent
        from tier4_simulation_msgs.msg import SimulationEvents

        self.event_type = FaultInjectionEvent
        self.message_type = SimulationEvents
        self.known = load_event_names(config) if config else None
        self.path = sock_path()
        self.server = bind_socket(self.path)
        self.running = True

        rclpy.init()
        self.node = rclpy.create_node("fault_injector")
        # Same QoS as the subscription of the fault injection node (reliable, volatile, keep last 10).
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.pub = self.node.create_publisher(SimulationEvents, topic(), qos)
        threading.Thread(target=rclpy.spin, args=(self.node,), daemon=True).start()

        event_list = f"{len(self.known)} events in {config}" if config else "not checked"
        self.log(
            f"started: domain {domain()}, topic {topic()}, socket {self.path}, "
            f"event names {event_list}"
        )

    @staticmethod
    def log(text):
        print(f"[{time.strftime('%T')}] {text}", flush=True)

    def ping(self, _tokens):
        return f"OK subscribers {self.pub.get_subscription_count()}"

    def stop(self, _tokens):
        self.running = False
        return "OK stop"

    def check_events(self, events):
        unknown = [name for name, _ in events if self.known is not None and name not in self.known]
        if unknown:
            raise ValueError(f"not in event_diag_list: {' '.join(unknown)}")
        if self.pub.get_subscription_count() == 0:
            raise ValueError(f"no subscriber of {topic()}")

    def inject(self, tokens):
        events = parse_events(tokens)
        self.check_events(events)
        msg = self.message_type()
        msg.stamp = self.node.get_clock().now().to_msg()
        msg.fault_injection_events = [self.event_type(name=n, level=lv) for n, lv in events]
        self.pub.publish(msg)
        return "OK " + " ".join(f"{n}={lv}" for n, lv in events)

    def reply_to(self, tokens):
        handler = {"ping": self.ping, "stop": self.stop}.get(tokens[0], self.inject)
        try:
            return handler(tokens)
        except ValueError as e:
            return f"NG {e}"

    def serve_one(self, conn):
        with conn:
            tokens = conn.recv(65536).decode().split()
            if not tokens:
                return
            reply = self.reply_to(tokens)
            if tokens[0] != "ping":
                self.log(f"{' '.join(tokens)} -> {reply}")
            conn.sendall((reply + "\n").encode())

    def run(self):
        try:
            while self.running:
                conn, _ = self.server.accept()
                self.serve_one(conn)
        except KeyboardInterrupt:
            pass
        finally:
            self.close()

    def close(self):
        self.server.close()
        if os.path.exists(self.path):
            os.unlink(self.path)
        # The spin thread keeps the process alive after rclpy shuts down, so exit right away.
        os._exit(0)


def serve(config):
    try:
        server = Server(config)
    except RuntimeError as e:
        print(e, file=sys.stderr)
        return 1
    server.run()
    return 0


def request(text):
    """Send a request to the server and return its reply."""
    try:
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as client:
            client.settimeout(3.0)
            client.connect(sock_path())
            client.sendall(text.encode())
            return client.recv(65536).decode().strip()
    except (FileNotFoundError, ConnectionRefusedError):
        return f"{NOT_RUNNING} ({sock_path()})"
    except socket.timeout:
        return "NG server does not respond"


def spawn_server(config):
    """Start the server in the background. Return an error message, or None on success."""
    if "AMENT_PREFIX_PATH" not in os.environ:
        return "NG source the setup.bash of your workspace first"
    command = [sys.executable, os.path.abspath(__file__), "serve"]
    command += ["--config", config] if config else []
    with open(log_path(), "a") as log:
        subprocess.Popen(
            command, stdin=subprocess.DEVNULL, stdout=log, stderr=log, start_new_session=True
        )
    return None


def has_subscriber(reply):
    return reply.startswith("OK") and not reply.endswith(" 0")


def wait_for_subscriber(wait_sec):
    """Wait until the server sees a subscriber, and return its last reply to ping."""
    end = time.time() + wait_sec
    reply = request("ping")
    while not has_subscriber(reply) and time.time() < end:
        time.sleep(0.1)
        reply = request("ping")
    if reply.startswith("NG"):
        return f"NG failed to start (see {log_path()})"
    return reply  # When it has no subscriber yet, the reply says so.


def start(config, wait_sec=5.0):
    """Start the server in the background unless it runs, and wait until it has a subscriber."""
    if request("ping").startswith(NOT_RUNNING):
        error = spawn_server(config)
        if error:
            return error
    return wait_for_subscriber(wait_sec)


def send(args):
    """Send events, starting the server first if it does not run."""
    try:
        parse_events(args.tokens)
    except ValueError as e:
        return f"NG {e}"
    text = " ".join(args.tokens)
    reply = request(text)
    if not reply.startswith(NOT_RUNNING):
        return reply
    started = start(args.config)
    if started.startswith("NG"):
        return started
    print(f"fault_injector: {started}", file=sys.stderr)
    return request(text)


COMMANDS = {
    "send": send,
    "start": lambda args: start(args.config),
    "ping": lambda args: request("ping"),
    "stop": lambda args: request("stop"),
}


def build_parser():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    sub = parser.add_subparsers(dest="cmd", required=True)
    commands = {name: sub.add_parser(name) for name in ("serve", "start", "send", "ping", "stop")}
    commands["send"].add_argument("tokens", nargs="+", metavar="EVENT LEVEL")
    for name in ("serve", "start", "send"):
        commands[name].add_argument(
            "--config",
            default=os.environ.get("FAULT_INJECTOR_CONFIG"),
            help="parameter file of the fault injection node, to check event names",
        )
    return parser


def main():
    args = build_parser().parse_args()
    if args.cmd == "serve":
        return serve(args.config)
    reply = COMMANDS[args.cmd](args)
    print(reply)
    return 0 if reply.startswith("OK") else 1


if __name__ == "__main__":
    sys.exit(main())
