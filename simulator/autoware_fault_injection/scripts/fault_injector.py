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
    for value in data.values():
        if isinstance(value, dict) and "ros__parameters" in value:
            return set(value["ros__parameters"].get("event_diag_list", {}).keys())
    return set()


def parse_events(tokens):
    """Parse "EVENT LEVEL [EVENT LEVEL ...]" into a list of (name, level)."""
    if not tokens or len(tokens) % 2:
        raise ValueError("usage: EVENT LEVEL [EVENT LEVEL ...]")
    events = []
    for name, level in zip(tokens[0::2], tokens[1::2]):
        if level not in LEVELS:
            raise ValueError(f"level must be 0 (OK) to 3 (STALE): {level}")
        events.append((name, int(level)))
    return events


def serve(config):
    import rclpy
    from rclpy.qos import DurabilityPolicy
    from rclpy.qos import HistoryPolicy
    from rclpy.qos import QoSProfile
    from rclpy.qos import ReliabilityPolicy
    from tier4_simulation_msgs.msg import FaultInjectionEvent
    from tier4_simulation_msgs.msg import SimulationEvents

    known = load_event_names(config) if config else None

    rclpy.init()
    node = rclpy.create_node("fault_injector")
    # Same QoS as the subscription of the fault injection node (reliable, volatile, keep last 10).
    qos = QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=10,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
    )
    pub = node.create_publisher(SimulationEvents, topic(), qos)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

    path = sock_path()
    if os.path.exists(path):
        try:
            with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as client:
                client.connect(path)
            print(f"already running: {path}", file=sys.stderr)
            return 1
        except OSError:
            os.unlink(path)  # The socket of a server that died.
    server = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    server.bind(path)
    os.chmod(path, 0o600)
    server.listen(8)
    event_list = f"{len(known)} events in {config}" if known is not None else "not checked"
    print(
        f"[{time.strftime('%T')}] started: domain {domain()}, topic {topic()}, "
        f"socket {path}, event names {event_list}",
        flush=True,
    )

    try:
        while True:
            conn, _ = server.accept()
            with conn:
                request = conn.recv(65536).decode().split()
                if not request:
                    continue
                if request[0] == "ping":
                    reply = f"OK subscribers {pub.get_subscription_count()}"
                elif request[0] == "stop":
                    conn.sendall(b"OK stop\n")
                    break
                else:
                    try:
                        events = parse_events(request)
                        unknown = [n for n, _ in events if known is not None and n not in known]
                        if unknown:
                            raise ValueError(f"not in event_diag_list: {' '.join(unknown)}")
                        if pub.get_subscription_count() == 0:
                            raise ValueError(f"no subscriber of {topic()}")
                        msg = SimulationEvents()
                        msg.stamp = node.get_clock().now().to_msg()
                        msg.fault_injection_events = [
                            FaultInjectionEvent(name=n, level=lv) for n, lv in events
                        ]
                        pub.publish(msg)
                        reply = "OK " + " ".join(f"{n}={lv}" for n, lv in events)
                    except ValueError as e:
                        reply = f"NG {e}"
                if request[0] != "ping":
                    print(f"[{time.strftime('%T')}] {' '.join(request)} -> {reply}", flush=True)
                conn.sendall((reply + "\n").encode())
    except KeyboardInterrupt:
        pass
    finally:
        server.close()
        if os.path.exists(path):
            os.unlink(path)
        # The spin thread keeps the process alive after rclpy shuts down, so exit right away.
        os._exit(0)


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


def start(config, wait_sec=5.0):
    """Start the server in the background unless it runs, and wait until it has a subscriber."""
    reply = request("ping")
    if reply.startswith(NOT_RUNNING):
        if "AMENT_PREFIX_PATH" not in os.environ:
            return "NG source the setup.bash of your workspace first"
        command = [sys.executable, os.path.abspath(__file__), "serve"]
        if config:
            command += ["--config", config]
        with open(log_path(), "a") as log:
            subprocess.Popen(
                command,
                stdin=subprocess.DEVNULL,
                stdout=log,
                stderr=log,
                start_new_session=True,
            )
    end = time.time() + wait_sec
    while True:
        reply = request("ping")
        if reply.startswith("OK") and not reply.endswith(" 0"):
            return reply
        if time.time() > end:
            if reply.startswith("NG"):
                return f"NG failed to start (see {log_path()})"
            return reply  # Running, but no subscriber yet.
        time.sleep(0.1)


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    sub = parser.add_subparsers(dest="cmd", required=True)
    config_help = "parameter file of the fault injection node, to check event names"
    for name in ("serve", "start"):
        sub.add_parser(name).add_argument(
            "--config", default=os.environ.get("FAULT_INJECTOR_CONFIG"), help=config_help
        )
    send = sub.add_parser("send")
    send.add_argument("tokens", nargs="+", metavar="EVENT LEVEL")
    send.add_argument("--config", default=os.environ.get("FAULT_INJECTOR_CONFIG"), help=config_help)
    sub.add_parser("ping")
    sub.add_parser("stop")
    args = parser.parse_args()

    if args.cmd == "serve":
        return serve(args.config)
    if args.cmd == "send":
        try:
            parse_events(args.tokens)
        except ValueError as e:
            print(f"NG {e}")
            return 2
        reply = request(" ".join(args.tokens))
        if reply.startswith(NOT_RUNNING):
            started = start(args.config)
            if started.startswith("NG"):
                print(started)
                return 1
            print(f"fault_injector: {started}", file=sys.stderr)
            reply = request(" ".join(args.tokens))
    elif args.cmd == "start":
        reply = start(args.config)
    else:
        reply = request(args.cmd)
    print(reply)
    return 0 if reply.startswith("OK") else 1


if __name__ == "__main__":
    sys.exit(main())
