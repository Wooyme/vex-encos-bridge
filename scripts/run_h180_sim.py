#!/usr/bin/env python3
"""Supervise the local H180 MuJoCo, Encos DDS and policy processes."""

import argparse
import os
import signal
import subprocess
import sys
import tempfile
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
VEX = ROOT.parent / "vex"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robot", choices=("h180", "h180_head_flex"), default="h180")
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--build", type=Path, default=ROOT / "build")
    parser.add_argument("--domain-id", type=int, default=42)
    parser.add_argument("--mqtt-broker", default="mqtt://localhost:1883")
    parser.add_argument(
        "--duration", type=float, default=0, help="Seconds after startup, 0 runs until interrupted"
    )
    args = parser.parse_args()
    daemon = args.build.resolve() / "vex_encos_dds_daemon"
    if not daemon.is_file():
        parser.error(f"Build the bridge first. Missing {daemon}")
    logs = Path(tempfile.mkdtemp(prefix="vex-h180-"))
    endpoint = logs / "sim.sock"
    print(f"Logs: {logs}", flush=True)
    children = []
    dds = ["--domain-id", str(args.domain_id)]

    def check():
        for name, proc, log in children:
            if proc.poll() is not None:
                raise RuntimeError(f"{name} exited ({proc.returncode}). See {log}")
        if len(children) >= 2 and "FAULT" in children[1][2].read_text(errors="replace"):
            raise RuntimeError(f"Bridge fault. See {children[1][2]}")

    def start(name, cwd, command, ready):
        log = logs / f"{name}.log"
        with log.open("w") as out:
            proc = subprocess.Popen(
                command, cwd=cwd, stdout=out, stderr=subprocess.STDOUT, start_new_session=True
            )
        children.append((name, proc, log))
        deadline = time.monotonic() + 90
        while time.monotonic() < deadline:
            check()
            if ready in log.read_text(errors="replace"):
                print(f"{name} ready", flush=True)
                return
            time.sleep(0.1)
        raise RuntimeError(f"{name} startup timed out. See {log}")

    def interrupt(*_):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, interrupt)
    try:
        start(
            "sim",
            VEX / "vex-sim",
            [
                "uv",
                "run",
                "--frozen",
                "vex-sim",
                "--robot",
                args.robot,
                "--encos-bridge",
                "--sim-socket",
                endpoint,
                *(["--headless"] if args.headless else []),
            ],
            f"Running {args.robot} at",
        )
        start(
            "bridge",
            ROOT,
            [
                daemon,
                "--profile",
                "h180",
                "--control-json",
                ROOT / "data/h180_control.json",
                "--backend",
                "mujoco",
                "--sim-socket",
                endpoint,
                "--no-mlock",
                "--dds-interface",
                "lo",
                *dds,
            ],
            "initial_state=DAMPING",
        )
        start(
            "policy",
            VEX / "vex-policy",
            [
                "uv",
                "run",
                "--frozen",
                "vex-policy",
                "--robot",
                "h180",
                "--interface",
                "lo",
                *dds,
                "--mqtt-broker",
                args.mqtt_broker,
            ],
            "Policy runtime ready",
        )
        print("Send the idle packet and policy commands over MQTT. Ctrl+C stops the stack.", flush=True)
        begin = time.monotonic()
        while not args.duration or time.monotonic() - begin < args.duration:
            check()
            time.sleep(0.25)
        check()
    except KeyboardInterrupt:
        pass
    except (OSError, RuntimeError) as exc:
        print(exc, file=sys.stderr)
        return 1
    finally:
        for _, proc, _ in reversed(children):
            for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
                try:
                    os.killpg(proc.pid, sig)
                    proc.wait(timeout=4)
                    break
                except ProcessLookupError:
                    break
                except subprocess.TimeoutExpired:
                    continue
        endpoint.unlink(missing_ok=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
