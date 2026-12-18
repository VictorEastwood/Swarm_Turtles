#!/usr/bin/env python3
"""Configure or check all SocketCAN interfaces in one ROS parameter file."""

import argparse
from dataclasses import dataclass
import json
from pathlib import Path
import re
import subprocess
import sys

import yaml


@dataclass(frozen=True)
class Channel:
    name: str
    mode: str
    bitrate: int
    dbitrate: int
    restart_ms: int
    tx_frame: str
    brs: bool

    def commands(self):
        base = ["ip", "link", "set", "dev", self.name]
        options = ["type", "can", "bitrate", str(self.bitrate)]
        if self.mode == "CANFD":
            options += ["dbitrate", str(self.dbitrate), "fd", "on"]
        else:
            options += ["fd", "off"]
        options += ["restart-ms", str(self.restart_ms)]
        return [base + ["down"], base + options, base + ["up"]]


def load_channels(params, override=None):
    """Keep the physical override separate from the YAML channel key."""
    if "can_interfaces" in params and "can_interface" in params:
        raise ValueError("choose either can_interfaces or legacy can_interface")
    names = params.get("can_interfaces", [params.get("can_interface", "can0")])
    if not isinstance(names, list) or not names:
        raise ValueError("can_interfaces must be a nonempty list")
    if override and len(names) != 1:
        raise ValueError("--interface requires a single channel")

    result = {}
    for name in names:
        for key in (name, override or name):
            if not re.fullmatch(r"[A-Za-z0-9_][A-Za-z0-9_-]{0,14}", key):
                raise ValueError(f"invalid channel name: {key}")
        if name in result:
            raise ValueError(f"duplicate channel: {name}")
        prefix = f"can_config.{name}."
        mode = params.get(prefix + "mode", "CAN")
        tx = params.get(prefix + "tx_frame", mode)
        bitrate = params.get(prefix + "bitrate", 1_000_000)
        dbitrate = params.get(prefix + "dbitrate", 0)
        restart = params.get(prefix + "restart_ms", 100)
        brs = params.get(prefix + "brs", False)
        if mode not in ("CAN", "CANFD") or tx not in ("CAN", mode):
            raise ValueError(f"{name}: invalid mode/tx_frame")
        if type(brs) is not bool or not all(
            type(n) is int and 0 <= n <= 2_147_483_647 for n in (bitrate, dbitrate, restart)
        ):
            raise ValueError(f"{name}: invalid timing or brs type")
        if not bitrate or (mode == "CANFD" and dbitrate < bitrate):
            raise ValueError(f"{name}: invalid bitrate or missing/invalid FD dbitrate")
        result[name] = Channel(override or name, mode, bitrate, dbitrate, restart,
                               tx, tx == "CANFD" and brs)

    for key in params:
        if key.startswith("can_config."):
            parts = key.split(".")
            options = ("mode", "bitrate", "dbitrate", "brs", "tx_frame", "restart_ms")
            if len(parts) != 3 or parts[1] not in result or parts[2] not in options:
                raise ValueError(f"unknown CAN setting: {key}")

    ids, masters, motors = set(), set(), set()
    for motor in params.get("motors", []):
        prefix = f"motor_config.{motor}."
        channel = params.get(prefix + "channel", names[0] if len(names) == 1 else None)
        cid, mid = params.get(prefix + "can_id"), params.get(prefix + "master_id")
        if motor in motors or channel not in result:
            raise ValueError(f"{motor}: duplicate motor or unknown channel {channel}")
        if type(cid) is not int or not 1 <= cid <= 15 or cid in ids:
            raise ValueError(f"{motor}: invalid or duplicate can_id {cid}")
        if type(mid) is not int or not 0 <= mid <= 2047 or (channel, mid) in masters:
            raise ValueError(f"{motor}: invalid or duplicate master_id {mid} on {channel}")
        motors.add(motor)
        ids.add(cid)
        masters.add((channel, mid))
    return list(result.values())


def run(command):
    proc = subprocess.run(command, check=False, text=True, capture_output=True)
    if proc.returncode:
        raise RuntimeError(f"{' '.join(command)}: {proc.stderr.strip() or proc.stdout.strip()}")
    return proc.stdout


def inspect(channel, check):
    link = json.loads(run(["ip", "-j", "-details", "link", "show", "dev", channel.name]))[0]
    kind = link.get("linkinfo", {}).get("info_kind")
    if kind not in ("can", "vcan"):
        raise ValueError(f"{channel.name}: refusing to configure a non-CAN device")
    if check:
        if "UP" not in link["flags"]:
            raise ValueError(f"{channel.name}: interface is down")
        if kind == "can":
            data = link["linkinfo"]["info_data"]
            if data.get("state") in ("BUS-OFF", "STOPPED", "SLEEPING"):
                raise ValueError(f"{channel.name}: {data['state']}")
            if data.get("restart_ms", channel.restart_ms) != channel.restart_ms:
                raise ValueError(f"{channel.name}: restart_ms mismatch")
            if (link["mtu"] == 72) != (channel.mode == "CANFD"):
                raise ValueError(f"{channel.name}: CAN/FD mode mismatch")
            actual = data.get("bittiming", {}).get("bitrate", data.get("bittiming_bitrate"))
            if actual != channel.bitrate:
                raise ValueError(f"{channel.name}: bitrate mismatch")
            if channel.mode == "CANFD":
                timing = data.get("data_bittiming", {})
                actual = timing.get("bitrate", data.get("data_bittiming_bitrate"))
                if actual != channel.dbitrate:
                    raise ValueError(f"{channel.name}: dbitrate mismatch")
        elif channel.mode == "CANFD" and link["mtu"] < 72:
            raise ValueError(f"{channel.name}: vcan MTU too small for FD")
    return kind


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path)
    parser.add_argument("--interface")
    parser.add_argument("--bitrate", type=int)
    parser.add_argument("--restart-ms", type=int)
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--check", action="store_true", help="verify without changing interfaces")
    group.add_argument("--dry-run", action="store_true", help="validate YAML and print commands")
    args = parser.parse_args()
    try:
        if args.config:
            if args.bitrate is not None or args.restart_ms is not None:
                raise ValueError("set timing in the YAML when using --config")
            document = yaml.safe_load(args.config.read_text(encoding="utf-8"))
            params = document["/**"]["ros__parameters"]
            if not isinstance(params, dict):
                raise ValueError("expected /**.ros__parameters mapping")
            if "can_interface_override" in params:
                raise ValueError("can_interface_override is reserved for the launch argument")
            for group in ("motor_config", "can_config"):
                for name, settings in params.pop(group, {}).items():
                    for option, value in settings.items():
                        key = f"{group}.{name}.{option}"
                        if key in params:
                            raise ValueError(f"duplicate parameter: {key}")
                        params[key] = value
        else:
            params = {}
            if args.bitrate is not None:
                params["can_config.can0.bitrate"] = args.bitrate
            if args.restart_ms is not None:
                params["can_config.can0.restart_ms"] = args.restart_ms
        channels = load_channels(params, args.interface)
        if args.dry_run:
            for channel in channels:
                for command in channel.commands():
                    print(" ".join(command))
            return 0
        # Preflight every interface before taking any of them down.
        kinds = [inspect(channel, args.check) for channel in channels]
        if not args.check:
            for channel, kind in zip(channels, kinds):
                commands = channel.commands()
                for command in (commands if kind == "can" else commands[-1:]):
                    run(command)
                inspect(channel, True)
        for channel in channels:
            print(f"{channel.name}: {channel.mode} UP, tx={channel.tx_frame}, BRS={channel.brs}")
        return 0
    except (OSError, RuntimeError, ValueError, TypeError, KeyError, IndexError,
            AttributeError, yaml.YAMLError) as exc:
        print(f"CAN configuration failed: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
