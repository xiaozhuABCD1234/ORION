#!/usr/bin/env python3
"""Read remote/build_targets.yaml and deploy_targets.yaml.

Kept dependency-free except PyYAML (always present in ROS 2 Jazzy images).
A sibling *.local.yaml is deep-merged for machine-local overrides.
"""
from __future__ import annotations

import argparse
import copy
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[2]
REMOTE = ROOT / "remote"


def deep_merge(base: dict, override: dict) -> dict:
    out = copy.deepcopy(base)
    for key, value in override.items():
        if isinstance(value, dict) and isinstance(out.get(key), dict):
            out[key] = deep_merge(out[key], value)
        else:
            out[key] = value
    return out


def load(name: str) -> dict:
    path = REMOTE / name
    if not path.is_file():
        raise SystemExit(f"missing {path}")
    data = yaml.safe_load(path.read_text()) or {}
    local = path.with_name(path.stem + ".local" + path.suffix)
    if local.is_file():
        data = deep_merge(data, yaml.safe_load(local.read_text()) or {})
    return data


def build_entries() -> list[dict]:
    data = load("build_targets.yaml")
    variant = data.get("active")
    variants = data.get("variants", {})
    if variant not in variants:
        raise SystemExit(f"unknown build variant: {variant}")
    return variants[variant].get("builds", [])


def deploy_board(board: str) -> dict:
    data = load("deploy_targets.yaml")
    boards = data.get("boards", {})
    if board not in boards:
        raise SystemExit(f"unknown deploy board: {board}")
    entry = dict(boards[board])
    entry.setdefault("profile", board)
    entry.update(
        {
            "artifact_root": data.get("artifact_root", "deploy"),
            "release_root": data.get("release_root", "/opt/orion"),
            "dev_dest": data.get("dev_dest", "~/orion_deploy"),
        }
    )
    return entry


def main() -> int:
    parser = argparse.ArgumentParser()
    sub = parser.add_subparsers(dest="cmd", required=True)

    sub.add_parser("builds", help="print: board platform profile")

    p_board = sub.add_parser("board", help="print one deploy field")
    p_board.add_argument("board")
    p_board.add_argument("field")

    p_all = sub.add_parser("boards", help="print board names")

    args = parser.parse_args()

    if args.cmd == "builds":
        for entry in build_entries():
            print(entry["board"], entry["platform"], entry.get("profile", entry["board"]))
        return 0

    if args.cmd == "boards":
        for board in load("deploy_targets.yaml").get("boards", {}):
            print(board)
        return 0

    if args.cmd == "board":
        entry = deploy_board(args.board)
        value = entry.get(args.field)
        if value is None:
            raise SystemExit(f"field {args.field} missing for board {args.board}")
        print(value)
        return 0

    return 2


if __name__ == "__main__":
    sys.exit(main())
