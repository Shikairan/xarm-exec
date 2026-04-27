#!/usr/bin/env python3
"""
从 JSON 文件（或 stdin）读取与 ``callfunc.tcp_pose_runner.run_tcp_pose_plan`` 相同的计划格式，连接机械臂并执行。

计划须为 object，且含非空列表 ``steps`` / ``instructions`` / ``sequence`` 之一；每项为
``{"action": "<ACTION_HANDLERS 键名>", "params": {...}}``。可选顶层 ``stop_on_error``（默认 ``True``）。

连接并使能后，本脚本**先**调用 ``Movement.return_to_initial_tcp_pose``，再调用 ``run_tcp_pose_plan``（并传入 ``skip_pre_initial_return=True``，避免重复回位）。请在仓库根目录执行::

    python test-tool/run_tcp_pose_plan.py 192.168.1.198 my_plan.json

或::

    python test-tool/run_tcp_pose_plan.py --arm-ip 192.168.1.198 --plan my_plan.json
"""

from __future__ import annotations

import argparse
import json
import logging
import sys
from pathlib import Path
from typing import Any, Dict, List

_ROOT = Path(__file__).resolve().parents[1]
if str(_ROOT) not in sys.path:
    sys.path.insert(0, str(_ROOT))

_SDK = _ROOT / "xArm-Python-SDK"
if (_SDK / "xarm").is_dir() and str(_SDK) not in sys.path:
    sys.path.insert(0, str(_SDK))

from xarm.wrapper import XArmAPI  # noqa: E402

from callfunc.Movement import return_to_initial_tcp_pose  # noqa: E402
from callfunc.tcp_pose_runner import run_tcp_pose_plan  # noqa: E402


def _load_plan(path: Path | None, raw_stdin: str | None) -> Dict[str, Any]:
    if path is not None:
        text = path.read_text(encoding="utf-8")
    elif raw_stdin is not None:
        text = raw_stdin
    else:
        raise ValueError("未指定计划文件且 stdin 为空")

    data = json.loads(text)
    if not isinstance(data, dict):
        raise TypeError("计划 JSON 根类型须为 object")

    inner = data.get("plan")
    if isinstance(inner, dict) and any(
        k in inner and inner[k] is not None for k in ("steps", "instructions", "sequence")
    ):
        return inner
    return data


def _setup_arm(arm_ip: str) -> XArmAPI:
    arm = XArmAPI(arm_ip)
    arm.motion_enable(True)
    arm.set_mode(0)
    arm.set_state(0)
    return arm


def _print_results(rows: List[Dict[str, Any]], *, verbose: bool) -> None:
    for row in rows:
        if verbose:
            print(json.dumps(row, ensure_ascii=False, indent=2))
        else:
            parts = [
                f"idx={row.get('index')}",
                f"action={row.get('action')!r}",
                f"success={row.get('success')}",
                f"code={row.get('code')}",
            ]
            if row.get("abort_after"):
                parts.append("abort_after=True")
            print(" ".join(parts))


def _all_success(rows: List[Dict[str, Any]]) -> bool:
    return all(bool(r.get("success")) for r in rows)


def main() -> int:
    p = argparse.ArgumentParser(
        description="按 tcp_pose_runner 计划 JSON 驱动 xArm（仓库根目录执行）"
    )
    p.add_argument("--arm-ip", help="机械臂控制器 IP（也可作为第一个位置参数）")
    p.add_argument(
        "positional",
        nargs="*",
        metavar="ARG",
        help="用法1: ARM_IP PLAN.json  用法2: 仅 PLAN.json（需同时传 --arm-ip）",
    )
    p.add_argument(
        "--plan",
        type=Path,
        default=None,
        help="计划 JSON 文件路径；省略且 stdin 有内容时从 stdin 读",
    )
    p.add_argument(
        "-v",
        "--verbose",
        action="store_true",
        help="每步打印完整 JSON 行",
    )
    args = p.parse_args()

    logging.basicConfig(level=logging.INFO if args.verbose else logging.WARNING)

    arm_ip: str | None = args.arm_ip
    plan_path: Path | None = args.plan
    pos = list(args.positional)

    if arm_ip is None and pos:
        arm_ip = pos[0]
        pos = pos[1:]
    if plan_path is None and pos:
        plan_path = Path(pos[0])
        pos = pos[1:]
    if pos:
        p.error(f"多余参数: {pos!r}")

    if not arm_ip:
        p.error("请指定机械臂 IP：--arm-ip 或第一个位置参数")

    stdin_text: str | None = None
    if plan_path is None:
        if not sys.stdin.isatty():
            stdin_text = sys.stdin.read()
        else:
            p.error("请指定计划文件：--plan PATH.json，或通过管道传入 JSON")

    try:
        plan = _load_plan(plan_path, stdin_text)
    except (OSError, json.JSONDecodeError, TypeError, ValueError) as e:
        print(f"加载计划失败: {e}", file=sys.stderr)
        return 2

    arm: XArmAPI | None = None
    try:
        arm = _setup_arm(arm_ip)
        init_code = int(return_to_initial_tcp_pose(arm))
        init_success = init_code == 0
        init_row: Dict[str, Any] = {
            "index": -1,
            "action": "return_to_initial_tcp_pose",
            "code": init_code,
            "success": init_success,
            "before_plan": True,
        }
        stop_on_error = bool(plan.get("stop_on_error", True))
        if not init_success and stop_on_error:
            init_row["abort_after"] = True
            rows = [init_row]
        else:
            rows = [init_row] + run_tcp_pose_plan(arm, plan, skip_pre_initial_return=True)
    except Exception as e:
        print(f"执行失败: {e}", file=sys.stderr)
        return 3
    finally:
        if arm is not None:
            try:
                arm.disconnect()
            except Exception:
                pass

    _print_results(rows, verbose=args.verbose)
    return 0 if _all_success(rows) else 1


if __name__ == "__main__":
    raise SystemExit(main())
