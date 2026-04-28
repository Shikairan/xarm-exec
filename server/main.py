#!/usr/bin/env python3
"""
统一入口：RealSense RGB UDP 推流 + Kafka 消费 JSON 运动计划 + xArm ``run_tcp_pose_plan``。

在仓库根目录执行::

    python server/main.py --kafka-bootstrap 10.0.0.1:9092 --arm-ip 192.168.1.198

依赖：见 ``server/README.md``。
"""

from __future__ import annotations

import argparse
import json
import logging
import signal
import sys
from pathlib import Path
from typing import Any, Dict, Optional

_ROOT = Path(__file__).resolve().parents[1]
if str(_ROOT) not in sys.path:
    sys.path.insert(0, str(_ROOT))
if str(_ROOT / "rsserver") not in sys.path:
    sys.path.insert(0, str(_ROOT / "rsserver"))

_SDK = _ROOT / "xArm-Python-SDK"
if (_SDK / "xarm").is_dir() and str(_SDK) not in sys.path:
    sys.path.insert(0, str(_SDK))

from realsense_rgb_udp_depth import RealSenseRgbUdpDepth  # noqa: E402

from callfunc.plan_depth_camera import clear_plan_depth_camera, set_plan_depth_camera  # noqa: E402
from callfunc.tcp_pose_runner import run_tcp_pose_plan  # noqa: E402
from xarm.wrapper import XArmAPI  # noqa: E402

DEFAULT_UDP_URL = "udp://10.213.35.42:18080/"
DEFAULT_KAFKA_TOPIC = "tcp_pose_plans"
DEFAULT_CONSUMER_GROUP = "xarm-server-consumer"

_shutdown = False
logger = logging.getLogger("server.main")


def _plan_has_steps(plan: Dict[str, Any]) -> bool:
    """与 ``tcp_pose_runner._take_steps`` 一致，且要求列表非空。"""
    for key in ("steps", "instructions", "sequence"):
        v = plan.get(key)
        if v is None:
            continue
        if isinstance(v, list) and len(v) > 0:
            return True
    return False


def parse_plan_dict(raw: Any) -> Optional[Dict[str, Any]]:
    """
    将 Kafka 消息体解析为可传入 ``run_tcp_pose_plan`` 的 dict。

    支持：整包即 plan；或 ``{"plan": {...}, ...}`` 且 ``plan`` 内含非空步骤列表。
    """
    if raw is None:
        return None
    if isinstance(raw, bytes):
        try:
            text = raw.decode("utf-8")
        except UnicodeDecodeError:
            logger.warning("消息非 UTF-8，已跳过")
            return None
    elif isinstance(raw, str):
        text = raw
    else:
        logger.warning("消息体类型不支持: %s", type(raw))
        return None

    text = text.strip()
    if not text:
        return None

    try:
        data = json.loads(text)
    except json.JSONDecodeError as e:
        logger.warning("JSON 解析失败: %s", e)
        return None

    if not isinstance(data, dict):
        logger.warning("JSON 根类型须为 object，得到: %s", type(data).__name__)
        return None

    inner = data.get("plan")
    if isinstance(inner, dict) and _plan_has_steps(inner):
        return inner
    if _plan_has_steps(data):
        return data

    logger.warning("JSON 中缺少非空 steps / instructions / sequence")
    return None


def _setup_arm(arm_ip: str) -> XArmAPI:
    arm = XArmAPI(arm_ip)
    arm.motion_enable(True)
    arm.set_mode(0)
    arm.set_state(0)
    return arm


def _signal_handler(signum: int, frame: Any) -> None:
    global _shutdown
    _shutdown = True
    logger.info("收到信号 %s，准备退出…", signum)


def main() -> int:
    global _shutdown

    parser = argparse.ArgumentParser(description="RealSense UDP 推流 + Kafka 运动计划 + xArm")
    parser.add_argument(
        "--udp-url",
        default=DEFAULT_UDP_URL,
        help=f"RGB MPEG-TS UDP 目标，默认 {DEFAULT_UDP_URL!r}",
    )
    parser.add_argument(
        "--kafka-bootstrap",
        required=True,
        metavar="HOST:PORT",
        help="Kafka bootstrap servers，逗号分隔多个",
    )
    parser.add_argument("--kafka-topic", default=DEFAULT_KAFKA_TOPIC, help="消费 topic")
    parser.add_argument("--consumer-group", default=DEFAULT_CONSUMER_GROUP, help="消费者 group.id")
    parser.add_argument(
        "--arm-ip",
        required=True,
        help="xArm 控制器 IP（必填）",
    )
    parser.add_argument("--verbose", action="store_true", help="DEBUG 日志")
    args = parser.parse_args()

    logging.basicConfig(
        level=logging.DEBUG if args.verbose else logging.INFO,
        format="%(asctime)s %(levelname)s %(message)s",
    )

    signal.signal(signal.SIGINT, _signal_handler)
    signal.signal(signal.SIGTERM, _signal_handler)

    cam: Optional[RealSenseRgbUdpDepth] = None
    arm: Optional[XArmAPI] = None
    consumer = None

    try:
        logger.info("启动 RealSense UDP 推流: %s", args.udp_url)
        cam = RealSenseRgbUdpDepth(args.udp_url)
        cam.start()
        logger.info("推流已启动")
        set_plan_depth_camera(cam)
        logger.info("已注册深度源供 move_along_optical_axis 目标深度闭环使用")

        logger.info("连接机械臂 %s", args.arm_ip)
        arm = _setup_arm(args.arm_ip)
        logger.info("机械臂已使能")

        try:
            from kafka import KafkaConsumer
        except ImportError:
            logger.error("请安装: pip install kafka-python")
            return 2

        servers = [s.strip() for s in args.kafka_bootstrap.split(",") if s.strip()]
        consumer = KafkaConsumer(
            args.kafka_topic,
            bootstrap_servers=servers,
            group_id=args.consumer_group,
            value_deserializer=lambda b: b,
            auto_offset_reset="latest",
            enable_auto_commit=True,
        )
        logger.info(
            "Kafka 消费中 topic=%s group=%s bootstrap=%s",
            args.kafka_topic,
            args.consumer_group,
            servers,
        )

        while not _shutdown:
            batch = consumer.poll(timeout_ms=1000)
            if _shutdown:
                break
            for _tp, messages in batch.items():
                for message in messages:
                    if _shutdown:
                        break
                    if message.value is None:
                        continue
                    raw = message.value
                    if isinstance(raw, bytes):
                        try:
                            raw_text = raw.decode("utf-8")
                        except UnicodeDecodeError:
                            raw_text = repr(raw)
                    else:
                        raw_text = str(raw)
                    # 终端直接打印消费到的消息体，便于与机械臂步进日志区分
                    print(raw_text, flush=True)
                    logger.info("已消费一条 Kafka 消息 (长度 %s 字符)", len(raw_text))
                    plan = parse_plan_dict(message.value)
                    if plan is None:
                        continue
                    try:
                        rows = run_tcp_pose_plan(arm, plan, pipeline=cam.pipeline)
                    except Exception:
                        logger.exception("run_tcp_pose_plan 失败")
                        continue
                    for row in rows:
                        logger.info(
                            "step idx=%s action=%s success=%s code=%s",
                            row.get("index"),
                            row.get("action"),
                            row.get("success"),
                            row.get("code"),
                        )

    finally:
        _shutdown = True
        clear_plan_depth_camera()
        if consumer is not None:
            try:
                consumer.close()
            except Exception as e:
                logger.warning("关闭 Kafka consumer: %s", e)
        if cam is not None:
            try:
                cam.stop()
            except Exception as e:
                logger.warning("停止 RealSense: %s", e)
        if arm is not None:
            try:
                arm.disconnect()
            except Exception as e:
                logger.warning("断开机械臂: %s", e)

    logger.info("已退出")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
