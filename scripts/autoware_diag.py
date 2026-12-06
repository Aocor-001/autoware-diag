#!/usr/bin/env python3
"""Local CLI for Autoware MCAP diagnostics.

Examples:
  python3 scripts/autoware_diag.py triage recording.mcap
  python3 scripts/autoware_diag.py incident recording.mcap --timestamp-iso '2026-12-05T11:26:38+08:00'
  python3 scripts/autoware_diag.py module recording.mcap --module prediction --timestamp 1800000000
"""
from __future__ import annotations

import argparse
import json
import signal
import sys
from pathlib import Path
from typing import Any, Callable, Dict

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT))

from autoware_diag.cache import Cache
from autoware_diag.aeb_scene import aeb_scene
from autoware_diag.bev_review import bev_review
from autoware_diag.camera import camera_clip, camera_frames, cleanup_camera, wait_for_camera_consumer
from autoware_diag.specialty import MODULE_TOPICS, analyze_module
from autoware_diag.core import detect_anomalies_local
from autoware_diag.errors import AnalysisError
from autoware_diag.events import detect_aeb_events, detect_mrm_events
from autoware_diag.health import analyze_vehicle_health
from autoware_diag.incident import investigate_incident
from autoware_diag.logs import analyze_diagnostics, analyze_rosout
from autoware_diag.map_review import map_review
from autoware_diag.modules import (
    analyze_chassis,
    analyze_localization,
    analyze_mcap_file,
    analyze_perception,
    analyze_planning_control,
    analyze_traffic_light,
)
from autoware_diag.overview import analyze_bag_overview, list_topics
from autoware_diag.quick import inspect_bag, triage_bag
from autoware_diag.schema import describe_message_schema, list_custom_messages
from autoware_diag.sensor_timing import sensor_timing
from autoware_diag.traffic_review import traffic_light_review
from autoware_diag.trajectory import scan_trajectory


COMMANDS: dict[str, tuple[Callable[[Dict[str, Any]], Any], str]] = {
    "inspect": (inspect_bag, "从 MCAP 摘要查看录制范围、话题和 Schema"),
    "triage": (triage_bag, "整包分诊，汇总覆盖、频率、日志和 AEB/MRM 事件"),
    "incident": (investigate_incident, "查看故障窗口内的信号和事件时间线"),
    "module": (analyze_module, "按窗口查询定位、感知、预测、规划、控制、硬件或系统"),
    "aeb": (detect_aeb_events, "检查整包的 AEB/FCW 请求和事件"),
    "mrm": (detect_mrm_events, "检查整包的 MRM 状态和事件"),
    "aeb-scene": (aeb_scene, "检查 AEB 碰撞几何和目标速度，可导出俯视图"),
    "bev-review": (bev_review, "对照 BEV、跟踪、预测和规划，可附相机帧"),
    "traffic-light": (analyze_traffic_light, "汇总整包的红绿灯识别"),
    "traffic-light-review": (traffic_light_review, "对照灯态、规划停车和停止线候选，可附检测框"),
    "map-review": (map_review, "查看定位和规划记录，可选叠加本地矢量地图"),
    "sensor-timing": (sensor_timing, "核对传感器时间戳、消息间隔和目标消失／重现"),
    "camera-frames": (camera_frames, "导出带时间戳的临时相机帧"),
    "camera-clip": (camera_clip, "导出单路相机的临时 MP4 短片"),
    "topics": (list_topics, "列出话题和消息统计"),
    "schema": (describe_message_schema, "查看指定话题或消息类型的录包 Schema"),
    "custom-messages": (list_custom_messages, "查看自定义消息及字段说明"),
    "overview": (analyze_bag_overview, "汇总录包、话题和诊断概况"),
    "mcap": (analyze_mcap_file, "查看录包基础统计和分模块概况"),
    "rosout": (analyze_rosout, "汇总 ROS 日志和代表性事件"),
    "diagnostics": (analyze_diagnostics, "汇总诊断状态和明细"),
    "health": (analyze_vehicle_health, "检查关键话题及车辆状态"),
    "anomalies": (detect_anomalies_local, "检查话题频率和消息间隔异常"),
    "perception": (analyze_perception, "检查整包的感知话题和目标统计"),
    "localization": (analyze_localization, "检查整包的 GNSS、惯导和定位状态"),
    "planning-control": (analyze_planning_control, "检查整包的规划与控制信号"),
    "chassis": (analyze_chassis, "检查整包的底盘指令、反馈和 CAN 状态"),
}


def _add_file(parser: argparse.ArgumentParser) -> None:
    parser.add_argument("file_path", type=Path, help="真实 MCAP 文件路径")


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="本地 Autoware / Pix Robobus MCAP 诊断")
    sub = parser.add_subparsers(dest="command", required=True)

    for name, (_, description) in COMMANDS.items():
        command = sub.add_parser(name, help=description, description=description)
        _add_file(command)

    trajectory = sub.add_parser('trajectory-staleness', help='跨包检查持续发布的相同轨迹')
    trajectory.add_argument('file_paths', type=Path, nargs='+')
    trajectory.add_argument('--topic', help='轨迹话题，默认最终规划轨迹')
    trajectory.add_argument('--min-duration', type=float, help='报告的最短重复持续时间，默认 1 秒')
    trajectory.add_argument('--max-gap', type=float, help='合并相邻相同样本的最大间隔，默认 0.5 秒')
    _add_window(trajectory)

    for name in ("inspect", "triage"):
        sub.choices[name].add_argument("--no-cache", action="store_true", help="不读写派生缓存")
    sub.choices["triage"].add_argument("--details", action="store_true", help="展开有界证据明细")
    cache = sub.add_parser("cache", help="管理诊断派生缓存（不修改原始录包）")
    cache.add_argument("action", choices=("info", "clear"))

    anomalies = sub.choices["anomalies"]
    anomalies.add_argument("--gap-threshold-s", type=float)
    anomalies.add_argument("--min-frequency-hz", type=float)

    rosout = sub.choices["rosout"]
    rosout.add_argument("--max-events", type=int)
    rosout.add_argument("--min-level", type=int)

    diagnostics = sub.choices["diagnostics"]
    diagnostics.add_argument("--max-status-details", type=int)

    schema = sub.choices["schema"]
    schema.add_argument("--topic")
    schema.add_argument("--schema-name")
    schema.add_argument("--include-schema-text", action=argparse.BooleanOptionalAction, default=None)

    for name in ("incident", "module", "camera-frames", "camera-clip", "aeb-scene", "bev-review", "traffic-light-review", "sensor-timing", "map-review"):
        _add_window(sub.choices[name])

    scene = sub.choices['aeb-scene']
    scene.add_argument('--object-uuid', help='要叠加的预测目标完整 UUID')
    scene.add_argument('--plot', action='store_true', help='导出临时俯视图 PNG')
    scene.add_argument('--hold', action='store_true', help='等待 stdin 确认后删除图片，需同时指定 --plot')

    bev = sub.choices['bev-review']
    bev.add_argument('--object-uuid', help='跟踪和预测目标的完整 UUID')
    bev.add_argument('--camera-frames', action='store_true', help='导出可清理的相机与 BEV 对照图')
    bev.add_argument('--camera', default='front_3mm')
    bev.add_argument('--frame-count', type=int, help='对照采样数，1–12，默认 3')
    bev.add_argument('--hold', action='store_true', help='等待 stdin 确认后删除对照图')

    tl = sub.choices['traffic-light-review']
    tl.add_argument('--camera-frames', action='store_true', help='导出临时相机帧并标注已对齐的红绿灯框')
    tl.add_argument('--camera', default='front_3mm')
    tl.add_argument('--frame-count', type=int, help='时间窗采样数，1–12，默认 3')
    tl.add_argument('--hold', action='store_true', help='等待 stdin 确认后删除相机帧')

    map_cmd = sub.choices['map-review']
    map_cmd.add_argument('--map-file', help='可选，仓库 map/ 目录内的 .osm 相对路径')
    map_cmd.add_argument('--confirm-map-alignment', action='store_true',
                         help='确认是录包当时的地图版本且 local_x/local_y 与录包 map 坐标一致')
    map_cmd.add_argument('--plot', action='store_true', help='地图可用且坐标确认后，在 map/ 内生成叠加图')

    timing = sub.choices['sensor-timing']
    timing.add_argument('--camera', help='只查指定相机，例如 front_3mm，默认查所有已知相机')
    timing.add_argument('--decode-camera', action='store_true', help='检查指定相机的视频解码，不生成媒体文件')
    timing.add_argument('--topic', action='append', help='补充传感器话题，可重复')
    timing.add_argument('--reference-topic', help='用于时间戳对齐的参考话题')
    timing.add_argument('--expected-hz', action='append', nargs=2, metavar=('TOPIC', 'HZ'), help='指定话题标称频率，可重复')
    timing.add_argument('--object-uuid', help='检查跟踪和预测的目标短时消失')
    timing.add_argument('--bev-roi', nargs=4, type=float, metavar=('X_MIN', 'X_MAX', 'Y_MIN', 'Y_MAX'),
                        help='检查 base_link 指定区域内的 BEV 检测占用，单位米')

    module = sub.choices["module"]
    module.add_argument("--module", required=True, choices=MODULE_TOPICS)
    module.add_argument("--object-uuid", help="跟踪或预测目标的完整 UUID")
    module.add_argument("--max-samples", type=int, help="每个话题最多返回 1–40 条样本")

    for name in ("camera-frames", "camera-clip"):
        camera = sub.choices[name]
        camera.add_argument("--camera", default="front_3mm")
        camera.add_argument("--hold", action="store_true", help="等待 stdin 确认后删除相机文件")
    sub.choices["camera-frames"].add_argument("--frame-count", type=int)
    cleanup = sub.add_parser("camera-cleanup", help="清除已经读取的临时相机文件")
    cleanup.add_argument("lease_id")
    return parser


def _add_window(parser: argparse.ArgumentParser) -> None:
    parser.add_argument("--timestamp", help="中心点的 Unix 秒")
    parser.add_argument("--timestamp-iso", help="中心点的 ISO 时间，建议带时区")
    parser.add_argument("--window-seconds", help="从中心点向前和向后各取多少秒")
    parser.add_argument("--start", help="窗口起点的 Unix 秒，与 --end 配对")
    parser.add_argument("--end", help="窗口终点的 Unix 秒")
    parser.add_argument("--start-iso", help="窗口起点的 ISO 时间，与 --end-iso 配对")
    parser.add_argument("--end-iso", help="窗口终点的 ISO 时间")


def _interrupt(signum, frame):
    raise KeyboardInterrupt


def _args_to_payload(namespace: argparse.Namespace) -> Dict[str, Any]:
    payload = vars(namespace).copy()
    payload["file_path"] = str(payload.pop("file_path"))
    payload.pop("command", None)
    return {key: value for key, value in payload.items() if value is not None}


def _unwrap_result(result: Any) -> Any:
    if not isinstance(result, dict) or "content" not in result:
        return result
    content = result.get("content") or []
    if len(content) != 1 or content[0].get("type") != "text":
        return result
    text = content[0].get("text", "")
    try:
        return json.loads(text)
    except json.JSONDecodeError:
        return {"text": text}


def main() -> int:
    parser = _build_parser()
    namespace = parser.parse_args()
    media = namespace.command in ('camera-frames', 'camera-clip') or (
        namespace.command == 'aeb-scene' and namespace.plot) or (
        namespace.command in ('bev-review', 'traffic-light-review') and namespace.camera_frames)
    if namespace.command == 'aeb-scene' and namespace.hold and not namespace.plot:
        parser.error('aeb-scene --hold requires --plot')
    if namespace.command in ('bev-review', 'traffic-light-review') and namespace.hold and not namespace.camera_frames:
        parser.error(f'{namespace.command} --hold requires --camera-frames')
    if media:
        signal.signal(signal.SIGTERM, _interrupt)
    result = None
    try:
        if namespace.command == "cache":
            cache = Cache()
            result = cache.info() if namespace.action == "info" else cache.clear()
        elif namespace.command == "camera-cleanup":
            result = cleanup_camera({"lease_id": namespace.lease_id})
        elif namespace.command == 'trajectory-staleness':
            result = scan_trajectory({key: value for key, value in vars(namespace).items() if value is not None})
        else:
            handler, _ = COMMANDS[namespace.command]
            result = handler(_args_to_payload(namespace))
        print(json.dumps(_unwrap_result(result), ensure_ascii=False, indent=2, default=str), flush=media)
        if media and namespace.hold and result.get("lease_id"):
            wait_for_camera_consumer(result, sys.stdin)
        return 0
    except AnalysisError as exc:
        print(json.dumps({"error": exc.message, "code": exc.code, "data": exc.data}, ensure_ascii=False, indent=2), file=sys.stderr)
        return 2
    except KeyboardInterrupt:
        if media and result is not None and result.get("lease_id"):
            cleanup_camera({"lease_id": result["lease_id"]})
        return 130
    except BrokenPipeError:
        if media and result is not None and result.get("lease_id"):
            cleanup_camera({"lease_id": result["lease_id"]})
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
