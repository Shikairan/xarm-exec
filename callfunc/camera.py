"""
RealSense 相机工具：读取 RGB 与深度流的内参。
依赖：pip install pyrealsense2

默认 **不按固定宽高启动**：使用设备默认流配置（宽度/高度为 0 表示由固件选择；帧率未指定时默认 30fps 以避免部分设备在“任意帧率”下无帧），
启动后从 ``pipeline.get_active_profile()`` 读取 **当前实际分辨率** 与内参。
亦可显式传入 width/height/fps 锁定某一档。
"""

from __future__ import annotations

import sys
import traceback
from typing import Any, Dict, Optional, Tuple


def _rs_debug(msg: str, *, debug: bool) -> None:
    if debug:
        print(f"[callfunc.camera] get_aligned_depth_and_intrinsics: {msg}", file=sys.stderr, flush=True)


def _intrinsics_to_dict(intr) -> Dict[str, Any]:
    """将 pyrealsense2 intrinsics 转为普通 dict，便于序列化与使用。"""
    return {
        "width": intr.width,
        "height": intr.height,
        "fx": intr.fx,
        "fy": intr.fy,
        "ppx": intr.ppx,
        "ppy": intr.ppy,
        "model": intr.model.name if hasattr(intr.model, "name") else str(intr.model),
        "coeffs": list(intr.coeffs),
    }


def _enable_depth_color_streams(
    config: Any,
    rs: Any,
    *,
    serial: Optional[str],
    width: Optional[int],
    height: Optional[int],
    fps: Optional[int],
) -> None:
    """配置 depth + color；width/height 均为 None 时使用 0,0 通配符由设备选默认分辨率。"""
    if serial:
        config.enable_device(serial)

    if width is None and height is None:
        # fps=0 表示“任意帧率”，部分设备（如 D405）与 0×0 通配组合时可能协商出不出帧的配置；未显式指定时默认 30。
        fz = 30 if fps is None else int(fps)
        config.enable_stream(rs.stream.depth, 0, 0, rs.format.z16, fz)
        config.enable_stream(rs.stream.color, 0, 0, rs.format.bgr8, fz)
    elif width is not None and height is not None:
        fz = 30 if fps is None else int(fps)
        config.enable_stream(rs.stream.depth, int(width), int(height), rs.format.z16, fz)
        config.enable_stream(rs.stream.color, int(width), int(height), rs.format.bgr8, fz)
    else:
        raise ValueError("width 与 height 须同时省略（设备默认）或同时指定正整数")


def get_realsense_intrinsics(
    width: Optional[int] = None,
    height: Optional[int] = None,
    fps: Optional[int] = None,
    serial: Optional[str] = None,
) -> Tuple[int, Dict[str, Any]]:
    """
    连接 RealSense，读取 RGB（color）与深度（depth）在当前 **实际运行分辨率** 下的内参。

    - 默认 ``width=height=None``：由设备选择默认流，再从活跃 profile 读取宽高与 fx,fy 等。
    - 若同时指定 ``width``、``height``：锁定该分辨率（须为设备支持的档位）。

    :param fps: 指定帧率；通配分辨率（未指定宽高）时 None 视作 30；锁定分辨率时 None 亦视作 30。
    :param serial: 多相机时指定设备序列号；单相机可省略
    :return: (code, data)。code==0 时 data 含 ``rgb``、``depth`` 内参 dict，且每项含 ``width``/``height``
             反映当前流尺寸；失败时 data 含 ``error``。
    """
    try:
        import pyrealsense2 as rs
    except ImportError as e:
        return 1, {"error": "未安装 pyrealsense2，请执行: pip install pyrealsense2", "detail": str(e)}

    pipeline = rs.pipeline()
    config = rs.config()
    try:
        _enable_depth_color_streams(config, rs, serial=serial, width=width, height=height, fps=fps)
        profile = pipeline.start(config)
        depth_stream = profile.get_stream(rs.stream.depth).as_video_stream_profile()
        color_stream = profile.get_stream(rs.stream.color).as_video_stream_profile()

        depth_intr = depth_stream.get_intrinsics()
        color_intr = color_stream.get_intrinsics()

        data = {
            "rgb": _intrinsics_to_dict(color_intr),
            "depth": _intrinsics_to_dict(depth_intr),
            "color_width": color_stream.width(),
            "color_height": color_stream.height(),
            "depth_width": depth_stream.width(),
            "depth_height": depth_stream.height(),
            "fps": color_stream.fps(),
        }
        return 0, data
    except Exception as e:
        return -1, {"error": str(e)}
    finally:
        try:
            pipeline.stop()
        except Exception:
            pass


def get_aligned_depth_at_pixel(
    u: int,
    v: int,
    width: Optional[int] = None,
    height: Optional[int] = None,
    fps: Optional[int] = None,
    serial: Optional[str] = None,
) -> Tuple[int, float]:
    """
    启动 RealSense，将 **深度对齐到彩色（align to color）** 后读取像素 (u,v) 处的深度。

    ``width``/``height`` 均为 ``None`` 时使用设备默认流分辨率（与 ``get_realsense_intrinsics()`` 默认行为一致）。
    返回值单位为 **米**。
    """
    try:
        import pyrealsense2 as rs
    except ImportError:
        return 1, float("nan")

    pipeline = rs.pipeline()
    config = rs.config()
    try:
        _enable_depth_color_streams(config, rs, serial=serial, width=width, height=height, fps=fps)
        pipeline.start(config)
        align = rs.align(rs.stream.color)
        frames = pipeline.wait_for_frames(timeout_ms=10000)
        aligned = align.process(frames)
        depth_frame = aligned.get_depth_frame()
        if not depth_frame:
            return -2, float("nan")
        ui, vi = int(u), int(v)
        fw, fh = depth_frame.get_width(), depth_frame.get_height()
        if ui < 0 or vi < 0 or ui >= fw or vi >= fh:
            return -4, float("nan")
        d = depth_frame.get_distance(ui, vi)
        if d <= 0:
            return -3, float("nan")
        return 0, float(d)
    except Exception:
        return -1, float("nan")
    finally:
        try:
            pipeline.stop()
        except Exception:
            pass


def get_aligned_depth_and_intrinsics(
    u: int,
    v: int,
    serial: Optional[str] = None,
    width: Optional[int] = None,
    height: Optional[int] = None,
    fps: Optional[int] = None,
    *,
    debug: bool = False,
) -> Tuple[int, Dict[str, Any]]:
    """
    **单次**开流：对齐深度后取 (u,v) 深度，并读取当前活跃流的 RGB/Depth 内参与实际分辨率。

    默认不传 width/height，即使用设备默认分辨率，避免与 ``get_realsense_intrinsics`` 两次开流不一致。

    成功时返回的 dict 含：``depth_m``, ``rgb``, ``depth``, ``color_width``, ``color_height``, ``fps`` 等。

    ``u``/``v`` 为 **0 起始** 的彩色图像素坐标，须满足 ``0 <= u < color_width``、``0 <= v < color_height``（例如 1280×720 流最大为 u=1279、v=719）。

    :param debug: 为 True 时向 stderr 打印开流各阶段与异常栈，便于排查超时、无帧等问题。
    """
    try:
        import pyrealsense2 as rs
    except ImportError as e:
        return 1, {"error": "未安装 pyrealsense2", "detail": str(e)}

    _rs_debug(
        f"start u={u} v={v} serial={serial!r} width={width} height={height} fps={fps}",
        debug=debug,
    )

    attempt_specs: list[tuple[Optional[int], Optional[int], Optional[int], str]] = [
        (width, height, fps, "primary"),
    ]
    if width is None and height is None:
        attempt_specs.append((640, 480, 30, "fallback640"))

    last_exc: Optional[BaseException] = None
    for w_t, h_t, fps_t, attempt_name in attempt_specs:
        pipeline = rs.pipeline()
        config = rs.config()
        try:
            _enable_depth_color_streams(
                config, rs, serial=serial, width=w_t, height=h_t, fps=fps_t
            )
            _rs_debug(f"[{attempt_name}] pipeline.start ...", debug=debug)
            profile = pipeline.start(config)
            depth_stream = profile.get_stream(rs.stream.depth).as_video_stream_profile()
            color_stream = profile.get_stream(rs.stream.color).as_video_stream_profile()
            cw, ch, dw, dh = (
                color_stream.width(),
                color_stream.height(),
                depth_stream.width(),
                depth_stream.height(),
            )
            cfps = color_stream.fps()
            _rs_debug(
                f"[{attempt_name}] started depth={dw}x{dh} color={cw}x{ch} @{cfps}fps",
                debug=debug,
            )

            align = rs.align(rs.stream.color)
            _rs_debug(f"[{attempt_name}] wait_for_frames(timeout_ms=10000) ...", debug=debug)
            frames = pipeline.wait_for_frames(timeout_ms=10000)
            _rs_debug("frames received", debug=debug)
            aligned = align.process(frames)
            depth_frame = aligned.get_depth_frame()
            if not depth_frame:
                err = {"error": "no depth frame"}
                _rs_debug(f"FAIL code=-2 {err}", debug=debug)
                return -2, err

            ui, vi = int(u), int(v)
            if ui < 0 or vi < 0 or ui >= cw or vi >= ch:
                err = {
                    "error": (
                        "像素 (u,v) 超出当前彩色流范围；须为 0 起始坐标，"
                        f"满足 0<=u<{cw}、0<=v<{ch}（当前 u={ui}, v={vi}）"
                    ),
                    "color_width": cw,
                    "color_height": ch,
                    "u": ui,
                    "v": vi,
                }
                _rs_debug(f"FAIL code=-4 {err}", debug=debug)
                return -4, err

            d = depth_frame.get_distance(ui, vi)
            _rs_debug(f"get_distance({u},{v}) -> {d} m", debug=debug)
            if d <= 0:
                err = {"error": "invalid depth at pixel", "depth_m": float(d)}
                _rs_debug(f"FAIL code=-3 {err}", debug=debug)
                return -3, err

            depth_intr = depth_stream.get_intrinsics()
            color_intr = color_stream.get_intrinsics()

            _rs_debug("OK", debug=debug)
            return 0, {
                "depth_m": float(d),
                "rgb": _intrinsics_to_dict(color_intr),
                "depth": _intrinsics_to_dict(depth_intr),
                "color_width": color_stream.width(),
                "color_height": color_stream.height(),
                "depth_width": depth_stream.width(),
                "depth_height": depth_stream.height(),
                "fps": color_stream.fps(),
            }
        except RuntimeError as e:
            last_exc = e
            will_retry = (
                attempt_name == "primary"
                and "didn't arrive" in str(e)
                and width is None
                and height is None
            )
            if will_retry:
                _rs_debug(f"PRIMARY timeout, retry fallback 640x480: {e}", debug=debug)
            else:
                err = {"error": str(e)}
                _rs_debug(f"EXCEPTION {type(e).__name__}: {e}", debug=debug)
                if debug:
                    traceback.print_exc(file=sys.stderr)
                return -1, err
        except Exception as e:
            err = {"error": str(e)}
            _rs_debug(f"EXCEPTION {type(e).__name__}: {e}", debug=debug)
            if debug:
                traceback.print_exc(file=sys.stderr)
            return -1, err
        finally:
            try:
                pipeline.stop()
                _rs_debug("pipeline.stop()", debug=debug)
            except Exception:
                pass

    err = {"error": str(last_exc) if last_exc else "unknown"}
    return -1, err


def main() -> None:
    """
    命令行测试入口。

    使用方式::
        python callfunc/camera.py
        python -m callfunc.camera
        python callfunc/camera.py -W 1280 -H 720
        python callfunc/camera.py --serial <设备序列号>
    """
    import argparse
    import json

    parser = argparse.ArgumentParser(
        description="读取 Intel RealSense RGB / 深度相机内参（测试脚本）",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
【编程接口说明】

  get_realsense_intrinsics(width=None, height=None, fps=None, serial=None)
      默认不传 width/height：由设备选择分辨率，再从活跃流读取内参。
      同时指定 width、height 可锁定某一档。

  返回值:
      code == 0  成功，含 rgb / depth 内参及 color_width、color_height 等
      code != 0  失败，含 error

  依赖: pip install pyrealsense2

【代码示例】

  from callfunc.camera import get_realsense_intrinsics
  code, info = get_realsense_intrinsics()
  if code == 0:
      print(info["color_width"], info["color_height"], info["rgb"]["fx"])
""",
    )
    parser.add_argument(
        "-W",
        "--width",
        type=int,
        default=None,
        help="流宽度；省略则由设备默认（推荐）",
    )
    parser.add_argument(
        "-H",
        "--height",
        type=int,
        default=None,
        help="流高度；须与 -W 同时指定或同时省略",
    )
    parser.add_argument(
        "--fps",
        type=int,
        default=None,
        help="帧率；省略则设备默认或与 -W/-H 搭配时默认 30",
    )
    parser.add_argument(
        "--serial",
        type=str,
        default=None,
        help="指定相机序列号（多相机时使用）",
    )
    parser.add_argument(
        "--json",
        action="store_true",
        help="以 JSON 打印完整结果",
    )

    args = parser.parse_args()

    code, data = get_realsense_intrinsics(
        width=args.width,
        height=args.height,
        fps=args.fps,
        serial=args.serial,
    )

    if args.json:
        print(json.dumps({"code": code, "data": data}, indent=2, ensure_ascii=False))
        raise SystemExit(0 if code == 0 else 1)

    print("exit code:", code)
    if code != 0:
        print("失败:", data)
        raise SystemExit(1)

    print(
        "当前流分辨率:",
        data.get("color_width"),
        "x",
        data.get("color_height"),
        "@",
        data.get("fps"),
        "fps",
    )
    print("RGB 内参:")
    for k, v in data["rgb"].items():
        print(f"  {k}: {v}")
    print("Depth 内参:")
    for k, v in data["depth"].items():
        print(f"  {k}: {v}")


if __name__ == "__main__":
    main()
