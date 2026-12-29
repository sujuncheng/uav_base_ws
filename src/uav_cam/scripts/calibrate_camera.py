#!/usr/bin/env python3
"""使用配套 A4 棋盘格标定单目相机内参。默认直接打开相机，无需 roscore。"""
import argparse
from contextlib import contextmanager
from datetime import datetime, timezone
import math
import os
from pathlib import Path
import sys
import tempfile
import time

import cv2
import rospkg
import yaml

from uav_cam.calibration import (CoverageError, ReprojectionError, SteadyBoard, calibrate,
                                 find_corners, new_view)
from uav_cam.capture import capture_options, open_camera
from uav_cam.configuration import camera_file, load_camera_config


def arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--vehicle", type=Path, help="机体档案目录")
    source.add_argument("--config", type=Path, help="指定 camera.yaml，默认使用 uav_cam 包内配置")
    parser.add_argument("--images", type=Path, help="离线原图目录，不打开相机")
    parser.add_argument("--preview", action="store_true", help="显示检测窗口，按 Q 或 Esc 取消")
    parser.add_argument("--samples", type=int, help="需要的不同视角数，默认 20，至少 10")
    parser.add_argument("--square-mm", type=float, help="单格实测边长，单位 mm")
    parser.add_argument("--timeout", type=float, default=0, help="实时采样超时秒数，0 表示不限时")
    parser.add_argument("--output", type=Path, help="输出路径，默认使用配置对应的 intrinsics.yaml")
    parser.add_argument("--force", action="store_true", help="允许备份后替换已有内参")
    return parser.parse_args()


@contextmanager
def frames(settings, images):
    if images:
        paths = sorted(p for p in images.iterdir() if p.suffix.lower() in
                       (".png", ".jpg", ".jpeg", ".bmp", ".tif", ".tiff"))
        if not paths:
            raise ValueError("目录内没有可用的图像")
        yield (cv2.imread(str(p), cv2.IMREAD_GRAYSCALE) for p in paths)
        return

    with open_camera(**settings) as cap:
        if not cap.isOpened():
            raise ValueError("无法打开相机，请先停止占用相机的节点并检查设备路径")

        def read_stream():
            while True:
                ok, image = cap.read()
                if not ok or image is None:
                    raise ValueError("读取相机失败")
                yield cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)

        yield read_stream()


def preview_frame(gray, corners, pattern, count, target, status, progress, notice):
    frame = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
    if corners is not None:
        cv2.drawChessboardCorners(frame, pattern, corners, True)
    if frame.shape[1] > 1100:
        frame = cv2.resize(frame, (1100, round(1100 * frame.shape[0] / frame.shape[1])))
    # Keep prompts above the picture so they never cover a corner.
    frame = cv2.copyMakeBorder(frame, 72, 0, 0, 0, cv2.BORDER_CONSTANT, value=(31, 28, 24))
    width = frame.shape[1]
    font = cv2.FONT_HERSHEY_SIMPLEX
    for message, y, color in (("%d/%d   %s   [Q] Quit" % (count, target, status), 26, (240, 240, 240)),
                              (notice, 53, (90, 203, 255))):
        scale = min(0.64, (width - 28) / max(1, cv2.getTextSize(message, font, 1, 1)[0][0]))
        cv2.putText(frame, message, (13, y), font, scale, color, 1, cv2.LINE_AA)
    if progress:
        cv2.rectangle(frame, (0, 65), (round(width * progress), 71), (94, 216, 140), -1)
    cv2.imshow("uav_cam calibration", frame)
    if cv2.waitKey(10) & 0xff in (27, ord("q"), ord("Q")):
        raise KeyboardInterrupt


def report_errors(ids, errors):
    print("逐帧重投影 RMS（px，# 为采集编号）")
    entries = ["#%02d %.3f" % (index, error) for index, error in zip(ids, errors)]
    for start in range(0, len(entries), 5):
        print("    ".join(entries[start:start + 5]), flush=True)


def collect(stream, args, size, pattern, samples, square, limit):
    # Keep original sample IDs across retries. Only corner coordinates stay in memory.
    views = {}
    sequence = 0
    steady = SteadyBoard(size)
    blocked = None
    notice = "Show the entire board, then hold it still for %.1f s" % steady.hold_seconds
    start = time.monotonic()
    next_status = 0
    pending = ""
    if not args.images:
        print("请移动到新位置后停稳至少 %.1f 秒，看到采集编号后再移动。" % steady.hold_seconds, flush=True)
    for gray in stream:
        if gray is None:
            raise ValueError("图像读取失败，请检查输入目录")
        if gray.shape[::-1] != size:
            raise ValueError("输入分辨率 %dx%d 与配置 %dx%d 不同，不能混用" % (*gray.shape[::-1], *size))
        now = time.monotonic()
        if not args.images and args.timeout and now - start >= args.timeout:
            break
        corners = find_corners(gray, pattern)
        if blocked is not None and (corners is None or new_view(corners, [blocked], size)):
            blocked = None
        candidate = corners is not None and blocked is None and new_view(corners, views.values(), size)
        accepted = candidate if args.images else steady.update(corners if candidate else None, now)
        if corners is None:
            status, hint = "Show full board", "请完整展示棋盘并保持清晰"
        elif not candidate:
            status, hint = "Move / tilt board", "请改变棋盘位置、距离或倾角"
        else:
            status, hint = "Hold still", "请停稳棋盘，保持角点位置稳定"
        if accepted:
            sequence += 1
            views[sequence] = corners
            status = "Captured #%02d" % sequence
            print("已采集 %d/%d（#%02d）" % (len(views), samples, sequence), flush=True)
            next_status = now + 3
        elif not args.images and now >= next_status:
            print(hint, flush=True)
            next_status = now + 3
        if args.preview:
            preview_frame(gray, corners, pattern, len(views), samples, status, steady.progress, notice)
        if not accepted:
            continue
        steady.reset()
        if len(views) < samples:
            continue

        ids = list(views)
        try:
            result = calibrate(list(views.values()), pattern, square, size, limit)
        except CoverageError as exc:
            pending = str(exc)
            notice = "Add another tilted view near a different edge"
            samples += 1
            print(pending, flush=True)
            continue
        except ReprojectionError as exc:
            report_errors(ids, exc.errors)
            worst = ids[exc.worst]
            rejected = views.pop(worst)
            if not args.images and worst == sequence:
                # Do not repeatedly recapture a rejected board that has not moved.
                blocked = rejected
            pending = "%s，已剔除 #%02d（%.3f px）" % (exc, worst, exc.errors[exc.worst])
            notice = "RMS %.3f px | Removed #%02d (%.3f px) | Take one new view" % (
                exc.rms, worst, exc.errors[exc.worst])
            print("%s。保留 %d 个视角，请补拍 1 个新视角。" % (pending, len(views)), flush=True)
            if sum(e > limit for e in exc.errors) * 2 >= len(ids):
                print("至少半数视角误差偏高，请检查棋盘平整度、对焦、光照与镜头模型。", flush=True)
            continue
        meta = result["calibration"]
        meta["sample_ids"] = ids
        report_errors(ids, meta["per_view_rms_px"])
        return result

    if pending:
        raise ValueError("%s。补拍未完成，未写入标定文件" % pending)
    raise ValueError("有效视角不足，已采集 %d/%d，未写入标定文件" % (len(views), samples))


def save_intrinsics(path, result, force):
    """Complete the YAML before exposing it to the publisher."""
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(mode="w", dir=str(path.parent), encoding="utf-8", delete=False) as temp:
        temporary = Path(temp.name)
        try:
            yaml.safe_dump(result, temp, sort_keys=False)
            temp.flush()
            if force and path.exists():
                backup = path.with_name(path.name + "." + datetime.now().strftime("%Y%m%d-%H%M%S-%f") + ".bak")
                os.link(path, backup)
                print("旧内参备份", backup)
                os.replace(temporary, path)
            else:
                os.link(temporary, path)  # 防止在采样期间出现的文件被意外覆盖
        finally:
            temporary.unlink(missing_ok=True)


def main():
    args = arguments()
    if args.vehicle:
        source = args.vehicle / "camera/camera.yaml"
    elif args.config:
        source = args.config
    else:
        source = Path(rospkg.RosPack().get_path("uav_cam")) / "config/camera.yaml"
    source = source.expanduser().absolute()
    config = load_camera_config(source)
    output = args.output or camera_file(config, "calibration_file", "intrinsics.yaml", for_write=True)
    if not output:
        raise ValueError("未配置标定文件，请指定 --output")
    output = output.expanduser().absolute()
    mount_file = camera_file(config, "extrinsics_file", "extrinsics.yaml", for_write=True)
    if output.resolve() == source.resolve() or (mount_file and output.resolve() == mount_file.resolve()):
        raise ValueError("内参文件不能覆盖运行配置或外参文件")
    if output.exists() and not args.force:
        raise ValueError("%s 已存在，如需备份后重标定请加 --force" % output)
    if args.preview and not os.environ.get("DISPLAY"):
        raise ValueError("没有图形桌面，请去掉 --preview")
    settings = capture_options(config)
    size = (settings["width"], settings["height"])
    board = config.get("checkerboard", {})
    if not isinstance(board, dict):
        raise ValueError("checkerboard 需要指定内角点和格长等参数")
    pattern = (int(board.get("columns", 9)), int(board.get("rows", 6)))
    samples = int(board.get("samples", 20)) if args.samples is None else args.samples
    square = float(board.get("square_mm", 25)) if args.square_mm is None else args.square_mm
    limit = float(board.get("max_rms_px", 1))
    if (min(pattern) < 3 or samples < 10 or not math.isfinite(args.timeout) or args.timeout < 0
            or not all(math.isfinite(v) and v > 0 for v in (square, limit))):
        raise ValueError("请检查棋盘参数、超时与误差阈值，至少需要 10 个不同视角")
    print("配置 %s\n%d×%d 像素，%d×%d 内角点，单格 %.3f mm，目标 %d 个视角" %
          (source, *size, *pattern, square, samples), flush=True)
    try:
        with frames(settings, args.images) as stream:
            result = collect(stream, args, size, pattern, samples, square, limit)
    finally:
        if args.preview:
            cv2.destroyAllWindows()
    result["calibration"]["date_utc"] = datetime.now(timezone.utc).isoformat(timespec="seconds")
    save_intrinsics(output, result, args.force)
    print("重投影 RMS %.3f px，内参已保存到 %s" % (result["calibration"]["rms_px"], output))


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        sys.exit("已取消标定")
    except (ValueError, TypeError, KeyError, OSError, yaml.YAMLError, cv2.error) as exc:
        sys.exit("[ERROR] " + str(exc))
