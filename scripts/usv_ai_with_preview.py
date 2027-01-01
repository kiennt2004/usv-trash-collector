#!/usr/bin/env python3
"""
Trình khởi chạy trung gian cho usv_ai_node.py kèm luồng xem trực tiếp Camera AI qua Web (MJPEG :8089).

Ưu điểm:
  - Không cần sửa trực tiếp file usv_ai_node.py bên trong ~/AI_Pi5/robot_trash_2/.
  - Tương thích với cả bản code cũ đang chạy ổn trên Pi 5 lẫn bản cập nhật mới từ repo Camera AI.
  - 0% chi phí CPU khi không có ai mở web xem camera.
  - Tự chuyển thư mục làm việc về gốc repo AI để luôn đọc đúng config.yaml & models/.

Ví dụ:
    python3 scripts/usv_ai_with_preview.py \
      --ai-script ~/AI_Pi5/robot_trash_2/ros2_usv_ai/usv_ai_node.py \
      --web-port 8089 -- --source picam
"""

from __future__ import annotations

import argparse
import os
from pathlib import Path
import runpy
import sys


def _ensure_usv_navigation_importable() -> None:
    try:
        import usv_navigation.ai_mjpeg_server  # noqa: F401
        return
    except ImportError:
        ws_root = Path(__file__).resolve().parent.parent
        src_pkg = ws_root / "src" / "usv_navigation"
        if src_pkg.is_dir() and str(src_pkg) not in sys.path:
            sys.path.insert(0, str(src_pkg))


def _default_ai_script() -> str:
    for cand in (
        Path.home() / "AI_Pi5" / "robot_trash_2" / "ros2_usv_ai" / "usv_ai_node.py",
        Path.home() / "AI_Pi5" / "ros2_usv_ai" / "usv_ai_node.py",
        Path.home() / "robot_trash_2" / "robot_trash_2" / "ros2_usv_ai" / "usv_ai_node.py",
    ):
        if cand.is_file():
            return str(cand)
    return str(Path.home() / "AI_Pi5" / "robot_trash_2" / "ros2_usv_ai" / "usv_ai_node.py")


def main() -> None:
    parser = argparse.ArgumentParser(description="Launch usv_ai_node.py with on-demand MJPEG web preview")
    parser.add_argument(
        "--ai-script",
        default=_default_ai_script(),
        help="Đường dẫn tới ros2_usv_ai/usv_ai_node.py",
    )
    parser.add_argument("--web-host", default="0.0.0.0")
    parser.add_argument("--web-port", type=int, default=8089, help="Cổng HTTP MJPEG (0 để tắt)")
    parser.add_argument("--jpeg-quality", type=int, default=68)
    parser.add_argument("--max-fps", type=float, default=10.0)
    args, passthrough = parser.parse_known_args()

    if passthrough and passthrough[0] == "--":
        passthrough = passthrough[1:]

    ai_script = Path(args.ai_script).expanduser().resolve()
    if not ai_script.is_file():
        print(f"[AI-PREVIEW] Không tìm thấy file node AI: {ai_script}", file=sys.stderr, flush=True)
        raise SystemExit(1)

    ai_root = ai_script.parent.parent
    if str(ai_root) not in sys.path:
        sys.path.insert(0, str(ai_root))
    os.chdir(str(ai_root))

    server = None
    uninstall_hook = None

    if args.web_port > 0:
        _ensure_usv_navigation_importable()
        from usv_navigation.ai_mjpeg_server import MjpegPreviewServer, install_pipeline_hook

        draw_fn = None
        pipeline_cls = None
        try:
            import usv_env_pipeline  # type: ignore[import-not-found]

            pipeline_cls = getattr(usv_env_pipeline, "USVEnvPipeline", None)
            draw_fn = getattr(usv_env_pipeline, "draw_usv_overlay", None)
        except Exception as exc:  # noqa: BLE001
            print(f"[AI-PREVIEW] Cảnh báo: không import được usv_env_pipeline ({exc}) -> chạy AI không preview.", file=sys.stderr, flush=True)

        if pipeline_cls is not None:
            server = MjpegPreviewServer(
                host=args.web_host,
                port=args.web_port,
                jpeg_quality=args.jpeg_quality,
                max_fps=args.max_fps,
                draw_fn=draw_fn,
            )
            if server.start():
                uninstall_hook = install_pipeline_hook(pipeline_cls, server)
                print(
                    f"[AI-PREVIEW] Luồng Camera AI MJPEG sẵn sàng tại http://{args.web_host}:{server.bound_port}/stream.mjpg "
                    "(on-demand: 0% CPU khi không mở xem).",
                    flush=True,
                )
            else:
                print(
                    f"[AI-PREVIEW] Cảnh báo: cổng {args.web_port} đang bận -> bỏ qua web preview, vẫn chạy Camera AI bình thường.",
                    file=sys.stderr,
                    flush=True,
                )
                server = None

    sys.argv = [str(ai_script), *passthrough]
    try:
        runpy.run_path(str(ai_script), run_name="__main__")
    finally:
        if uninstall_hook is not None:
            uninstall_hook()
        if server is not None:
            server.stop()


if __name__ == "__main__":
    main()
