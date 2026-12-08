"""独立预览 EP 图传的黄线识别，可切换各处理图层。"""

import argparse
from time import perf_counter

from track_io import TrackFeed, add_connection_arguments, connect_ep, demo_reader, load_image, open_camera
from track_overlay import OverlayWindow, vision_status
from track_vision import track_frame


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--image", help="打开本地赛道图片")
    source.add_argument("--demo", action="store_true", help="播放合成赛道")
    add_connection_arguments(parser)
    args = parser.parse_args()
    if args.image:
        result = track_frame(load_image(args.image), perf_counter())
        window = OverlayWindow("EP 黄线叠加 · 本地图像")
        window.show(lambda: (result, 0.0), lambda image, _: "静态图像 · {} 组双黄边".format(len(image.lane.pairs)))
    elif args.demo:
        with TrackFeed(demo_reader()) as feed:
            OverlayWindow("EP 黄线叠加 · 离线演示").show(feed.display, vision_status)
    else:
        with connect_ep(args) as ep, open_camera(ep, args.resolution) as read_frame, TrackFeed(read_frame) as feed:
            OverlayWindow("EP 黄线叠加 · 实时图传").show(feed.display, vision_status)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit(130)
    except (RuntimeError, OSError) as error:
        raise SystemExit(str(error)) from error
