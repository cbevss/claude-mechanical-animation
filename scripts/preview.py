#!/usr/bin/env python3
"""Turn rendered frames into a looping animation or a labelled contact sheet. Needs Pillow.

    python preview.py anim frames/ --out preview.webp --fps 24 --width 480
    python preview.py anim frames/ --out preview.gif --fps 24 --width 480
    python preview.py sheet frames/ --out sheet.png --columns 4 --count 8
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path


def pick(paths: list, count: int) -> list:
    """`count` evenly spaced items, always including the first and last."""
    if count <= 0 or count >= len(paths):
        return list(paths)
    if count == 1:
        return [paths[0]]
    return [paths[round(i * (len(paths) - 1) / (count - 1))] for i in range(count)]


def frame_number(path: Path) -> int:
    digits = "".join(c for c in path.stem.rsplit("_", 1)[-1] if c.isdigit())
    return int(digits) if digits else 0


def build(args) -> None:
    from PIL import Image, ImageDraw

    frames = sorted(Path(args.folder).glob("*.png"), key=lambda p: (frame_number(p), p.name))
    if not frames:
        raise FileNotFoundError(f"no PNG frames in {args.folder}")

    def load(path):
        with Image.open(path) as source:
            image = source.convert("RGB")
        height = round(image.height * args.width / image.width)
        return image.resize((args.width, height), Image.LANCZOS)

    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    if args.command == "anim":
        images = [load(p) for p in frames]
        if out.suffix.lower() not in (".gif", ".webp"):
            raise ValueError("--out must end in .webp or .gif")
        if out.suffix.lower() == ".webp":
            # Full colour, so gradients in rendered backgrounds do not band as they do in a GIF.
            ticks = [round(1000 * i / args.fps) for i in range(len(images) + 1)]
            images[0].save(out, save_all=True, append_images=images[1:], loop=0, quality=args.quality, method=6,
                           duration=[b - a for a, b in zip(ticks, ticks[1:])])
            print(f"{out}: {out.stat().st_size / 1024:.0f} kB from {len(frames)} frames")
            return
        # One shared palette from a sample of frames stops the background shimmering.
        strip = Image.new("RGB", (args.width, images[0].height * 4))
        for row, image in enumerate(pick(images, 4)):
            strip.paste(image, (0, row * images[0].height))
        palette = strip.quantize(colors=args.colours, method=Image.MEDIANCUT)
        converted = [i.quantize(palette=palette, dither=Image.NONE) for i in images]
        # GIF delays are whole centiseconds; spread the rounding so the loop keeps its length.
        ticks = [round(100 * i / args.fps) for i in range(len(converted) + 1)]
        durations = [10 * (b - a) for a, b in zip(ticks, ticks[1:])]
        converted[0].save(out, save_all=True, append_images=converted[1:], duration=durations, loop=0,
                          optimize=True, disposal=1)
    else:
        chosen = pick(frames, args.count)
        tiles = [load(p) for p in chosen]
        rows = (len(tiles) + args.columns - 1) // args.columns
        sheet = Image.new("RGB", (args.columns * args.width, rows * tiles[0].height), (20, 20, 22))
        draw = ImageDraw.Draw(sheet)
        for index, (tile, path) in enumerate(zip(tiles, chosen)):
            x, y = (index % args.columns) * args.width, (index // args.columns) * tile.height
            sheet.paste(tile, (x, y))
            draw.rectangle([x, y, x + 74, y + 18], fill=(20, 20, 22))
            draw.text((x + 6, y + 4), f"frame {frame_number(path)}", fill=(235, 235, 235))
        sheet.save(out, optimize=True)
    print(f"{out}: {out.stat().st_size / 1024:.0f} kB from {len(frames)} frames")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="command", required=True)
    gif = sub.add_parser("anim", help="looping animated WebP or GIF, chosen by the --out suffix")
    gif.add_argument("--quality", type=int, default=82, help="WebP quality")
    gif.add_argument("--fps", type=float, default=24.0)
    gif.add_argument("--colours", type=int, default=255, help="GIF palette size")
    sheet = sub.add_parser("sheet", help="labelled contact sheet")
    sheet.add_argument("--columns", type=int, default=4)
    sheet.add_argument("--count", type=int, default=8)
    for one in (gif, sheet):
        one.add_argument("folder")
        one.add_argument("--out", required=True)
        one.add_argument("--width", type=int, default=480, help="width of one frame")
    args = parser.parse_args(argv)
    try:
        build(args)
    except ImportError:
        print("error: Pillow is required: python -m pip install pillow", file=sys.stderr)
        return 2
    except (OSError, ValueError) as problem:
        print(f"error: {problem}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
