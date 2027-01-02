"""Generate a self-contained HTML replay and/or animated GIF."""
import argparse
import base64
from io import BytesIO
from pathlib import Path
import sys

from PIL import Image

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from PlanningControl.control.pure_pursuit import PurePursuit
from PlanningControl.environment.scenarios import SCENARIOS, make_scenario
from PlanningControl.visualization.dashboard import Dashboard


def record(scene, controller):
    if controller == "mpc":
        from PlanningControl.control.mpc import MPC
        return Dashboard(make_scenario(scene), MPC(), "MPC")
    return Dashboard(make_scenario(scene), PurePursuit(), "Pure Pursuit + P")


def export(dashboard, html=None, gif=None):
    for dest in (html, gif):
        if dest:
            dest.parent.mkdir(exist_ok=True, parents=True)
    frames, palette = [], None
    if html:
        template = Path(__file__).with_name("visualization") / "player.html"
        before, after = template.read_text(encoding="utf8").split("__FRAMES__")
        stream = html.open("w", encoding="utf8")
    try:
        if html:
            stream.write(before + "[")
        for i in range(len(dashboard.samples)):
            image = dashboard.frame(i)
            if html:
                buf = BytesIO()
                image.save(buf, "PNG", compress_level=2)
                data = base64.b64encode(buf.getvalue()).decode("ascii")
                stream.write(f'"data:image/png;base64,{data}",\n')
            if gif:
                if palette is None:
                    palette = image.quantize(colors=256)
                frames.append(image.quantize(palette=palette, dither=Image.Dither.NONE))
        if html:
            stream.write("]" + after)
    finally:
        if html:
            stream.close()
    if gif:
        frames[0].save(gif, save_all=True, append_images=frames[1:], loop=0,
                       duration=100, optimize=False, disposal=1)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--scene", choices=SCENARIOS, default="slow_car")
    parser.add_argument("--controller", choices=("pp", "mpc"), default="mpc")
    parser.add_argument("--html", type=Path, help="Standalone browser replay")
    parser.add_argument("--gif", type=Path, help="Animated GIF at 10 fps")
    args = parser.parse_args()
    if not args.html and not args.gif:
        args.html = Path(__file__).parent / "results" / f"{args.scene}-{args.controller}.html"
    if args.html and args.html.suffix.lower() != ".html":
        parser.error("--html expects an .html path")
    if args.gif and args.gif.suffix.lower() != ".gif":
        parser.error("--gif expects a .gif path")
    dashboard = record(args.scene, args.controller)
    export(dashboard, args.html, args.gif)
    print(f"{dashboard.duration:.1f} s, {len(dashboard.samples)} frames, "
          f"issues={dashboard.run.issues}, fallbacks={dashboard.fallbacks}")
    for path in (args.html, args.gif):
        if path:
            print(path.resolve())


if __name__ == "__main__":
    main()
