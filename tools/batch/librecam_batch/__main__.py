"""Command line of the batch tool.

    python -m librecam_batch gui
    python -m librecam_batch crawl ROOT [ROOT ...] -o runfile.json [--format xml] [options]
    python -m librecam_batch convert runfile.json runfile.xml
    python -m librecam_batch run runfile.json [--librecam PATH] [-- extra librecam batch options]
"""

from __future__ import annotations

import argparse
import sys
from typing import Optional

from . import jobfile, runner
from .crawl import find_sequences, unique_names


def _tracking(args) -> dict:
    tracking: dict = {"target_points": args.target}
    if args.no_robust:
        tracking["robust"] = False
    else:
        tracking["robust"] = True
    return tracking


def crawl_command(args) -> int:
    sequences = []
    for root in args.root:
        sequences.extend(find_sequences(root, min_frames=args.min_frames, max_depth=args.max_depth))
    if not sequences:
        print("no image sequences found", file=sys.stderr)
        return 1
    names = unique_names(sequences)
    jobs = []
    for seq, name in zip(sequences, names):
        first, last = seq.longest_run()
        if args.skip_head:
            first = min(last, first + args.skip_head)
        note = "  ({} missing)".format(seq.missing) if seq.missing else ""
        print("{:<28} {:>5} frames  {}-{}{}  {}".format(name, seq.count, first, last, note, seq.pattern))
        jobs.append(jobfile.job_for(seq, name=name, first=first, last=last))
    if args.list_only:
        return 0
    defaults = {"output_dir": args.output_dir, "fit_lens": not args.no_lens, "tracking": _tracking(args),
                "solve": {"enabled": not args.no_solve, "loss": "cauchy"}}
    if args.focal_mm is not None:
        if not args.sensor_mm:
            print("--focal-mm needs --sensor-mm (the sensor width in millimetres)", file=sys.stderr)
            return 2
        if args.focal_px is not None:
            print("give the focal length once: --focal-px, or --focal-mm with --sensor-mm", file=sys.stderr)
            return 2
        defaults["focal_mm"], defaults["sensor_width_mm"] = args.focal_mm, args.sensor_mm
    elif args.focal_px is not None:
        defaults["focal_px"] = args.focal_px
    if args.overwrite:
        defaults["overwrite"] = True
    if args.matte:
        defaults["matte"] = args.matte
    document = jobfile.build_document(jobs, defaults)
    if not args.output:
        print("no -o given: nothing written", file=sys.stderr)
        return 0
    fmt = jobfile.write(args.output, document, None if args.format == "auto" else args.format)
    print("wrote {} job(s) to {} ({})".format(len(jobs), args.output, fmt))
    return 0


def convert_command(args) -> int:
    document = jobfile.read(args.input)
    fmt = jobfile.write(args.output, document, None if args.format == "auto" else args.format)
    print("wrote {} ({})".format(args.output, fmt))
    return 0


def run_command(args) -> int:
    exe = runner.find_librecam(args.librecam)
    if not exe:
        print("cannot find the librecam program: give --librecam PATH, set $LIBRECAM, or put it on the PATH",
              file=sys.stderr)
        return 3
    return runner.run_batch(exe, args.runfile, args.extra, on_line=print)


def main(argv: Optional[list] = None) -> int:
    parser = argparse.ArgumentParser(prog="librecam_batch", description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="command")
    sub.add_parser("gui", help="open the wizard")

    c = sub.add_parser("crawl", help="find plates under folders and write a run file")
    c.add_argument("root", nargs="+", help="folder(s) to search")
    c.add_argument("-o", "--output", help="the run file to write (.json or .xml)")
    c.add_argument("--format", choices=("auto", "json", "xml"), default="auto")
    c.add_argument("--min-frames", type=int, default=5, help="shortest sequence to list (default 5)")
    c.add_argument("--max-depth", type=int, default=None, help="folder levels below each root (default: no limit)")
    c.add_argument("--target", type=int, default=100, help="points to keep alive (default 100)")
    c.add_argument("--output-dir", default=".autotracking", help="where projects are saved; relative to each plate")
    c.add_argument("--skip-head", type=int, default=0, help="leave out the first N frames of each plate's run")
    c.add_argument("--no-solve", action="store_true", help="track only")
    c.add_argument("--no-lens", action="store_true", help="do not estimate lens distortion")
    c.add_argument("--no-robust", action="store_true", help="plain tracking without the occlusion, backward and moving-object steps")
    c.add_argument("--matte", help="an occluding matte sequence for every plate")
    c.add_argument("--focal-mm", type=float, help="known focal length in millimetres (needs --sensor-mm)")
    c.add_argument("--sensor-mm", type=float, help="sensor width in millimetres")
    c.add_argument("--focal-px", type=float, help="known focal length in pixels")
    c.add_argument("--overwrite", action="store_true", help="run again even when the project exists")
    c.add_argument("--list", dest="list_only", action="store_true", help="only list what was found")

    v = sub.add_parser("convert", help="convert a run file between JSON and XML")
    v.add_argument("input")
    v.add_argument("output")
    v.add_argument("--format", choices=("auto", "json", "xml"), default="auto")

    r = sub.add_parser("run", help="run a run file with librecam batch")
    r.add_argument("runfile")
    r.add_argument("--librecam", help="the librecam program")
    r.add_argument("extra", nargs="*", help="further options for librecam batch (after --)")

    args = parser.parse_args(argv)
    if args.command in (None, "gui"):
        from .gui import main as gui_main
        gui_main()
        return 0
    return {"crawl": crawl_command, "convert": convert_command, "run": run_command}[args.command](args)


if __name__ == "__main__":
    sys.exit(main())
