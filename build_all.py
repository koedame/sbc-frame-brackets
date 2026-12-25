"""Generate 3MF, STL and STEP files and the HTML viewer for the brackets (board x mount x orientation x without / with integrated standoffs).

Ready-made files for every model are attached to each GitHub release; build only when you change something.

Usage:
  python build_all.py --board PiB --mount 20 --orient flat-portrait --format 3mf
                                               # only what you need: here the PiB bracket (Raspberry Pi B size) for 20x20, flat portrait, as 3MF
  python build_all.py --board PiB --check      # also check interference with the frame and board, unsupported areas, print time,
                                               # that the bracket is held (moved 0.3 mm forward, up or down, it hits the frame) and that flat head
                                               # screws stay below the back of the flat plates, and that every extrude() in the
                                               # scripts names its direction; for DIN rail
                                               # against steel and aluminium rails, and whether the leaf springs can bend far enough to push on;
                                               # for a screwless version, that the board moved 0.5 mm along its plane hits the bracket (located),
                                               # that lifted 0.3 mm it still touches every claw, clip and side post, or the cradle (held down:
                                               # at least 0.001 mm3, as a side pin touches only on a corner), that the claws, clips and the tabs
                                               # under them keep out of the plug zones, and the strain of the clips
                                               # (exit 1 if a check fails)
  python build_all.py --check --board-step vim1s-pcba-3d-v11.stp --board-step ROCK5B_v1.42_3D.step
                                               # check against the boards' official 3D models (not put in viewer.html)
  python build_all.py --coupons                # also write fit test coupons (clearance 0.00 / 0.05 / 0.10 mm)
  python build_all.py                          # everything (every model in 3MF, STL and STEP, and viewer.html) to models/
  python build_all.py --check --jobs 2         # the boards are built and checked in separate processes, by default as many at once as
                                               # there are CPUs and free memory for (--jobs); the output is the same, board by board

pack_release.py arranges what a full build with --coupons wrote into the files of a release (one zip per bracket).

Requirements: Python 3.12 to 3.14, build123d (plus trimesh, shapely, networkx, rtree and manifold3d for --check)
"""
import argparse, ast, glob, json, os, sys
from concurrent.futures import ProcessPoolExecutor
from multiprocessing import get_context
from pathlib import Path
from build123d import Pos, Compound, Mesher, export_step, export_stl
import sbc_brackets as sb

HERE = os.path.dirname(os.path.abspath(__file__))
FORMATS = ["3mf", "stl", "step", "viewer"]
BED = 256.0                                   # size of the build plate the 3MF and STL are placed on (centred)
RETAIN_D = 0.3                                # retention: moved this far forward, up or down, the bracket must hit what it is on
RETAIN = {"forward": (0, RETAIN_D, 0), "up": (RETAIN_D, 0, 0), "down": (-RETAIN_D, 0, 0)}
LOCATE_D = 0.5
HELD_MIN = 0.001
LOCATE = {"+x": (LOCATE_D, 0, 0), "-x": (-LOCATE_D, 0, 0), "+y": (0, LOCATE_D, 0), "-y": (0, -LOCATE_D, 0)}
JOB_GIB, JOB_GIB_OFFICIAL = 1.5, 3.0


def model_id(B, series, spacer, orient=sb.UPRIGHT, screwless=False):
    """PiB_2020_upright-portrait, PiB_2020_upright-portrait_standoffs, PiB_2020_upright-portrait_screwless,
    PiB_2020_flat-portrait, ...: every part of the name is always there, so the files of one mount sort and read as a list of
    orientations"""
    return f"{B.name}_{sb.mount_tag(series)}_{orient}" + ("_standoffs" if spacer else "") + ("_screwless" if screwless else "")


def on_plate(shape):
    bb = shape.bounding_box()
    return Pos(BED / 2 - (bb.min.X + bb.max.X) / 2, BED / 2 - (bb.min.Y + bb.max.Y) / 2, -bb.min.Z) * shape   # centre it, keeping the print orientation


def write_3mf(shape, path, name):
    m = Mesher(); m.add_shape(on_plate(shape), linear_deflection=0.02, angular_deflection=0.2, part_number=name); m.write(path)


def write(shape, formats, out, name):
    """Write a model in the formats asked for: 3MF and STL laid on the build plate as printed, STEP where it is"""
    if "3mf" in formats:
        write_3mf(shape, os.path.join(out, name + ".3mf"), name)
    if "stl" in formats:
        export_stl(on_plate(shape), os.path.join(out, name + ".stl"), tolerance=0.02, angular_tolerance=0.2)
    if "step" in formats:
        export_step(shape, os.path.join(out, name + ".step"))


def mesh(shape, tol=0.08, nd=2):
    v, t = (sb.world() * shape).tessellate(tol, 0.3)
    return dict(v=[round(c, nd) for p in v for c in (p.X, p.Y, p.Z)], t=[i for tri in t for i in tri])


def overlap(s, parts, doubts, what):
    """Interference between the bracket and a board: the volume (mm3) shared with its solid parts (common_volume), and for parts
    that are only surfaces, the area (mm2) of surface inside the bracket (surface_area). Both add to doubts if OCC and the meshes
    disagree"""
    from checks_overlap import common_volume, surface_area
    vol, shells = 0.0, []
    sbb = s.bounding_box()
    for g in parts:
        gb = g.bounding_box()
        if (gb.min.X > sbb.max.X or gb.max.X < sbb.min.X or gb.min.Y > sbb.max.Y or gb.max.Y < sbb.min.Y
                or gb.min.Z > sbb.max.Z or gb.max.Z < sbb.min.Z):
            continue
        if g.solids():
            vol += common_volume(s, g, doubts, what)
        else:
            shells.append(g)
    return vol, (surface_area(s, shells, doubts, what) if shells else 0.0)


def undirected_extrudes():
    """The extrude() calls in the scripts that neither name the direction (dir=) nor go both ways (both=True). Without dir,
    build123d extrudes along the face's normal, and a Polygon's normal depends on which way its points go round: a profile
    mirrored by a sign turns the other way and extrudes backwards"""
    found = []
    for f in sorted(glob.glob(os.path.join(HERE, "*.py"))):
        for n in ast.walk(ast.parse(Path(f).read_text(encoding="utf-8"))):
            if (isinstance(n, ast.Call) and getattr(n.func, "id", getattr(n.func, "attr", None)) == "extrude"
                    and not any(k.arg == "dir" or (k.arg == "both" and getattr(k.value, "value", None) is True)
                                for k in n.keywords)):
                found.append(f"{os.path.basename(f)}:{n.lineno}")
    return found


def disagree(doubts):
    """The overlaps that OCC and the meshes measured differently (checks_overlap), for the end of a model's line"""
    return "" if not doubts else "  OCC and mesh disagree (check fails): " + "; ".join(doubts)


def default_jobs(n, job_gib, cgroup="/sys/fs/cgroup", meminfo="/proc/meminfo"):
    """How many boards to build at once: at most n, the CPUs this process may use (affinity, capped by the cgroup's cpu.max),
    and the free memory divided by job_gib. Free memory is the cgroup's memory.max - memory.current + inactive_file
    (page cache the kernel can drop), or MemAvailable when the cgroup has no limit"""
    cpus = len(os.sched_getaffinity(0))
    try:
        quota, period = Path(f"{cgroup}/cpu.max").read_text().split()
        if quota != "max":
            cpus = min(cpus, int(quota) // int(period))
    except (OSError, ValueError):
        pass
    free = None
    try:
        limit = Path(f"{cgroup}/memory.max").read_text().strip()
        if limit != "max":
            stat = dict(line.split() for line in Path(f"{cgroup}/memory.stat").read_text().splitlines())
            free = int(limit) - int(Path(f"{cgroup}/memory.current").read_text()) + int(stat.get("inactive_file", 0))
    except (OSError, ValueError):
        pass
    if free is None:
        free = next(int(line.split()[1]) * 1024 for line in Path(meminfo).read_text().splitlines() if line.startswith("MemAvailable:"))
    return max(1, min(n, cpus, int(free / (job_gib * 2**30))))


def build_board(job):
    """Build (and with --check, check) one board's cradle and then all its models, in one process: the cradle's meshes and
    the official 3D models are reused by every model of the board, and nothing is shared with other boards. Returns the
    lines to print, the failed models, how many were checked and what the board adds to viewer.html"""
    name, a, steps = job
    B = next(B for B in sb.BOARDS if B.name == name)
    viewer = "viewer" in a.format
    if a.check:
        import checks_print as cp, checks_time as ct, checks_overlap as co
    official = [(os.path.basename(p), sb.official(p)[1]) for p in steps]
    boards_chk = official or [("board", [B.ghost()])]   # what the board overlap is measured against (board frame)
    frames = {s: sb.mount_frames(s, 300) for s in a.mount}
    lines = []; models = []; ghosts = {}; cradles = {}; failed = []; n_checked = 0
    if B.cradle():   # a board with no mounting holes snaps into a cradle that is screwed on
        n, c = f"{B.name}_cradle", B.cradle()
        write(c, a.format, a.out, n)
        bb = c.bounding_box()
        line = f"{n:40s} size {[round(x, 1) for x in (bb.size.X, bb.size.Y, bb.size.Z)]} mm  volume {round(c.volume / 1000, 1)} cm3"
        if a.check:
            hits = []; doubts = []; bad = len(c.solids()) != 1
            for lab, gs in boards_chk:
                v, ar = overlap(B.cradle_placed(), gs, doubts, lab)
                hits.append(f"{lab} overlap {v:.2f} mm3" + ("" if all(g.solids() for g in gs) else f" + {ar:.2f} mm2 of surface"))
                bad |= round(v, 2) > 0 or round(ar, 2) > 0
            unsup = cp.unsupported(c)[0]
            bad |= unsup > 0 or bool(doubts)
            line += (f"  {'  '.join(hits)}  unsupported {unsup} mm2  ~{ct.estimate(c)['min']} min"
                     + ("" if len(c.solids()) == 1 else f"  {len(c.solids())} separate solids (must be 1)")
                     + disagree(doubts))
            n_checked += 1
            if bad:
                failed.append(n)
        lines.append(line)
        boards_chk = [(lab, gs + [B.cradle_placed()]) for lab, gs in boards_chk]   # the brackets must clear it too
    for orient, series, spacer, screwless in [(o, se, sp, sl) for o in a.orient for se in a.mount for sp, sl in sb.variants(B, o)]:
        n = model_id(B, series, spacer, orient, screwless)
        M = sb.place(B, orient, series)
        Bs = B.screwless_board() if screwless else B
        gk = ((B.name if orient == sb.UPRIGHT else f"{B.name}_{sb.mount_tag(series)}_{orient}")   # board shown with this model
              + ("_screwless" if screwless else ""))
        cradle = B.cradle() and not screwless
        if viewer and gk not in ghosts:
            ghosts[gk] = mesh(Compound([M * Bs.ghost()]), 0.3)
            if cradle:
                cradles[gk] = mesh(M * B.cradle_placed())
        s = B.bracket(series, spacer, orient, screwless)
        write(s, a.format, a.out, n)
        bb = s.bounding_box()
        strain = B.screwless_strain() if screwless else None
        m = dict(id=n, name=B.name, title=B.title, series=series, mount=sb.mount_label(series), spacer=spacer,
                 orient=orient, orient_label=sb.ORIENTS[orient], ghost=gk, cradle=f"{B.name}_cradle" if cradle else None,
                 size=[round(x, 1) for x in (bb.size.X, bb.size.Y, bb.size.Z)], vol=round(s.volume / 1000, 1), min=None,
                 hole_d=B.hole_d, boss=(dict(B.standoffs, n=len(B.spacer_xy())) if spacer else None),
                 screwless=(dict(h=Bs.standoffs["h"], d=B.standoffs["d"], n=len(B.standoff_at), cradle=bool(B.cradle_def),
                                 pins=0 if B.cradle_def else len(B.pins()), claws=len(B.screwless_def.get("claws", [])),
                                 clips=len(B.screwless_def.get("clips", [])), side="side_pin_h" in B.screwless_def,
                                 strain=strain and round(strain[2] * 100, 2)) if screwless else None))
        line = f"{n:40s} size {m['size']} mm  volume {m['vol']} cm3"
        if a.check:
            hit_frame = []; loose = []; doubts = []
            for lab, fr in frames[series]:
                hit_frame.append(co.common_volume(s, fr, doubts, lab))
                loose += [f"{d} on the {lab}" for d, v in RETAIN.items()
                          if round(co.common_volume(Pos(*v) * s, fr, doubts, f"moved {d} on the {lab}"), 2) <= 0]
            hits = []; bad = any(round(v, 2) > 0 for v in hit_frame) or len(s.solids()) != 1 or bool(loose)
            dh = Bs.standoffs["h"] - B.standoffs["h"]
            chk = boards_chk if not screwless else (
                [(lab, [sb.moved(Pos(0, 0, dh), g) for g in gs]) for lab, gs in official] if official
                else [("board", [B.screwless_ghost()])])
            for lab, gs in chk:
                v, ar = overlap(s, [sb.moved(M, g) for g in gs], doubts, lab)
                hits.append(f"{lab} overlap {v:.2f} mm3" + ("" if all(g.solids() for g in gs) else f" + {ar:.2f} mm2 of surface"))
                bad |= round(v, 2) > 0 or round(ar, 2) > 0
            if orient.startswith("flat"):              # the plate lies on the frame: the screw heads have to sink into it
                v, _ = overlap(s, [M * h for h in B.flat_heads()], doubts, "flat head screws")
                hits.append(f"flat head screws overlap {v:.2f} mm3")
                bad |= round(v, 2) > 0
            if screwless:
                gd = B.screwless_ghost()
                free = [d for d, v in LOCATE.items()
                        if round(co.common_volume(s, M * Pos(*v) * gd, doubts, f"board moved {d}"), 2) <= 0]
                hooks = B.screwless_hooks()
                holds = [("cradle", B.screwless_features()[2][0])] if B.cradle_def else hooks
                slack = [nm for nm, f in holds
                         if co.common_volume(M * f, M * Pos(0, 0, RETAIN_D) * gd, doubts, f"board lifted at the {nm}") < HELD_MIN]
                zones = [M * z for _, z in B.screwless_zones([sb.moved(Pos(0, 0, dh), g).bounding_box()
                                                              for _, gs in official for g in gs])]
                tabs = B.screwless_features()[0]
                plug = sum(overlap(M * f, zones, doubts, "plug zones")[0] for f in tabs + [f for _, f in hooks]) if zones else 0.0
                hits.append(("located" if not free else f"not located: the board moves {LOCATE_D} mm " + ", ".join(free))
                            + ("  held down" if not slack else f"  not held down: lifted {RETAIN_D} mm it clears the " + ", ".join(slack))
                            + f"  plug zones overlap {plug:.2f} mm3"
                            + (f"  clip strain {strain[2]:.2%} (root {strain[0]} mm, tip {strain[1]} mm)" if strain else ""))
                bad |= bool(free) or bool(slack) or round(plug, 2) > 0 or bool(strain and strain[2] > sb.STRAIN_MAX)
            hit_board = "  ".join(hits)
            unsup = cp.unsupported(s)[0]
            bad |= unsup > 0
            m["min"] = ct.estimate(s)["min"]
            line += (f"  frame overlap {hit_frame[0]:.2f}" + "".join(f" ({lab} {v:.2f})" for (lab, _), v in zip(frames[series][1:], hit_frame[1:]))
                     + ("  held" if not loose else f"  not held: comes off when moved {RETAIN_D} mm " + ", ".join(loose))
                     + f"  {hit_board}  unsupported {unsup} mm2  ~{m['min']} min"
                     + ("" if len(s.solids()) == 1 else f"  {len(s.solids())} separate solids (must be 1)"))
            if series == "DIN":
                spring = sb.din_spring_hit(s, doubts)
                bad |= round(spring, 2) > 0
                line += f"  leaf spring travel {sb.din_spring_travel():.2f} mm overlap {spring:.2f} mm3"
            bad |= bool(doubts)
            line += disagree(doubts)
            n_checked += 1
            if bad:
                failed.append(n)
        lines.append(line)
        if viewer:
            m["mesh"] = mesh(s)
        models.append(m)
    return dict(lines=lines, failed=failed, checked=n_checked, ghosts=ghosts, cradles=cradles, models=models)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=os.path.join(HERE, "models"))
    ap.add_argument("--board-step", action="append", default=[], metavar="PATH",
                    help="a board's official 3D model (STEP, or STL for one published only as STL), used for the board interference check in place of the simplified board. "
                         "Repeat for several models; the file name tells which board it is (official_models in boards/<board>.json). Not put in viewer.html")
    ap.add_argument("--check", action="store_true", help="check every model built; exit 1 if any check fails")
    ap.add_argument("--coupons", action="store_true")
    ap.add_argument("--board", nargs="+", choices=[B.name for B in sb.BOARDS], default=[B.name for B in sb.BOARDS])
    ap.add_argument("--mount", nargs="+", choices=["20", "40", "DIN"], default=["20", "40", "DIN"])
    ap.add_argument("--orient", nargs="+", choices=list(sb.ORIENTS), default=list(sb.ORIENTS))
    ap.add_argument("--format", nargs="+", choices=FORMATS, default=FORMATS,
                    help="viewer.html shows only the models built in the same run")
    ap.add_argument("--jobs", type=int, metavar="N",
                    help="boards built at once, each in its own process (default: as many as there are CPUs and free memory for, "
                         f"{JOB_GIB:g} GiB each, {JOB_GIB_OFFICIAL:g} GiB with --board-step). 1 builds them one after another in this process")
    a = ap.parse_args()
    if a.jobs is not None and a.jobs < 1:
        ap.error("--jobs must be 1 or more")
    a.mount = [x if x == "DIN" else int(x) for x in a.mount]
    viewer = "viewer" in a.format
    os.makedirs(a.out, exist_ok=True)
    boards = [B for B in sb.BOARDS if B.name in a.board]
    if a.check and (bad := undirected_extrudes()):
        sys.exit("extrude() without dir= or both=True, so its direction follows the face's normal: " + ", ".join(bad))
    steps = {}
    for p in a.board_step:
        steps.setdefault(sb.official_board(p).name, []).append(p)
    jobs = [(B.name, a, steps.get(B.name, [])) for B in boards]
    n_jobs = a.jobs or default_jobs(len(jobs), JOB_GIB_OFFICIAL if a.board_step else JOB_GIB)
    models = []; ghosts = {}; cradles = {}; failed = []; n_checked = 0
    with ProcessPoolExecutor(n_jobs, mp_context=get_context("spawn")) as ex:
        for r in (map if n_jobs == 1 else ex.map)(build_board, jobs):
            print("\n".join(r["lines"]), flush=True)
            models += r["models"]; ghosts.update(r["ghosts"]); cradles.update(r["cradles"]); failed += r["failed"]
            n_checked += r["checked"]
    if a.coupons:
        for series in [x for x in a.mount if x != "DIN"]:
            for i, fit in enumerate(sb.COUPON_FITS):
                export_stl(sb.coupon(series, fit, i + 1), os.path.join(a.out, f"fit_test_{series}{series}_{i + 1}.stl"))
        print("Coupons: fit_test_*_1 = clearance 0.00 mm, _2 = 0.05 mm (same as the brackets), _3 = 0.10 mm. Told apart by the number of notches")
    if viewer:
        # Boards in the viewer are built only from the simplified shapes, which can be distributed. The official 3D models from
        # --board-step are used only for interference checks; not even a converted shape goes into viewer.html
        # (so the manufacturers' CAD data is not redistributed)
        data = dict(frames={s: mesh(sb.mount_frame(s, 260), 0.2) for s in a.mount},
                    ghosts=ghosts,
                    cradles=cradles,
                    models=models)
        tpl = Path(HERE, "viewer.tpl.html").read_text(encoding="utf-8")
        three = Path(HERE, "vendor", "three.min.js").read_text(encoding="utf-8")
        orbit = Path(HERE, "vendor", "OrbitControls.js").read_text(encoding="utf-8")
        lic = Path(HERE, "vendor", "LICENSE-three.txt").read_text(encoding="utf-8").strip()
        html = (tpl.replace("__THREE_LICENSE__", lic)
                   .replace("__THREE__", three.replace("</script", "<\\/script"))
                   .replace("__ORBIT__", orbit.replace("</script", "<\\/script"))
                   # The data comes from the board definitions; "<" escaped so that no string in it can close the <script>
                   .replace("__DATA__", json.dumps(data, separators=(",", ":")).replace("<", "\\u003c")))
        Path(a.out, "viewer.html").write_text(html, encoding="utf-8")
        print("Wrote viewer.html")
    if a.check:
        if failed:
            sys.exit(f"Checks failed for {len(failed)} of {n_checked} models: " + ", ".join(failed))
        print(f"Checks passed for all {n_checked} models")


if __name__ == "__main__":
    sys.path.insert(0, HERE)
    main()
