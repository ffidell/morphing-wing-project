"""Phase 8 runner, called by run_cfd.m:  python cfd_run.py job.json [--setup-only]

1. Draws and checks every wing shape. 2. Makes the meshes that are missing. 3. Solves the cases that are not finished.
--setup-only makes the mesh of the first case and applies its settings, without solving (a check of the tools).
"""
import csv
import hashlib
import json
import os
import sys
import tempfile
import time
import warnings

import numpy as np

import cfd_geometry as geo


def shapes(job):
    """Outline files, check table and picture. Returns {flap: outline}."""
    folder = os.path.join(job["out_dir"], "shapes")
    os.makedirs(folder, exist_ok=True)
    flaps = sorted({float(f) for f in aslist(job["shape_flaps"])} | {float(c["flap"]) for c in job["cases"]})
    out, rows = {}, []
    for f in flaps:
        o = geo.build(job["airfoil_file"], job["poses_file"], f)
        r = geo.check_outline(o)
        out[f] = o
        rows.append(r)
        np.savetxt(os.path.join(folder, "flap_%+03d.csv" % round(f)), geo.sample(o), delimiter=",", fmt="%.4f",
                   header="x_mm,y_mm", comments="")
        print("  flap %+5.1f deg: %s  (closed outline %s, furthest from the source points %.2f mm, largest kink %.2f deg)"
              % (f, "OK" if r["ok"] else "PROBLEM", "yes" if r["valid"] else "NO", r["max_dev_mm"], r["kink_deg"]))
    with open(os.path.join(folder, "shape_check.csv"), "w", newline="") as h:
        w = csv.DictWriter(h, list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    picture(out, os.path.join(folder, "shapes.png"))
    bad = [r["flap"] for r in rows if not r["ok"]]
    if bad:
        raise SystemExit("Stopped: the shape check failed at flap %s. See shapes/shape_check.csv." % bad)
    return out


def picture(outlines, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fl = sorted(outlines)
    col = plt.cm.viridis(np.linspace(0, 0.9, len(fl)))
    fig, ax = plt.subplots(2, 1, figsize=(12, 9.5), gridspec_kw={"height_ratios": [1, 1.7]})
    for f, c in zip(fl, col):
        P = geo.sample(outlines[f])
        P = np.vstack([P, P[:1]]) / 1000
        for a in ax:
            a.plot(P[:, 0], P[:, 1], color=c, lw=1.4, label="%+g°" % f)
    for a in ax:
        a.axvline(geo.X_FLEX * geo.CHORD / 1000, color="0.6", lw=0.8, ls="--", zorder=0)
        a.set_aspect("equal")
        a.set_ylabel("height (m)")
        a.spines[["top", "right"]].set_visible(False)
    ax[0].set_title("Whole section, 3.8 m chord", loc="left")
    ax[1].set_title("Moving part (dashed line: end of the fixed front, 70 % chord)", loc="left")
    ax[1].set_xlim(2.45, 3.9)
    ax[1].set_ylim(-0.62, 0.32)
    ax[1].set_xlabel("distance from the nose (m)")
    ax[1].legend(title="Flap angle", loc="lower left", frameon=False)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def aslist(v):
    return v if isinstance(v, list) else [v]


def case_name(c):
    tag = "" if c["turbulence"] == "sst" else "_" + c["turbulence"]
    return "%s_flap%+03d_alpha%+03d_%s%s" % (c["flow"], round(c["flap"]), round(c["alpha"]), c["mesh"], tag)


def settings_id(job, c):
    """Short code of everything that changes a result, so a changed setting is not mistaken for a finished case."""
    keys = ("turbulence_intensity", "viscosity_ratio", "residual", "first_order_iterations", "max_iterations", "check_every",
            "settle_checks", "tol_cl", "tol_cd", "tol_cm", "mesh")
    d = {**{k: job[k] for k in keys}, "level": job["levels"][c["mesh"]], "case": {k: c[k] for k in ("mach", "re", "T_K")}}
    return hashlib.sha1(json.dumps(d, sort_keys=True).encode()).hexdigest()[:10]


def finished(folder, c):
    p = os.path.join(folder, "result.json")
    if not os.path.exists(p):
        return False
    r = json.load(open(p))
    return r.get("shape_id") == c["shape_id"] and r.get("settings_id") == c["settings_id"]


def find_ansys(version):
    """Fluent is found through AWP_ROOT261. A MATLAB opened before Ansys was installed does not have it: read it from Windows."""
    name = "AWP_ROOT" + version.replace(".", "")
    if name in os.environ:
        return
    import winreg
    try:
        with winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, r"SYSTEM\CurrentControlSet\Control\Session Manager\Environment") as k:
            os.environ[name] = winreg.QueryValueEx(k, name)[0]
    except OSError:
        raise SystemExit("Ansys %s was not found on this computer (%s is not set)." % (version, name))


def main():
    job = json.load(open(sys.argv[1]))
    setup_only = "--setup-only" in sys.argv
    job["cases"] = aslist(job["cases"])
    sys.stdout.reconfigure(line_buffering=True)
    print("Shapes")
    outlines = shapes(job)
    if not job["cases"]:
        print("Shapes only: Fluent was not opened. Picture: %s" % os.path.join(job["out_dir"], "shapes", "shapes.png"))
        return

    find_ansys(job["fluent_version"])
    import ansys.fluent.core as pf
    import cfd_mesh
    import cfd_solve
    warnings.filterwarnings("ignore", module="cfd_")
    log = os.path.join(tempfile.gettempdir(), "phase8_fluent")       # Fluent's scratch files and logs, outside OneDrive
    os.makedirs(log, exist_ok=True)
    cores = job["cores_student"] if job["licence"] == "student" else job["cores_full"]

    def launch(mode):
        kw = {"dimension": 2} if mode == "solver" else {}
        for attempt in range(4):                     # right after one Fluent closes, the next may be refused
            try:
                return pf.launch_fluent(product_version=job["fluent_version"], mode=mode, precision="double",
                                        ui_mode="no_gui", processor_count=cores if mode == "solver" else 2,
                                        start_timeout=300, cwd=log, start_transcript=False, **kw)
            except Exception as e:
                err = e
                time.sleep(15)
        raise SystemExit("Fluent did not open. Close any other Fluent window and try again.\n%s" % str(err)[:500])

    todo = []
    for c in job["cases"]:
        folder = os.path.join(job["out_dir"], "cases", case_name(c))
        c["shape_id"] = geo.shape_id(outlines[float(c["flap"])])
        c["settings_id"] = settings_id(job, c)
        if not setup_only and finished(folder, c):
            print("%s: already finished, skipped" % case_name(c))
        else:
            todo.append((c, folder))
    if setup_only:
        todo = todo[:1]

    meshes = {}
    for c, _ in todo:
        key = (float(c["flap"]), c["mesh"])
        if key in meshes:
            continue
        meshes[key] = os.path.join(job["out_dir"], "mesh", "flap%+03d_%s.msh.h5" % (round(key[0]), key[1]))
        stamp = meshes[key].replace(".msh.h5", ".json")
        want = {**job["mesh"], **job["levels"][c["mesh"]], "shape_id": c["shape_id"], "recipe": cfd_mesh.VERSION}
        if os.path.exists(meshes[key]) and os.path.exists(stamp) and json.load(open(stamp)) == want:
            continue
        print("Mesh: flap %+g deg, %s" % key, flush=True)
        t = cfd_mesh.make_mesh(meshes[key], [outlines[key[0]]["spline"]], want, launch)
        json.dump(want, open(stamp, "w"))
        print("  made in %.0f s" % t, flush=True)

    walls = ["wing_lower", "wing_upper", "wing_te"]
    failed = []
    for i, (c, folder) in enumerate(todo, 1):
        name = case_name(c)
        print("Case %d of %d: %s" % (i, len(todo), name), flush=True)
        os.makedirs(folder, exist_ok=True)
        opt = {**job, "chord_mm": job["mesh"]["chord_mm"]}
        s = launch("solver")
        try:
            F = cfd_solve.setup(s, meshes[(float(c["flap"]), c["mesh"])], c, opt, walls)
            cells, quality = cfd_solve.cell_count(s, log)
            print("  %d cells (worst cell quality %.3f), speed %.1f m/s, pressure %.0f Pa" % (cells, quality, F["V"], F["p"]))
            c.update(cells=cells, mesh_quality=quality)
            if job["licence"] == "student" and cells > job["max_cells_student"]:
                raise RuntimeError("Mesh is over the Student limit in cfd_settings.m")
            if setup_only:
                print("  Settings accepted by Fluent. Nothing was solved.")
                continue
            r = cfd_solve.solve(s, c, opt, folder, walls, F, outlines[float(c["flap"])])
            print("  %s: lift %.4f, drag %.5f, moment %.4f, %d iterations, %.1f min"
                  % (r["status"], r["cl"], r["cd"], r["cm"], r["iterations"], r["seconds"] / 60), flush=True)
        except Exception as e:                       # one bad case must not stop an overnight set
            failed.append(name)
            print("  FAILED: %s" % str(e)[:600], flush=True)
        finally:
            s.exit()
    if not setup_only:
        table(job)
    if failed:
        raise SystemExit("%d case(s) failed: %s" % (len(failed), ", ".join(failed)))


def table(job):
    """results.csv: one row per finished case, and the cruise lift graph."""
    rows = []
    root = os.path.join(job["out_dir"], "cases")
    for d in sorted(os.listdir(root)):
        p = os.path.join(root, d, "result.json")
        if os.path.exists(p):
            rows.append({"case": d, **json.load(open(p))})
    if rows:
        with open(os.path.join(job["out_dir"], "results.csv"), "w", newline="") as h:
            w = csv.DictWriter(h, list(rows[0]))
            w.writeheader()
            w.writerows(rows)
        lift_curve(rows, os.path.join(job["out_dir"], "cruise_lift.png"))


def lift_curve(rows, path):
    """cruise_lift.png: lift against wing angle, one line per flap angle (medium mesh). Hollow points did not settle."""
    rows = [r for r in rows if r["flow"] == "cruise" and r["mesh"] == "medium"]
    flaps = sorted({r["flap"] for r in rows}, reverse=True)
    if not any(sum(r["flap"] == f for r in rows) > 1 for f in flaps):
        return                                       # one point is not a curve
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(9, 5.5))
    ax.grid(color="0.92", lw=0.8)
    ax.axhline(0, color="0.6", lw=0.8)
    col = ["#1f5fa8", "#c0561a"] if len(flaps) <= 2 else [plt.cm.viridis(v) for v in np.linspace(0, 0.85, len(flaps))]
    for f, k in zip(flaps, col):
        q = sorted((r for r in rows if r["flap"] == f), key=lambda r: r["alpha"])
        for p0, p1 in zip(q, q[1:]):
            ok = p0["status"] == p1["status"] == "settled"
            ax.plot([p0["alpha"], p1["alpha"]], [p0["cl"], p1["cl"]], color=k, lw=2 if ok else 1.2, ls="-" if ok else "--")
        for r in q:
            ax.plot(r["alpha"], r["cl"], "o", ms=8, mec=k, mew=1.8, mfc=k if r["status"] == "settled" else "white", zorder=3)
        ax.plot([], [], "o-", color=k, ms=8, lw=2, label="flap %g°" % f)
    if any(r["status"] != "settled" for r in rows):
        ax.plot([], [], "o--", color="0.4", mfc="white", mew=1.8, ms=8, lw=1.2, label="not settled (lift keeps swinging)")
    ax.set(xlabel="wing angle (°)", ylabel="lift coefficient")
    ax.set_title("Cruise lift, Mach %g, medium mesh" % rows[0]["mach"], loc="left")
    ax.spines[["top", "right"]].set_visible(False)
    ax.legend(frameon=False, loc="upper left")
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


if __name__ == "__main__":
    main()
