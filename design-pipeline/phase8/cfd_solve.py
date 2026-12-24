"""Sets up and solves one case in Fluent: flow settings, solve, settled check, saving."""
import csv
import json
import math
import os
import re
import time

import cfd_post

R_AIR, GAMMA = 287.055, 1.4


def flow(case, chord_m):
    """Pressure, speed and density that give the asked Mach and Reynolds numbers at this temperature."""
    T, M, Re = case["T_K"], case["mach"], case["re"]
    mu = 1.716e-5 * (T / 273.11) ** 1.5 * (273.11 + 110.56) / (T + 110.56)      # Sutherland, same constants as Fluent
    V = M * math.sqrt(GAMMA * R_AIR * T)
    rho = Re * mu / (V * chord_m)
    return {"T": T, "M": M, "V": V, "rho": rho, "p": rho * R_AIR * T, "mu": mu, "q": 0.5 * rho * V ** 2}


def setup(s, mesh_file, case, o, walls):
    """Reads the mesh and applies every setting. No iterations."""
    st = s.settings
    st.file.read_mesh(file_name=mesh_file.replace("\\", "/"))
    c = o["chord_mm"] / 1000
    F = flow(case, c)
    a = math.radians(case["alpha"])
    g, mdl, bc = st.setup.general, st.setup.models, st.setup.boundary_conditions
    g.solver.type = "pressure-based"
    g.solver.two_dim_space = "planar"
    g.solver.time = "steady"
    g.operating_conditions.operating_pressure = F["p"]                # pressures are then differences from the outside air
    mdl.energy.enabled = True
    split = [n for n in bc.interior.get_object_names() if n.endswith("shadow")]
    if split:                                                         # air could not pass from one region to the other
        raise RuntimeError("The near and outer mesh regions are not joined: %s" % split)
    if case["turbulence"] == "sst":
        mdl.viscous.model = "k-omega"
        mdl.viscous.k_omega_model = "sst"
    elif case["turbulence"] == "sa":
        mdl.viscous.model = "spalart-allmaras"
    else:
        raise ValueError("Unknown turbulence model '%s'" % case["turbulence"])
    air = st.setup.materials.fluid["air"]
    air.density.option = "ideal-gas"
    air.viscosity.option = "sutherland"

    far = bc.pressure_far_field["farfield"]
    far.momentum.gauge_pressure.value = 0
    far.momentum.mach_number.value = F["M"]
    far.momentum.flow_direction[0].value = math.cos(a)
    far.momentum.flow_direction[1].value = math.sin(a)
    far.thermal.temperature.value = F["T"]
    if case["turbulence"] == "sst":
        far.turbulence.turbulence_specification = "Intensity and Viscosity Ratio"
        far.turbulence.turbulent_intensity = o["turbulence_intensity"]
        far.turbulence.turbulent_viscosity_ratio = o["viscosity_ratio"]
    else:
        far.turbulence.turbulence_specification = "Turbulent Viscosity Ratio"
        far.turbulence.turbulent_viscosity_ratio = 3.0

    rv = st.setup.reference_values
    rv.area, rv.length, rv.depth = c, c, 1.0
    rv.density, rv.velocity = F["rho"], F["V"]
    rv.pressure, rv.temperature, rv.viscosity = 0, F["T"], F["mu"]

    m = st.solution.methods
    m.p_v_coupling.flow_scheme = "Coupled"
    rd = st.solution.report_definitions
    lift, drag = [-math.sin(a), math.cos(a)], [math.cos(a), math.sin(a)]
    rd.lift["cl"] = {}
    rd.lift["cl"].zones, rd.lift["cl"].force_vector = walls, lift
    rd.drag["cd"] = {}
    rd.drag["cd"].zones, rd.drag["cd"].force_vector = walls, drag
    rd.moment["cm"] = {}                                              # about 25 % chord, + = nose up
    rd.moment["cm"].zones = walls
    rd.moment["cm"].mom_center = [0.25 * c, 0.0]
    rd.moment["cm"].mom_axis = [0.0, 0.0, -1.0]
    eq = st.solution.monitor.residual.equations
    for n in eq.get_object_names():
        eq[n].absolute_criteria = o["residual"]
    return F


def cell_count(s, folder):
    """Number of cells, read from Fluent's own size report."""
    p = os.path.join(folder, "size_%d.txt" % int(time.time() * 1000)).replace("\\", "/")
    s.settings.file.start_transcript(file_name=p)
    s.settings.mesh.size_info()
    s.settings.mesh.quality()
    s.settings.file.stop_transcript()
    t = open(p).read()
    n = int(re.search(r"Level\s+Cells.*?\n\s*0\s+(\d+)", t).group(1))
    q = float(re.search(r"Minimum Orthogonal Quality\s*=\s*([\d.eE+-]+)", t).group(1))
    os.remove(p)
    return n, q


def values(s):
    out = {}
    for d in s.settings.solution.report_definitions.compute(report_defs=["cl", "cd", "cm"]):
        for k, v in d.items():
            out[k] = float(v[0] if isinstance(v, (list, tuple)) else v)
    return out


def settled(hist, o):
    """'settled', 'oscillating' or 'running', from the last checks of lift, drag and moment."""
    n = o["settle_checks"]
    if len(hist) < 2 * n:
        return "running"
    ok = True
    osc = True
    for k, tol in (("cl", o["tol_cl"]), ("cd", o["tol_cd"]), ("cm", o["tol_cm"])):
        a = [h[k] for h in hist[-n:]]
        b = [h[k] for h in hist[-2 * n:-n]]
        ok &= max(a) - min(a) < tol
        osc &= abs(sum(a) / n - sum(b) / n) < 2 * tol
    return "settled" if ok else ("oscillating" if osc else "running")


def solve(s, case, o, folder, walls, F, outline):
    """Runs one case that setup() prepared, and saves everything in its folder."""
    st, t0 = s.settings, time.time()
    sol = st.solution
    sol.initialization.hybrid_initialize()
    schemes = sol.methods.spatial_discretization.discretization_scheme
    second = {k: schemes[k]() for k in schemes.get_object_names()}
    hist, status = [], "running"

    def go(n):
        sol.run_calculation.iterate(iter_count=n)
        hist.append({"iteration": (hist[-1]["iteration"] if hist else 0) + n, **values(s)})
        with open(os.path.join(folder, "history.csv"), "w", newline="") as f:      # kept up to date, to follow a run
            w = csv.DictWriter(f, ["iteration", "cl", "cd", "cm"])
            w.writeheader()
            w.writerows(hist)
        if not all(math.isfinite(hist[-1][k]) and abs(hist[-1][k]) < 1000 for k in ("cl", "cd", "cm")):
            raise RuntimeError("The solution blew up at iteration %d" % hist[-1]["iteration"])

    for k in second:                                                  # a short, stable first-order start
        if k in ("density", "mom", "k", "omega", "nut", "temperature"):
            schemes[k] = "first-order-upwind"
    go(o["first_order_iterations"])
    for k, v in second.items():
        schemes[k] = "second-order-upwind" if k in ("density", "mom", "k", "omega", "nut", "temperature") else v
    hist.clear()
    done = 0
    while done < o["max_iterations"]:
        go(o["check_every"])
        done += o["check_every"]
        status = settled(hist, o)
        if status == "settled":
            break
    if status == "running":
        status = "not settled"
    n = o["settle_checks"]
    mean = {k: sum(h[k] for h in hist[-n:]) / len(hist[-n:]) for k in ("cl", "cd", "cm")}

    p = folder.replace("\\", "/")
    for old in ("solution.cas.h5", "solution.dat.h5"):                # Fluent would wait for an answer to "overwrite?"
        if os.path.exists(os.path.join(folder, old)):
            os.remove(os.path.join(folder, old))
    st.file.write_case_data(file_name=p + "/solution.cas.h5")
    surf = cfd_post.read_surface(s, walls)
    cfd_post.save_surface(surf, os.path.join(folder, "surface.csv"))
    c = o["chord_mm"] / 1000
    cfd_post.save_flow(s, os.path.join(folder, "flow.npz"), [v * c for v in o["mesh"]["near_region_chords"]])
    loads = cfd_post.analyse(surf, o, case, F, outline)
    if abs(loads["cl_check"] - hist[-1]["cl"]) > 0.01 * max(1, abs(hist[-1]["cl"])):
        print("  WARNING: lift from the saved skin pressures (%.4f) differs from Fluent's (%.4f)" % (loads["cl_check"], hist[-1]["cl"]))
    res = {**case, "status": status, **mean, "l_over_d": mean["cl"] / mean["cd"], "iterations": done,
           "seconds": round(time.time() - t0), **loads}
    cfd_post.pictures(folder, outline, case, F, res, c)
    tmp = os.path.join(folder, "result.json.tmp")                     # result.json appears last: it marks a finished case
    with open(tmp, "w") as f:
        json.dump(res, f, indent=1)
    os.replace(tmp, os.path.join(folder, "result.json"))
    return res
