"""Turns one Fluent solution into the numbers and pictures we need: skin pressures, separation point, Phase 3 load coefficients."""
import csv
import math
import os

import numpy as np

import cfd_geometry as geo

COLS = ["x1_m", "y1_m", "x2_m", "y2_m", "pressure_Pa", "tau_x_Pa", "tau_y_Pa", "y_plus"]


def read_surface(s, walls):
    """{wall: rows of COLS}, one row per cell face on the skin. Pressure is the difference from the outside air."""
    from ansys.fluent.core.fields.field_data.requests import ScalarFieldDataRequest, SurfaceDataType, SurfaceFieldDataRequest
    fd = s.fields.field_data
    out = {}
    for w in walls:
        g = fd.get_field_data(SurfaceFieldDataRequest(
            surfaces=[w], data_types=[SurfaceDataType.Vertices, SurfaceDataType.FacesConnectivity]))[w]
        V = np.array(g.vertices)[:, :2]
        C = np.array([list(c) for c in g.connectivity])
        cols = [np.array(fd.get_field_data(ScalarFieldDataRequest(field_name=n, surfaces=[w], node_value=False,
                                                                 boundary_value=True))[w])
                for n in ("pressure", "x-wall-shear", "y-wall-shear", "y-plus")]
        out[w] = np.column_stack([V[C[:, 0]], V[C[:, 1]], *cols])
    return out


def save_surface(surf, path):
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["wall"] + COLS)
        for k, A in surf.items():
            w.writerows([[k] + ["%.8g" % v for v in r] for r in A])


def analyse(surf, job, case, F, outline):
    """Load coefficients in the Phase 3 definition (mw_xfoil_coeffs.m), separation points and an independent lift check.

    Unlike Phase 3, the small pressure on the blunt trailing edge is counted as part of the tail."""
    from shapely.geometry import Point, Polygon
    c = job["mesh"]["chord_mm"] / 1000
    pose = geo.load_pose(job["poses_file"], case["flap"], joints=True)
    E1, T1 = pose["E"] / 1000, pose["T"] / 1000
    U0, L0 = pose["flexUp"][0] / 1000, pose["flexLo"][0] / 1000
    poly = Polygon(geo.sample(outline, 4001) / 1000)

    names, rows = [], []
    for k, A in surf.items():
        names += [k] * len(A)
        rows.append(A)
    names, A = np.array(names), np.vstack(rows)
    mid, d = 0.5 * (A[:, :2] + A[:, 2:4]), A[:, 2:4] - A[:, :2]
    ln = np.linalg.norm(d, axis=1)
    n = np.column_stack([-d[:, 1], d[:, 0]]) / ln[:, None]
    inside = np.array([poly.contains(Point(p)) for p in mid + 1e-3 * n])
    n[inside] *= -1                                                   # out of the wing
    dP = -A[:, [4]] * n * ln[:, None]                                 # pressure force on the skin, N per m of span
    dV = A[:, 5:7] * ln[:, None]                                      # friction force
    qc = F["q"] * c

    dl = math.radians(case["flap"])
    e, nrm = np.array([math.cos(dl), -math.sin(dl)]), np.array([math.sin(dl), math.cos(dl)])
    tail = (mid - T1) @ e > 1e-9
    flex = ~tail & (mid[:, 0] > geo.X_FLEX * c)

    def moment(p, m):
        r = mid[m] - p
        return float((r[:, 0] * dP[m, 1] - r[:, 1] * dP[m, 0]).sum())

    Ft = dP[tail].sum(0)
    out = {"tail_Fn": float(Ft @ nrm / qc), "tail_Fa": float(Ft @ e / qc),
           "tail_M": moment(0.5 * (T1 + E1), tail) / (qc * c)}
    for tag, p0, p1, m in (("up", U0, E1, flex & (names == "wing_upper")), ("lo", L0, T1, flex & (names == "wing_lower"))):
        Lv = p1 - p0
        Ln = np.linalg.norm(Lv)
        Lh = Lv / Ln
        R = moment(p0, m) / Ln * np.array([-Lh[1], Lh[0]]) + 0.5 * (dP[m].sum(0) @ Lh) * Lh
        out[tag + "_Rx"], out[tag + "_Ry"] = float(R[0] / qc), float(R[1] / qc)
    a = math.radians(case["alpha"])
    up = np.array([-math.sin(a), math.cos(a)])
    out["cl_pressure"] = float(dP.sum(0) @ up / qc)
    out["cl_check"] = float((dP + dV).sum(0) @ up / qc)               # must equal Fluent's own lift

    for tag, w in (("upper", "wing_upper"), ("lower", "wing_lower")):
        m = names == w
        i = np.argsort(mid[m, 0])
        x, t = mid[m, 0][i] / c, d[m][i] / ln[m][i][:, None]
        t = t * np.sign(t[:, [0]])                                    # towards the trailing edge
        tau = (A[m, 5:7][i] * t).sum(1)
        back = (tau < 0) & (x > 0.10)                                 # the nose region is left out (stagnation point)
        out["sep_%s" % tag] = float(x[back].min()) if back.any() else None        # first backward flow, fraction of chord
        out["backflow_%s_percent" % tag] = float(100 * ln[m][i][back].sum() / ln[m].sum())
    out["y_plus_max"] = float(A[:, 7].max())
    return out


def save_flow(s, path, near_m):
    """Speed and pressure at every node of the near region, for the pictures."""
    tmp = path.replace(".npz", ".csv").replace("\\", "/")
    s.settings.file.export.ascii(file_name=tmp, surface_name_list=[], delimiter="comma", location="node",
                                 quantities=["pressure", "x-velocity", "y-velocity"])
    A = np.loadtxt(tmp, delimiter=",", skiprows=1, usecols=range(1, 6))
    os.remove(tmp)
    x0, x1, y0, y1 = near_m
    A = A[(A[:, 0] > x0) & (A[:, 0] < x1) & (A[:, 1] > y0) & (A[:, 1] < y1)]
    np.savez_compressed(path, xy=A[:, :2], pressure=A[:, 2], velocity=A[:, 3:5])


def pictures(folder, outline, case, F, res, c):
    """flow.png (speed and streamlines) and pressure.png (pressure along the wing, friction direction)."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.path import Path
    from matplotlib.tri import LinearTriInterpolator, Triangulation
    z = np.load(os.path.join(folder, "flow.npz"))
    P = geo.sample(outline, 1201) / 1000
    wing = Path(P)
    XY, U = z["xy"], z["velocity"]
    T = Triangulation(XY[:, 0], XY[:, 1])
    T.set_mask(wing.contains_points(XY[T.triangles].mean(1)))
    title = "Flap %+g°, wing angle %g°, %s mesh" % (case["flap"], case["alpha"], case["mesh"])

    fig, ax = plt.subplots(2, 1, figsize=(12, 11), gridspec_kw={"height_ratios": [1, 1.15]})
    for a, (x0, x1, y0, y1), dens in ((ax[0], (-0.6, 5.6, -1.35, 1.2), 2.2), (ax[1], (2.5, 4.5, -0.85, 0.45), 2.6)):
        im = a.tripcolor(T, np.linalg.norm(U, axis=1) / F["V"], shading="gouraud", cmap="viridis", vmin=0, vmax=2.0)
        gx, gy = np.meshgrid(np.linspace(x0, x1, 420), np.linspace(y0, y1, 260))
        u, v = (LinearTriInterpolator(T, U[:, k])(gx, gy) for k in (0, 1))
        hole = wing.contains_points(np.column_stack([gx.ravel(), gy.ravel()])).reshape(gx.shape)
        u, v = np.ma.array(u, mask=np.ma.getmaskarray(u) | hole), np.ma.array(v, mask=np.ma.getmaskarray(v) | hole)
        a.streamplot(gx, gy, u, v, color="white", linewidth=0.6, density=dens, arrowsize=0.7)
        a.fill(P[:, 0], P[:, 1], color="0.92", ec="k", lw=0.8, zorder=3)
        a.set(xlim=(x0, x1), ylim=(y0, y1), aspect="equal", ylabel="height (m)")
        fig.colorbar(im, ax=a, label="speed / outside speed", shrink=0.85)
    ax[0].set_title(title, loc="left")
    ax[1].set_title("Close-up of the flap", loc="left")
    ax[1].set_xlabel("distance from the nose (m)")
    fig.tight_layout()
    fig.savefig(os.path.join(folder, "flow.png"), dpi=130)
    plt.close(fig)

    rows = list(csv.reader(open(os.path.join(folder, "surface.csv"))))[1:]
    fig, ax = plt.subplots(figsize=(11, 5.5))
    for w, lab, col in (("wing_upper", "top skin", "#1f5fa8"), ("wing_lower", "bottom skin", "#c0561a")):
        A = np.array([[float(v) for v in r[1:]] for r in rows if r[0] == w])
        x = 0.5 * (A[:, 0] + A[:, 2]) / c
        i = np.argsort(x)
        ax.plot(x[i], A[i, 4] / F["q"], color=col, lw=1.6, label=lab)
    if res.get("sep_upper"):
        ax.axvline(res["sep_upper"], color="0.4", ls="--", lw=1)
        ax.text(res["sep_upper"] + 0.01, 0.97, "flow separates\n%.0f %% chord" % (100 * res["sep_upper"]), ha="left", va="top",
                transform=ax.get_xaxis_transform(), color="0.3")
    ax.invert_yaxis()
    ax.set(xlabel="distance from the nose / chord", ylabel="pressure coefficient (suction upwards)")
    ax.set_title(title, loc="left")
    ax.spines[["top", "right"]].set_visible(False)
    ax.legend(frameon=False, loc="lower left", bbox_to_anchor=(0.25, 0.75))
    fig.tight_layout()
    fig.savefig(os.path.join(folder, "pressure.png"), dpi=130)
    plt.close(fig)
