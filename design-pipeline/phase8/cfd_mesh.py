"""Makes the 2D mesh of one flap angle with Fluent's own 2D mesher.

One mesh serves every wing angle, because the wing angle is set by turning the airflow, not the wing.
Fluent crashes if this workflow is started twice in one session, so each mesh gets a new session.
"""
import os
import time

import numpy as np

import cfd_step

VERSION = 2       # raise this when the mesh recipe below changes, so old meshes are made again


def make_mesh(mesh_file, splines, m, launch):
    """m: mesh settings (mm). launch(mode): opens Fluent. Returns the seconds it took."""
    t0 = time.time()
    folder = os.path.dirname(mesh_file)
    os.makedirs(folder, exist_ok=True)
    f = mesh_file.replace("\\", "/")
    step = f.replace(".msh.h5", ".stp")
    if os.path.exists(mesh_file):                                     # Fluent would wait for an answer to "overwrite?"
        os.remove(mesh_file)
    c = m["chord_mm"]
    cfd_step.write_step(step, splines, m["farfield_chords"] * c, (0.5 * c, 0), [v * c for v in m["near_region_chords"]])

    s = launch("meshing")
    try:
        w = s.two_dimensional_meshing()

        def run(name, task):
            if not task():
                raise RuntimeError("Meshing step failed: %s" % name)

        L = w.load_cad_geometry
        L.file_name = step
        L.length_unit = "mm"
        L.refaceting.facet_resolution = "Custom"
        L.refaceting.custom_deviation = m["facet_deviation_mm"]
        L.refaceting.custom_normal_angle = m["facet_angle_deg"]
        run("read the shape", L)
        run("regions", w.update_regions)

        # Name the edges by where they are: Fluent does not keep the names in the STEP file
        mu = s.meshing_utilities
        found = {}
        for z in mu.get_edge_zones(filter="*"):
            (xa, ya, _), (xb, yb, _) = mu.get_bounding_box_of_zone_list(zone_id_list=[z])
            name = _edge_name(xa, xb, ya, yb, splines, m)
            found.setdefault(name, []).append(z)
            if name == "near":                                        # keep Fluent's own label: it joins the two regions here
                continue
            mu.add_labels_on_edge_zones(edge_zone_id_list=[z], label_name_list=[name])
            mu.remove_labels_on_edge_zones(edge_zone_id_list=[z], label_name_list=["part-boundary"])
        walls = [n for n in found if n.startswith("wing")]
        need = {"farfield", "near"} | {"wing_%s" % k for k in ("lower", "upper", "te")}
        if not need <= set(found):
            raise RuntimeError("Edges not recognised, found only: %s" % sorted(found))
        for z in mu.get_face_zones(filter="*"):                       # the near region is the small face
            (xa, _, _), (xb, _, _) = mu.get_bounding_box_of_zone_list(zone_id_list=[z])
            if xb - xa < 1.5 * m["farfield_chords"] * c:
                mu.add_labels_on_face_zones(face_zone_id_list=[z], label_name_list=["near_face"])
        run("regions", w.update_regions)

        B = w.update_boundaries
        B.selection_type = "label"
        B.boundary_label_list = ["farfield"] + walls
        B.boundary_label_type_list = ["pressure-far-field"] + ["wall"] * len(walls)
        run("boundaries", B)

        G = w.define_global_sizing
        G.min_size = m["te_size_mm"]
        G.max_size = m["max_size_mm"]
        G.growth_rate = m["growth_rate"]
        G.size_functions = "Curvature"
        G.curvature_normal_angle = m["curvature_angle_deg"]
        run("global sizes", G)

        A = w.add_local_sizing_wtm
        te = [n for n in walls if n.endswith("te")]
        for name, kind, labels, size in (("wing", "Edge Size", [n for n in walls if n not in te], m["wing_size_mm"]),
                                         ("te", "Edge Size", te, m["te_size_mm"]),
                                         ("near", "Face Size", ["near_face"], m["near_size_mm"])):
            A.add_child = True
            A.boi_execution = kind
            if kind == "Edge Size":
                A.edge_label_list = labels
            else:
                A.boi_face_label_list = labels
            A.boi_size = size
            A.boi_growth_rate = m["growth_rate"]
            A.boi_control_name = name
            run("size " + name, A.add_child_and_update)

        P = w.add_2d_boundary_layers
        P.add_child = True
        P.grow_on = "selected-labels"
        P.edge_label_list = walls
        P.offset_method_type = "uniform"
        P.number_of_layers = m["n_layers"]
        P.first_layer_height = m["first_layer_mm"]
        P.rate = m["layer_growth"]
        P.control_name = "bl"
        run("boundary layer", P.add_child_and_update)

        M = w.generate_initial_surface_mesh
        M.generate_quads = True
        M.surface_2d_preferences.show_advanced_options = True
        M.surface_2d_preferences.merge_face_zones_based_on_labels = False   # merging the two faces makes Fluent stop
        run("mesh", M)
        O = w.write_2d_mesh
        O.file_name = f
        run("save the mesh", O)
    finally:
        s.exit()
    if not os.path.exists(mesh_file):
        raise RuntimeError("Fluent did not write %s" % mesh_file)
    return time.time() - t0


def _edge_name(xa, xb, ya, yb, splines, m):
    c = m["chord_mm"]
    if max(xb - xa, yb - ya) > 1.5 * m["farfield_chords"] * c:
        return "farfield"
    near = [v * c for v in m["near_region_chords"]]
    if min(abs(xa - near[0]), abs(xb - near[1]), abs(ya - near[2]), abs(yb - near[3])) < 1.0:
        return "near"
    best = None
    for i, sp in enumerate(splines):
        pre = "wing" if len(splines) == 1 else "wing%d" % (i + 1)
        P = sp(np.linspace(sp.t[0], sp.t[-1], 4001))
        k = int(P[:, 0].argmin())
        for name, Q in (("_lower", P[:k + 1]), ("_upper", P[k:]), ("_te", P[[0, -1]])):
            d = abs(Q[:, 0].min() - xa) + abs(Q[:, 0].max() - xb) + abs(Q[:, 1].min() - ya) + abs(Q[:, 1].max() - yb)
            if best is None or d < best[0]:
                best = (d, pre + name)
    if best[0] > 4.0:
        raise RuntimeError("Unknown edge in the shape (box mismatch %.1f mm)" % best[0])
    return best[1]
