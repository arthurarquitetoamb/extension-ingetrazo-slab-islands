"""Slab Islands: detect closed islands in lines, build slabs.

The plugin reads reference lines from the selection (or the
loose mesh), detects the islands -- the closed contours the
lines form, including islands inside islands -- and extrudes
each island into a slab volume. An Offset control grows or
shrinks every island contour before extruding: positive
offset expands the slab past its lines, negative offset
pulls it inside them, zero follows the lines exactly.

The reference lines are never destroyed. Update rebuilds the
slabs from the lines as they are now, so changing the island
layout gives a new slab design: the slabs are parametric.

Install: copy this file into the IngeTrazo plugins folder and
restart IngeTrazo. The Slab Islands panel is pinned in the
plugins window from startup.

Tested on IngeTrazo 0.6.5.1 (Windows).

Copyright (C) 2026 Arthur and contributors.
SPDX-License-Identifier: GPL-3.0-or-later
"""

import math
import time

try:
    from PySide6.QtGui import QColor, QVector3D
    from PySide6.QtWidgets import (
        QCheckBox, QColorDialog, QComboBox, QDoubleSpinBox,
        QHBoxLayout,
        QLabel, QPushButton, QVBoxLayout, QWidget,
    )
except Exception:
    QColor = QVector3D = None
    QCheckBox = QColorDialog = QComboBox = None
    QDoubleSpinBox = None
    QHBoxLayout = QLabel = QPushButton = QVBoxLayout = None
    QWidget = None

try:
    from core.group import Group
    from core.mesh import Mesh
except Exception:
    Group = Mesh = None

try:
    from tools.base import Tool
except Exception:
    Tool = object

try:
    from views.extension_api import ExtensionApp
except Exception:
    ExtensionApp = None

PREFIX = "SI"
DEFAULT_THICKNESS = 0.15
DEFAULT_OFFSET = 0.0
DEFAULT_ELEVATION = 0.0


def _sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _add(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def _mul(a, s):
    return (a[0] * s, a[1] * s, a[2] * s)


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _cross(a, b):
    return (a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


def _length(a):
    return math.sqrt(_dot(a, a))


def _norm(a):
    size = _length(a)
    if size < 1e-12:
        return None
    return _mul(a, 1.0 / size)


def _key(p):
    return (round(p[0], 9), round(p[1], 9), round(p[2], 9))


AXES = {"X": (1.0, 0.0, 0.0), "Y": (0.0, 1.0, 0.0),
        "Z": (0.0, 0.0, 1.0)}
# Plane coordinates (u, v) for a projection axis: the
# silhouette is the contour seen looking along the axis.
PLANE = {"Z": (0, 1), "X": (1, 2), "Y": (2, 0)}


def _plane_uv(point, axis):
    u, v = PLANE.get(axis, (0, 1))
    return (point[u], point[v])


def _point(obj):
    pos = getattr(obj, "position", obj)
    try:
        return (float(pos.x()), float(pos.y()), float(pos.z()))
    except Exception:
        pass
    try:
        return (float(pos[0]), float(pos[1]), float(pos[2]))
    except Exception:
        return None


def _edge_points(edge):
    for names in (("v0", "v1"), ("a", "b")):
        a = _point(getattr(edge, names[0], None))
        b = _point(getattr(edge, names[1], None))
        if a is not None and b is not None:
            return (a, b)
    return None


def _is_slab(group):
    return str(getattr(group, "name", "") or "").startswith(
        PREFIX + " ")


def _read_segments(scene, include_loose=True, axis="Z"):
    """Reference line segments (a, b) from the selection.

    Selected groups contribute their line edges recursively;
    slab groups never do. With no selection segments, the
    loose mesh is read when include_loose is on. Edges that
    border a face are face boundaries, not reference lines.
    """
    segments = []
    seen = set()

    def add(a, b):
        if a is None or b is None or _key(a) == _key(b):
            return
        key = tuple(sorted((_key(a), _key(b))))
        if key in seen:
            return
        seen.add(key)
        segments.append((a, b))

    def read_mesh(mesh, include_face_edges=False):
        for edge in list(getattr(mesh, "edges", None) or []):
            if getattr(edge, "faces", None) \
                    and not include_face_edges:
                continue
            points = _edge_points(edge)
            if points:
                add(points[0], points[1])
        # A group may hold the island as a face with no
        # loose edges: its contour is the island.
        if include_face_edges and not segments:
            for face in list(getattr(mesh, "faces", None)
                             or []):
                loop = _face_loop(face)
                if loop:
                    for i in range(len(loop)):
                        add(loop[i],
                            loop[(i + 1) % len(loop)])

    def collect(group, depth=0):
        found = []
        if group is None or depth > 12 or _is_slab(group):
            return found
        mesh = getattr(group, "mesh", None)
        if mesh is not None:
            for edge in list(getattr(mesh, "edges", None)
                             or []):
                points = _edge_points(edge)
                if points:
                    found.append(points)
            if not found:
                for face in list(getattr(mesh, "faces", None)
                                 or []):
                    loop = _face_loop(face)
                    if loop:
                        for i in range(len(loop)):
                            found.append(
                                (loop[i],
                                 loop[(i + 1) % len(loop)]))
        for child in list(getattr(group, "children", None)
                          or []):
            found.extend(collect(child, depth + 1))
        return found

    def walk(group):
        # An explicitly selected group contributes only its
        # silhouette: the largest closed contour its edges
        # form. Internal subdivisions of the group are not
        # islands and must not section the slab.
        found = collect(group)
        projected = []
        seen_xy = set()
        for a, b in found:
            pa = (a[0], a[1], 0.0)
            pb = (b[0], b[1], 0.0)
            if abs(pa[0] - pb[0]) < 1e-9 \
                    and abs(pa[1] - pb[1]) < 1e-9:
                continue
            key = tuple(sorted((_key(pa), _key(pb))))
            if key in seen_xy:
                continue
            seen_xy.add(key)
            projected.append((pa, pb))
        projected = _prune_dangling(projected)
        loops = detect_islands(projected, axis,
                               include_outer=True)
        if not loops:
            for a, b in found:
                add(a, b)
            return
        # The silhouette is the outer boundary of the
        # projection: the clockwise loop around the whole
        # group. The largest bounded face is not it -- a
        # circular wall whose top is segmented into quads
        # projects to two rings joined by radial edges, so
        # its largest bounded face is the inner ring and the
        # slab would shrink by the wall thickness.
        outer = [loop for loop in loops
                 if _signed_area(loop, axis) < -1e-12]
        if outer:
            silhouette = min(
                outer,
                key=lambda loop: _signed_area(loop, axis))
            silhouette = list(reversed(silhouette))
        else:
            silhouette = max(
                loops,
                key=lambda loop: abs(
                    _signed_area(loop, axis)))
        for i in range(len(silhouette)):
            add(silhouette[i],
                silhouette[(i + 1) % len(silhouette)])

    selection = list(getattr(scene, "selection", None) or [])
    for item in selection:
        points = _edge_points(item)
        if points:
            add(points[0], points[1])
        else:
            walk(item)
    if not segments and include_loose:
        loose = getattr(scene, "loose_mesh", None)
        if loose is not None:
            read_mesh(loose)
    return segments


def _prune_dangling(segments):
    """Drop segments ending at a free vertex, repeatedly.

    A spur sticking out of a group (a stray line, a brace
    end) is not part of its silhouette; left in, the outer
    boundary walk would run out along it and back.
    """
    segments = list(segments)
    while True:
        degree = {}
        for a, b in segments:
            degree[_key(a)] = degree.get(_key(a), 0) + 1
            degree[_key(b)] = degree.get(_key(b), 0) + 1
        kept = [(a, b) for a, b in segments
                if degree[_key(a)] > 1
                and degree[_key(b)] > 1]
        if len(kept) == len(segments):
            return kept
        segments = kept


def detect_islands(segments, axis="Z", include_outer=False):
    """Closed contours (islands) formed by the segments.

    Half-edge face traversal on the planar graph: at each
    vertex, the next edge is the one turning sharpest left
    from the reverse direction, which walks every bounded
    face of the drawing exactly once. Islands inside islands
    come out as their own contours. Returns a list of point
    loops, counter-clockwise in plan.
    """
    adjacency = {}
    points = {}
    for a, b in segments:
        ka, kb = _key(a), _key(b)
        points[ka], points[kb] = a, b
        adjacency.setdefault(ka, []).append(kb)
        adjacency.setdefault(kb, []).append(ka)
    for key in adjacency:
        adjacency[key] = sorted(set(adjacency[key]))

    def angle(frm, to):
        a, b = points[frm], points[to]
        au, av = _plane_uv(a, axis)
        bu, bv = _plane_uv(b, axis)
        return math.atan2(bv - av, bu - au)

    visited = set()
    islands = []
    for a, b in segments:
        for start in ((_key(a), _key(b)), (_key(b), _key(a))):
            if start in visited:
                continue
            loop = []
            edge = start
            guard = 0
            while edge not in visited and guard < 10000:
                visited.add(edge)
                loop.append(points[edge[0]])
                frm, to = edge
                reverse = angle(to, frm)
                candidates = adjacency.get(to, [])
                if not candidates:
                    loop = []
                    break
                # Sharpest left turn from the reverse
                # direction keeps the face on the left.
                forward = [c for c in candidates if c != frm]
                nxt = max(
                    forward or candidates,
                    key=lambda c: (angle(to, c) - reverse)
                    % (2.0 * math.pi))
                edge = (to, nxt)
                guard += 1
            if len(loop) < 3:
                continue
            area = _signed_area(loop, axis)
            if area > 1e-12 or (include_outer
                                and area < -1e-12):
                islands.append(loop)
    return islands


def _signed_area(loop, axis="Z"):
    total = 0.0
    for i in range(len(loop)):
        a, b = loop[i], loop[(i + 1) % len(loop)]
        au, av = _plane_uv(a, axis)
        bu, bv = _plane_uv(b, axis)
        total += au * bv - bu * av
    return total / 2.0


def offset_loop(loop, offset, axis="Z"):
    """The island contour offset outward by ``offset``.

    Each edge moves along its outward normal and adjacent
    moved edges intersect at the new corner (mitre). A
    negative offset shrinks the island; if it collapses,
    the original loop is returned.
    """
    if abs(offset) < 1e-12 or len(loop) < 3:
        return list(loop)
    if _signed_area(loop, axis) < 0:
        loop = list(reversed(loop))
    lines = []
    count = len(loop)
    for i in range(count):
        a, b = loop[i], loop[(i + 1) % count]
        au, av = _plane_uv(a, axis)
        bu, bv = _plane_uv(b, axis)
        direction2 = _norm((bu - au, bv - av, 0.0))
        if direction2 is None:
            return list(loop)
        u_idx, v_idx = PLANE.get(axis, (0, 1))
        direction = [0.0, 0.0, 0.0]
        direction[u_idx] = direction2[0]
        direction[v_idx] = direction2[1]
        direction = tuple(direction)
        outward = [0.0, 0.0, 0.0]
        outward[u_idx] = direction2[1]
        outward[v_idx] = -direction2[0]
        outward = tuple(outward)
        moved = _add(a, _mul(outward, offset))
        lines.append((moved, direction))
    result = []
    for i in range(count):
        p1, d1 = lines[i - 1]
        p2, d2 = lines[i]
        u_idx, v_idx = PLANE.get(axis, (0, 1))
        denom = d1[u_idx] * d2[v_idx] - d1[v_idx] * d2[u_idx]
        if abs(denom) < 1e-12:
            result.append(p2)
            continue
        t = ((p2[u_idx] - p1[u_idx]) * d2[v_idx]
             - (p2[v_idx] - p1[v_idx]) * d2[u_idx]) / denom
        point = [p1[0] + d1[0] * t,
                 p1[1] + d1[1] * t,
                 p1[2] + d1[2] * t]
        axis_idx = 3 - u_idx - v_idx
        point[axis_idx] = loop[i][axis_idx]
        result.append(tuple(point))
    if _signed_area(result, axis) <= 1e-12:
        return list(loop)
    return result


def _slab_group(loop, thickness, elevation, name, color,
                hole_loop=None, hole_loops=None,
                slope_degrees=0.0,
                slope_axis="X", axis="Z", slope_centre=None):
    """One island extruded into a manifold slab volume.

    A hole loop cuts an opening through the slab: top and
    bottom faces carry it as a hole and its walls close the
    opening. A slope angle inclines the whole slab around
    its centre, about the chosen horizontal axis.
    """
    if Group is None or Mesh is None or QVector3D is None:
        return None
    centre = slope_centre or (
        sum(p[0] for p in loop) / len(loop),
        sum(p[1] for p in loop) / len(loop),
        sum(p[2] for p in loop) / len(loop))
    angle = math.radians(slope_degrees)
    cos_a, sin_a = math.cos(angle), math.sin(angle)

    axis_vector = AXES.get(axis, AXES["Z"])

    def place(p, lift):
        lifted = _add(p, _mul(axis_vector, elevation + lift))
        rel = _sub(lifted, centre)
        if isinstance(slope_axis, (tuple, list)):
            # Axis defined by a line the user selected:
            # rotate about its horizontal direction.
            axis_dir = _norm((float(slope_axis[0]),
                              float(slope_axis[1]), 0.0))
            if axis_dir is None:
                axis_dir = (1.0, 0.0, 0.0)
        elif slope_axis == "Y":
            axis_dir = (0.0, 1.0, 0.0)
        else:
            axis_dir = (1.0, 0.0, 0.0)
        # Rodrigues rotation about the slope axis.
        rotated = _add(
            _add(_mul(rel, cos_a),
                 _mul(_cross(axis_dir, rel), sin_a)),
            _mul(axis_dir,
                 _dot(axis_dir, rel) * (1.0 - cos_a)))
        return _add(centre, rotated)

    base = [place(p, 0.0) for p in loop]
    top = [place(p, thickness) for p in loop]
    all_holes = list(hole_loops or [])
    if hole_loop:
        all_holes.append(hole_loop)
    holes_base = [[place(p, 0.0) for p in hole]
                  for hole in all_holes]
    holes_top = [[place(p, thickness) for p in hole]
                 for hole in all_holes]
    mesh = Mesh()

    def add_face(points, holes=None):
        pts = [QVector3D(float(p[0]), float(p[1]), float(p[2]))
               for p in points]
        holes_pts = [[QVector3D(float(p[0]), float(p[1]),
                                float(p[2])) for p in hole]
                     for hole in (holes or [])]
        try:
            face = mesh.add_face(pts, holes_pts or None)
        except TypeError:
            face = mesh.add_face(pts)
        except Exception:
            return None
        if face is not None and color is not None:
            try:
                face.attrs["color"] = tuple(
                    float(v) for v in color)
            except Exception:
                pass
        return face

    add_face(list(reversed(base)), holes_base or None)
    add_face(top, [list(reversed(hole))
                   for hole in holes_top] or None)
    count = len(base)
    for i in range(count):
        j = (i + 1) % count
        add_face([base[i], base[j], top[j], top[i]])
    for hole_base, hole_top in zip(holes_base, holes_top):
        count = len(hole_base)
        for i in range(count):
            j = (i + 1) % count
            add_face([hole_base[j], hole_base[i],
                      hole_top[i], hole_top[j]])
    group = Group(mesh, name=name)
    if color is not None:
        try:
            group.material = {"color": tuple(
                float(v) for v in color)}
        except Exception:
            pass
    return group


def _remove_slabs(scene):
    removed = 0
    groups = getattr(scene, "groups", None)
    if groups is None:
        return 0
    for group in list(groups):
        if _is_slab(group):
            try:
                groups.remove(group)
                removed += 1
            except Exception:
                pass
    return removed


def _face_loop(face):
    raw = getattr(face, "vertices", None)
    if raw is None:
        raw = getattr(face, "loop", None)
    if raw is None:
        return None
    points = [_point(item) for item in list(raw)]
    if len(points) < 3 or any(q is None for q in points):
        return None
    return points


def capture_hole_faces(scene, purpose="hole"):
    """Loops of the selected faces, to cut holes in slabs.

    Directly selected faces and faces inside selected
    groups both count. Returns (loops, message).
    """
    loops = []

    def walk(item, depth=0):
        if item is None or depth > 12:
            return
        if _is_slab(item):
            # The built slab itself can be selected: its
            # largest face is the hole or extension contour.
            mesh = getattr(item, "mesh", None)
            candidates = []
            for face in list(getattr(mesh, "faces", None)
                             or []):
                loop = _face_loop(face)
                if loop:
                    candidates.append(loop)
            if candidates:
                loops.append(max(
                    candidates,
                    key=lambda loop: abs(_signed_area(loop))))
            return
        loop = _face_loop(item)
        if loop:
            loops.append(loop)
            return
        mesh = getattr(item, "mesh", None)
        for face in list(getattr(mesh, "faces", None) or []):
            loop = _face_loop(face)
            if loop:
                loops.append(loop)
        for child in list(getattr(item, "children", None)
                          or []):
            walk(child, depth + 1)

    for item in list(getattr(scene, "selection", None) or []):
        walk(item)
    if not loops:
        return ([], "Select the face for the %s." % purpose)
    return (loops, "%s face captured: %d face(s)."
            % (purpose.capitalize(), len(loops)))


def capture_slope_axis(scene):
    """Direction of the longest selected line, or None.

    The user selects a line to define the slope or fall
    axis; its horizontal direction is the rotation axis.
    """
    best = None
    best_len = 0.0
    for item in list(getattr(scene, "selection", []) or []):
        edges = []
        mesh = getattr(item, "mesh", None)
        if mesh is not None:
            edges = list(getattr(mesh, "edges", []) or [])
        elif hasattr(item, "v0") or hasattr(item, "a"):
            edges = [item]
        for edge in edges:
            pair = _edge_points(edge)
            if pair is None:
                continue
            direction = _sub(pair[1], pair[0])
            length = math.hypot(direction[0], direction[1])
            if length > best_len:
                best_len = length
                best = (direction[0] / length,
                        direction[1] / length, 0.0)
    if best is None:
        return (None, "Select a line to define the slope axis.")
    return (best, "Slope axis set from selected line.")


def _weld_extension(slab, extension):
    """Boolean-union an extension into its main slab.

    Returns the welded group, or None when the native
    union is unavailable or refuses -- the caller then
    keeps the extension as its own volume.
    """
    try:
        from core import solids
        result = solids.run("union", [slab, extension])
    except Exception:
        return None
    # solids.run returns (removed, created): the welded
    # volume is in created, never in removed.
    if isinstance(result, (list, tuple)) and len(result) == 2:
        created = result[1]
        groups = created if isinstance(
            created, (list, tuple)) else [created]
    else:
        groups = result if isinstance(result, (list, tuple)) \
            else [result]
    for group in groups:
        if group is not None and getattr(group, "mesh", None) \
                is not None:
            try:
                group.name = slab.name
            except Exception:
                pass
            return group
    return None


def _group_points(group):
    """Unique points and face loops of a group mesh."""
    mesh = getattr(group, "mesh", None)
    loops = []
    for face in list(getattr(mesh, "faces", None) or []):
        loop = _face_loop(face)
        if loop:
            loops.append(loop)
    points = []
    seen = set()
    raw = []
    for vertex in list(getattr(mesh, "vertices", None) or []):
        point = _point(getattr(vertex, "position", vertex))
        if point:
            raw.append(point)
    if not raw:
        for loop in loops:
            raw.extend(loop)
    for point in raw:
        key = _key(point)
        if key not in seen:
            seen.add(key)
            points.append(point)
    return points, loops


def _group_color(group):
    material = getattr(group, "material", None)
    if isinstance(material, dict) and material.get("color"):
        try:
            return tuple(float(v) for v in material["color"])
        except Exception:
            pass
    mesh = getattr(group, "mesh", None)
    for face in list(getattr(mesh, "faces", None) or []):
        attrs = getattr(face, "attrs", None)
        if isinstance(attrs, dict) and attrs.get("color"):
            try:
                return tuple(float(v) for v in attrs["color"])
            except Exception:
                pass
    return None


def _existing_slab_plane(scene, extension_loops):
    """Plane of the built slab nearest the extension.

    Returns (group, bottom_point, normal, thickness,
    color), or None. The normal comes from the slab's
    largest face, so an inclined slab gives its real
    angle; the thickness is the point span along that
    normal, not the z span, which on an inclined slab
    would also count the rise across its width.
    """
    loops = [loop for loop in (extension_loops or [])
             if len(loop) >= 3]
    if not loops:
        return None
    flat = [q for loop in loops for q in loop]
    centre = (sum(q[0] for q in flat) / len(flat),
              sum(q[1] for q in flat) / len(flat))
    best = None
    for group in list(getattr(scene, "groups", None) or []):
        if not _is_slab(group):
            continue
        points, face_loops = _group_points(group)
        if not points:
            continue
        xs = [q[0] for q in points]
        ys = [q[1] for q in points]
        dx = max(min(xs) - centre[0], 0.0,
                 centre[0] - max(xs))
        dy = max(min(ys) - centre[1], 0.0,
                 centre[1] - max(ys))
        rank = (math.hypot(dx, dy),
                (max(xs) - min(xs)) * (max(ys) - min(ys)))
        if best is None or rank < best[0]:
            best = (rank, group, points, face_loops)
    if best is None:
        return None
    _rank, group, points, face_loops = best
    normal = (0.0, 0.0, 1.0)
    largest = 0.0
    for loop in face_loops:
        total = (0.0, 0.0, 0.0)
        for i in range(len(loop)):
            total = _add(total, _cross(
                loop[i], loop[(i + 1) % len(loop)]))
        size = _length(total)
        if size > largest:
            candidate = _norm(total)
            if candidate is not None:
                if candidate[2] < 0.0:
                    candidate = _mul(candidate, -1.0)
                # A slab top is never near vertical; a
                # near-vertical largest face is a side
                # wall of a narrow slab, not its top.
                if candidate[2] >= 0.2:
                    largest = size
                    normal = candidate
    projections = [_dot(q, normal) for q in points]
    low = min(projections)
    thickness = max(projections) - low
    if thickness < 1e-9:
        return None
    bottom_points = [q for q, proj in zip(points, projections)
                     if proj - low < 1e-6]
    bottom = tuple(
        sum(q[i] for q in bottom_points) / len(bottom_points)
        for i in range(3))
    return (group, bottom, normal, thickness,
            _group_color(group))


def _plane_slab_group(loop, bottom, normal, thickness,
                      name, color):
    """Extension volume on an existing slab's planes.

    Each contour point keeps its plan position and takes
    the z of the existing slab's bottom plane there; the
    top is the bottom shifted along the slab normal by
    its thickness. Bottom and top are therefore coplanar
    with the old slab at any elevation and any slope,
    with no elevation added a second time.
    """
    if Group is None or Mesh is None or QVector3D is None:
        return None
    if abs(normal[2]) < 1e-9:
        return None
    base = []
    for q in loop:
        z = bottom[2] - (
            normal[0] * (q[0] - bottom[0])
            + normal[1] * (q[1] - bottom[1])) / normal[2]
        base.append((float(q[0]), float(q[1]), z))
    top = [_add(q, _mul(normal, thickness)) for q in base]
    mesh = Mesh()

    def add_face(points):
        pts = [QVector3D(float(p[0]), float(p[1]), float(p[2]))
               for p in points]
        try:
            face = mesh.add_face(pts)
        except Exception:
            return None
        if face is not None and color is not None:
            try:
                face.attrs["color"] = tuple(
                    float(v) for v in color)
            except Exception:
                pass
        return face

    add_face(list(reversed(base)))
    add_face(top)
    for i in range(len(base)):
        j = (i + 1) % len(base)
        add_face([base[i], base[j], top[j], top[i]])
    group = Group(mesh, name=name)
    if color is not None:
        try:
            group.material = {"color": tuple(
                float(v) for v in color)}
        except Exception:
            pass
    return group


def _covers(fused, groups):
    """True when fused bounds cover every group in groups.

    Guards the weld: a union result that lost the old
    slab must never replace it.
    """
    fused_points, _loops = _group_points(fused)
    if not fused_points:
        return False
    for group in groups:
        points, _loops = _group_points(group)
        for i in range(3):
            if min(q[i] for q in fused_points) > \
                    min(q[i] for q in points) + 1e-4:
                return False
            if max(q[i] for q in fused_points) < \
                    max(q[i] for q in points) - 1e-4:
                return False
    return True


def build_slabs(scene, segments, thickness=DEFAULT_THICKNESS,
                offset=DEFAULT_OFFSET,
                elevation=DEFAULT_ELEVATION, color=None,
                replace=False, hole_offset=0.0,
                slope_degrees=0.0, slope_axis="X",
                hole_loops=None,
                extension_loops=None, axis="Z",
                fall_ratio=None, extension_elevation=None):
    """Detect islands and build one slab per island.

    Returns (built, note). With replace, previous slabs are
    removed first -- that is the parametric update.
    """
    if fall_ratio is not None:
        # Fall (ratio): rise over run, as in drainage.
        slope_degrees = math.degrees(math.atan(fall_ratio))
    islands = detect_islands(segments, axis)
    if (extension_loops or hole_loops) and any(
            _is_slab(group) for group in list(
                getattr(scene, "groups", None) or [])):
        # Captured extension/hole acts on the built slab,
        # whatever reference lines are also selected.
        islands = []
    existing = None
    existing_plane = None
    if not islands and extension_loops:
        # Extension alone joins the slab already built:
        # it is built on that slab's own bottom and top
        # planes -- same elevation, angle and thickness
        # whatever the panel says -- and the old slab is
        # never removed in this path.
        existing_plane = _existing_slab_plane(
            scene, extension_loops)
        if existing_plane is not None:
            existing = existing_plane[0]
            replace = False
    if not islands and hole_loops and not extension_loops:
        # Hole alone cuts the slab already built, by
        # boolean subtraction of a prism on its planes.
        plane = _existing_slab_plane(scene, hole_loops)
        if plane is None:
            return ([], "no existing slab to cut: "
                    "build the main slab first")
        old, bottom, normal, old_thickness, old_color = plane
        try:
            from core import solids
        except Exception:
            return ([], "hole unavailable: solids missing")
        current = old
        for loop in hole_loops:
            # The cutter spans past both slab planes, so
            # the hole crosses the full thickness whether
            # the reference face came from below or above.
            cutter_bottom = _add(
                bottom, _mul(normal, -0.1))
            cutter = _plane_slab_group(
                loop, cutter_bottom, normal,
                old_thickness + 0.2, "SI Hole cutter",
                old_color)
            if cutter is None:
                continue
            try:
                removed, created = solids.run(
                    "subtract", [cutter, current])
            except Exception:
                return ([], "hole failed: subtract refused")
            groups = created if isinstance(
                created, (list, tuple)) else [created]
            groups = [g for g in groups
                      if g is not None
                      and getattr(g, "mesh", None) is not None]
            if not groups:
                return ([], "hole failed: subtract empty")
            current = groups[0]
            current.name = old.name
        try:
            scene.groups.remove(old)
        except Exception:
            pass
        if current not in list(
                getattr(scene, "groups", None) or []):
            scene.groups.append(current)
        try:
            scene.version += 1
        except Exception:
            pass
        return ([current],
                "Hole cut in %s" % old.name)
    if not islands and existing is None:
        if extension_loops:
            return ([], "no existing slab to join: "
                    "build the main slab first")
        return ([], "no islands detected: draw closed contours")
    if replace:
        _remove_slabs(scene)
    built = [existing] if existing is not None else []
    for index, loop in enumerate(
            [] if existing is not None else islands, start=1):
        contour = offset_loop(loop, offset, axis)
        hole = None
        if hole_offset > 1e-12:
            # Second offset, inward from the slab contour:
            # the opening it leaves is the hole.
            candidate = offset_loop(contour, -hole_offset, axis)
            if candidate != contour and len(candidate) >= 3:
                hole = candidate
        flat_holes = [
            [(q[0], q[1], contour[0][2]) for q in hole_loop]
            for hole_loop in (hole_loops or [])]
        group = _slab_group(
            contour, thickness, elevation,
            "%s Slab %02d" % (PREFIX, index), color,
            hole_loop=hole, hole_loops=flat_holes or None,
            slope_degrees=slope_degrees,
            slope_axis=slope_axis, axis=axis)
        if group is None:
            continue
        try:
            scene.groups.append(group)
        except Exception:
            continue
        built.append(group)
    # Extension faces: each captured face contour extrudes
    # as its own slab volume attached to the main slab,
    # same thickness, elevation and slope, so a balcony, a
    # landing or a widened strip grows from the island.
    extensions = 0
    welded = 0
    for loop in (extension_loops or []):
        if len(loop) < 3:
            continue
        extensions += 1
        if existing_plane is not None:
            _old, bottom, normal, old_thickness, \
                old_color = existing_plane
            group = _plane_slab_group(
                loop, bottom, normal, old_thickness,
                "%s Extension %02d" % (PREFIX, extensions),
                old_color if old_color is not None else color)
        else:
            main_loop = islands[0]
            main_centre = (
                sum(q[0] for q in main_loop) / len(main_loop),
                sum(q[1] for q in main_loop) / len(main_loop),
                sum(q[2] for q in main_loop) / len(main_loop))
            flat_loop = [(q[0], q[1], main_centre[2])
                         for q in loop]
            group = _slab_group(
                flat_loop, thickness, elevation,
                "%s Extension %02d" % (PREFIX, extensions),
                color, slope_degrees=slope_degrees,
                slope_axis=slope_axis, axis=axis,
                slope_centre=main_centre)
        if group is None:
            continue
        # Weld the extension into the main slab: one
        # manifold volume, no internal faces where they
        # overlap. Failure keeps it separate and says so.
        main = built[0] if built else None
        fused = _weld_extension(main, group) \
            if main is not None else None
        if fused is not None and not _covers(
                fused, [main, group]):
            # The union lost part of the old slab or of
            # the extension: refuse it, keep both.
            fused = None
            if main not in list(
                    getattr(scene, "groups", None) or []):
                try:
                    scene.groups.append(main)
                except Exception:
                    pass
        if fused is not None:
            try:
                scene.groups.remove(main)
            except Exception:
                pass
            if fused not in list(
                    getattr(scene, "groups", None) or []):
                try:
                    scene.groups.append(fused)
                except Exception:
                    continue
            built[0] = fused
            welded += 1
            continue
        try:
            scene.groups.append(group)
        except Exception:
            continue
        built.append(group)
    try:
        scene.version += 1
    except Exception:
        pass
    if existing is not None and hole_loops:
        _cut, cut_note = build_slabs(
            scene, [], hole_loops=hole_loops, axis=axis)
        note = "Extension joined %s, %s" % (
            existing.name, cut_note)
    elif existing is not None:
        note = "Extension joined %s" % existing.name
    else:
        note = "Built %d slab(s) from %d island(s)" % (
            len(islands), len(islands))
    if extensions:
        note += ", %d extension(s)" % extensions
        if welded:
            note += ", welded"
        elif extensions:
            note += ", weld unavailable, kept separate"
    return (built, note)


class SlabIslandsWidget(QWidget):
    """The Slab Islands side-tray panel."""

    def __init__(self, viewport=None, app=None):
        super().__init__()
        self._viewport = viewport
        self._app = app
        self._color = (0.75, 0.77, 0.81)
        self._hole_loops = []
        self._extension_loops = []
        self._slope_axis_line = None
        self._built_elevation = None
        self.setWindowTitle("Slab Islands")
        layout = QVBoxLayout(self)

        def spin(label, value, low, high, step):
            row = QHBoxLayout()
            row.addWidget(QLabel(label))
            box = QDoubleSpinBox()
            box.setRange(low, high)
            box.setDecimals(3)
            box.setSingleStep(step)
            box.setValue(value)
            row.addWidget(box)
            layout.addLayout(row)
            return box

        self.thick_spin = spin("Thickness:", DEFAULT_THICKNESS,
                               0.001, 10.0, 0.01)
        self.offset_spin = spin("Offset:", DEFAULT_OFFSET,
                                -10.0, 10.0, 0.01)
        self.elevation_spin = spin("Elevation:",
                                   DEFAULT_ELEVATION,
                                   -100.0, 100.0, 0.1)
        self.hole_spin = spin("Hole offset:", 0.0,
                              0.0, 10.0, 0.01)
        self.slope_spin = spin("Slope (degrees):", 0.0,
                               -60.0, 60.0, 1.0)
        self.fall_spin = spin("Fall (ratio):", 0.0,
                              -2.0, 2.0, 0.01)
        mode_row = QHBoxLayout()
        mode_row.addWidget(QLabel("Incline by:"))
        self.incline_combo = QComboBox()
        for mode_name in ("Slope", "Fall"):
            self.incline_combo.addItem(mode_name)
        mode_row.addWidget(self.incline_combo)
        layout.addLayout(mode_row)
        axis_row = QHBoxLayout()
        axis_row.addWidget(QLabel("Slope or fall axis:"))
        self.slope_axis_combo = QComboBox()
        for axis_name in ("X", "Y"):
            self.slope_axis_combo.addItem(axis_name)
        axis_row.addWidget(self.slope_axis_combo)
        layout.addLayout(axis_row)
        self.axis_label = QLabel("Axis line: None")
        layout.addWidget(self.axis_label)
        axis_line_row = QHBoxLayout()
        self.axis_line_button = QPushButton(
            "Use selected line as axis")
        self.axis_line_button.clicked.connect(
            self._capture_axis_line)
        axis_line_row.addWidget(self.axis_line_button)
        self.axis_clear_button = QPushButton("No axis line")
        self.axis_clear_button.clicked.connect(
            self._clear_axis_line)
        axis_line_row.addWidget(self.axis_clear_button)
        layout.addLayout(axis_line_row)
        # Visual indicator of the incline direction: the
        # arrow points to the side the slab falls to,
        # before building. Sign flips the side.
        self.direction_label = QLabel("Fall direction: level")
        layout.addWidget(self.direction_label)
        for signal_owner in (self.slope_spin, self.fall_spin):
            try:
                signal_owner.valueChanged.connect(
                    self._update_direction)
            except Exception:
                pass
        for signal_owner in (self.incline_combo,
                             self.slope_axis_combo):
            try:
                signal_owner.currentIndexChanged.connect(
                    self._update_direction)
            except Exception:
                pass
        self._update_direction()
        self.color_button = QPushButton("Color")
        self.color_button.clicked.connect(self._pick_color)
        layout.addWidget(self.color_button)
        self.hole_label = QLabel("Hole face: None")
        layout.addWidget(self.hole_label)
        hole_row = QHBoxLayout()
        self.hole_button = QPushButton(
            "Use selected face as hole")
        self.hole_button.clicked.connect(self._capture_hole)
        hole_row.addWidget(self.hole_button)
        self.hole_clear_button = QPushButton("No hole face")
        self.hole_clear_button.clicked.connect(
            self._clear_hole)
        hole_row.addWidget(self.hole_clear_button)
        layout.addLayout(hole_row)
        self.extension_label = QLabel("Extension face: None")
        layout.addWidget(self.extension_label)
        ext_row = QHBoxLayout()
        self.extension_button = QPushButton(
            "Use selected face as extension")
        self.extension_button.clicked.connect(
            self._capture_extension)
        ext_row.addWidget(self.extension_button)
        self.extension_clear_button = QPushButton(
            "No extension face")
        self.extension_clear_button.clicked.connect(
            self._clear_extension)
        ext_row.addWidget(self.extension_clear_button)
        layout.addLayout(ext_row)
        self.loose_check = QCheckBox("Include loose mesh")
        self.loose_check.setChecked(True)
        layout.addWidget(self.loose_check)
        self.build_button = QPushButton("Build slabs")
        self.build_button.clicked.connect(
            lambda: self._run(replace=False))
        layout.addWidget(self.build_button)
        self.update_button = QPushButton("Update slabs")
        self.update_button.clicked.connect(
            lambda: self._run(replace=True))
        layout.addWidget(self.update_button)
        self.status_label = QLabel(
            "Select lines forming closed islands, then Build.")
        layout.addWidget(self.status_label)

    def _scene(self):
        viewport = self._viewport
        scene = getattr(viewport, "scene", None)
        if scene is not None:
            return scene
        return getattr(self._app, "scene", None)

    def _pick_color(self):
        if QColorDialog is None:
            return
        chosen = QColorDialog.getColor()
        try:
            if chosen.isValid():
                self._color = (chosen.redF(), chosen.greenF(),
                               chosen.blueF())
        except Exception:
            pass

    def _capture_hole(self):
        scene = self._scene()
        if scene is None:
            self.status_label.setText("No scene available.")
            return
        loops, message = capture_hole_faces(scene)
        if loops:
            self._hole_loops = loops
            self.hole_label.setText(
                "Hole face: %d face(s)" % len(loops))
        self.status_label.setText(message)

    def _clear_hole(self):
        self._hole_loops = []
        self._extension_loops = []
        self.hole_label.setText("Hole face: None")
        self.status_label.setText("Hole face cleared.")

    def _capture_extension(self):
        scene = self._scene()
        if scene is None:
            self.status_label.setText("No scene available.")
            return
        loops, message = capture_hole_faces(
            scene, purpose="extension")
        if loops:
            self._extension_loops = loops
            self.extension_label.setText(
                "Extension face: %d face(s)" % len(loops))
        self.status_label.setText(message)

    def _clear_extension(self):
        self._extension_loops = []
        self.extension_label.setText("Extension face: None")
        self.status_label.setText("Extension face cleared.")

    def _update_direction(self, *_args):
        if self.incline_combo.currentText() == "Fall":
            value = self.fall_spin.value()
            label = "Fall"
        else:
            value = self.slope_spin.value()
            label = "Slope"
        if abs(value) < 1e-12:
            self.direction_label.setText(
                "Fall direction: level")
            return
        axis = self._slope_axis_line \
            or self.slope_axis_combo.currentText()
        if isinstance(axis, (tuple, list)):
            # Falling side is perpendicular to the axis
            # line, turned by the sign.
            side = (-axis[1], axis[0])
            if value < 0:
                side = (-side[0], -side[1])
            arrow = "-> (%+.2f, %+.2f)" % side
        elif axis == "Y":
            arrow = "-> +X" if value > 0 else "-> -X"
        else:
            arrow = "-> -Y" if value > 0 else "-> +Y"
        self.direction_label.setText(
            "%s direction: falls %s" % (label, arrow))

    def _capture_axis_line(self):
        scene = self._scene()
        if scene is None:
            self.status_label.setText("No scene available.")
            return
        direction, message = capture_slope_axis(scene)
        if direction is not None:
            self._slope_axis_line = direction
            self.axis_label.setText("Axis line: set")
            self._update_direction()
        self.status_label.setText(message)

    def _clear_axis_line(self):
        self._slope_axis_line = None
        self.axis_label.setText("Axis line: None")
        self._update_direction()
        self.status_label.setText("Axis line cleared.")

    def _run(self, replace):
        started = time.time()
        scene = self._scene()
        if scene is None:
            self.status_label.setText("No scene available.")
            return
        # Everything is bound to the Z projection: the
        # silhouette is the contour seen from above.
        segments = _read_segments(
            scene, include_loose=self.loose_check.isChecked(),
            axis="Z")
        built, note = build_slabs(
            scene, segments,
            thickness=self.thick_spin.value(),
            offset=self.offset_spin.value(),
            elevation=self.elevation_spin.value(),
            color=self._color, replace=replace,
            hole_offset=self.hole_spin.value(),
            slope_degrees=self.slope_spin.value(),
            slope_axis=(self._slope_axis_line
                        or self.slope_axis_combo.currentText()),
            hole_loops=self._hole_loops or None,
            extension_loops=self._extension_loops or None,
            axis="Z",
            fall_ratio=(self.fall_spin.value()
                        if self.incline_combo.currentText()
                        == "Fall" else None),
            extension_elevation=(
                self._built_elevation if replace else None))
        if built:
            # The extension assumes the elevation of the
            # main slab already built, on update.
            self._built_elevation = self.elevation_spin.value()
        self.status_label.setText(
            "%s (%.2fs)" % (note, time.time() - started))


class SlabIslandsTool(Tool):
    """Tool entry point: opens the Slab Islands panel."""

    name = "Slab Islands"

    def activate(self, viewport=None, app=None):
        widget = SlabIslandsWidget(viewport=viewport, app=app)
        if ExtensionApp is not None and viewport is not None:
            try:
                window = viewport.window()
                ext = ExtensionApp(window, "slab_islands")
                ext.add_panel("Slab Islands", widget,
                              name="slab_islands")
                return widget
            except Exception:
                pass
        widget.show()
        return widget


def setup(app):
    """Pin the panel in the plugins window from startup."""
    try:
        viewport = getattr(app, "viewport", None)
        widget = SlabIslandsWidget(viewport=viewport, app=app)
        app.add_panel("Slab Islands", widget,
                      name="slab_islands")
    except Exception:
        pass
