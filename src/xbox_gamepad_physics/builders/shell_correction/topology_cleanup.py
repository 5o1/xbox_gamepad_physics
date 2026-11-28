"""Bounded, piece-local sliver collapse and partner-boundary edge splitting.

Task C2 (2026-11-28) fixes the height threshold at 1e-5 mm and movement
budget at 1e-4 mm. No component is welded to another component. Blender's
edge_split, face_split, and collapse operators interpolate corner data.
"""
import os


def topology_cleanup(mesh, world, scale_mm, settings):
    import bmesh
    from mathutils import Vector

    height_limit = settings["minimum_triangle_height_mm"]
    move_limit = settings["maximum_vertex_move_mm"]
    bm = bmesh.new()
    bm.from_mesh(mesh)
    bm.verts.ensure_lookup_table()
    bm.faces.ensure_lookup_table()
    original_vertices = list(bm.verts)
    original_positions = [scale_mm * (world @ vertex.co) for vertex in original_vertices]
    lineage = {vertex: {index} for index, vertex in enumerate(original_vertices)}
    pieces = {}
    for vertex in original_vertices:
        if vertex in pieces:
            continue
        piece = len(set(pieces.values()))
        pieces[vertex] = piece
        pending = [vertex]
        while pending:
            current = pending.pop()
            for edge in current.link_edges:
                other = edge.other_vert(current)
                if other not in pieces:
                    pieces[other] = piece
                    pending.append(other)
    original_piece_count = len(set(pieces.values()))
    source = bm.faces.layers.int.new("cleanup_source_polygon")
    work = bm.faces.layers.int.new("cleanup_work_index")
    for index, face in enumerate(bm.faces):
        face[source] = index
    # Preserve input corner data through geometry edits; final shading is
    # generated independently after this cleanup.
    normals = bm.loops.layers.float_vector.new("cleanup_corner_normal")
    for face, polygon in zip(bm.faces, mesh.polygons):
        for loop, loop_index in zip(face.loops, polygon.loop_indices):
            loop[normals] = mesh.corner_normals[loop_index].vector
    class EventLog(list):
        def append(self, record):
            super().append(record)
            if os.environ.get("SHELL_CLEANUP_DEBUG"):
                print("TOPOLOGY", len(self), record["operation"], record.get("reason", ""), flush=True)

    events = EventLog()
    removed_faces = []
    split_faces = []
    max_inserted_distance = 0.0
    original_faces = len(bm.faces)

    def pad(vertex):
        return scale_mm * (world @ vertex.co)

    def face_record(face):
        points = [pad(vertex) for vertex in face.verts]
        return {"source_polygon": face[source], "piece": pieces[face.verts[0]],
                "pad_mm": [list(point) for point in points],
                "center_pad_mm": list(sum(points, Vector()) / len(points))}

    def split_edge(edge, first, fraction, target_co, reason):
        nonlocal max_inserted_distance
        a, b = edge.verts
        pa, pb = pad(a), pad(b)
        old_faces = [face_record(face) for face in edge.link_faces]
        _, vertex = bmesh.utils.edge_split(edge, first, fraction)
        pieces[vertex] = pieces[a]
        lineage[vertex] = set()
        projected = pad(vertex)
        vertex.co = target_co.copy()
        displacement = (pad(vertex) - projected).length
        max_inserted_distance = max(max_inserted_distance, displacement)
        if displacement > move_limit:
            raise ValueError("Topology edge insertion exceeds the requested movement bound")
        record = {"operation": "edge_split", "reason": reason, "piece": pieces[vertex],
                  "edge_pad_mm": [list(pa), list(pb)], "inserted_pad_mm": list(pad(vertex)),
                  "inserted_point_displacement_mm": displacement, "faces_split": old_faces}
        events.append(record)
        split_faces.extend(old_faces)
        return vertex

    def collapse_edge(edge, target_co, reason):
        a, b = edge.verts
        if pieces[a] != pieces[b]:
            raise ValueError("Edge collapse crosses an input piece boundary")
        inherited = lineage[a] | lineage[b]
        target_pad = scale_mm * (world @ target_co)
        if any((target_pad - original_positions[index]).length > move_limit for index in inherited):
            raise ValueError("No piece-local edge collapse target within the movement budget")
        incident = set(a.link_faces) | set(b.link_faces)
        records = {face: face_record(face) for face in incident}
        before = [list(pad(a)), list(pad(b))]
        a.co = target_co.copy()
        b.co = target_co.copy()
        bmesh.ops.collapse(bm, edges=[edge], uvs=False)
        survivor = a if a.is_valid else b
        lineage[survivor] = inherited
        removed = [record for face, record in records.items() if not face.is_valid]
        removed_faces.extend(removed)
        events.append({"operation": "edge_collapse", "reason": reason,
            "source_piece": pieces[survivor], "target_piece": pieces[survivor],
            "edge_before_pad_mm": before, "target_pad_mm": list(pad(survivor)),
            "removed_faces": removed})
        return survivor

    def sliver_sources():
        faces = list(bm.faces)
        for index, face in enumerate(faces):
            face[work] = index
        temporary = bm.copy()
        bmesh.ops.triangulate(temporary, faces=list(temporary.faces), quad_method="FIXED", ngon_method="BEAUTY")
        temporary_work = temporary.faces.layers.int[work.name]
        selected = set()
        for face in temporary.faces:
            a, b, c = [scale_mm * (world @ vertex.co) for vertex in face.verts]
            longest = max((a-b).length, (b-c).length, (c-a).length)
            height = (b-a).cross(c-a).length / longest if longest else 0.0
            if height < height_limit:
                selected.add(face[temporary_work])
        temporary.free()
        return [faces[index] for index in sorted(selected)]

    def remove_slivers():
        selected = sliver_sources()
        if not selected:
            return False
        for face in selected:
            if len(face.verts) != 3:
                record = face_record(face)
                bmesh.ops.triangulate(bm, faces=[face], quad_method="FIXED", ngon_method="BEAUTY")
                split_faces.append(record)
                events.append({"operation": "triangulate_sliver_polygon", "faces_split": [record]})
        # Re-evaluate after triangulation, processing one triangle then rescanning.
        face = sliver_sources()[0]
        if len(face.verts) != 3:
            raise ValueError("Sliver triangulation did not produce a triangle")
        edges = sorted(face.edges, key=lambda edge: (pad(edge.verts[0])-pad(edge.verts[1])).length)
        short = edges[0]
        if (pad(short.verts[0])-pad(short.verts[1])).length <= move_limit:
            target = min(short.verts, key=lambda vertex: tuple(pad(vertex)))
            collapse_edge(short, target.co.copy(), "triangle_height_below_limit")
        else:
            longest = edges[-1]
            a, b = longest.verts
            opposite = next(vertex for vertex in face.verts if vertex not in longest.verts)
            pa, pb, pc = pad(a), pad(b), pad(opposite)
            fraction = (pc-pa).dot(pb-pa) / (pb-pa).length_squared
            if not 0 < fraction < 1:
                raise ValueError("Sliver altitude foot is outside its longest edge")
            neighbors = list(longest.link_faces)
            # The altitude is short even when all three original edges are long.
            inserted = split_edge(longest, a, fraction, opposite.co, "sliver_altitude_foot")
            record = face_record(face)
            bmesh.utils.face_split(face, inserted, opposite)
            split_faces.append(record)
            events.append({"operation": "sliver_altitude_face_split", "faces_split": [record]})
            # Constrain the neighbor triangulation to retain the inserted point.
            # An unconstrained beauty diagonal can recreate the removed sliver.
            for neighbor in neighbors:
                if neighbor is face or not neighbor.is_valid:
                    continue
                pending = [neighbor]
                while pending:
                    polygon = pending.pop()
                    if len(polygon.verts) <= 3:
                        continue
                    loop = next(loop for loop in polygon.loops if loop.vert is inserted)
                    record = face_record(polygon)
                    new_face, _ = bmesh.utils.face_split(polygon, inserted, loop.link_loop_next.link_loop_next.vert)
                    split_faces.append(record)
                    events.append({"operation": "constrain_altitude_neighbor_split", "faces_split": [record]})
                    pending.extend([polygon, new_face])
            altitude = next(edge for edge in inserted.link_edges if opposite in edge.verts)
            collapse_edge(altitude, opposite.co.copy(), "triangle_height_below_limit")
        return True

    def repair_one_partner_edge():
        edges = [edge for edge in bm.edges if edge.is_boundary]
        vertices = sorted({vertex for edge in edges for vertex in edge.verts}, key=lambda vertex: tuple(pad(vertex)))
        for anchor in vertices:
            point = pad(anchor)
            for edge in edges:
                if not edge.is_valid or anchor in edge.verts or pieces[anchor] == pieces[edge.verts[0]]:
                    continue
                a, b = edge.verts
                pa, pb = pad(a), pad(b)
                line = pb-pa
                if not line.length_squared:
                    continue
                fraction = (point-pa).dot(line) / line.length_squared
                if not 0 < fraction < 1:
                    continue
                if (pa + fraction * line-point).length > move_limit:
                    continue
                nearest = min(edge.verts, key=lambda vertex: (pad(vertex)-point).length)
                endpoint_distance = (pad(nearest)-point).length
                if endpoint_distance <= move_limit:
                    # Deterministic anchor avoids swapping nearly coincident seam endpoints.
                    if tuple(point) >= tuple(pad(nearest)):
                        continue
                inserted = split_edge(edge, a, fraction, anchor.co, "partner_piece_tjunction")
                if endpoint_distance <= move_limit:
                    short_edge = next(e for e in inserted.link_edges if nearest in e.verts)
                    collapse_edge(short_edge, anchor.co.copy(), "partner_seam_endpoint_alignment")
                return True
        return False

    try:
        while remove_slivers():
            pass
        while repair_one_partner_edge():
            while remove_slivers():
                pass
        # Collapsing a zero-height triangle can leave unused wire edges.
        wires = [edge for edge in bm.edges if not edge.link_faces]
        if wires:
            events.append({"operation": "remove_unused_wire_edges", "edges_pad_mm":
                           [[list(pad(v)) for v in edge.verts] for edge in wires]})
            bmesh.ops.delete(bm, geom=wires, context="EDGES")
        movements = []
        for vertex in bm.verts:
            for index in lineage.get(vertex, ()):
                distance = (pad(vertex)-original_positions[index]).length
                movements.append({"source_vertex": index, "piece": pieces[vertex],
                    "before_pad_mm": list(original_positions[index]), "after_pad_mm": list(pad(vertex)),
                    "distance_mm": distance})
        maximum = max((record["distance_mm"] for record in movements), default=0.0)
        remaining_pieces = len({pieces[vertex] for vertex in bm.verts if vertex.link_faces})
        final_faces = len(bm.faces)
        bm.to_mesh(mesh)
        mesh.update()
        layer = mesh.attributes.get("cleanup_corner_normal")
        if layer:
            mesh.normals_split_custom_set([item.vector for item in layer.data])
            mesh.attributes.remove(layer)
        for name in ("cleanup_source_polygon", "cleanup_work_index"):
            layer = mesh.attributes.get(name)
            if layer:
                mesh.attributes.remove(layer)
        return {"settings": settings, "original_piece_count": original_piece_count,
            "remaining_piece_count": remaining_pieces, "faces_before": original_faces, "faces_after": final_faces,
            "max_original_vertex_displacement_mm": maximum,
            "max_inserted_point_displacement_mm": max_inserted_distance,
            "moved_original_vertices": [record for record in movements if record["distance_mm"] > 0],
            "events": events, "removed_faces": removed_faces, "split_faces": split_faces}
    finally:
        bm.free()
