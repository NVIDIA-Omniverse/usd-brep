# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Convert omniSolid B-rep USD layers between the BrepArray schema (before 2.0.0) and PrelimBrep.

Works on the specs of one layer with pxr.Sdf (and UsdUtils to rebase asset paths), so neither schema needs to be
registered. See README.md for what each direction writes.
"""

import math
import os
import shutil
import struct
import tempfile
from collections import Counter

from pxr import Gf, Sdf, Tf, UsdUtils

OLD = "BrepArray"
NEW = "PrelimBrep"
POINT = "BrepPointAPI"
FLT_MAX = 3.4028234663852886e38

CURVES = {
    "Nurb": (),
    "Circle": ("center", "axis", "refDirection", "radius"),
    "Line": ("origin", "direction"),
    "Ellipse": ("center", "axis", "refDirection", "xRadius", "yRadius"),
}
SURFACES = {
    "Sphere": ("center", "axis", "refDirection", "radius"),
    "Plane": ("origin", "axis", "refDirection"),
    "Cylinder": ("origin", "axis", "refDirection", "radius"),
    "Cone": ("origin", "axis", "refDirection", "radius", "semiAngle"),
    "Torus": ("origin", "axis", "refDirection", "majorRadius", "minorRadius"),
}
UV = "brep:curveUv:nurb:"
SURFACE_NURB = "brep:surface:nurb:"


class ConversionError(Exception):
    """A prim cannot be converted without losing or guessing data."""


def _arrays():
    """Every packed BrepArray array: name -> (domain, values per element, domain its values index, API schema)."""
    table = {}

    def add(domain, names, per=1, rebase=None, api=None):
        table.update({name: (domain, per, rebase, api) for name in names})

    add("brep", ["brep:intersectTol3d", "brep:regionCount"])
    add("brep", ["brep:extent"], 2)
    add("region", ["region:shellCount", "region:type"])
    add("shell", ["shell:faceuseCount", "shell:wireEdgeCount", "shell:pointType"])
    add("faceuse", ["faceuse:orientationType"])
    add("faceuse", ["faceuse:faceIndex"], rebase="face")
    add("face", ["face:loopCount", "face:surfaceType", "face:trimType"])
    add("face", ["face:range"], 2)
    add("loop", ["loop:edgeuseCount"])
    add("loop", ["loop:vertexIndex"], rebase="vertex")
    add("edgeuse", ["edgeuse:orientationType", "edgeuse:thisRadialEntryType"])
    add("edgeuse", ["edgeuse:edgeIndex"], rebase="edge")
    add("edgeuse", ["edgeuse:nextRadialEUIndex"], rebase="edgeuse")
    add("edgeuse", [UV + "vertexCount", UV + "order"], api="BrepCurveUvNurbAPI")
    add("curveUv.cv", [UV + "controlVertices", UV + "weights"], api="BrepCurveUvNurbAPI")
    add("curveUv.knot", [UV + "knots"], api="BrepCurveUvNurbAPI")
    for edge in ("edge", "wireEdge"):
        add(edge, [f"{edge}:curveType"])
        add(edge, [f"{edge}:range"], 2)
        add(edge, [f"{edge}:vertexIndices"], rebase="vertex")
        for kind, props in CURVES.items():
            inst = f"{edge}3d{kind}"
            api = f"BrepCurve3d{kind}API:{inst}"
            prefix = f"brep:{inst}:curve3d:{kind.lower()}:"
            if kind == "Nurb":
                add(inst, [prefix + "vertexCount", prefix + "order"], api=api)
                add(inst + ".cv", [prefix + "controlVertices", prefix + "weights"], api=api)
                add(inst + ".knot", [prefix + "knots"], api=api)
            else:
                add(inst, [prefix + prop for prop in props], api=api)
    add("vertex", ["vertex:pointType"])
    add("vertexPoint", ["brep:vertexPoint:point:position"], api="BrepPointAPI:vertexPoint")
    add("shellPoint", ["brep:shellPoint:point:position"], api="BrepPointAPI:shellPoint")
    api = "BrepSurfaceNurbAPI"
    add("surfaceNurb", [SURFACE_NURB + p for p in ("uVertexCount", "vVertexCount", "uOrder", "vOrder")], api=api)
    add("surfaceNurb.cv", [SURFACE_NURB + "controlVertices", SURFACE_NURB + "weights"], api=api)
    add("surfaceNurb.uKnot", [SURFACE_NURB + "uKnots"], api=api)
    add("surfaceNurb.vKnot", [SURFACE_NURB + "vKnots"], api=api)
    for kind, props in SURFACES.items():
        add(f"surface{kind}", [f"brep:surface:{kind.lower()}:{p}" for p in props], api=f"BrepSurface{kind}API")
    return table


CURVE_TOKENS = {f"BrepCurve3d{kind}API": kind for kind in CURVES}
SURFACE_TOKENS = {"BrepSurfaceNurbAPI": "Nurb", **{f"BrepSurface{kind}API": kind for kind in SURFACES}}
ARRAYS = _arrays()
GEOMETRY_APIS = {api for _, _, _, api in ARRAYS.values() if api}
# The API a Brep's type tokens require for each geometry domain, as BrepReadFromUsdStage checks
TYPED_APIS = {d: api for d, _, _, api in ARRAYS.values() if api and "." not in d and d != "edgeuse"}


def enclosing_float_box(lo, hi):
    """The tightest float box holding the double box [lo, hi], as UsdBrepData::EnclosingFloatRange; None if empty."""
    if any(math.isnan(a) or math.isnan(b) or a > b for a, b in zip(lo, hi)):
        return None

    def to_float(x):
        return struct.unpack("f", struct.pack("f", min(max(x, -FLT_MAX), FLT_MAX)))[0]

    def step(f, up):  # the next float toward +inf (up) or -inf
        if f == 0:
            tiny = struct.unpack("f", struct.pack("I", 1))[0]
            return tiny if up else -tiny
        bits = struct.unpack("I", struct.pack("f", f))[0] + (1 if (f > 0) == up else -1)
        return struct.unpack("f", struct.pack("I", bits))[0]

    low, high = [to_float(a) for a in lo], [to_float(b) for b in hi]
    low = [step(f, False) if f > a and f > -FLT_MAX else f for f, a in zip(low, lo)]
    high = [step(f, True) if f < b and f < FLT_MAX else f for f, b in zip(high, hi)]
    return [Gf.Vec3f(*low), Gf.Vec3f(*high)]


def _value(prim, name, allow_unknown=False):
    """The default value of attribute `name`, or None when it is not authored."""
    attr = prim.attributes.get(name)
    if attr is None:
        return None
    if attr.HasInfo("timeSamples") or attr.HasInfo("connectionPaths") or attr.default is None:
        raise ConversionError(f"{prim.path}: {name} has time samples, connections or no default value")
    if isinstance(attr.default, Sdf.ValueBlock):
        raise ConversionError(f"{prim.path}: {name} is blocked")
    if not allow_unknown and isinstance(attr.default, Sdf.UnregisteredValue):
        raise ConversionError(f"{prim.path}: {name} has unknown type {attr.typeName}")
    return attr.default


def _replace(prim, name, type_name, value):
    """Author `name` as `type_name` = `value`, keeping the old spec's variability and other metadata."""
    old = prim.attributes.get(name)
    info = {}
    variability, custom = Sdf.VariabilityUniform, False
    if old is not None:
        variability, custom = old.variability, old.custom
        info = {
            k: old.GetInfo(k) for k in old.ListInfoKeys() if k not in ("typeName", "default", "variability", "custom")
        }
        prim.RemoveProperty(old)
    attr = Sdf.AttributeSpec(prim, name, type_name, variability, custom)
    for key, val in info.items():
        attr.SetInfo(key, val)
    attr.default = value


def _remove(prim, *names):
    for name in names:
        if name in prim.attributes:
            prim.RemoveProperty(prim.attributes[name])


def _brep_counts(prim, v, n, has_uv=False):
    """Each packed Brep's element count per domain, walking the arrays as UsdBrepArraySpans does on main."""
    starts, out = Counter(), []
    for k in range(n):
        c = Counter(brep=1, region=v["brep:regionCount"][k])

        def sl(name):
            domain, per = ARRAYS[name][:2]
            return list(_part(v.get(name, []), starts[domain] * per, (starts[domain] + c[domain]) * per))

        c["shell"] = sum(sl("region:shellCount"))
        faceuses, wires, points = sl("shell:faceuseCount"), sl("shell:wireEdgeCount"), sl("shell:pointType")
        c["faceuse"], c["wireEdge"] = sum(faceuses), sum(wires)
        if c["faceuse"] % 2:
            raise ConversionError(f"{prim.path}: Brep {k} has an odd number of faceuses ({c['faceuse']})")
        c["shellPoint"] = sum(f == 0 and w == 0 and p == POINT for f, w, p in zip(faceuses, wires, points))
        c["face"] = c["faceuse"] // 2
        c["loop"] = sum(sl("face:loopCount"))
        loop_edgeuses = sl("loop:edgeuseCount")
        c["edgeuse"] = sum(loop_edgeuses)
        c["edge"] = len(set(sl("edgeuse:edgeIndex")))
        for attr_name, table, prefix in (
            ("edge:curveType", CURVE_TOKENS, "edge3d"),
            ("wireEdge:curveType", CURVE_TOKENS, "wireEdge3d"),
            ("face:surfaceType", SURFACE_TOKENS, "surface"),
        ):
            for token in sl(attr_name):
                kind = table.get(token)
                if kind is None:
                    raise ConversionError(f"{prim.path}: unknown {attr_name} token {token!r}")
                c[prefix + kind] += 1
        # Deduplicate vertex-loop vertices alongside edge vertices so shared vertex-loop indices are counted once
        loop_vertices = {i for i, count in zip(sl("loop:vertexIndex"), loop_edgeuses) if count == 0}
        edge_vertices = {i for pair in sl("edge:vertexIndices") + sl("wireEdge:vertexIndices") for i in pair}
        c["vertex"] = len(loop_vertices | edge_vertices)
        c["vertexPoint"] = sl("vertex:pointType").count(POINT)
        for inst in ("edge3dNurb", "wireEdge3dNurb", "curveUv"):
            prefix = UV if inst == "curveUv" else f"brep:{inst}:curve3d:nurb:"
            counts = sl(prefix + "vertexCount")
            c[inst + ".cv"] = sum(counts)
            c[inst + ".knot"] = sum(counts) + sum(sl(prefix + "order"))
        u, w = sl(SURFACE_NURB + "uVertexCount"), sl(SURFACE_NURB + "vVertexCount")
        c["surfaceNurb.cv"] = sum(a * b for a, b in zip(u, w))
        c["surfaceNurb.uKnot"] = sum(u) + sum(sl(SURFACE_NURB + "uOrder"))
        c["surfaceNurb.vKnot"] = sum(w) + sum(sl(SURFACE_NURB + "vOrder"))
        out.append((Counter(starts), c))
        starts.update(c)

    has_wire = any(name.startswith("wireEdge:") for name in v)
    for name, (domain, per, _, api) in ARRAYS.items():
        if domain == "brep" or name in v:
            continue
        if api == "BrepCurveUvNurbAPI" and not has_uv:
            continue
        if starts[domain] > 0 or (domain == "wireEdge" and has_wire):
            raise ConversionError(
                f"{prim.path}: missing {name} (its {n} Breps require {starts[domain] * per} values)"
            )

    for name, values in v.items():
        domain, per = ARRAYS[name][:2]
        if starts[domain] * per != len(values):
            raise ConversionError(
                f"{prim.path}: {name} has {len(values)} values but its {n} Breps account for {starts[domain] * per}"
            )
    return out


def _part(values, begin, end):
    """values[begin:end], for a list or a Vt array, whose slices that would be empty come back as None."""
    part = values[begin:end]
    return type(values)() if part is None else part


def _slice(prim, name, v, start, count):
    """Brep k's part of packed array `name` in `v`, with indices made local to the Brep."""
    domain, per, rebase, _ = ARRAYS[name]
    part = _part(v.get(name, []), start[domain] * per, (start[domain] + count[domain]) * per)
    if rebase is None:
        return part

    def local(i):
        if not 0 <= i - start[rebase] < count[rebase]:
            raise ConversionError(f"{prim.path}: {name} value {i} is not an index of its own Brep")
        return i - start[rebase]

    if name == "loop:vertexIndex":  # only a vertex loop's counts; writers put 0 there for a loop with edgeuses
        edgeuses = _slice(prim, "loop:edgeuseCount", v, start, count) if "loop:edgeuseCount" in v else [0] * len(part)
        return [i if edgeuse_count else local(i) for i, edgeuse_count in zip(part, edgeuses)]
    if name.endswith(":vertexIndices"):
        return [Gf.Vec2i(local(a), local(b)) for a, b in part]
    return [local(i) for i in part]


def _api_items(op):
    return [
        op.explicitItems,
        op.prependedItems,
        op.appendedItems,
        op.addedItems,
        op.deletedItems,
        op.orderedItems,
    ]


def _without(op, drop):
    """A copy of list op `op` without the items in `drop`."""
    lists = [[i for i in items if i not in drop] for items in _api_items(op)]
    if op.isExplicit:
        return Sdf.TokenListOp.CreateExplicit(lists[0])
    out = Sdf.TokenListOp()
    out.prependedItems = lists[1]
    out.appendedItems = lists[2]
    out.addedItems = lists[3]
    out.deletedItems = lists[4]
    out.orderedItems = lists[5]
    return out


def _split_subset(prim, subset, counts, children):
    """Copy a brep or face GeomSubset of a packed prim, and its family's type, to the children it covers."""
    kind = _value(subset, "elementType") or "face"  # UsdGeomSubset's fallback
    indices = _value(subset, "indices")
    family = prim.attributes.get(f"subsetFamily:{_value(subset, 'familyName')}:familyType")
    if kind not in ("brep", "face") or indices is None:
        raise ConversionError(f"{subset.path}: only brep and face GeomSubsets with indices can be split between Breps")
    total = len(children) if kind == "brep" else sum(c["face"] for _, c in counts)
    if any(not 0 <= i < total for i in indices):
        raise ConversionError(f"{subset.path}: an index is outside the {total} {kind}s of {prim.path}")
    for k, ((start, count), child) in enumerate(zip(counts, children)):
        if kind == "brep":
            local = [0] if k in indices else []
        else:
            local = [i - start["face"] for i in indices if 0 <= i - start["face"] < count["face"]]
        if local:
            path = child.path.AppendChild(subset.name)
            Sdf.CopySpec(prim.layer, subset.path, prim.layer, path)
            prim.layer.GetAttributeAtPath(path.AppendProperty("indices")).default = local
            if family is not None and family.name not in child.attributes:
                Sdf.CopySpec(prim.layer, family.path, prim.layer, child.path.AppendProperty(family.name))


def _check_arcs(prim):
    for key in ("references", "payload", "inheritPaths", "specializes", "variantSetNames"):
        if prim.HasInfo(key):
            raise ConversionError(
                f"{prim.path}: has composition arcs ({key}); convert the layer holding its B-rep data"
            )


def _unpack(prim, v, n):
    """Replace packed prim `prim` with an Xform holding one PrelimBrep child, Brep_<k>, per Brep."""
    _value(prim, "extent")
    unknown = [a.name for a in prim.attributes if a.name.startswith("brep:") and a.name not in ARRAYS]
    apis = prim.GetInfo("apiSchemas") if prim.HasInfo("apiSchemas") else Sdf.TokenListOp()
    applied = list(apis.ApplyOperations([]))
    all_apis = list(dict.fromkeys(i for items in _api_items(apis) for i in items))
    unknown += [i for i in all_apis if i.startswith("Brep") and i not in GEOMETRY_APIS]
    if unknown:
        raise ConversionError(f"{prim.path}: cannot split unknown B-rep data between Breps: {unknown}")
    has_uv = "BrepCurveUvNurbAPI" in applied or any(name.startswith(UV) for name in v)
    try:
        counts = _brep_counts(prim, v, n, has_uv=has_uv)
    except (TypeError, ValueError, IndexError) as e:  # such as a token[] where a count array belongs
        raise ConversionError(f"{prim.path}: malformed B-rep arrays ({e})") from e
    names = [f"Brep_{k}" for k in range(n)]
    if any(name in prim.nameChildren for name in names):
        raise ConversionError(f"{prim.path}: already has a child named Brep_<k>")
    gprim = [a for a in prim.attributes if a.name in ("doubleSided", "orientation") or a.name.startswith("primvars:")]
    for attr in gprim:
        if attr.name.startswith("primvars:") and attr.GetInfo("interpolation") != "constant":
            raise ConversionError(f"{prim.path}: {attr.name} is not constant, so it cannot be copied to each Brep")
        if attr.HasInfo("connectionPaths"):
            raise ConversionError(f"{prim.path}: {attr.name} has connections, so it cannot be copied to each Brep")
    subsets = [c for c in prim.nameChildren if c.typeName == "GeomSubset"]
    # Import reads a Brep's material from its own prim, not a parent's, so each child gets the direct bindings
    bindings = [
        r for r in prim.relationships if r.name.startswith("material:binding") and ":collection:" not in r.name + ":"
    ]

    children = []
    for k, (start, count) in enumerate(counts):
        child = Sdf.PrimSpec(prim, names[k], Sdf.SpecifierDef, NEW)
        children.append(child)
        if prim.HasInfo("customData"):
            child.SetInfo("customData", prim.GetInfo("customData"))
        uv_counts = _slice(prim, UV + "vertexCount", v, start, count)
        child_apis = {api for domain, api in TYPED_APIS.items() if count[domain]}
        for name in v:
            domain, per, rebase, api = ARRAYS[name]
            if domain == "brep":
                continue
            part = _slice(prim, name, v, start, count)
            if api and (not part or (api == "BrepCurveUvNurbAPI" and not any(uv_counts))):
                continue  # as the writer, author geometry only when the Brep has some
            Sdf.CopySpec(prim.layer, prim.path.AppendProperty(name), prim.layer, child.path.AppendProperty(name))
            child.attributes[name].default = part
            if api:
                child_apis.add(api)
        if "brep:intersectTol3d" in v:
            _replace(child, "brep:intersectTol3d", Sdf.ValueTypeNames.Double, v["brep:intersectTol3d"][k])
        if "brep:extent" in v:
            box = enclosing_float_box(*_corners(prim, "brep:extent", v["brep:extent"][2 * k : 2 * k + 2]))
            if box:
                _replace(child, "extent", Sdf.ValueTypeNames.Float3Array, box)
        for spec in gprim:
            Sdf.CopySpec(prim.layer, spec.path, prim.layer, child.path.AppendProperty(spec.name))
        for spec in bindings:
            # CopySpec remaps relationship targets under `prim` into `child`, breaking materials nested under `prim`.
            Sdf.CopySpec(prim.layer, spec.path, prim.layer, child.path.AppendProperty(spec.name))
            child.relationships[spec.name].targetPathList.CopyItems(spec.targetPathList)
        if bindings:
            child_apis.add("MaterialBindingAPI")
        if child_apis & set(applied):
            child.SetInfo("apiSchemas", Sdf.TokenListOp.Create(prependedItems=[i for i in applied if i in child_apis]))

    families = [f"subsetFamily:{_value(subset, 'familyName')}:familyType" for subset in subsets]
    for subset in subsets:
        _split_subset(prim, subset, counts, children)
        del prim.nameChildren[subset.name]
    _remove(prim, "extent", *v, *(a.name for a in gprim), *families)
    kept = _without(apis, GEOMETRY_APIS)
    if kept.isExplicit or any(_api_items(kept)):
        prim.SetInfo("apiSchemas", kept)
    else:
        prim.ClearInfo("apiSchemas")
    prim.typeName = "Xform"


def _corners(prim, name, values):
    """Validate a 2-corner 3D box attribute (brep:extent or extent) and return (lo, hi) as Gf.Vec3d."""
    try:
        if len(values) == 2:
            lo, hi = Gf.Vec3d(*values[0]), Gf.Vec3d(*values[1])
            if all(math.isfinite(c) for corner in (lo, hi) for c in corner):
                return lo, hi
    except TypeError:
        pass
    raise ConversionError(f"{prim.path}: {name} must hold two corners of 3 finite numbers")


def _check_brep_attrs(prim):
    """Refuse time-sampled, connected, defaultless or blocked B-rep attributes, even on a one-Brep prim."""
    for attr in prim.attributes:
        if attr.name in ARRAYS:
            _value(prim, attr.name, allow_unknown=True)


def _to_new(prim):
    _check_arcs(prim)
    brep_attrs = [a for a in prim.attributes if a.name in ARRAYS]
    # An unknown type is not an array type either: include it so _value names it when unpacking
    names = [a.name for a in brep_attrs if a.typeName.isArray or isinstance(a.default, Sdf.UnregisteredValue)]
    if len(names) < len(brep_attrs):
        raise ConversionError(f"{prim.path}: has B-rep attributes that are not arrays, as {OLD} needs")
    n = len(_value(prim, "brep:regionCount")) if "brep:regionCount" in names else 0
    if n > 1:
        # Vt arrays: only counts, types and indices, which are read value by value, become Python lists
        v = {name: _value(prim, name) for name in names}
        if "brep:intersectTol3d" not in v:
            raise ConversionError(f"{prim.path}: needs brep:intersectTol3d, one value per Brep")
        return _unpack(prim, v, n)
    if n == 0:
        if any(_value(prim, name) for name in names):
            raise ConversionError(f"{prim.path}: has no brep:regionCount, so its B-rep data belongs to no Brep")
        _remove(prim, "brep:regionCount", "brep:extent", "brep:intersectTol3d")
    else:  # n == 1: keep other arrays in place, only checking they are not time-sampled, connected or blocked
        _check_brep_attrs(prim)
        tol = _value(prim, "brep:intersectTol3d") if "brep:intersectTol3d" in names else None
        if tol is None or len(tol) != 1:
            raise ConversionError(f"{prim.path}: brep:intersectTol3d must hold one value for one Brep")
        regions = _value(prim, "region:type") if "region:type" in names else None
        if regions is not None and len(regions) != _value(prim, "brep:regionCount")[0]:
            raise ConversionError(f"{prim.path}: brep:regionCount does not match region:type")
        _replace(prim, "brep:intersectTol3d", Sdf.ValueTypeNames.Double, tol[0])
        if "brep:extent" in names:
            lo, hi = _corners(prim, "brep:extent", _value(prim, "brep:extent"))
            box = enclosing_float_box(lo, hi)
            extent = _value(prim, "extent")
            if extent is not None:
                ext_lo, ext_hi = _corners(prim, "extent", extent)
                if box and all(a <= b for a, b in zip(ext_lo, lo)) and all(a >= b for a, b in zip(ext_hi, hi)):
                    box = None
                elif box:
                    box = [Gf.Vec3f(*map(min, ext_lo, box[0])), Gf.Vec3f(*map(max, ext_hi, box[1]))]
            if box:
                _replace(prim, "extent", Sdf.ValueTypeNames.Float3Array, box)
        _remove(prim, "brep:regionCount", "brep:extent")
    prim.typeName = NEW


def _to_old(prim):
    _check_arcs(prim)
    _check_brep_attrs(prim)
    regions = _value(prim, "region:type")
    n = len(regions) if regions is not None else 0
    tol, extent, region_count = (_value(prim, name) for name in ("brep:intersectTol3d", "extent", "brep:regionCount"))
    if "brep:extent" in prim.attributes:
        raise ConversionError(f"{prim.path}: already has a brep:extent, which PrelimBrep does not use")
    expected_region_count = [n] if n else []
    if region_count is not None and list(region_count) != expected_region_count:
        raise ConversionError(f"{prim.path}: has a brep:regionCount that does not match region:type")
    if n == 0:
        if tol is not None:
            raise ConversionError(f"{prim.path}: has no regions, so there is no Brep for brep:intersectTol3d")
    else:
        if tol is None or prim.attributes["brep:intersectTol3d"].typeName != Sdf.ValueTypeNames.Double:
            raise ConversionError(f"{prim.path}: needs one double brep:intersectTol3d")
        if extent is None:
            raise ConversionError(f"{prim.path}: needs an extent with 2 corners to write brep:extent")
        lo, hi = _corners(prim, "extent", extent)
        if any(a > b for a, b in zip(lo, hi)):
            raise ConversionError(f"{prim.path}: extent corners are reversed, so they contain no Brep")
        _replace(prim, "brep:intersectTol3d", Sdf.ValueTypeNames.DoubleArray, [tol])
        _replace(prim, "brep:extent", Sdf.ValueTypeNames.Double3Array, [lo, hi])
    if regions is not None and region_count is None:
        _replace(prim, "brep:regionCount", Sdf.ValueTypeNames.UIntArray, expected_region_count)
    prim.typeName = OLD


def _copy_layer(layer):
    copy = Sdf.Layer.CreateAnonymous(".usda")
    copy.TransferContent(layer)
    return copy


def _convert_layer(layer, to):
    """In-place implementation of convert_layer on a disposable working copy."""
    if to not in ("new", "old"):
        raise ValueError(f"to must be 'new' or 'old', not {to!r}")
    source = OLD if to == "new" else NEW
    paths = []
    layer.Traverse(Sdf.Path.absoluteRootPath, lambda p: paths.append(p) if p.IsPrimPath() else None)
    converted = []
    for path in paths:
        prim = layer.GetPrimAtPath(path)
        if prim is None:  # a GeomSubset moved to a Brep_<k> child
            continue
        if prim.typeName == source:
            (_to_new if to == "new" else _to_old)(prim)
            converted.append(path)
        elif prim.typeName not in (OLD, NEW) and any(a.name in ARRAYS for a in prim.attributes):
            raise ConversionError(f"{path}: has B-rep attributes but is not a {OLD} or {NEW} prim")
    return converted


def convert_layer(layer, to):
    """Convert every Brep prim spec in `layer` to the `to` ("new" or "old") schema; return the converted paths.

    Leaves `layer` unchanged if any prim cannot be converted.
    """
    work = _copy_layer(layer)
    converted = _convert_layer(work, to)
    if converted:
        layer.TransferContent(work)
    return converted


def _has_udim_tiles(target):
    """Return True when any 4-digit UDIM tile exists on disk for a path containing `<UDIM>` in its basename."""
    directory, pattern = os.path.dirname(target) or ".", os.path.basename(target)
    prefix, tail = pattern.split("<UDIM>", 1)
    try:
        entries = os.listdir(directory)
    except OSError:
        return False
    for name in entries:
        if name.startswith(prefix) and name.endswith(tail):
            tile = name[len(prefix) : len(name) - len(tail) if tail else None]
            if len(tile) == 4 and tile.isascii() and tile.isdigit():
                return True
    return False


def _rebase_asset_paths(layer, source, output):
    """Make the relative asset paths `layer` has as `source` name the same files when it is saved as `output`."""
    old, new = (os.path.dirname(os.path.abspath(p)) for p in (source, output))
    if old == new:
        return

    def rebase(path):
        if not path or os.path.isabs(path) or "://" in path or path.startswith("`"):  # URIs and expressions too
            return path
        target = os.path.normpath(os.path.join(old, path))
        exists = _has_udim_tiles(target) if "<UDIM>" in os.path.basename(target) else os.path.exists(target)
        if not path.startswith(("./", "../")) and not exists:
            return path  # a search path is looked up next to the layer first, else on the search path: keep that
        try:
            path = os.path.relpath(target, new).replace(os.sep, "/")
        except ValueError:  # on another Windows drive
            return target.replace(os.sep, "/")
        return path if path.startswith("../") else "./" + path

    # ModifyAssetPaths drops an asset[]'s empty entries, in the default and in each time sample: note them, then put
    # them back so the others keep their positions. rebase never empties a path itself.
    arrays = {}  # (path, time or None for the default) -> the value before

    def note(path):
        spec = layer.GetObjectAtPath(path)
        if not isinstance(spec, Sdf.AttributeSpec) or spec.typeName != Sdf.ValueTypeNames.AssetArray:
            return
        values = [(None, spec.default)] + [(t, layer.QueryTimeSample(path, t)) for t in layer.ListTimeSamplesForPath(path)]
        for time, value in values:
            if value and not isinstance(value, Sdf.ValueBlock) and not all(a.path for a in value):
                arrays[path, time] = list(value)

    layer.Traverse(Sdf.Path.absoluteRootPath, note)
    UsdUtils.ModifyAssetPaths(layer, rebase)
    for (path, time), before in arrays.items():
        spec = layer.GetAttributeAtPath(path)
        current = spec.default if time is None else layer.QueryTimeSample(path, time)
        after = iter(current or ())
        value = [a if not a.path else next(after) for a in before]
        if time is None:
            spec.default = value
        else:
            layer.SetTimeSample(path, time, value)


def _convert_file_impl(open_path, source, output, in_place, to):
    try:  # pxr reports most failures by raising
        layer = Sdf.Layer.OpenAsAnonymous(str(open_path))
    except Tf.ErrorException as e:
        raise ConversionError(f"cannot open {source}: {str(e).strip()}") from e
    if layer is None:
        raise ConversionError(f"cannot open {source}")
    copy = _copy_layer(layer)
    converted = _convert_layer(copy, to)
    if not converted and in_place:
        return converted
    _rebase_asset_paths(copy, source, output)
    # A .usd output keeps the input's text or binary format rather than defaulting to binary
    source_format = layer.GetFileFormat().formatId
    if source_format == "usd":
        source_format = Sdf.UsdFileFormat.GetUnderlyingFormatForLayer(layer)
    keep = os.path.splitext(str(output))[1].lower() == ".usd" and source_format in ("usda", "usdc")
    args = {"format": source_format} if keep else {}
    try:
        written = copy.Export(str(output), args=args)
    except Tf.ErrorException as e:
        raise ConversionError(f"cannot write {output}: {str(e).strip()}") from e
    if not written:
        raise ConversionError(f"cannot write {output}")
    return converted


def convert_file(source, output, to):
    """Convert the layer at `source` and save it to `output` (which may be `source`); return the converted paths.

    Relative asset paths are rewritten to name the same files from `output`. Nothing is written when a prim cannot
    be converted.
    """
    in_place = os.path.exists(str(source)) and os.path.exists(str(output)) and os.path.samefile(str(source), str(output))
    if not in_place:
        return _convert_file_impl(source, source, output, False, to)
    # Copy to a temp file before opening so `source` is never memory-mapped (as .usdc otherwise is, even once copied),
    # allowing Windows in-place overwrite without mutating global Sdf.Layer detached-layer rules.
    with tempfile.TemporaryDirectory() as tmp:
        staged = os.path.join(tmp, os.path.basename(str(source)))
        try:
            shutil.copyfile(str(source), staged)
        except OSError as e:
            raise ConversionError(f"cannot open {source}: {e}") from e
        return _convert_file_impl(staged, source, output, True, to)
