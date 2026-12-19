<!-- SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved. -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# brep_schema_convert

Converts omniSolid B-rep USD files between the two schema versions:

- **old**: `BrepArray` prims (before 2.0.0). One prim can pack several Breps; `brep:intersectTol3d`
  (`double[]`), `brep:regionCount` (`uint[]`) and `brep:extent` (`double3[]`, two corners) have one entry per
  Brep, and every other array is concatenated with indices global to the prim.
- **new**: `PrelimBrep` prims, each holding one Brep, with a scalar `double brep:intersectTol3d`, no
  `brep:regionCount` (it is `region:type.size()`) and no `brep:extent`. The inherited `float3[] extent`, when
  authored, must contain the Brep.

```bash
python -m brep_schema_convert --to new old.usda new.usda
python -m brep_schema_convert --to old new.usdc old.usdc
python -m brep_schema_convert --to new model.usda --in-place
```

It needs only `pxr` (with `tools` on `PYTHONPATH`). It edits the specs of the one layer it is given, so neither schema
has to be registered. The output extension picks `.usda` or `.usdc`; a `.usd` output keeps the input's text or binary
format. The functions `convert_file` and `convert_layer` do the same from Python. Prims already in the target schema are
left as they are. When the output is in another directory, relative asset paths (sublayers, references, payloads, asset
attributes) are rewritten so they still name the same files. A search path (no `./` or `../`) is rewritten only when its
file is next to the input; otherwise it is kept, to be found on the search path.

If any prim cannot be converted without losing or guessing data, nothing is written and the error names the prim. That
includes time-sampled, connected or blocked B-rep attributes, composition arcs (references, payloads, inherits,
specializes, variants) on a B-rep prim, B-rep attributes on a prim of another type, and array lengths that do not match
what the Breps' counts account for.

## --to new

**One Brep in a prim**: converted in place. The type becomes `PrelimBrep`, the tolerance becomes a scalar, and
`brep:regionCount` and `brep:extent` are removed. If `extent` already contains `brep:extent` it is kept. Otherwise it
is set to `brep:extent` rounded outward to float, as the writers do (`UsdBrepData::EnclosingFloatRange`), joined
with any authored `extent`.

**Several Breps in a prim**: the prim, at the same path, becomes an `Xform` with `PrelimBrep` children `Brep_0`,
`Brep_1`, …, as `export_breps` writes them. Each child gets:

- its own part of every array, with indices made local to the Brep;
- its tolerance and its own `extent` (its `brep:extent` rounded outward);
- the applied geometry APIs it has data for or its type tokens name; geometry attributes only when the Brep has
  such geometry, as the writer does;
- the prim's `customData`, `doubleSided`, `orientation` and constant `primvars:*`, with their `:indices`;
- the prim's direct `material:binding` relationships and `MaterialBindingAPI`, since import reads a Brep's
  material from its own prim, not from a parent.

The `Xform` keeps everything else: transform ops, `material:binding` (for rendering), other properties, metadata and
non-geometry API schemas. A `GeomSubset` with `elementType = "brep"` is copied to each Brep it lists, with `indices =
[0]`. One with `elementType = "face"` (or none, which means face) is copied to each Brep that has faces in it, with
local face indices. The subset family's `subsetFamily:<familyName>:familyType` moves with its subsets.
`loop:vertexIndex` is rebased only for vertex loops; for a loop with edgeuses it is not read, as on import, and is kept
as written (`export_breps` writes 9999999 there, `occt_to_usd` 0). The conversion fails on other subsets, on a missing
`brep:intersectTol3d`, on a primvar that is not constant, on unknown `brep:` attributes or `Brep*` API schemas, and on a
prim that already has a `Brep_<k>` child. Relationships elsewhere that target the packed prim or its subsets, such as a
tessellated mesh's `BrepSource`, are not updated: they now name the `Xform`, or subset paths that no longer exist.

## --to old

Each `PrelimBrep` becomes a one-Brep `BrepArray` in place: `brep:intersectTol3d = [tol]`,
`brep:regionCount = [region:type.size()]` and `brep:extent` = the two `extent` corners as `double3`. Children of an
`Xform` stay separate prims; they are not packed back into one.

A prim with regions and no `extent` is refused. `brep:extent` would have to be the Brep's box, which cannot be found
exactly from the arrays without a geometry kernel (curved faces bulge past their control points or analytic data).
Author an extent first, for example by importing and exporting the file with the new version.

A one-Brep prim converted old → new → old differs only in `brep:extent`, which becomes the float-rounded
`extent`, slightly larger than the original double box, and in `extent` where it was widened or added.
New → old → new gives the same file.

## Tests

`tools/brep_schema_convert_test` (run by `tests.sh` and `tests.bat`). `packed_brep_array.usda` there packs nine Breps
with UV curves, NURBS and analytic surfaces, wire edges, a shell point, transforms and material subsets.
`cube_brep_array_main.usda` is two cubes as `export_breps` wrote them before this schema change, with a brep subset
each.
