<!-- SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved. -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# BREP_USD_DATA

Reads and writes `PrelimBrep` prims. It is the base layer that every USD BRep converter
builds on, and depends only on OpenUSD, not on SMLib or any other modeling kernel.

A `PrelimBrep` prim holds one BRep in a set of flat arrays, one array for each topology and
geometry attribute in the [schema](../schema/README.md). Objects refer to each other by index
rather than by pointer. Several BReps are written as several prims, for example `PrelimBrep`
children of an `Xform`. `UsdBrepPrimData` holds those arrays in memory, one-to-one with a
prim's attributes; in memory it can also hold several BReps, but it writes only one per prim.

| Header | Purpose |
|---|---|
| `UsdBrepPrimData.h` | `UsdBrepPrimData`, the in-memory copy of a `PrelimBrep` prim; its header comment explains the array layout |
| `UsdBrepRead.h`, `UsdBrepWrite.h` | `BrepReadFromUsdStage` and `BrepWriteToUsdStage` copy between a prim and `UsdBrepPrimData` |
| `UsdBrepBuilder.h` | `UsdBrepBuilder` appends BReps to `UsdBrepPrimData` one region, shell, face, loop, edge and vertex at a time |
| `UsdBrepUtilities.h` | `RegisterOmniSolidResourcesPlugin` registers the schema from `OMNISOLID_PLUGIN_PATH`; call it before opening a stage |
| `UsdBrepTokens.h` | The schema's attribute and value tokens |

Libraries built on it:

- [BREP_STAGING](../BREP_STAGING/README.md) builds `UsdBrepPrimData` from another format's BReps
  (the import side).
- [USD_BREP_UTILS](../USD_BREP_UTILS/README.md) iterates, queries and evaluates BReps in
  `UsdBrepPrimData` (the export side).
- `BREP_SM_USD` converts between `UsdBrepPrimData` and SMLib BReps; it is what
  [SM_API_USD](../SM_API_USD/inc/SmApiUsd.h) uses.
