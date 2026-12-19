// SPDX-FileCopyrightText: Copyright (c) 2025-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

/*********************************************************************************************************************
 * FILE NAME --- UsdBrepStageUtils.h
 * PURPOSE: Utilities for discovering and loading PrelimBrep prims from a USD stage.
 *
 * CONTAINS:
 *  namespace UsdBrep {
 *      FindBrepPrims()  - find all PrelimBrep prims in a stage
 *      LoadAllBreps()   - load all PrelimBrep prims from a USD file
 *      LoadBrep()       - load a single PrelimBrep from a prim
 *      SaveBrep()       - write a UsdBrepPrimData to a prim
 *  }
 * ******************************************************************************************************************/

#ifndef _USD_BREP_STAGE_UTILS_H_
#define _USD_BREP_STAGE_UTILS_H_

#include "UsdBrepHeaders.h" // pxr warning-suppression guard; keep ahead of <pxr/..> includes
#include "UsdBrepPrimData.h"
#include "UsdBrepUtilsConfig.h"

#include <pxr/usd/usd/stage.h>

#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace UsdBrep
{
PXR_NAMESPACE_USING_DIRECTIVE
using UsdBrepData::UsdBrepPrimData;

// Find all PrelimBrep prims in a stage by matching the prim type name "PrelimBrep"
// (the defining marker of a PrelimBrep prim).
USD_BREP_EXPORT std::vector<UsdPrim> FindBrepPrims(const UsdStageRefPtr& rStage);

// Load a single PrelimBrep prim into a UsdBrepPrimData.
// Returns true on success.
USD_BREP_EXPORT bool LoadBrep(const UsdPrim& rPrim, UsdBrepPrimData& rArrays);

// Open a USD file and load all PrelimBrep prims found in the stage.
// Results are appended as (SdfPath, unique_ptr<UsdBrepPrimData>) pairs.
// unique_ptr is used because UsdBrepPrimData is non-copyable/non-movable.
// Returns true if the file was opened successfully (even if no PrelimBrep prims were found).
USD_BREP_EXPORT bool LoadAllBreps(const std::string& sUsdFilePath, std::vector<std::pair<SdfPath, std::unique_ptr<UsdBrepPrimData>>>& rResults);

// Write a UsdBrepPrimData to an existing PrelimBrep prim.
// The prim must already exist on the stage. Returns true on success.
USD_BREP_EXPORT bool SaveBrep(const UsdBrepPrimData& rArrays, UsdPrim& rPrim);

} // end namespace UsdBrep

#endif // _USD_BREP_STAGE_UTILS_H_
