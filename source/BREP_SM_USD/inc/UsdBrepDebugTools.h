// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

/*********************************************************************************************************************
 * FILE NAME --- UsdBrepDebugTools.h
 * PURPOSE: Debugging tools for
            UsdBrepPrimData and UsdBrepPrimSpans classes
 * ******************************************************************************************************************/

#ifndef _USD_BREP_DEBUG_TOOLS_H_
#define _USD_BREP_DEBUG_TOOLS_H_

#include "SmuConfig.h"

// USD includes
#include "UsdBrepHeaders.h"

namespace UsdBrepData
{
class UsdBrepPrimData;
class UsdBrepPrimSpans;

// prettyPrint UsdBrepPrimData and UsdBrepPrimSpans
SMU_EXPORT void Dump_BrepData(const UsdBrepPrimData& rArrays, bool bDumpData = false);
SMU_EXPORT void Dump_BrepSpans(const UsdBrepPrimData& rArrays, const UsdBrepPrimSpans& rSpans, bool bDumpData = false);

SMU_EXPORT void Dump_PrimProperties(const pxr::UsdPrim& crPrim);
SMU_EXPORT void Dump_PrimSpecProperties(const pxr::SdfPrimSpecHandle& rPrimSpecHandle);
SMU_EXPORT void Dump_PrimProperties_fromPrimSpecHandle(const pxr::SdfPrimSpecHandle& crPrimSpecHandle, pxr::UsdStageRefPtr& rStage);

} // end namespace UsdBrepData

/*********************************************************************************************************************
  outputFiles directory
 ********************************************************************************************************************/

SMU_EXPORT bool usdBrep_CreateOutputFiles();

/*********************************************************************************************************************
  standardized I/O
 ********************************************************************************************************************/

SMU_EXPORT void usdBrep_WriteString(const std::string& string);

#endif // no _USD_BREP_DEBUG_TOOLS_H_
