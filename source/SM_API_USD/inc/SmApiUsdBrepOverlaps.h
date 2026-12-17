// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
/******************************************************************//**
* FILE NAME --- SmApiUsdBrepOverlaps.h
* PURPOSE: Find overlapping Breps in BrepArray prims of an open stage.
*          The file call and the types are in SmApiUsd.h.
**********************************************************************/

#ifndef _SM_API_USD_BREP_OVERLAPS_H_
#define _SM_API_USD_BREP_OVERLAPS_H_

#include "SmApiUsd.h" // SmApiUsdConfig.h, SmMessages.h and the option and result types

#include "UsdBrepHeaders.h" // pxr headers with warning suppression (BREP_USD_DATA)
#include <pxr/usd/usd/prim.h>

#include <vector>

/// Find Breps of crBrepArrays, in world space, that interpenetrate, touch, contain each other or are within the
/// clearance. Each instance proxy is a placement of its own; a prim listed more than once is searched once.
/// Transforms are read at the default time. Invisible prims and prims with guide or proxy purpose are skipped unless
/// m_bIncludeHidden is set. PointInstancer instances are not placed: BrepArrays under a PointInstancer are skipped,
/// and one a PointInstancer targets from elsewhere is tested where it is.
/// SmApiBrepRelationship tells touching from interpenetrating by sampling; m_bExactCheck confirms touching pairs
/// with a Boolean intersection. Uses a private SmContext, so threads may call it while the stage is not modified.
/// @return SM_SUCCESS, with failed and skipped prims listed in rResult; SM_ERR_INVALID_INPUT for a negative clearance
SM_API_USD_EXPORT SmStatus SmApiUsdFindBrepOverlaps
(
    const std::vector<pxr::UsdPrim>  & crBrepArrays,
    const SmApiUsdOverlapOptions     & crOptions,
    SmApiUsdOverlapResult            & rResult
);

/// The same search on every prim of crStage that holds Breps (UsdBrepData::IsBrepArrayPrim: the BrepArray type or a
/// brep:regionCount attribute), instance proxies included, as SmApiUsdFindBrepOverlapsFile does.
/// @return as above; SM_ERR_NULL_POINTER for a null stage
SM_API_USD_EXPORT SmStatus SmApiUsdFindBrepOverlaps
(
    const pxr::UsdStagePtr           & crStage,
    const SmApiUsdOverlapOptions     & crOptions,
    SmApiUsdOverlapResult            & rResult
);

#endif // _SM_API_USD_BREP_OVERLAPS_H_
