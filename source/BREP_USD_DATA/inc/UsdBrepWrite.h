// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

/*********************************************************************************************************************
 * FILE NAME --- UsdBrepWrite.h
 * PURPOSE: UsdBrepPrimData to UsdBrepPrim translations
 *
 * CONTAINS:
 *  namespace: UsdBrepData{ // translation functions
 *                           BrepWriteToUsdStage()
 *                         }
 * ******************************************************************************************************************/

#ifndef _USD_BREP_WRITE_H_
#define _USD_BREP_WRITE_H_

#include "UsdBrepConfig.h"

// USD includes
#include "UsdBrepHeaders.h"

namespace UsdBrepData
{
PXR_NAMESPACE_USING_DIRECTIVE

class UsdBrepPrimData;

// UsdBrepPrimData to USD
USDBREP_EXPORT bool BrepWriteToUsdStage(const UsdBrepPrimData& rArrays, pxr::UsdPrim& rUsdBrepPrim);

} // end namespace UsdBrepData

#endif // no _USD_BREP_WRITE_H_
