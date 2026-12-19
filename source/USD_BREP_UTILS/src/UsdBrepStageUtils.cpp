// SPDX-FileCopyrightText: Copyright (c) 2025-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "UsdBrepStageUtils.h"

#include "UsdBrepRead.h"
#include "UsdBrepTokens.h"
#include "UsdBrepWrite.h"

#include <pxr/usd/usd/primRange.h>

#include <memory>

namespace UsdBrep
{
PXR_NAMESPACE_USING_DIRECTIVE
using namespace UsdBrepData;

/*********************************************************************************************************************
 * FindBrepPrims: traverse the stage and collect prims whose type name is
 * "PrelimBrep", which is the defining marker of a PrelimBrep prim.
 ********************************************************************************************************************/
std::vector<UsdPrim> FindBrepPrims(const UsdStageRefPtr& rStage)
{
    std::vector<UsdPrim> results;

    if (!rStage)
    {
        return results;
    }

    for (const UsdPrim& prim : rStage->TraverseAll())
    {
        if (prim.GetTypeName() == TfToken("PrelimBrep"))
        {
            results.push_back(prim);
        }
    }

    return results;
}

/*********************************************************************************************************************
 * LoadBrep: read a single PrelimBrep prim into a UsdBrepPrimData.
 ********************************************************************************************************************/
bool LoadBrep(const UsdPrim& rPrim, UsdBrepPrimData& rArrays)
{
    if (!rPrim)
    {
        return false;
    }

    rArrays.ReSet();
    return BrepReadFromUsdStage(rPrim, rArrays);
}

/*********************************************************************************************************************
 * LoadAllBreps: open a USD file and load every PrelimBrep prim found.
 * Returns true if the stage was opened successfully.
 ********************************************************************************************************************/
bool LoadAllBreps(const std::string& sUsdFilePath, std::vector<std::pair<SdfPath, std::unique_ptr<UsdBrepPrimData>>>& rResults)
{
    UsdStageRefPtr stage = UsdStage::Open(sUsdFilePath);
    if (!stage)
    {
        return false;
    }

    std::vector<UsdPrim> prims = FindBrepPrims(stage);

    for (const UsdPrim& prim : prims)
    {
        auto pArrays = std::make_unique<UsdBrepPrimData>();
        if (BrepReadFromUsdStage(prim, *pArrays))
        {
            rResults.emplace_back(prim.GetPath(), std::move(pArrays));
        }
    }

    return true;
}

/*********************************************************************************************************************
 * SaveBrep: write a UsdBrepPrimData to an existing PrelimBrep prim.
 ********************************************************************************************************************/
bool SaveBrep(const UsdBrepPrimData& rArrays, UsdPrim& rPrim)
{
    if (!rPrim)
    {
        return false;
    }

    return BrepWriteToUsdStage(rArrays, rPrim);
}

} // end namespace UsdBrep
