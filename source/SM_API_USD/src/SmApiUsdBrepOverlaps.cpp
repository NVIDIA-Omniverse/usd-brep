// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
/******************************************************************//**
* FILE NAME --- SmApiUsdBrepOverlaps.cpp
* PURPOSE: Find overlapping Breps in BrepArray prims.
**********************************************************************/

#include "SmApiUsdBrepOverlaps.h"

#include "UsdBrepSuppressPixarWarningsPush.h"
#include <pxr/base/tf/hash.h>
#include <pxr/usd/usd/primRange.h>
#include <pxr/usd/usd/stage.h>
#include <pxr/usd/usdGeom/gprim.h>
#include <pxr/usd/usdGeom/imageable.h>
#include <pxr/usd/usdGeom/tokens.h>
#include <pxr/usd/usdGeom/pointInstancer.h>
#include <pxr/usd/usdGeom/xformCache.h>
#include "UsdBrepSuppressPixarWarningsPop.h"

#include "SmuConvert.h"
#include "UsdBrepUtilities.h"
#include "SmApiQueries.h"
#include "SmBrep.h"
#include "SmContext.h"
#include "SmMerge.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <numeric>
#include <unordered_map>
#include <unordered_set>
#include <utility>

PXR_NAMESPACE_USING_DIRECTIVE

namespace
{

/// A Brep placed in world space.
struct Solid
{
    SdfPath sPath;
    std::size_t lBrep = 0;
    std::unique_ptr<SmBrep> pBrep;
    SmPoint3d sMin, sMax;  // world bounding box
    double dVolume = std::numeric_limits<double>::quiet_NaN(); // computed on demand; -1 if it cannot be
};

/// Why a BrepArray is left out as not part of the visible model, or null if it is searched: it is invisible, or its
/// purpose is guide or proxy (default and render geometry is searched). Both are computed, so they are inherited.
const char* Hidden(const UsdPrim& crPrim)
{
    // A BrepArray without the schema's type name is not a UsdGeomImageable: read its own visibility and purpose, and
    // take what it inherits from its nearest imageable ancestor.
    TfToken sVisibility, sPurpose;
    bool bPurposeAuthored = false;
    UsdPrim sImageablePrim = crPrim;
    if (!UsdGeomImageable(crPrim))
    {
        crPrim.GetAttribute(UsdGeomTokens->visibility).Get(&sVisibility);
        const UsdAttribute sPurposeAttr = crPrim.GetAttribute(UsdGeomTokens->purpose);
        bPurposeAuthored = sPurposeAttr.HasAuthoredValue() && sPurposeAttr.Get(&sPurpose);
        do
        {
            sImageablePrim = sImageablePrim.GetParent();
        } while (sImageablePrim && !UsdGeomImageable(sImageablePrim));
    }
    const UsdGeomImageable sImageable(sImageablePrim);
    if (sVisibility == UsdGeomTokens->invisible ||
        (sImageable && sImageable.ComputeVisibility() == UsdGeomTokens->invisible))
    {
        return "invisible";
    }
    // A purpose authored on the prim wins over the inherited one, as in UsdGeomImageable::ComputePurpose.
    if (!bPurposeAuthored && sImageable)
    {
        sPurpose = sImageable.ComputePurpose();
    }
    if (sPurpose == UsdGeomTokens->guide)
    {
        return "guide purpose";
    }
    if (sPurpose == UsdGeomTokens->proxy)
    {
        return "proxy purpose";
    }
    return nullptr;
}

/// Why a BrepArray cannot be placed in world space, or null if it can.
const char* Unplaceable(const UsdPrim& crPrim, const GfMatrix4d& crM)
{
    for (UsdPrim sParent = crPrim.GetParent(); sParent; sParent = sParent.GetParent())
    {
        if (sParent.IsA<UsdGeomPointInstancer>())
        {
            return "under a PointInstancer";
        }
    }
    if (crM.GetColumn(3) != GfVec4d(0.0, 0.0, 0.0, 1.0))
    {
        return "projective transform";
    }
    return nullptr;
}

/// Copy a Brep into crContext (SmApiBrepCopy copies into the default context).
std::unique_ptr<SmBrep> CopyBrep(const SmContext& crContext, const SmBrep& crBrep)
{
    std::unique_ptr<SmBrep> pCopy(new (crContext) SmBrep(crBrep, NULL, NULL, TRUE, FALSE));
    if (pCopy && pCopy->GetCopyStatus() != SM_SUCCESS)
    {
        pCopy.reset();
    }
    return pCopy;
}

/// SmApiBrepRelationship's code as a relationship; Undetermined for a code it does not document.
SmApiUsdOverlapRelationship RelationshipOf(int iRelationship)
{
    using Rel = SmApiUsdOverlapRelationship;
    switch (iRelationship)
    {
    case 0: return Rel::Separate;
    case 1: return Rel::Touching;
    case 2: return Rel::Interpenetrating;
    case 3: return Rel::AContainsB;
    case 4: return Rel::BContainsA;
    default: return Rel::Undetermined;
    }
}

/// Intersect copies of two Breps in crContext (SmApiBooleanIntersection uses the default context); null on failure.
std::unique_ptr<SmBrep> Intersect(const SmContext& crContext, const SmBrep& crBrepA, const SmBrep& crBrepB)
{
    std::unique_ptr<SmBrep> pBrepA = CopyBrep(crContext, crBrepA);
    std::unique_ptr<SmBrep> pBrepB = pBrepA ? CopyBrep(crContext, crBrepB) : nullptr;
    if (!pBrepB)
    {
        return nullptr;
    }
    SmMerge sMerge(crContext, pBrepA.get(), pBrepB.get());
    SmBrep* pResult = nullptr;
    const SmStatus sStat = (pBrepA->IsManifoldSolid() && pBrepB->IsManifoldSolid())
                               ? sMerge.ManifoldBoolean(SM_BO_INTERSECTION, pResult)
                               : sMerge.NonManifoldBoolean(SM_BO_INTERSECTION, pResult);
    if (sStat != SM_SUCCESS || !pResult)
    {
        return nullptr;
    }
    SM_ASSERT(pResult == pBrepA.get());
    pBrepA.release(); // pBrepB was merged into pBrepA, which is the result
    pBrepB.release();
    return std::unique_ptr<SmBrep>(pResult);
}

/// Search crInputs, or every BrepArray of crStage when it is given. Report failures per Brep or pair.
void FindOverlaps(const std::vector<UsdPrim>& crInputs,
                  const UsdStagePtr& crStage,
                  const SmApiUsdOverlapOptions& crOptions,
                  SmApiUsdOverlapResult& rResult)
{
    // A private context, so concurrent calls do not share mark counters.
    SmContext sContext;
    std::vector<Solid> vSolids;
    {
        std::vector<UsdPrim> vBrepArrays;
        if (crStage)
        {
            for (const UsdPrim& crPrim : crStage->Traverse(UsdTraverseInstanceProxies()))
            {
                if (UsdBrepData::IsBrepArrayPrim(crPrim))
                {
                    vBrepArrays.push_back(crPrim);
                }
            }
        }
        else
        {
            // A prim listed more than once is one placement, not a Brep overlapping itself.
            std::unordered_set<UsdPrim, TfHash> sListed;
            for (const UsdPrim& crPrim : crInputs)
            {
                if (sListed.insert(crPrim).second)
                {
                    vBrepArrays.push_back(crPrim);
                }
            }
        }

        // Import each prototype once and copy it per placement.
        std::unordered_map<UsdPrim, std::vector<SMU_BrepConvert::BrepImportResult>, TfHash> mImported;
        std::vector<std::unique_ptr<SmBrep>> vOwned;
        UsdGeomXformCache sXformCache;
        for (const UsdPrim& crPrim : vBrepArrays)
        {
            if (const char* pReason = crOptions.m_bIncludeHidden ? nullptr : Hidden(crPrim))
            {
                rResult.m_sSkipped.emplace_back(crPrim.GetPath().GetString(), pReason);
                continue;
            }
            const GfMatrix4d sWorld = sXformCache.GetLocalToWorldTransform(crPrim);
            if (const char* pReason = Unplaceable(crPrim, sWorld))
            {
                rResult.m_sSkipped.emplace_back(crPrim.GetPath().GetString(), pReason);
                continue;
            }
            const UsdPrim sSource = crPrim.IsInstanceProxy() ? crPrim.GetPrimInPrototype() : crPrim;
            auto [it, bNewSource] = mImported.try_emplace(sSource);
            if (bNewSource)
            {
                SMU_BrepConvert::BrepMove_UsdToSMLibWithResults(sContext, UsdGeomGprim(sSource), it->second, FALSE);
                for (const SMU_BrepConvert::BrepImportResult& crImport : it->second)
                {
                    vOwned.emplace_back(crImport.pBrep);
                }
            }
            if (it->second.empty())
            {
                rResult.m_sFailed.emplace_back(crPrim.GetPath().GetString(), "no Brep could be imported");
                continue;
            }
            // GfMatrix4d rows match SmBrep::Transform's layout, which handles shear and mirroring.
            double aMatrix[4][4];
            sWorld.Get(aMatrix);
            for (const SMU_BrepConvert::BrepImportResult& crImport : it->second)
            {
                const std::string sBrep = "Brep " + std::to_string(crImport.iPackedBrepIndex);
                Solid sSolid;
                sSolid.sPath = crPrim.GetPath();
                sSolid.lBrep = crImport.iPackedBrepIndex;
                sSolid.pBrep = crImport.pBrep ? CopyBrep(sContext, *crImport.pBrep) : nullptr;
                if (!sSolid.pBrep)
                {
                    rResult.m_sFailed.emplace_back(
                        crPrim.GetPath().GetString(),
                        sBrep + " could not be imported" +
                            (crImport.bRemainingMembersSkipped ? "; remaining Breps skipped" : ""));
                    continue;
                }
                if (sSolid.pBrep->Transform(aMatrix) != SM_SUCCESS ||
                    SmApiBrepBoundingBox(sSolid.pBrep.get(), FALSE, sSolid.sMin, sSolid.sMax) != SM_SUCCESS)
                {
                    rResult.m_sFailed.emplace_back(crPrim.GetPath().GetString(),
                                                   sBrep + " could not be placed in world space");
                    continue;
                }
                vSolids.push_back(std::move(sSolid));
            }
        }
    }
    rResult.m_lBrepCount = vSolids.size();

    // Broad phase: sweep bounding boxes along x. The boxes include the Brep tolerance, so touching pairs stay in.
    const double dPad = crOptions.m_dClearance + 1.0e-6;
    std::vector<std::size_t> vOrder(vSolids.size());
    std::iota(vOrder.begin(), vOrder.end(), 0);
    std::sort(vOrder.begin(), vOrder.end(),
              [&](std::size_t a, std::size_t b) { return vSolids[a].sMin.x < vSolids[b].sMin.x; });
    std::vector<std::pair<std::size_t, std::size_t>> vCandidates;
    for (std::size_t i = 0; i < vOrder.size(); ++i)
    {
        const Solid& crA = vSolids[vOrder[i]];
        for (std::size_t j = i + 1; j < vOrder.size() && vSolids[vOrder[j]].sMin.x <= crA.sMax.x + dPad; ++j)
        {
            const Solid& crB = vSolids[vOrder[j]];
            if (crB.sMin.y <= crA.sMax.y + dPad && crA.sMin.y <= crB.sMax.y + dPad &&
                crB.sMin.z <= crA.sMax.z + dPad && crA.sMin.z <= crB.sMax.z + dPad)
            {
                vCandidates.emplace_back(std::min(vOrder[i], vOrder[j]), std::max(vOrder[i], vOrder[j]));
            }
        }
    }
    std::sort(vCandidates.begin(), vCandidates.end());
    rResult.m_lCandidatePairs = vCandidates.size();

    // Narrow phase.
    auto volumeOf = [](Solid& rSolid)
    {
        if (std::isnan(rSolid.dVolume) &&
            SmApiBrepComputeVolume(rSolid.pBrep.get(), 1.0e-6, rSolid.dVolume) != SM_SUCCESS)
        {
            rSolid.dVolume = -1.0;
        }
        return rSolid.dVolume;
    };
    using Rel = SmApiUsdOverlapRelationship;
    for (const auto& crCandidate : vCandidates)
    {
        Solid& rA = vSolids[crCandidate.first];
        Solid& rB = vSolids[crCandidate.second];
        SmApiUsdOverlap sPair;
        sPair.m_sPathA = rA.sPath.GetString();
        sPair.m_lBrepA = rA.lBrep;
        sPair.m_sPathB = rB.sPath.GetString();
        sPair.m_lBrepB = rB.lBrep;
        int iRelationship = 0;
        if (SmApiBrepRelationship(rA.pBrep.get(), rB.pBrep.get(), iRelationship, sPair.m_dDistance) != SM_SUCCESS)
        {
            sPair.m_sMethod = "relationship failed";
            rResult.m_sOverlaps.push_back(sPair);
            continue;
        }
        sPair.m_eRelationship = RelationshipOf(iRelationship);
        if (sPair.m_eRelationship == Rel::Separate && sPair.m_dDistance > crOptions.m_dClearance)
        {
            continue;
        }
        if (crOptions.m_bOverlapVolume &&
            (sPair.m_eRelationship == Rel::AContainsB || sPair.m_eRelationship == Rel::BContainsA))
        {
            // No contact, so the contained Brep is the overlap.
            const double dContained = volumeOf(sPair.m_eRelationship == Rel::AContainsB ? rB : rA);
            if (dContained >= 0.0)
            {
                sPair.m_dOverlapVolume = dContained;
            }
        }
        // Touching and interpenetrating are sampled; the rest are exact.
        const bool bTouching = sPair.m_eRelationship == Rel::Touching;
        const bool bOverlapping = sPair.m_eRelationship == Rel::Interpenetrating;
        sPair.m_sMethod = (bTouching || bOverlapping) ? "sampled" : "exact";
        if ((crOptions.m_bExactCheck && bTouching) || (crOptions.m_bOverlapVolume && bOverlapping))
        {
            const std::unique_ptr<SmBrep> pResult = Intersect(sContext, *rA.pBrep, *rB.pBrep);
            double dVolume = 0.0; // an empty or sheet result (contact only) measures 0
            const bool bMeasured = pResult && SmApiBrepComputeVolume(pResult.get(), 1.0e-6, dVolume) == SM_SUCCESS;
            // The smaller Brep bounds an intersection with volume. Measuring the Breps costs more than the Boolean,
            // so it is done only then: contact measures 0, and most touching pairs are contact.
            const double dSmaller = bMeasured && dVolume > 0.0 ? std::min(volumeOf(rA), volumeOf(rB)) : 0.0;
            if (!bMeasured || dSmaller < 0.0)
            {
                sPair.m_sMethod = "sampled; exact check failed";
            }
            else if (dVolume > dSmaller * (1.0 + 1.0e-4))
            {
                // Booleans of tangent surfaces can return impossible solids. A sample inside the other Brep is still
                // evidence of an overlap, so a sampled overlap stands; sampled contact is left undetermined.
                sPair.m_bInconsistent = true;
                if (bOverlapping)
                {
                    sPair.m_sMethod = "sampled; exact check: intersection larger than the smaller Brep";
                }
                else
                {
                    sPair.m_eRelationship = Rel::Undetermined;
                    sPair.m_sMethod = "exact check: intersection larger than the smaller Brep";
                }
            }
            else if (bOverlapping && dVolume == 0.0)
            {
                sPair.m_sMethod = "sampled; volume check inconclusive (zero volume)";
            }
            else
            {
                // Use the Boolean to promote sampled contact when the intersection has sufficient thickness.
                if (bTouching && dVolume > 0.0)
                {
                    // Twice volume over area is the intersection's thickness. Comparing it with the tolerances, not
                    // the Breps' volumes, keeps a small overlap of large Breps from reading as touching.
                    double dArea = 0.0;
                    const double dTol = rA.pBrep->GetTolerance() + rB.pBrep->GetTolerance();
                    const bool bAreaKnown = SmApiBrepComputeArea(pResult.get(), 1.0e-6, dArea) == SM_SUCCESS;
                    // Without an area, a positive volume counts as an overlap.
                    if (!bAreaKnown || 2.0 * dVolume > dTol * dArea)
                    {
                        sPair.m_eRelationship = Rel::Interpenetrating;
                    }
                }
                sPair.m_sMethod = "exact";
                sPair.m_dOverlapVolume = dVolume;
            }
        }
        rResult.m_sOverlaps.push_back(sPair);
    }
}

/// FindOverlaps, with a kernel exception reported as a failure, as SmApiUsdHealBrepArray does.
SmStatus FindOverlapsSafely(const std::vector<UsdPrim>& crBrepArrays,
                            const UsdStagePtr& crStage,
                            const SmApiUsdOverlapOptions& crOptions,
                            SmApiUsdOverlapResult& rResult)
{
    rResult = SmApiUsdOverlapResult();
    if (!(crOptions.m_dClearance >= 0.0))
    {
        return SM_ERR_INVALID_INPUT;
    }
    try
    {
        FindOverlaps(crBrepArrays, crStage, crOptions, rResult);
        return SM_SUCCESS;
    }
    catch (const std::exception& error)
    {
        rResult = SmApiUsdOverlapResult();
        rResult.m_sMessage = error.what();
    }
    catch (...)
    {
        rResult = SmApiUsdOverlapResult();
        rResult.m_sMessage = "unexpected kernel exception";
    }
    return SM_ERR;
}

} // namespace


const char* SmApiUsdOverlapRelationshipName(SmApiUsdOverlapRelationship eRelationship)
{
    switch (eRelationship)
    {
        case SmApiUsdOverlapRelationship::Separate: return "separate";
        case SmApiUsdOverlapRelationship::Touching: return "touching";
        case SmApiUsdOverlapRelationship::Interpenetrating: return "interpenetrating";
        case SmApiUsdOverlapRelationship::AContainsB: return "a_contains_b";
        case SmApiUsdOverlapRelationship::BContainsA: return "b_contains_a";
        default: return "undetermined";
    }
}


SmStatus SmApiUsdFindBrepOverlaps(const std::vector<UsdPrim>& crBrepArrays,
                                  const SmApiUsdOverlapOptions& crOptions,
                                  SmApiUsdOverlapResult& rResult)
{
    return FindOverlapsSafely(crBrepArrays, {}, crOptions, rResult);
}


SmStatus SmApiUsdFindBrepOverlaps(const UsdStagePtr& crStage,
                                  const SmApiUsdOverlapOptions& crOptions,
                                  SmApiUsdOverlapResult& rResult)
{
    if (!crStage)
    {
        rResult = SmApiUsdOverlapResult();
        return SM_ERR_NULL_POINTER;
    }
    return FindOverlapsSafely({}, crStage, crOptions, rResult);
}


SmStatus SmApiUsdFindBrepOverlapsFile(const char* pInputFile,
                                      const SmApiUsdOverlapOptions& crOptions,
                                      SmApiUsdOverlapResult& rResult)
{
    rResult = SmApiUsdOverlapResult();
    auto fail = [&](SmStatus sStat, const std::string& sMessage)
    {
        rResult.m_sMessage = sMessage;
        return sStat;
    };
    if (!pInputFile)
    {
        return fail(SM_ERR_NULL_POINTER, "no input file");
    }
    if (SmApiUsdEnsurePluginRegistered() != SM_SUCCESS)
    {
        return fail(SM_ERR, "cannot register omniSolid schema");
    }
    const UsdStageRefPtr sStage = UsdStage::Open(pInputFile);
    if (!sStage)
    {
        return fail(SM_ERR, std::string("cannot open input: ") + pInputFile);
    }
    const SmStatus sStat = SmApiUsdFindBrepOverlaps(sStage, crOptions, rResult);
    if (sStat == SM_ERR_INVALID_INPUT)
    {
        return fail(sStat, "clearance must not be negative");
    }
    // Every BrepArray found contributes a placement or a diagnostic.
    if (sStat == SM_SUCCESS && rResult.m_lBrepCount == 0 && rResult.m_sFailed.empty() && rResult.m_sSkipped.empty())
    {
        return fail(SM_ERR_INVALID_INPUT, std::string("no BrepArray prims found in ") + pInputFile);
    }
    return sStat;
}
