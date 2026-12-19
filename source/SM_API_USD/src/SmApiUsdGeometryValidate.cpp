// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

/******************************************************************//**
* FILE NAME --- SmApiUsdGeometryValidate.cpp
* PURPOSE: Import a PrelimBrep prim's Breps, run SmBrep::AssertValid on each, and check that an authored extent
*          contains each.
**********************************************************************/

#include "SmApiUsdGeometryValidate.h"
#include "SmApiUsd.h"

#include "UsdBrepSuppressPixarWarningsPush.h"
#include <pxr/usd/usd/primRange.h>
#include <pxr/usd/usdGeom/gprim.h>
#include <pxr/usd/usdGeom/tokens.h>
#include "UsdBrepSuppressPixarWarningsPop.h"

#include "SmuConvert.h"
#include "UsdBrepUtilities.h"
#include "SmAssertArray.h"
#include "SmBrep.h"
#include "SmContext.h"
#include "SmCurve.h"
#include "SmEdge.h"
#include "SmEdgeuse.h"
#include "SmExtent3d.h"
#include "SmFaceuse.h"
#include "SmLoop.h"
#include "SmLoopuse.h"
#include "SmSurface.h"
#include "SmVertex.h"
#include "SmVertexuse.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <memory>
#include <map>
#include <set>
#include <string>

PXR_NAMESPACE_USING_DIRECTIVE

namespace
{

double SecondsSince(std::chrono::steady_clock::time_point sStart)
{
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - sStart).count();
}

// The index of each face, edge and vertex of a Brep. Import creates them in the prim's order, which these lists keep.
struct ElementIndices
{
    std::map<const SmObject*, std::size_t> m_sIndex;

    explicit ElementIndices(const SmBrep& crBrep)
    {
        SmTArray<SmFace*> sFaces;
        SmTArray<SmEdge*> sEdges;
        SmTArray<SmVertex*> sVertices;
        crBrep.GetFaces(sFaces);
        crBrep.GetEdges(sEdges);
        crBrep.GetVertices(sVertices);
        Add(sFaces);
        Add(sEdges);
        Add(sVertices);
    }

    template <class T> void Add(const SmTArray<T*>& crElements)
    {
        for (ULONG ii = 0; ii < crElements.GetSize(); ++ii)
            m_sIndex.emplace(crElements[ii], ii);
    }

    // "face 3 edge 12" for the face, edge and vertex the object of a failed check belongs to. Null-checked
    // throughout, because the topology can be broken.
    std::string Locate(const SmObject* pObj) const
    {
        // A surface or curve belongs to the face, edge or edgeuse that owns it, perhaps through another surface.
        for (int ii = 0; ii < 2 && pObj != nullptr; ++ii)
        {
            if (pObj->IsKindOf(SmSurface_TYPE))
                pObj = static_cast<const SmSurface*>(pObj)->GetOwner();
            else if (pObj->IsKindOf(SmCurve_TYPE))
                pObj = static_cast<const SmCurve*>(pObj)->GetOwner();
        }
        const SmObject* pFace = nullptr;
        const SmObject* pEdge = nullptr;
        const SmObject* pVertex = nullptr;
        const SmLoopuse* pLoopuse = nullptr;
        if (pObj == nullptr)
            return "";
        if (pObj->IsKindOf(SmFace_TYPE))
            pFace = pObj;
        else if (pObj->IsKindOf(SmFaceuse_TYPE))
            pFace = static_cast<const SmFaceuse*>(pObj)->GetFace();
        else if (pObj->IsKindOf(SmLoop_TYPE))
            pLoopuse = static_cast<const SmLoop*>(pObj)->GetLoopuse();
        else if (pObj->IsKindOf(SmLoopuse_TYPE))
            pLoopuse = static_cast<const SmLoopuse*>(pObj);
        else if (pObj->IsKindOf(SmEdgeuse_TYPE))
        {
            const SmEdgeuse* pEdgeuse = static_cast<const SmEdgeuse*>(pObj);
            pEdge = pEdgeuse->GetEdge();
            pLoopuse = pEdgeuse->GetLoopuse();
        }
        else if (pObj->IsKindOf(SmEdge_TYPE))
            pEdge = pObj;
        else if (pObj->IsKindOf(SmVertexuse_TYPE))
            pVertex = static_cast<const SmVertexuse*>(pObj)->GetVertex();
        else if (pObj->IsKindOf(SmVertex_TYPE))
            pVertex = pObj;
        if (pLoopuse != nullptr && pLoopuse->GetFaceuse() != nullptr)
            pFace = pLoopuse->GetFaceuse()->GetFace();

        std::string sWhere;
        auto add = [&](const char* pKind, const SmObject* pElement)
        {
            const auto sFound = m_sIndex.find(pElement);
            if (sFound != m_sIndex.end())
                sWhere += (sWhere.empty() ? "" : " ") + std::string(pKind) + " " + std::to_string(sFound->second);
        };
        add("face", pFace);
        add("edge", pEdge);
        add("vertex", pVertex);
        return sWhere;
    }
};

// The prim's authored extent, if it has a well-formed one; a malformed one is the schema validator's to report.
bool AuthoredExtent(const UsdPrim& crBrep, SmExtent3d& rExtent)
{
    const UsdAttribute sAttr = crBrep.GetAttribute(UsdGeomTokens->extent);
    VtArray<GfVec3f> aExtent;
    if (!sAttr.HasAuthoredValue() || !sAttr.Get(&aExtent, UsdTimeCode::Default()) || aExtent.size() != 2)
        return false;
    for (int ii = 0; ii < 3; ++ii)
    {
        if (!(aExtent[0][ii] <= aExtent[1][ii]))
            return false;
    }
    rExtent = SmExtent3d(SmPoint3d(aExtent[0][0], aExtent[0][1], aExtent[0][2]), SmPoint3d(aExtent[1][0], aExtent[1][1], aExtent[1][2]));
    return true;
}

// Whether crBox lies in crExtent grown by dTol on every side.
bool ExtentContains(const SmExtent3d& crExtent, const SmExtent3d& crBox, double dTol)
{
    return crBox.GetUMin() >= crExtent.GetUMin() - dTol && crBox.GetUMax() <= crExtent.GetUMax() + dTol &&
           crBox.GetVMin() >= crExtent.GetVMin() - dTol && crBox.GetVMax() <= crExtent.GetVMax() + dTol &&
           crBox.GetWMin() >= crExtent.GetWMin() - dTol && crBox.GetWMax() <= crExtent.GetWMax() + dTol;
}

// The authored extent must contain the Brep: its curves and surfaces, not their control points, which can lie
// outside a correct extent. The tight box is expensive, so it is computed only when the cheap box sticks out.
// Returns an empty string, or what was found.
std::string CheckExtentContainsBrep(const SmExtent3d& crExtent, const SmBrep& crBrep)
{
    const double dTol = crBrep.GetTolerance();
    SmExtent3d sBox;
    if (crBrep.CalculateBoundingBox(sBox, FALSE, FALSE, FALSE) == SM_SUCCESS && ExtentContains(crExtent, sBox, dTol))
        return "";
    if (crBrep.CalculateTightBoundingBox(sBox) != SM_SUCCESS)
        return "cannot compute the Brep's box to compare with extent";
    if (ExtentContains(crExtent, sBox, dTol))
        return "";
    char sMsg[512];
    std::snprintf(sMsg, sizeof(sMsg),
                  "extent [(%.9g, %.9g, %.9g), (%.9g, %.9g, %.9g)] does not contain the Brep's box [(%.9g, %.9g, %.9g), (%.9g, %.9g, %.9g)] "
                  "within tolerance %.3g",
                  crExtent.GetUMin(), crExtent.GetVMin(), crExtent.GetWMin(), crExtent.GetUMax(), crExtent.GetVMax(), crExtent.GetWMax(),
                  sBox.GetUMin(), sBox.GetVMin(), sBox.GetWMin(), sBox.GetUMax(), sBox.GetVMax(), sBox.GetWMax(), dTol);
    return sMsg;
}

SmStatus Validate(const UsdPrim& crBrep, int iLevel, SmApiUsdGeometryResult& rResult)
{
    // One SmContext per prim: deleting Breps while reusing a shared context corrupts
    // kernel marks and caches.
    SmContext sContext;
    std::vector<SmBrep*> vImported;
    auto sStart = std::chrono::steady_clock::now();
    // Don't heal: healing can repair the defects being looked for, and the healer can crash on invalid Breps.
    const SmStatus sStat = SMU_BrepConvert::BrepMove_UsdToSMLib(sContext, UsdGeomGprim(crBrep), vImported,
                                                                /*bHealerIsEnabled*/ FALSE);
    rResult.m_dImportSeconds = SecondsSince(sStart);
    std::vector<std::unique_ptr<SmBrep>> vBreps(vImported.begin(), vImported.end());
    if (sStat != SM_SUCCESS)
    {
        rResult.m_sMessage = "import failed, status=" + std::to_string(sStat);
        return SM_ERR;
    }
    if (vBreps.empty() || std::find(vBreps.begin(), vBreps.end(), nullptr) != vBreps.end())
    {
        rResult.m_sMessage = "import produced missing Breps";
        return SM_ERR;
    }

    SmExtent3d sExtent;
    const bool bHasExtent = AuthoredExtent(crBrep, sExtent);

    sStart = std::chrono::steady_clock::now();
    for (std::size_t lBrep = 0; lBrep < vBreps.size(); ++lBrep)
    {
        bool bInvalid = false;
        SmAssertArray sAList;
        if (!vBreps[lBrep]->AssertValid(&sAList, static_cast<SmAssertTestLevel>(iLevel)))
        {
            bInvalid = true;
            const ElementIndices sIndices(*vBreps[lBrep]);
            for (ULONG jj = 0; jj < sAList.GetSize(); ++jj)
            {
                const SmAssertReport* pRep = sAList[jj];
                if (pRep == nullptr)
                {
                    continue;
                }
                TCHAR sMsg[SM_TBLOCK_SIZE];
                pRep->FormatLogMessage(sMsg, SM_TBLOCK_SIZE);
                rResult.m_sFailures.push_back(
                    { lBrep, smos_FromTChar(pRep->m_sOwnerTypeString ? pRep->m_sOwnerTypeString : _T("?")),
                      smos_FromTChar(pRep->m_pName ? pRep->m_pName : _T("?")), smos_FromTChar(sMsg),
                      sIndices.Locate(pRep->GetOwnerObject()) });
            }
        }
        if (bHasExtent)
        {
            std::string sDetail = CheckExtentContainsBrep(sExtent, *vBreps[lBrep]);
            if (!sDetail.empty())
            {
                bInvalid = true;
                rResult.m_sFailures.push_back({ lBrep, "SmBrep", "Extent", std::move(sDetail), "" });
            }
        }
        if (bInvalid)
            ++rResult.m_lInvalidBreps;
    }
    rResult.m_lBrepCount = vBreps.size();
    rResult.m_dValidateSeconds = SecondsSince(sStart);
    return SM_SUCCESS;
}

} // namespace

SmStatus SmApiUsdGeometryValidate(const UsdPrim& crBrep, int iLevel, SmApiUsdGeometryResult& rResult)
{
    rResult = SmApiUsdGeometryResult();
    if (iLevel < 0 || iLevel > 2)
    {
        return SM_ERR_INVALID_INPUT;
    }
    // Report a kernel exception as a failure, as SmApiUsdHealBrep does.
    try
    {
        return Validate(crBrep, iLevel, rResult);
    }
    catch (const std::exception& error)
    {
        rResult = SmApiUsdGeometryResult();
        rResult.m_sMessage = error.what();
    }
    catch (...)
    {
        rResult = SmApiUsdGeometryResult();
        rResult.m_sMessage = "unexpected kernel exception";
    }
    return SM_ERR;
}

SmStatus SmApiUsdFindGeometryPrims(const UsdStagePtr& crStage, std::vector<std::pair<SdfPath, UsdPrim>>& rPrims, std::size_t* pVisited)
{
    rPrims.clear();
    if (pVisited)
    {
        *pVisited = 0;
    }
    if (!crStage)
    {
        return SM_ERR_NULL_POINTER;
    }
    std::size_t lVisited = 0;
    std::map<SdfPath, UsdPrim> sBreps;
    std::map<SdfPath, UsdPrim> sPendingPrototypes;
    std::set<SdfPath> sVisitedPrototypes;

    // Seed a sorted work queue with active authored instances.
    for (const UsdPrim& sPrim : crStage->Traverse())
    {
        ++lVisited;
        if (!sPrim.IsActive())
        {
            continue;
        }
        if (sPrim.IsInstance())
        {
            sPendingPrototypes.emplace(sPrim.GetPath(), sPrim.GetPrototype());
        }
        if (UsdBrepData::IsBrepPrim(sPrim))
        {
            sBreps.emplace(sPrim.GetPath(), sPrim);
        }
    }

    // The smallest authored path reaches each prototype first, so shared
    // prototype contents are traversed and imported only once.
    while (!sPendingPrototypes.empty())
    {
        const auto sNext = sPendingPrototypes.begin();
        const SdfPath sPrototypeKey = sNext->first;
        const UsdPrim sPrototype = sNext->second;
        sPendingPrototypes.erase(sNext);
        if (!sPrototype || !sVisitedPrototypes.insert(sPrototype.GetPath()).second)
        {
            continue;
        }

        for (const UsdPrim& sPrim : UsdPrimRange(sPrototype))
        {
            ++lVisited;
            if (!sPrim.IsActive())
            {
                continue;
            }
            const SdfPath sRelativePath = sPrim.GetPath().MakeRelativePath(sPrototype.GetPath());
            const SdfPath sStablePath = sPrototypeKey.AppendPath(sRelativePath);
            if (sPrim.IsInstance())
            {
                sPendingPrototypes.emplace(sStablePath, sPrim.GetPrototype());
            }
            if (UsdBrepData::IsBrepPrim(sPrim))
            {
                sBreps.emplace(sStablePath, sPrim);
            }
        }
    }

    rPrims.assign(sBreps.begin(), sBreps.end());
    if (pVisited)
    {
        *pVisited = lVisited;
    }
    return SM_SUCCESS;
}

SmStatus SmApiUsdValidateGeometryFile(const char* pInputFile, int iLevel, std::vector<SmApiUsdGeometryPrimResult>& rResults)
{
    rResults.clear();
    if (!pInputFile)
    {
        return SM_ERR_NULL_POINTER;
    }
    // Kernel messages can hold non-UTF-8 bytes, which Python cannot decode.
    auto ascii = [](std::string s)
    {
        std::replace_if(s.begin(), s.end(), [](char c) { return static_cast<unsigned char>(c) > 127; }, '?');
        return s;
    };
    auto fail = [&](SmStatus sStat, const std::string& sMessage)
    {
        rResults.assign(1, SmApiUsdGeometryPrimResult{ "", {}, sMessage });
        return sStat;
    };
    if (iLevel < 0 || iLevel > 2)
    {
        return fail(SM_ERR_INVALID_INPUT, "level must be 0, 1 or 2");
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
    std::vector<std::pair<SdfPath, UsdPrim>> vPrims;
    const SmStatus sFindStat = SmApiUsdFindGeometryPrims(sStage, vPrims);
    if (sFindStat != SM_SUCCESS)
    {
        return fail(sFindStat, std::string("cannot search for PrelimBrep prims in: ") + pInputFile);
    }
    for (const auto& rFound : vPrims)
    {
        SmApiUsdGeometryResult sResult;
        SmApiUsdGeometryValidate(rFound.second, iLevel, sResult);
        SmApiUsdGeometryPrimResult& rPrim = rResults.emplace_back();
        rPrim.m_sPrimPath = rFound.first.GetString();
        rPrim.m_sMessage = ascii(sResult.m_sMessage);
        for (const SmApiUsdGeometryFailure& rFailure : sResult.m_sFailures)
        {
            const std::string sWhere = rFailure.m_sWhere.empty() ? "" : rFailure.m_sWhere + " ";
            rPrim.m_sFailures.push_back(ascii(rFailure.m_sCheck + ": Brep " + std::to_string(rFailure.m_lBrep) + " " +
                                              sWhere + rFailure.m_sOwner + ": " + rFailure.m_sDetail));
        }
    }
    return rResults.empty() ? fail(SM_ERR_INVALID_INPUT, std::string("no PrelimBrep prims found in ") + pInputFile)
                            : SM_SUCCESS;
}
