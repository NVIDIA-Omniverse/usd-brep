// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

/*********************************************************************************************************************
 * FILE NAME --- UsdBrepWrite.cpp
 * PURPOSE: UsdBrepPrimData to UsdBrepPrim translations
 * ******************************************************************************************************************/

#include "UsdBrepWrite.h"

#include "UsdBrepDiagnostics.h"
#include "UsdBrepPrimData.h"
#include "UsdBrepTokens.h"
#include "UsdBrepUtilities.h"

// USD includes
#include "UsdBrepHeaders.h"

#include <algorithm>
#include <cassert>

/*********************************************************************************************************************
 PURPOSE: UsdBrepPrimData method implementations

 NOTES:
 ********************************************************************************************************************/
namespace UsdBrepData
{

// clang-format off
/*********************************************************************************************************************
 PURPOSE: move UsdBrepPrimData data into the rUsdBrepPrim

 NOTES:
 I. USD PrelimBrep data usage for prim     = a OmniSolidPrelimBrep object
                                  primSpec = related PrimSpec on root layer
                                  primPath = path to base prim
    1. PrelimBrep meta data
       a) path  = "PrimPath.source"          -> customData(token="source", value=<std::string>)     = origin CAD system string label
       b) path  = "PrimPath.extent"          -> attribute (token="extent", value= VtArray<GfVec3f>) = BBox (union of all Brep BBoxes)

    2. PrelimBrep Topo and Geom data
       c) paths = "PrimPath.AttribTokenName" -> all PrelimBrep schema attributes
       d) paths = "PrimPath.AttribTokenName" -> all BrepGeometry applied APIs attributes

    3. Materials for perBrep and perFace uses
        e) path = "PrimPath.materal:binding" -> relationship(token:["materialBinding"]) for PrelimBrep material = default for all Brep materials
        f) path = "PrimPath/subset_ii"        -> prim.subGeom, one per BrepMaterial when different Breps use different Materials
        f.1) path = "PrimPath/subset_ii.elementType"     -> attribute   (token:["elementType"], value:[token=["brep"]) 
                                                         -> attribute   (token:["elementType"], value:[token=["face"])
        f.2) path = "PrimPath/subset_ii.indices" -> attribute   (token:["indices"],     value:[VtArray<uint32_t>])
             materialBinding
        f.3) path = "PrimPath/subset_ii.material:binding" -> relationship(token:["materialBinding"])
             rendering material path for breps or faces in the indices list
 ********************************************************************************************************************/
// clang-format on
bool BrepWriteToUsdStage(
    const UsdBrepPrimData& rArrays, // in : UsdBrepPrimData being read
    pxr::UsdPrim& rUsdBrepPrim //      out: USDBrep prim
)
{
    // Check if prim is valid
    if (!rUsdBrepPrim)
    {
        USDBREP_ERROR("Invalid UsdPrim provided to BrepWriteToUsdStage");
        return false;
    }

    // A PrelimBrep prim holds exactly one Brep: write several Breps as several prims.
    if (rArrays.TotalBrepCount() != 1 || rArrays.m_sBrepXSectTol3dArray.size() != 1)
    {
        USDBREP_ERROR(
            "%s",
            ("BrepWriteToUsdStage: " + std::to_string(rArrays.TotalBrepCount()) + " Breps for " + rUsdBrepPrim.GetPath().GetString() +
             "; a PrelimBrep prim must hold exactly one Brep and one brep:intersectTol3d")
                .c_str()
        );
        return false;
    }

    // The reader takes the region count from region:type, so every region array must have one entry per region.
    if (rArrays.m_sRegionTypeArray.size() != rArrays.m_sBrepRegionCountArray[0] ||
        rArrays.m_sRegionShellCountArray.size() != rArrays.m_sBrepRegionCountArray[0])
    {
        USDBREP_ERROR(
            "%s",
            ("BrepWriteToUsdStage: " + rUsdBrepPrim.GetPath().GetString() + " has " + std::to_string(rArrays.m_sBrepRegionCountArray[0]) +
             " regions but " + std::to_string(rArrays.m_sRegionTypeArray.size()) + " region:type and " +
             std::to_string(rArrays.m_sRegionShellCountArray.size()) + " region:shellCount entries")
                .c_str()
        );
        return false;
    }

    // check state - Verify 'omniSolid/resources' is registered
    assert(IsOmniSolidResourcesPluginRegistered());

    // Get the usd stage
    pxr::UsdStageRefPtr sStage = rUsdBrepPrim.GetStage();
    if (!sStage)
    {
        USDBREP_ERROR("rUsdBrepPrim has no valid stage.");
        return false;
    }

    // get the path for the UsdBrepPrim
    pxr::SdfPath sBrepPath = rUsdBrepPrim.GetPath();

    // Get the UsdBrepPrim primSpecHandle
    pxr::SdfLayerHandle rootLayer = sStage->GetRootLayer();
    if (!rootLayer)
    {
        USDBREP_ERROR("Failed to get root layer from stage.");
        return false;
    }

    // Check if the path is valid
    if (sBrepPath.IsEmpty())
    {
        USDBREP_ERROR("Empty SdfPath provided to BrepWriteToUsdStage");
        return false;
    }

    pxr::SdfPrimSpecHandle sUsdBrepPrimSpecHandle = rootLayer->GetPrimAtPath(sBrepPath);

    // no work - missing or dormant sUsdBrepPrimSpecHandle input
    if (!sUsdBrepPrimSpecHandle || sUsdBrepPrimSpecHandle->IsDormant())
    {
        USDBREP_ERROR("Invalid input. No or dormant sUsdBrepPrimSpecHandle input.");
        return false;
    }

    // Whether extent has an opinion other than the root layer's spec on this prim, such as in a sublayer or a reference:
    // an empty box must then block it. Found before the change block, while the composed stage is current.
    const pxr::SdfPath sExtentPath = sBrepPath.AppendProperty(UsdGeomTokens->extent);
    bool bOtherExtentOpinion = false;
    for (const pxr::SdfPropertySpecHandle& rSpec : rUsdBrepPrim.GetAttribute(UsdGeomTokens->extent).GetPropertyStack())
    {
        if (rSpec && (rSpec->GetLayer() != rootLayer || rSpec->GetPath() != sExtentPath))
        {
            bOtherExtentOpinion = true;
            break;
        }
    }

    // Open the changeblock - for efficiency, accumulate all change notices to send at once when this ChangeBlock exits scope
    SdfChangeBlock sChangeBlock;

    // begin scope: Move UsdBrepPrimData data to UsdBrepPrim
    {
        // UsdBrepPrim.GetPrim() path - no work the prim spec path is already a part of its definition

        // PrelimBrep source string
        sUsdBrepPrimSpecHandle->SetCustomData(UsdBrepSolidTokens->source, VtValue(rArrays.m_sCADSource));

        // BBox = stored union of all individual Brep_ii BBoxes - inherited from UsdGeomBoundable; optional. The new
        // value replaces the old one as a unit: the old root extent goes, with any time samples that would still win at
        // numeric times, and an empty box (read from a prim without extent) blocks any weaker opinion.
        if (pxr::SdfAttributeSpecHandle sOldExtent = rootLayer->GetAttributeAtPath(sExtentPath))
        {
            sUsdBrepPrimSpecHandle->RemoveProperty(sOldExtent);
        }
        if (rArrays.m_sBrep_BBox.IsEmpty())
        {
            if (bOtherExtentOpinion &&
                !setAttributeSpec(sUsdBrepPrimSpecHandle, UsdGeomTokens->extent, SdfValueTypeNames->Float3Array, VtValue(SdfValueBlock())))
            {
                USDBREP_ERROR("Failed to block extent attribute on UsdBrepPrim");
                return false;
            }
        }
        else if (!setAttributeSpec(
                     sUsdBrepPrimSpecHandle,
                     UsdGeomTokens->extent,
                     SdfValueTypeNames->Float3Array,
                     VtValue(VtArray<GfVec3f>{ rArrays.m_sBrep_BBox.GetMin(), rArrays.m_sBrep_BBox.GetMax() })
                 ))
        {
            USDBREP_ERROR("Failed to set extent attribute on UsdBrepPrim");
            return false;
        }

        // material properties
        size_t lBrepMaterialCount = 0;

        // material path and index arrays must pair up, or assignments would be silently dropped
        auto pairedArrays = [](const char* pWhat, size_t lPaths, size_t lIndexLists)
        {
            if (lPaths != lIndexLists)
            {
                USDBREP_ERROR("%s material path and index arrays disagree (%zu paths, %zu index lists)", pWhat, lPaths, lIndexLists);
            }
            return lPaths == lIndexLists;
        };
        if (!pairedArrays("Brep", rArrays.m_sBrepMaterial_BrepPathArray.size(), rArrays.m_sBrepMaterial_BrepIndexArray.size()) ||
            !pairedArrays("Face", rArrays.m_sFaceMaterial_FacePathArray.size(), rArrays.m_sFaceMaterial_FaceIndexArray.size()))
        {
            return false;
        }
        const size_t lBrepMaterialPairs = rArrays.m_sBrepMaterial_BrepPathArray.size();

        // true when the indices name every Brep (a count match would accept duplicates)
        auto coversEveryBrep = [&rArrays](const VtIntArray& crIndices)
        {
            std::vector<bool> sCovered(rArrays.TotalBrepCount(), false);
            for (int iIndex : crIndices)
            {
                if (iIndex < 0 || static_cast<size_t>(iIndex) >= sCovered.size())
                {
                    return false;
                }
                sCovered[static_cast<size_t>(iIndex)] = true;
            }
            return std::find(sCovered.begin(), sCovered.end(), false) == sCovered.end();
        };
        // one per-Brep material on every Brep; entries without a material path are ignored
        const bool bSharedBrepMaterial = lBrepMaterialPairs == 1 && !rArrays.m_sBrepMaterial_BrepPathArray[0].IsEmpty() &&
                                         coversEveryBrep(rArrays.m_sBrepMaterial_BrepIndexArray[0]);

        // PrelimBrep binding: the shared material, else the PrelimBrep material (which also covers
        // Breps outside every subset); none when empty, as a targetless binding binds to nothing
        const SdfPath sArrayMaterialPath = bSharedBrepMaterial ? rArrays.m_sBrepMaterial_BrepPathArray[0] : rArrays.m_sBrep_MaterialPath;
        if (!sArrayMaterialPath.IsEmpty())
        {
            // without the applied API, the binding resolves only with legacy bindings allowed
            if (!AddAppliedSchema(sUsdBrepPrimSpecHandle, UsdSchemaRegistry::GetSchemaTypeName(TfType::Find<UsdShadeMaterialBindingAPI>())))
            {
                USDBREP_ERROR("Failed to add UsdShadeMaterialBindingAPI schema to the PrelimBrep");
                return false;
            }
            SdfRelationshipSpecHandle matBinding = SdfRelationshipSpec::New(sUsdBrepPrimSpecHandle, UsdShadeTokens->materialBinding, false);
            if (!matBinding)
            {
                USDBREP_ERROR("Failed to create material binding relationship spec");
                return false;
            }
            matBinding->GetTargetPathList().ClearEditsAndMakeExplicit();
            matBinding->GetTargetPathList().Add(sArrayMaterialPath.MakeAbsolutePath(sUsdBrepPrimSpecHandle->GetPath()));
        }

        // otherwise one materialBinding GeomSubset per per-Brep material
        if (lBrepMaterialPairs > 0 && !bSharedBrepMaterial)
        {
            // For each BrepMaterial - make a materialBinding geomSubset child of UsdBrepPrim with path =
            // "PrimPath/subset_ii"
            //
            //   set sGeomSubsetPrimSpecHandle->attribute  "PrimPath/subset_ii.elementType =
            //                                             ["brep"]specifies indices are Brep indices
            //
            //       sGeomSubsetPrimSpecHandle->attribute  "PrimPath/subset_ii.indices     = VtArray<uint32_t>,
            //             array of BrepIndices using this material binding sGeomSubsetPrimSpecHandle->relationship
            //
            //       "PrimPath/subset_ii.material:binding = relationship set with one Material SdfPath used as the
            //       display material for the brep or faces lists in indices
            for (size_t ii = 0; ii < lBrepMaterialPairs; ++ii)
            {
                // no work for this ii - no Breps or no material
                if (rArrays.m_sBrepMaterial_BrepIndexArray[ii].size() == 0 || rArrays.m_sBrepMaterial_BrepPathArray[ii].IsEmpty())
                {
                    continue;
                }

                // new geomset - ("PrimPath/subset_N"), N counts the subsets written so far, so skipped
                // entries leave no gap for the face subsets below to collide with
                SdfPrimSpecHandle sGeomSubsetPrimSpecHandle = SdfPrimSpec::New(
                    sUsdBrepPrimSpecHandle,
                    "subset_" + std::to_string(lBrepMaterialCount),
                    SdfSpecifierDef,
                    "GeomSubset"
                );
                if (!sGeomSubsetPrimSpecHandle)
                {
                    USDBREP_ERROR("%s", ("Failed to create GeomSubset prim spec for subset_" + std::to_string(lBrepMaterialCount)).c_str());
                    return false;
                }
                bool addSchemaResult = AddAppliedSchema(
                    sGeomSubsetPrimSpecHandle,
                    UsdSchemaRegistry::GetSchemaTypeName(TfType::Find<UsdShadeMaterialBindingAPI>())
                );
                if (!addSchemaResult)
                {
                    USDBREP_ERROR("%s", ("Failed to add UsdShadeMaterialBindingAPI schema to subset_" + std::to_string(lBrepMaterialCount)).c_str());
                    return false;
                }

                // geomset_ii->attributes  - ("PrimPath/subset_ii.elementType", "PrimPath/subset_ii.indices")
                pxr::SdfAttributeSpecHandle elementTypeAttr = setAttributeSpec(
                    sGeomSubsetPrimSpecHandle,
                    UsdGeomTokens->elementType,
                    SdfValueTypeNames->Token,
                    VtValue(UsdBrepSolidTokens->brep)
                );

                if (!elementTypeAttr)
                {
                    USDBREP_ERROR("%s", ("Failed to set elementType attribute on subset_" + std::to_string(lBrepMaterialCount)).c_str());
                    return false;
                }
                pxr::SdfAttributeSpecHandle indicesAttr = setAttributeSpec(
                    sGeomSubsetPrimSpecHandle,
                    UsdGeomTokens->indices,
                    SdfValueTypeNames->IntArray,
                    VtValue(rArrays.m_sBrepMaterial_BrepIndexArray[ii])
                );

                if (!indicesAttr)
                {
                    USDBREP_ERROR("%s", ("Failed to set indices attribute on subset_" + std::to_string(lBrepMaterialCount)).c_str());
                    return false;
                }

                // matBinding = geomset_ii->relationship - ("PrimPath/subset_ii.material:binding")
                SdfRelationshipSpecHandle matBinding = SdfRelationshipSpec::New(sGeomSubsetPrimSpecHandle, UsdShadeTokens->materialBinding, false);
                if (!matBinding)
                {
                    USDBREP_ERROR(
                        "%s",
                        ("Failed to create material binding relationship spec for subset_" + std::to_string(lBrepMaterialCount)).c_str()
                    );
                    return false;
                }

                // add sBrepMaterialPaths[ii] to matBinding using matBinding->listOperator
                matBinding->GetTargetPathList().ClearEditsAndMakeExplicit(); // make implied paths explicit
                matBinding->GetTargetPathList().Add(rArrays.m_sBrepMaterial_BrepPathArray[ii].MakeAbsolutePath(sUsdBrepPrimSpecHandle->GetPath()));

                // count the Brep materials
                lBrepMaterialCount++;
            } // end iter every BrepMaterial
        } // end different Breps use different materials check

        // when faces are using face materials - build a materialBinding GeomSubset.{elementType, indices,
        // materialBinding} for each material
        if (rArrays.m_sFaceMaterial_FacePathArray.size() > 0)
        {
            // For each FaceMaterial - make a materialBinding sGeomSubsetPrimSpecHandle child of UsdBrepPrim
            // with path = "PrimPath/subset_ii"
            //
            //   set sGeomSubsetPrimSpecHandle->attribute    "PrimPath/subset_ii.elementType =
            //           ["face"] specifies indices are Face indices
            //
            //   sGeomSubsetPrimSpecHandle->attribute    "PrimPath/subset_ii.indices = VtArray<uint32_t>, array of
            //       FaceIndices using this material binding sGeomSubsetPrimSpecHandle->relationship
            //       "PrimPath/subset_ii.material:binding = relationship set with one Material SdfPath used as the
            //       display material for the brep or faces lists in indices
            for (size_t ii = 0; ii < rArrays.m_sFaceMaterial_FacePathArray.size(); ++ii)
            {
                // new geomset_ii          - ("PrimPath/subset_(ii + lBrepMaterialCount))
                SdfPrimSpecHandle sGeomSubsetPrimSpecHandle = SdfPrimSpec::New(
                    sUsdBrepPrimSpecHandle,
                    "subset_" + std::to_string(ii + lBrepMaterialCount),
                    SdfSpecifierDef,
                    "GeomSubset"
                );

                if (!sGeomSubsetPrimSpecHandle)
                {
                    USDBREP_ERROR("%s", ("Failed to create GeomSubset prim spec for subset_" + std::to_string(ii + lBrepMaterialCount)).c_str());
                    return false;
                }
                bool addSchemaResult = AddAppliedSchema(
                    sGeomSubsetPrimSpecHandle,
                    UsdSchemaRegistry::GetSchemaTypeName(TfType::Find<UsdShadeMaterialBindingAPI>())
                );
                if (!addSchemaResult)
                {
                    USDBREP_ERROR(
                        "%s",
                        ("Failed to add UsdShadeMaterialBindingAPI schema to subset_" + std::to_string(ii + lBrepMaterialCount)).c_str()
                    );
                    return false;
                }

                // geomset_ii->attributes  - ("PrimPath/subset_(ii + lBrepMaterialCount).elementType",
                // "PrimPath/subset_(ii + lBrepMaterialCount).indices")
                pxr::SdfAttributeSpecHandle elementTypeAttr = setAttributeSpec(
                    sGeomSubsetPrimSpecHandle,
                    UsdGeomTokens->elementType,
                    SdfValueTypeNames->Token,
                    VtValue(UsdBrepSolidTokens->face)
                );

                if (!elementTypeAttr)
                {
                    USDBREP_ERROR("%s", ("Failed to set elementType attribute on subset_" + std::to_string(ii + lBrepMaterialCount)).c_str());
                    return false;
                }
                pxr::SdfAttributeSpecHandle indicesAttr = setAttributeSpec(
                    sGeomSubsetPrimSpecHandle,
                    UsdGeomTokens->indices,
                    SdfValueTypeNames->IntArray,
                    VtValue(rArrays.m_sFaceMaterial_FaceIndexArray[ii])
                );

                if (!indicesAttr)
                {
                    USDBREP_ERROR("%s", ("Failed to set indices attribute on subset_" + std::to_string(ii + lBrepMaterialCount)).c_str());
                    return false;
                }

                // matBinding = geomset_ii->relationship - ("PrimPath/subset_(ii +
                // lBrepMaterialCount).material:binding")
                SdfRelationshipSpecHandle matBinding = SdfRelationshipSpec::New(sGeomSubsetPrimSpecHandle, UsdShadeTokens->materialBinding, false);
                if (!matBinding)
                {
                    USDBREP_ERROR(
                        "%s",
                        ("Failed to create material binding relationship spec for subset_" + std::to_string(ii + lBrepMaterialCount)).c_str()
                    );
                    return false;
                }

                // add sBrepMaterialPaths[ii] to matBinding using matBinding->listOperator
                matBinding->GetTargetPathList().ClearEditsAndMakeExplicit(); // make implied paths explicit
                if (!rArrays.m_sFaceMaterial_FacePathArray[ii].IsEmpty())
                {
                    // add per FaceMaterialPath to PathList
                    matBinding->GetTargetPathList().Add(rArrays.m_sFaceMaterial_FacePathArray[ii].MakeAbsolutePath(sUsdBrepPrimSpecHandle->GetPath())
                    );
                }

            } // end iter every FaceMaterialPath
        } // end faces are using face materials check
    } // end scope: Move UsdBrepPrimData data to UsdBrepPrim

    // begin scope: Move UsdBrepPrimData topology object data to UsdBrepPrimSpecHandle
    {
        // move Brep metadata to UsdBrepPrimSpecHandle
        setAttributeSpec(
            sUsdBrepPrimSpecHandle,
            UsdBrepSolidTokens->brepIntersectTol3d,
            SdfValueTypeNames->Double,
            VtValue(rArrays.m_sBrepXSectTol3dArray[0])
        );

        // move Regions to UsdBrepPrimSpecHandle
        setAttributeSpec(sUsdBrepPrimSpecHandle, UsdBrepSolidTokens->regionType, SdfValueTypeNames->TokenArray, VtValue(rArrays.m_sRegionTypeArray));
        setAttributeSpec(
            sUsdBrepPrimSpecHandle,
            UsdBrepSolidTokens->regionShellCount,
            SdfValueTypeNames->UIntArray,
            VtValue(rArrays.m_sRegionShellCountArray)
        );

        // move Shells to UsdBrepPrimSpecHandle
        setAttributeSpec(
            sUsdBrepPrimSpecHandle,
            UsdBrepSolidTokens->shellFaceuseCount,
            SdfValueTypeNames->UIntArray,
            VtValue(rArrays.m_sShellFaceuseCountArray)
        );
        setAttributeSpec(
            sUsdBrepPrimSpecHandle,
            UsdBrepSolidTokens->shellWireEdgeCount,
            SdfValueTypeNames->UIntArray,
            VtValue(rArrays.m_sShellWireEdgeCountArray)
        );
        setAttributeSpec(
            sUsdBrepPrimSpecHandle,
            UsdBrepSolidTokens->shellPointType,
            SdfValueTypeNames->TokenArray,
            VtValue(rArrays.m_sShellPointTypeArray)
        );

        // move Faceuses to UsdBrepPrimSpecHandle
        setAttributeSpec(
            sUsdBrepPrimSpecHandle,
            UsdBrepSolidTokens->faceuseFaceIndex,
            SdfValueTypeNames->UIntArray,
            VtValue(rArrays.m_sFaceuseFaceIndexArray)
        );
        setAttributeSpec(
            sUsdBrepPrimSpecHandle,
            UsdBrepSolidTokens->faceuseOrientationType,
            SdfValueTypeNames->TokenArray,
            VtValue(rArrays.m_sFaceuseOrientationTypeArray)
        );

        // move Faces to UsdBrepPrimSpecHandle
        setAttributeSpec(
            sUsdBrepPrimSpecHandle,
            UsdBrepSolidTokens->faceLoopCount,
            SdfValueTypeNames->UIntArray,
            VtValue(rArrays.m_sFaceLoopCountArray)
        );
        setAttributeSpec(
            sUsdBrepPrimSpecHandle,
            UsdBrepSolidTokens->faceSurfaceType,
            SdfValueTypeNames->TokenArray,
            VtValue(rArrays.m_sFaceSurfaceTypeArray)
        );
        setAttributeSpec(
            sUsdBrepPrimSpecHandle,
            UsdBrepSolidTokens->faceTrimType,
            SdfValueTypeNames->TokenArray,
            VtValue(rArrays.m_sFaceTrimTypeArray)
        );
        setAttributeSpec(sUsdBrepPrimSpecHandle, UsdBrepSolidTokens->faceRange, SdfValueTypeNames->Double2Array, VtValue(rArrays.m_sFaceRangeArray));

        // move Loops to UsdBrepPrimSpecHandle
        setAttributeSpec(
            sUsdBrepPrimSpecHandle,
            UsdBrepSolidTokens->loopEdgeuseCount,
            SdfValueTypeNames->UIntArray,
            VtValue(rArrays.m_sLoopEdgeuseCountArray)
        );
        setAttributeSpec(
            sUsdBrepPrimSpecHandle,
            UsdBrepSolidTokens->loopVertexIndex,
            SdfValueTypeNames->UIntArray,
            VtValue(rArrays.m_sLoopVertexIndexArray)
        );

        // move Edgeuses to UsdBrepPrimSpecHandle
        setAttributeSpec(
            sUsdBrepPrimSpecHandle,
            UsdBrepSolidTokens->edgeuseEdgeIndex,
            SdfValueTypeNames->UIntArray,
            VtValue(rArrays.m_sEdgeuseEdgeIndexArray)
        );
        setAttributeSpec(
            sUsdBrepPrimSpecHandle,
            UsdBrepSolidTokens->edgeuseOrientationType,
            SdfValueTypeNames->TokenArray,
            VtValue(rArrays.m_sEdgeuseOrientationTypeArray)
        );
        setAttributeSpec(
            sUsdBrepPrimSpecHandle,
            UsdBrepSolidTokens->edgeuseNextRadialEUIndex,
            SdfValueTypeNames->UIntArray,
            VtValue(rArrays.m_sEdgeuseNextRadialEUIndexArray)
        );
        setAttributeSpec(
            sUsdBrepPrimSpecHandle,
            UsdBrepSolidTokens->edgeuseThisRadialEntryType,
            SdfValueTypeNames->TokenArray,
            VtValue(rArrays.m_sEdgeuseThisRadialEntryTypeArray)
        );

        // move Edges to UsdBrepPrimSpecHandle
        setAttributeSpec(
            sUsdBrepPrimSpecHandle,
            UsdBrepSolidTokens->edgeCurveType,
            SdfValueTypeNames->TokenArray,
            VtValue(rArrays.m_sEdgeCurveTypeArray)
        );
        setAttributeSpec(sUsdBrepPrimSpecHandle, UsdBrepSolidTokens->edgeRange, SdfValueTypeNames->DoubleArray, VtValue(rArrays.m_sEdgeRangeArray));
        setAttributeSpec(
            sUsdBrepPrimSpecHandle,
            UsdBrepSolidTokens->edgeVertexIndices,
            SdfValueTypeNames->Int2Array,
            VtValue(rArrays.m_sEdgeVertexIndicesArray)
        );

        // move WireEdges to UsdBrepPrimSpecHandle
        setAttributeSpec(
            sUsdBrepPrimSpecHandle,
            UsdBrepSolidTokens->wireEdgeCurveType,
            SdfValueTypeNames->TokenArray,
            VtValue(rArrays.m_sWireEdgeCurveTypeArray)
        );
        setAttributeSpec(
            sUsdBrepPrimSpecHandle,
            UsdBrepSolidTokens->wireEdgeRange,
            SdfValueTypeNames->DoubleArray,
            VtValue(rArrays.m_sWireEdgeRangeArray)
        );
        setAttributeSpec(
            sUsdBrepPrimSpecHandle,
            UsdBrepSolidTokens->wireEdgeVertexIndices,
            SdfValueTypeNames->Int2Array,
            VtValue(rArrays.m_sWireEdgeVertexIndicesArray)
        );

        // move Vertices to UsdBrepPrimSpecHandle
        setAttributeSpec(
            sUsdBrepPrimSpecHandle,
            UsdBrepSolidTokens->vertexPointType,
            SdfValueTypeNames->TokenArray,
            VtValue(rArrays.m_sVertexPointTypeArray)
        );

    } // end scope: Move UsdBrepPrimData topology object data to UsdBrepPrimSpecHandle

    // begin scope: Move UsdBrepPrimData geometry object data to UsdBrepPrimSpecHandle
    {
        // move VertexPoint Positions to UsdBrepPrimSpecHandle
        if (rArrays.m_sVertex_PointPositionArray.size() > 0)
        {
            AddMultiAppliedSchema(sUsdBrepPrimSpecHandle, UsdBrepSolidTokens->brepPointAPI, UsdBrepSolidTokens->vertexPoint);

            setMultiAppliedAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepSolidTokens->vertexPoint,
                UsdBrepSolidTokens->brepPointPosition,
                SdfValueTypeNames->Point3dArray,
                VtValue(rArrays.m_sVertex_PointPositionArray)
            );
        }

        // move ShellPoint Positions to UsdBrepPrimSpecHandle
        if (rArrays.m_sShell_PointPositionArray.size() > 0)
        {
            // Add ShellPoint Position geometry API to UsdBrepPrimSpecHandle
            AddMultiAppliedSchema(sUsdBrepPrimSpecHandle, UsdBrepSolidTokens->brepPointAPI, UsdBrepSolidTokens->shellPoint);

            setMultiAppliedAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepSolidTokens->shellPoint,
                UsdBrepSolidTokens->brepPointPosition,
                SdfValueTypeNames->Point3dArray,
                VtValue(rArrays.m_sShell_PointPositionArray)
            );
        }

        // move Edge 3d CircleCurve to UsdBrepPrimSpecHandle
        if (rArrays.m_sEdge_CurveCircle_RadiusArray.size() > 0)
        {
            AddMultiAppliedSchema(sUsdBrepPrimSpecHandle, UsdBrepCurveTokens->brepCurve3dCircleAPI, UsdBrepCurveTokens->edge3dCircle);

            setMultiAppliedAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepCurveTokens->edge3dCircle,
                UsdBrepCurveTokens->brep3dCircleCenter,
                SdfValueTypeNames->Point3dArray,
                VtValue(rArrays.m_sEdge_CurveCircle_CenterArray)
            );
            setMultiAppliedAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepCurveTokens->edge3dCircle,
                UsdBrepCurveTokens->brep3dCircleAxis,
                SdfValueTypeNames->Vector3dArray,
                VtValue(rArrays.m_sEdge_CurveCircle_AxisArray)
            );
            setMultiAppliedAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepCurveTokens->edge3dCircle,
                UsdBrepCurveTokens->brep3dCircleRefDirection,
                SdfValueTypeNames->Vector3dArray,
                VtValue(rArrays.m_sEdge_CurveCircle_RefDirectionArray)
            );
            setMultiAppliedAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepCurveTokens->edge3dCircle,
                UsdBrepCurveTokens->brep3dCircleRadius,
                SdfValueTypeNames->DoubleArray,
                VtValue(rArrays.m_sEdge_CurveCircle_RadiusArray)
            );
        }

        // move Edge 3d LineCurve to UsdBrepPrimSpecHandle
        if (rArrays.m_sEdge_CurveLine_OriginArray.size() > 0)
        {
            AddMultiAppliedSchema(sUsdBrepPrimSpecHandle, UsdBrepCurveTokens->brepCurve3dLineAPI, UsdBrepCurveTokens->edge3dLine);

            setMultiAppliedAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepCurveTokens->edge3dLine,
                UsdBrepCurveTokens->brep3dLineOrigin,
                SdfValueTypeNames->Point3dArray,
                VtValue(rArrays.m_sEdge_CurveLine_OriginArray)
            );
            setMultiAppliedAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepCurveTokens->edge3dLine,
                UsdBrepCurveTokens->brep3dLineDirection,
                SdfValueTypeNames->Vector3dArray,
                VtValue(rArrays.m_sEdge_CurveLine_DirectionArray)
            );
        }

        // move Edge 3d EllipseCurve to UsdBrepPrimSpecHandle
        if (rArrays.m_sEdge_CurveEllipse_CenterArray.size() > 0)
        {
            AddMultiAppliedSchema(sUsdBrepPrimSpecHandle, UsdBrepCurveTokens->brepCurve3dEllipseAPI, UsdBrepCurveTokens->edge3dEllipse);

            setMultiAppliedAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepCurveTokens->edge3dEllipse,
                UsdBrepCurveTokens->brep3dEllipseCenter,
                SdfValueTypeNames->Point3dArray,
                VtValue(rArrays.m_sEdge_CurveEllipse_CenterArray)
            );
            setMultiAppliedAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepCurveTokens->edge3dEllipse,
                UsdBrepCurveTokens->brep3dEllipseAxis,
                SdfValueTypeNames->Vector3dArray,
                VtValue(rArrays.m_sEdge_CurveEllipse_AxisArray)
            );
            setMultiAppliedAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepCurveTokens->edge3dEllipse,
                UsdBrepCurveTokens->brep3dEllipseRefDirection,
                SdfValueTypeNames->Vector3dArray,
                VtValue(rArrays.m_sEdge_CurveEllipse_RefDirectionArray)
            );
            setMultiAppliedAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepCurveTokens->edge3dEllipse,
                UsdBrepCurveTokens->brep3dEllipseXRadius,
                SdfValueTypeNames->DoubleArray,
                VtValue(rArrays.m_sEdge_CurveEllipse_XRadiusArray)
            );
            setMultiAppliedAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepCurveTokens->edge3dEllipse,
                UsdBrepCurveTokens->brep3dEllipseYRadius,
                SdfValueTypeNames->DoubleArray,
                VtValue(rArrays.m_sEdge_CurveEllipse_YRadiusArray)
            );
        }

        // move Edge 3d BSplineCurve to UsdBrepPrimSpecHandle
        if (rArrays.m_sEdge_CurveNurb_ControlVerticesArray.size() > 0)
        {
            AddMultiAppliedSchema(sUsdBrepPrimSpecHandle, UsdBrepCurveTokens->brepCurve3dNurbAPI, UsdBrepCurveTokens->edge3dNurb);

            setMultiAppliedAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepCurveTokens->edge3dNurb,
                UsdBrepCurveTokens->brep3dNurbControlVertices,
                SdfValueTypeNames->Point3dArray,
                VtValue(rArrays.m_sEdge_CurveNurb_ControlVerticesArray)
            );
            setMultiAppliedAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepCurveTokens->edge3dNurb,
                UsdBrepCurveTokens->brep3dNurbVertexCount,
                SdfValueTypeNames->UIntArray,
                VtValue(rArrays.m_sEdge_CurveNurb_VertexCountArray)
            );
            setMultiAppliedAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepCurveTokens->edge3dNurb,
                UsdBrepCurveTokens->brep3dNurbOrder,
                SdfValueTypeNames->UIntArray,
                VtValue(rArrays.m_sEdge_CurveNurb_OrderArray)
            );
            setMultiAppliedAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepCurveTokens->edge3dNurb,
                UsdBrepCurveTokens->brep3dNurbKnots,
                SdfValueTypeNames->DoubleArray,
                VtValue(rArrays.m_sEdge_CurveNurb_KnotsArray)
            );
            setMultiAppliedAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepCurveTokens->edge3dNurb,
                UsdBrepCurveTokens->brep3dNurbWeights,
                SdfValueTypeNames->DoubleArray,
                VtValue(rArrays.m_sEdge_CurveNurb_WeightsArray)
            );
        }

        // move WireEdge 3d CircleCurve to UsdBrepPrimSpecHandle
        if (rArrays.m_sWireEdge_CurveCircle_RadiusArray.size() > 0)
        {
            AddMultiAppliedSchema(sUsdBrepPrimSpecHandle, UsdBrepCurveTokens->brepCurve3dCircleAPI, UsdBrepCurveTokens->wireEdge3dCircle);

            setMultiAppliedAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepCurveTokens->wireEdge3dCircle,
                UsdBrepCurveTokens->brep3dCircleCenter,
                SdfValueTypeNames->Point3dArray,
                VtValue(rArrays.m_sWireEdge_CurveCircle_CenterArray)
            );
            setMultiAppliedAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepCurveTokens->wireEdge3dCircle,
                UsdBrepCurveTokens->brep3dCircleAxis,
                SdfValueTypeNames->Vector3dArray,
                VtValue(rArrays.m_sWireEdge_CurveCircle_AxisArray)
            );
            setMultiAppliedAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepCurveTokens->wireEdge3dCircle,
                UsdBrepCurveTokens->brep3dCircleRefDirection,
                SdfValueTypeNames->Vector3dArray,
                VtValue(rArrays.m_sWireEdge_CurveCircle_RefDirectionArray)
            );
            setMultiAppliedAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepCurveTokens->wireEdge3dCircle,
                UsdBrepCurveTokens->brep3dCircleRadius,
                SdfValueTypeNames->DoubleArray,
                VtValue(rArrays.m_sWireEdge_CurveCircle_RadiusArray)
            );
        }

        // move WireEdge 3d LineCurve to UsdBrepPrimSpecHandle
        if (rArrays.m_sWireEdge_CurveLine_OriginArray.size() > 0)
        {
            AddMultiAppliedSchema(sUsdBrepPrimSpecHandle, UsdBrepCurveTokens->brepCurve3dLineAPI, UsdBrepCurveTokens->wireEdge3dLine);

            setMultiAppliedAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepCurveTokens->wireEdge3dLine,
                UsdBrepCurveTokens->brep3dLineOrigin,
                SdfValueTypeNames->Point3dArray,
                VtValue(rArrays.m_sWireEdge_CurveLine_OriginArray)
            );
            setMultiAppliedAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepCurveTokens->wireEdge3dLine,
                UsdBrepCurveTokens->brep3dLineDirection,
                SdfValueTypeNames->Vector3dArray,
                VtValue(rArrays.m_sWireEdge_CurveLine_DirectionArray)
            );
        }

        // move WireEdge 3d EllipseCurve to UsdBrepPrimSpecHandle
        if (rArrays.m_sWireEdge_CurveEllipse_CenterArray.size() > 0)
        {
            AddMultiAppliedSchema(sUsdBrepPrimSpecHandle, UsdBrepCurveTokens->brepCurve3dEllipseAPI, UsdBrepCurveTokens->wireEdge3dEllipse);

            setMultiAppliedAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepCurveTokens->wireEdge3dEllipse,
                UsdBrepCurveTokens->brep3dEllipseCenter,
                SdfValueTypeNames->Point3dArray,
                VtValue(rArrays.m_sWireEdge_CurveEllipse_CenterArray)
            );
            setMultiAppliedAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepCurveTokens->wireEdge3dEllipse,
                UsdBrepCurveTokens->brep3dEllipseAxis,
                SdfValueTypeNames->Vector3dArray,
                VtValue(rArrays.m_sWireEdge_CurveEllipse_AxisArray)
            );
            setMultiAppliedAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepCurveTokens->wireEdge3dEllipse,
                UsdBrepCurveTokens->brep3dEllipseRefDirection,
                SdfValueTypeNames->Vector3dArray,
                VtValue(rArrays.m_sWireEdge_CurveEllipse_RefDirectionArray)
            );
            setMultiAppliedAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepCurveTokens->wireEdge3dEllipse,
                UsdBrepCurveTokens->brep3dEllipseXRadius,
                SdfValueTypeNames->DoubleArray,
                VtValue(rArrays.m_sWireEdge_CurveEllipse_XRadiusArray)
            );
            setMultiAppliedAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepCurveTokens->wireEdge3dEllipse,
                UsdBrepCurveTokens->brep3dEllipseYRadius,
                SdfValueTypeNames->DoubleArray,
                VtValue(rArrays.m_sWireEdge_CurveEllipse_YRadiusArray)
            );
        }

        // move WireEdge 3d BSplineCurve to UsdBrepPrimSpecHandle
        if (rArrays.m_sWireEdge_CurveNurb_ControlVerticesArray.size() > 0)
        {
            AddMultiAppliedSchema(sUsdBrepPrimSpecHandle, UsdBrepCurveTokens->brepCurve3dNurbAPI, UsdBrepCurveTokens->wireEdge3dNurb);

            setMultiAppliedAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepCurveTokens->wireEdge3dNurb,
                UsdBrepCurveTokens->brep3dNurbControlVertices,
                SdfValueTypeNames->Point3dArray,
                VtValue(rArrays.m_sWireEdge_CurveNurb_ControlVerticesArray)
            );
            setMultiAppliedAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepCurveTokens->wireEdge3dNurb,
                UsdBrepCurveTokens->brep3dNurbVertexCount,
                SdfValueTypeNames->UIntArray,
                VtValue(rArrays.m_sWireEdge_CurveNurb_VertexCountArray)
            );
            setMultiAppliedAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepCurveTokens->wireEdge3dNurb,
                UsdBrepCurveTokens->brep3dNurbOrder,
                SdfValueTypeNames->UIntArray,
                VtValue(rArrays.m_sWireEdge_CurveNurb_OrderArray)
            );
            setMultiAppliedAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepCurveTokens->wireEdge3dNurb,
                UsdBrepCurveTokens->brep3dNurbKnots,
                SdfValueTypeNames->DoubleArray,
                VtValue(rArrays.m_sWireEdge_CurveNurb_KnotsArray)
            );
            setMultiAppliedAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepCurveTokens->wireEdge3dNurb,
                UsdBrepCurveTokens->brep3dNurbWeights,
                SdfValueTypeNames->DoubleArray,
                VtValue(rArrays.m_sWireEdge_CurveNurb_WeightsArray)
            );
        }

        // VertexCount and Order carry one record per edgeuse. A (0, 0) record means that
        // edgeuse has no UV trim curve and consumes no packed control vertices, weights,
        // or knots. Apply the schema when at least one real curve exists; an all-zero or
        // empty set carries no UV data and does not need BrepCurveUvNurbAPI.
        bool hasUvCurves = std::any_of(
            rArrays.m_sEdgeuse_CurveNurb_VertexCountArray.begin(),
            rArrays.m_sEdgeuse_CurveNurb_VertexCountArray.end(),
            [](uint32_t v)
            {
                return v != 0;
            }
        );
        if (hasUvCurves)
        {
            AddAppliedSchema(sUsdBrepPrimSpecHandle, UsdBrepCurveTokens->brepCurveUvNurbAPI);

            setAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepCurveTokens->brepCurveUvNurbControlVertices,
                SdfValueTypeNames->Double2Array,
                VtValue(rArrays.m_sEdgeuse_CurveNurb_ControlVerticesArray)
            );
            setAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepCurveTokens->brepCurveUvNurbVertexCount,
                SdfValueTypeNames->UIntArray,
                VtValue(rArrays.m_sEdgeuse_CurveNurb_VertexCountArray)
            );
            setAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepCurveTokens->brepCurveUvNurbOrder,
                SdfValueTypeNames->UIntArray,
                VtValue(rArrays.m_sEdgeuse_CurveNurb_OrderArray)
            );
            setAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepCurveTokens->brepCurveUvNurbKnots,
                SdfValueTypeNames->DoubleArray,
                VtValue(rArrays.m_sEdgeuse_CurveNurb_KnotsArray)
            );
            setAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepCurveTokens->brepCurveUvNurbWeights,
                SdfValueTypeNames->DoubleArray,
                VtValue(rArrays.m_sEdgeuse_CurveNurb_WeightsArray)
            );
        }

        // move SphereSurfaces to UsdBrepPrimSpecHandle
        if (rArrays.m_sFace_SurfaceSphere_RadiusArray.size() > 0)
        {
            AddAppliedSchema(sUsdBrepPrimSpecHandle, UsdBrepSurfaceTokens->brepSurfaceSphereAPI);

            setAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepSurfaceTokens->brepSurfaceSphereCenter,
                SdfValueTypeNames->Point3dArray,
                VtValue(rArrays.m_sFace_SurfaceSphere_CenterArray)
            );
            setAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepSurfaceTokens->brepSurfaceSphereAxis,
                SdfValueTypeNames->Vector3dArray,
                VtValue(rArrays.m_sFace_SurfaceSphere_AxisArray)
            );
            setAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepSurfaceTokens->brepSurfaceSphereRefDirection,
                SdfValueTypeNames->Vector3dArray,
                VtValue(rArrays.m_sFace_SurfaceSphere_RefDirectionArray)
            );
            setAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepSurfaceTokens->brepSurfaceSphereRadius,
                SdfValueTypeNames->DoubleArray,
                VtValue(rArrays.m_sFace_SurfaceSphere_RadiusArray)
            );
        }

        // move PlaneSurfaces to UsdBrepPrimSpecHandle
        if (rArrays.m_sFace_SurfacePlane_OriginArray.size() > 0)
        {
            AddAppliedSchema(sUsdBrepPrimSpecHandle, UsdBrepSurfaceTokens->brepSurfacePlaneAPI);

            setAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepSurfaceTokens->brepSurfacePlaneOrigin,
                SdfValueTypeNames->Point3dArray,
                VtValue(rArrays.m_sFace_SurfacePlane_OriginArray)
            );
            setAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepSurfaceTokens->brepSurfacePlaneAxis,
                SdfValueTypeNames->Vector3dArray,
                VtValue(rArrays.m_sFace_SurfacePlane_AxisArray)
            );
            setAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepSurfaceTokens->brepSurfacePlaneRefDirection,
                SdfValueTypeNames->Vector3dArray,
                VtValue(rArrays.m_sFace_SurfacePlane_RefDirectionArray)
            );
        }

        // move CylinderSurfaces to UsdBrepPrimSpecHandle
        if (rArrays.m_sFace_SurfaceCylinder_RadiusArray.size() > 0)
        {
            AddAppliedSchema(sUsdBrepPrimSpecHandle, UsdBrepSurfaceTokens->brepSurfaceCylinderAPI);

            setAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepSurfaceTokens->brepSurfaceCylinderOrigin,
                SdfValueTypeNames->Point3dArray,
                VtValue(rArrays.m_sFace_SurfaceCylinder_OriginArray)
            );
            setAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepSurfaceTokens->brepSurfaceCylinderAxis,
                SdfValueTypeNames->Vector3dArray,
                VtValue(rArrays.m_sFace_SurfaceCylinder_AxisArray)
            );
            setAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepSurfaceTokens->brepSurfaceCylinderRefDirection,
                SdfValueTypeNames->Vector3dArray,
                VtValue(rArrays.m_sFace_SurfaceCylinder_RefDirectionArray)
            );
            setAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepSurfaceTokens->brepSurfaceCylinderRadius,
                SdfValueTypeNames->DoubleArray,
                VtValue(rArrays.m_sFace_SurfaceCylinder_RadiusArray)
            );
        }

        // move ConeSurfaces to UsdBrepPrimSpecHandle
        if (rArrays.m_sFace_SurfaceCone_RadiusArray.size() > 0)
        {
            AddAppliedSchema(sUsdBrepPrimSpecHandle, UsdBrepSurfaceTokens->brepSurfaceConeAPI);

            setAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepSurfaceTokens->brepSurfaceConeOrigin,
                SdfValueTypeNames->Point3dArray,
                VtValue(rArrays.m_sFace_SurfaceCone_OriginArray)
            );
            setAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepSurfaceTokens->brepSurfaceConeAxis,
                SdfValueTypeNames->Vector3dArray,
                VtValue(rArrays.m_sFace_SurfaceCone_AxisArray)
            );
            setAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepSurfaceTokens->brepSurfaceConeRefDirection,
                SdfValueTypeNames->Vector3dArray,
                VtValue(rArrays.m_sFace_SurfaceCone_RefDirectionArray)
            );
            setAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepSurfaceTokens->brepSurfaceConeRadius,
                SdfValueTypeNames->DoubleArray,
                VtValue(rArrays.m_sFace_SurfaceCone_RadiusArray)
            );
            setAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepSurfaceTokens->brepSurfaceConeSemiAngle,
                SdfValueTypeNames->DoubleArray,
                VtValue(rArrays.m_sFace_SurfaceCone_SemiAngleArray)
            );
        }

        // move TorusSurfaces to UsdBrepPrimSpecHandle
        if (rArrays.m_sFace_SurfaceTorus_MajorRadiusArray.size() > 0)
        {
            AddAppliedSchema(sUsdBrepPrimSpecHandle, UsdBrepSurfaceTokens->brepSurfaceTorusAPI);

            setAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepSurfaceTokens->brepSurfaceTorusOrigin,
                SdfValueTypeNames->Point3dArray,
                VtValue(rArrays.m_sFace_SurfaceTorus_OriginArray)
            );
            setAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepSurfaceTokens->brepSurfaceTorusAxis,
                SdfValueTypeNames->Vector3dArray,
                VtValue(rArrays.m_sFace_SurfaceTorus_AxisArray)
            );
            setAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepSurfaceTokens->brepSurfaceTorusRefDirection,
                SdfValueTypeNames->Vector3dArray,
                VtValue(rArrays.m_sFace_SurfaceTorus_RefDirectionArray)
            );
            setAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepSurfaceTokens->brepSurfaceTorusMajorRadius,
                SdfValueTypeNames->DoubleArray,
                VtValue(rArrays.m_sFace_SurfaceTorus_MajorRadiusArray)
            );
            setAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepSurfaceTokens->brepSurfaceTorusMinorRadius,
                SdfValueTypeNames->DoubleArray,
                VtValue(rArrays.m_sFace_SurfaceTorus_MinorRadiusArray)
            );
        }

        // move 3dBSplineSurfaces to UsdBrepPrimSpecHandle
        if (rArrays.m_sFace_SurfaceNurb_ControlVerticesArray.size() > 0)
        {
            AddAppliedSchema(sUsdBrepPrimSpecHandle, UsdBrepSurfaceTokens->brepSurfaceNurbAPI);

            setAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepSurfaceTokens->brepSurfaceNurbControlVertices,
                SdfValueTypeNames->Point3dArray,
                VtValue(rArrays.m_sFace_SurfaceNurb_ControlVerticesArray)
            );
            setAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepSurfaceTokens->brepSurfaceNurbUKnots,
                SdfValueTypeNames->DoubleArray,
                VtValue(rArrays.m_sFace_SurfaceNurb_UKnotsArray)
            );
            setAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepSurfaceTokens->brepSurfaceNurbUOrder,
                SdfValueTypeNames->UIntArray,
                VtValue(rArrays.m_sFace_SurfaceNurb_UOrderArray)
            );
            setAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepSurfaceTokens->brepSurfaceNurbUVertexCount,
                SdfValueTypeNames->UIntArray,
                VtValue(rArrays.m_sFace_SurfaceNurb_UVertexCountArray)
            );
            setAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepSurfaceTokens->brepSurfaceNurbVKnots,
                SdfValueTypeNames->DoubleArray,
                VtValue(rArrays.m_sFace_SurfaceNurb_VKnotsArray)
            );

            setAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepSurfaceTokens->brepSurfaceNurbVOrder,
                SdfValueTypeNames->UIntArray,
                VtValue(rArrays.m_sFace_SurfaceNurb_VOrderArray)
            );
            setAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepSurfaceTokens->brepSurfaceNurbVVertexCount,
                SdfValueTypeNames->UIntArray,
                VtValue(rArrays.m_sFace_SurfaceNurb_VVertexCountArray)
            );
            setAttributeSpec(
                sUsdBrepPrimSpecHandle,
                UsdBrepSurfaceTokens->brepSurfaceNurbWeights,
                SdfValueTypeNames->DoubleArray,
                VtValue(rArrays.m_sFace_SurfaceNurb_WeightsArray)
            );
        }
    } // end scope: Move UsdBrepPrimData geometry object data to UsdBrepPrimSpecHandle

    // all done
    return true;
} // end UsdBrepData::BrepWriteToUsdStage

} // end namespace UsdBrepData
