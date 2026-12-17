// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

/*___*/
/**********************************************************************
* FILE NAME --- smtopo_test.cpp
* PURPOSE ---  Test topology functions.
*
**********************************************************************/
/*___*/

#include "StdAfx.h"
#include <SmTypes.h>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>
#include <smTopoTest.h>
#include <smFaceTest.h>
#include <smTestBrep.h>
#include <SmTopologyIntersector.h>
#include <SmTrimmingTools.h>
#include <SmShape.h>
#include <SmCrvOnSurf.h>
#include <SmBrepCutting.h>
#include <SmAssertArray.h>
#include <SmEdgeProps.h>
#include <SmFace.h>
#include <SmFaceProps.h>
#include <SmOwningTopology.h>
#include <SmOffsetCurve.h>
#include <SmOffsetSurface.h>
#include <SmSurfOfExtrusion.h>
#include <SmPrimitiveCreation.h>
#include <SmBrepData.h>
#include <algorithm>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>
#include <SmCylinder.h>
#include <SmSphere.h>
#include <SmProtoTopology.h>
#include <SmLine.h>
#include <SmTrackTopologyChanges.h>
#include <NL_Geometry.h>
#include <algorithm>
#include <chrono>
#include <climits>
#include <filesystem>
#include <fstream>
#include <sstream>

#define SM_NEW_READER 1

class SmBrepValidationTestAccess
{
public:
  static SmTopology * SetEdgeuseOwner(SmEdgeuse * pEdgeuse, SmTopology * pOwner)
    {
      SmTopology * pOldOwner = pEdgeuse->m_pSorLU ;
      pEdgeuse->m_pSorLU = pOwner ;
      return pOldOwner ;
    }

  // Exercise partial topology without adding a mutation API to the kernel.
  static SmStatus CheckUnlinkedSeamEvidence
   (SmEdgeuse *pEdgeuse) // in : connected seam occurrence to temporarily unlink
    {
      for(ULONG lMissing=0; lMissing<2; ++lMissing)
        {
          SmEdgeuse *pCCW = pEdgeuse->m_pCCW;
          SmEdgeuse *pCW  = pEdgeuse->m_pCW;
          if(lMissing == 0) { pEdgeuse->m_pCCW = NULL; }
          if(lMissing == 1) { pEdgeuse->m_pCW  = NULL; }
          SmSeamSideType eForward,eBackward;
          SmStatus       sStatus = pEdgeuse->FindSeamSides
            (pEdgeuse->GetEdge()->GetInterval().GetMid(), // in : encounter parameter on this edge
             SM_SP_U,                                    // in : periodic parameter being crossed
             1e-7,                                       // in : 3D seam neighborhood
             FALSE,                                      // in : match connected endpoints
             eForward,                                   // out: evidence toward the CCW edgeuse
             eBackward);                                 // out: evidence toward the CW edgeuse
          pEdgeuse->m_pCCW = pCCW;
          pEdgeuse->m_pCW  = pCW;
          SER(sStatus);
          if(lMissing == 0 && eForward  != SM_SEAM_SIDE_UNKNOWN) { return SM_ERR; }
          if(lMissing != 0 && eBackward != SM_SEAM_SIDE_UNKNOWN) { return SM_ERR; }
        }
      return SM_SUCCESS;
    }
} ;


static SmBoolean sm_HasAssertReport(const SmAssertArray & crAsserts, ULONG lListIndex, ULONG lTestIndex, const void * pOwner)
{
  for(ULONG ii=0; ii<crAsserts.GetSize(); ii++)
    {
      if(   crAsserts[ii] != NULL
         && crAsserts[ii]->GetListIndex() == lListIndex
         && crAsserts[ii]->GetTestIndex() == lTestIndex
         && crAsserts[ii]->GetOwner() == pOwner)
        { return TRUE ; }
    }
  return FALSE ;
}

static SmBoolean sm_StartsWith(const TCHAR * pText, const TCHAR * pPrefix)
{
  for( ; *pPrefix != 0; ++pText, ++pPrefix)
    { if(*pText != *pPrefix) { return FALSE ; } }
  return TRUE ;
}

/*******************************************************************//**
PURPOSE: Check physical loop closure and the gap/tolerance pair it reports.
***********************************************************************/
static SmStatus my_test_loop_closure_excess()
{
  MYPRINTF(_T("\n********** Entered: my_test_loop_closure_excess"));
  // Binary fractions keep the at-tolerance boundary exact. The last case has
  // its largest gap at edgeuse 0 but its largest excess over tolerance at 2.
  const SmZoneTol3d asZoneTols[4] = {0.25,0.25,0.03125,0.03125};
  const double     aadGaps[4][4] = {{0.,0.,0.,0.}, {0.25,0.,0.,0.},
                                  {0.5,0.,0.,0.}, {0.75,0.,0.5,0.}};
  for(ULONG lCase=0; lCase<4; ++lCase)
    {
      SmContext           sContext;
      SmBrep             *pBrep = new(sContext) SmBrep();
      SmObjDelete         sCleanup(pBrep);
      SmPrimitiveCreation sPrimitive(pBrep->GetInfiniteRegion());
      SER(sPrimitive.CreateBox(16.,16.,16.,SmAxis2Placement()));
      SmTArray<SmFace*> sFaces;
      SmTArray<SmLoop*> sLoops;
      pBrep->GetFaces(sFaces);
      sFaces[0]->GetLoops(sLoops);
      SmLoopuse           *pLoopuse = sLoops[0]->GetLoopuse();
      SmTArray<SmEdgeuse*>  sEdgeuses;
      pLoopuse->GetEdgeuses(sEdgeuses);
      AERN(sEdgeuses.GetSize() == 4,SM_ERR);
      AERN(pLoopuse->IsClosed3d() && pLoopuse->IsClosedPtrs(),SM_ERR);

      // Keep the shared vertices and loop links intact, while displacing the
      // defining curve's traversal endpoint to create a known physical gap.
      pBrep->Notify(SM_NO_PRE_EDIT,pBrep,NULL,NULL);
      for(ULONG lEdgeuse=0; lEdgeuse<4; ++lEdgeuse)
        {
          SmEdgeuse      *pEdgeuse = sEdgeuses[lEdgeuse];
          SmEdge         *pEdge    = pEdgeuse->GetEdge();
          SmPoint3d       sStart   = pEdgeuse->GetVertexuse()->GetVertex()->GetPoint();
          SmPoint3d       sEnd     = sEdgeuses[(lEdgeuse+1)%4]->GetVertexuse()->GetVertex()->GetPoint();
          SmBSplineCurve *pCurve   = NULL;
          sEnd += SmVector3d(0.,0.,aadGaps[lCase][lEdgeuse]);
          SmBoolean bSame = pEdgeuse->GetOrientation() == SM_OT_SAME;
          SER(SmBSplineCurve::CreateLineSegment
            (sContext,                 // in : context for new curve
             3,                        // in : curve dimension
             bSame ? sStart : sEnd,     // in : start in curve parameter order
             bSame ? sEnd : sStart,     // in : end in curve parameter order
             pCurve));                 // out: replacement defining curve
          SER(pEdge->Replace3DCurve(pCurve));
          pEdge->SetTolerance(asZoneTols[lEdgeuse],FALSE,FALSE);
        }
      AERN(pLoopuse->IsClosedPtrs(),SM_ERR);

      for(ULONG lAll=0; lAll<2; ++lAll)
        {
          SmBoolean    bCheckAll = lAll != 0;
          SmEdgeuse   *pGapEdgeuse = NULL;
          double       dGap = -1.;
          SmXSectTol3d sGapTol = 1.;
          SmBoolean    bClosed = pLoopuse->IsClosed3d
            (bCheckAll,    // in : scan every gap or stop at the first excessive gap
             &pGapEdgeuse, // out: first edgeuse of the reported gap
             &dGap,        // out: reported gap distance
             &sGapTol);    // out: intersection tolerance for that same gap
          ULONG        lExpected = lCase == 3 && bCheckAll ? 2 : 0;
          double       dExpectedGap = aadGaps[lCase][lExpected];
          SmXSectTol3d sExpectedTol = lCase == 0 ? SmXSectTol3d(0.) :
            SmTol::GetXSectTol3d(sEdgeuses[lExpected],sEdgeuses[(lExpected+1)%4]);
          AERN(bClosed == (lCase != 3),SM_ERR);
          AERN(pGapEdgeuse == (lCase == 0 ? NULL : sEdgeuses[lExpected]),SM_ERR);
          AERN(smos_Fabs(dGap-dExpectedGap) < 1e-12,SM_ERR);
          AERN(smos_Fabs(sGapTol-sExpectedTol) < 1e-12,SM_ERR);
          AERN(sLoops[0]->IsClosed3d(bCheckAll) == bClosed,SM_ERR);
        }

      // Exercise the validator consumer at its normal registration level.
      SmAssertArray sAsserts;
      SmBoolean     bValid = pLoopuse->AssertValid(&sAsserts,SM_LEVEL_2,SM_NO_WALK);
      AERN(bValid == (lCase != 3),SM_ERR);
      AERN(sm_HasAssertReport(sAsserts,SM_LIST_0,5,pLoopuse) == (lCase == 3),SM_ERR);
      AERN(sAsserts.GetSize() == (lCase == 3 ? 1u : 0u),SM_ERR);

      if(lCase == 3)
        {
          // AssertValid formats the message in a local buffer, so the report must keep its own copy.
          const SmAssertReport *pReport = NULL;
          for(ULONG lReport=0; lReport<sAsserts.GetSize(); ++lReport)
            { if(sAsserts[lReport] != NULL && sAsserts[lReport]->GetTestIndex() == 5) { pReport = sAsserts[lReport]; } }
          AERN(pReport != NULL,SM_ERR);
          AERN(sm_StartsWith(pReport->m_pMessage,_T("SmLoopuse::AssertValid - found loop with out of tol")),SM_ERR);

          // Overwriting the caller's buffer must not change the report, nor a copy or assignment of it.
          TCHAR sBuff[32];
          SM_STRCPY(sBuff,_T("original message"));
          SmAssertReport sReport
            (pLoopuse,                    // in : reporting object
             5,                           // in : test index
             pLoopuse->GetClassType(),    // in : reporting class
             pLoopuse,                    // in : owner
             pLoopuse->GetClassType(),    // in : owner type
             pLoopuse->GetClassString(),  // in : owner type string
             NULL,                        // in : no other object
             0,                           // in : other type
             _T("NULL"),                  // in : other type string
             SM_UNDEF_DOUBLE,             // in : no tolerance
             SM_UNDEF_DOUBLE,             // in : no value
             SM_LIST_0,                   // in : label list
             sBuff                        // in : message in the caller's buffer
#ifdef SM_DEBUG_CODE
            ,FILE_NAME,LINE_NUMBER
#endif
            );
          SM_STRCPY(sBuff,_T("overwritten!!!!!!"));
          AERN(SM_STRCMP(sReport.m_pMessage,_T("original message")) == 0,SM_ERR);
          SmAssertReport sCopy(sReport);
          AERN(SM_STRCMP(sCopy.m_pMessage,_T("original message")) == 0,SM_ERR);
          AERN(sCopy.m_pMessage != sReport.m_pMessage,SM_ERR);
          SmAssertReport sAssigned(*pReport);
          sAssigned = sReport;
          AERN(SM_STRCMP(sAssigned.m_pMessage,_T("original message")) == 0,SM_ERR);
          AERN(sAssigned.m_pMessage != sReport.m_pMessage,SM_ERR);
        }
    }
  return SM_SUCCESS;
}

// A Brep file holding a table count too big to allocate, or cut short, is rejected.
static SmStatus my_test_read_brep_rejects_bad_data()
{
  MYPRINTF(_T("\n********** Entered: my_test_read_brep_rejects_bad_data"));

  // Keep expected reader diagnostics out of the files; restore logging before checking the status.
  class ScopedDisableFileOutput
  {
  public:
    ScopedDisableFileOutput()
      : m_bOutputLong(smGet_OutputLong()),
        m_bOutputThin(smGet_OutputThin()),
        m_bOutputDebugLog(smGet_OutputDebugLog())
      {
        smSet_OutputLong(FALSE);
        smSet_OutputThin(FALSE);
        smSet_OutputDebugLog(FALSE);
      }

    ~ScopedDisableFileOutput()
      {
        smSet_OutputLong(m_bOutputLong);
        smSet_OutputThin(m_bOutputThin);
        smSet_OutputDebugLog(m_bOutputDebugLog);
      }

  private:
    SmBoolean m_bOutputLong;
    SmBoolean m_bOutputThin;
    SmBoolean m_bOutputDebugLog;
  };

  SmContext sContext;
  SmBrep * pBox = new(sContext) SmBrep();
  SmObjDelete sBoxCleanup(pBox);
  SmPrimitiveCreation sPrimitive(pBox->GetInfiniteRegion());
  SER(sPrimitive.CreateBox(10.0, 10.0, 10.0, SmAxis2Placement()));
  SER(pBox->WriteToFile(_T("OutputFiles/read_check_box.smb")));

  std::vector<std::string> sLines;
  {
    std::ifstream sIn("OutputFiles/read_check_box.smb");
    for (std::string sLine; std::getline(sIn, sLine); ) { sLines.push_back(sLine); }
  }

  // every table count line, e.g. "2 Shells In Brep"
  ULONG lNumCounts = 0;
  for (size_t lRow = 0; lRow < sLines.size(); lRow++)
    {
      const std::string & rLine = sLines[lRow];
      if (rLine.size() < 8 || rLine.compare(rLine.size() - 8, 8, " In Brep") != 0) { continue; }
      lNumCounts++;
      {
        std::ofstream sOut("OutputFiles/read_check_bad_count.smb");
        for (size_t ii = 0; ii < sLines.size(); ii++)
          { sOut << (ii == lRow ? "200000000" + rLine.substr(rLine.find(' ')) : sLines[ii]) << '\n'; }
      }

      SmBrep      *pRead = new(sContext) SmBrep();
      SmObjDelete  sReadCleanup(pRead);
      SmStatus     sReadStatus;
      {
        ScopedDisableFileOutput sQuietRead;
        sReadStatus = pRead->ReadFromFile(sContext, _T("OutputFiles/read_check_bad_count.smb"));
      }
      AERN(sReadStatus == SM_ERR_INVALID_INPUT, SM_ERR);
    }
  AERN(lNumCounts == 13, SM_ERR);

  // the file cut short: binary at every byte, ASCII at every line start (a number cut short still reads as a number)
  SER(pBox->WriteToFile(_T("OutputFiles/read_check_box_binary.smb"), SM_BINARY));
  const char * aFiles[2] = {"OutputFiles/read_check_box.smb", "OutputFiles/read_check_box_binary.smb"};
  const SmFileType aTypes[2] = {SM_ASCII, SM_BINARY};
  for (int ii = 0; ii < 2; ii++)
    {
      std::string sBytes;
      {
        std::ifstream sIn(aFiles[ii], std::ios::binary);
        sBytes.assign(std::istreambuf_iterator<char>(sIn), std::istreambuf_iterator<char>());
      }
      AERN(sBytes.size() > 1000, SM_ERR);
      for (size_t lCut = 0; lCut < sBytes.size(); lCut++)
        {
          if (aTypes[ii] == SM_ASCII && lCut > 0 && sBytes[lCut - 1] != '\n') { continue; }
          {
            std::ofstream sOut("OutputFiles/truncated.smb", std::ios::binary);
            sOut.write(sBytes.data(), (std::streamsize)lCut);
          }
          SmBrep      *pRead = new(sContext) SmBrep();
          SmObjDelete  sReadCleanup(pRead);
          SmStatus     sReadStatus;
          {
            ScopedDisableFileOutput sQuietRead;
            sReadStatus = pRead->ReadFromFile(sContext, _T("OutputFiles/truncated.smb"), aTypes[ii]);
          }
          AERN(sReadStatus == SM_ERR_INVALID_INPUT, SM_ERR);
        }
    }
  return SM_SUCCESS;
}

// A binary Brep file holding a value too big for a ULONG is rejected where ULONG is 32 bits (Windows).
static SmStatus my_test_read_brep_rejects_value_too_big()
{
  MYPRINTF(_T("\n********** Entered: my_test_read_brep_rejects_value_too_big"));

  SmContext sContext;
  SmBrep * pBox = new(sContext) SmBrep();
  SmObjDelete sBoxCleanup(pBox);
  SmPrimitiveCreation sPrimitive(pBox->GetInfiniteRegion());
  SER(sPrimitive.CreateBox(10.0, 10.0, 10.0, SmAxis2Placement()));
  SmTArray<SmFace*> sFaces;
  pBox->GetFaces(sFaces);
  sFaces[0]->SetUserIndex2(0x5EED5EED);
  SER(pBox->WriteToFile(_T("OutputFiles/read_check_big_value.smb"), SM_BINARY));

  // the file stores the user index in 8 little-endian bytes; set bit 32. User index 2 is the last value
  // SmTopologyData::ReadFromDB reads, so a reader that ignores its failure stays in step and reads the file.
  std::string sBytes;
  {
    std::ifstream sIn("OutputFiles/read_check_big_value.smb", std::ios::binary);
    sBytes.assign(std::istreambuf_iterator<char>(sIn), std::istreambuf_iterator<char>());
  }
  const std::string sIndex("\xED\x5E\xED\x5E\0\0\0\0", 8);
  const size_t lPos = sBytes.find(sIndex);
  AERN(lPos != std::string::npos && sBytes.find(sIndex, lPos + 1) == std::string::npos, SM_ERR);
  sBytes[lPos + 4] = 1;
  {
    std::ofstream sOut("OutputFiles/read_check_big_value.smb", std::ios::binary);
    sOut.write(sBytes.data(), (std::streamsize)sBytes.size());
  }

  SmBrep * pRead = new(sContext) SmBrep();
  SmObjDelete sReadCleanup(pRead);
  const SmStatus eRead = pRead->ReadFromFile(sContext, _T("OutputFiles/read_check_big_value.smb"), SM_BINARY);
  if constexpr (sizeof(ULONG) == 4)
    {
      AERN(eRead == SM_ERR_INVALID_INPUT, SM_ERR);
    }
  else
    {
      // the value fits, so the file reads with it
      SER(eRead);
      SmTArray<SmFace*> sReadFaces;
      pRead->GetFaces(sReadFaces);
      ULONG lFound = 0;
      for (ULONG ii = 0; ii < sReadFaces.GetSize(); ii++)
        {
          if ((unsigned long long)sReadFaces[ii]->GetUserIndex2() == 0x15EED5EEDull) { lFound++; }
        }
      AERN(lFound == 1, SM_ERR);
    }
  return SM_SUCCESS;
}

// A part file holding a count or attribute index too big to allocate is rejected.
static SmStatus my_test_read_part_rejects_oversized_counts()
{
  MYPRINTF(_T("\n********** Entered: my_test_read_part_rejects_oversized_counts"));

  SmContext sContext;
  SmBrep * pBox = new(sContext) SmBrep();
  SmObjDelete sBoxCleanup(pBox);
  SmPrimitiveCreation sPrimitive(pBox->GetInfiniteRegion());
  SER(sPrimitive.CreateBox(10.0, 10.0, 10.0, SmAxis2Placement()));
  SmTArray<SmCurve*> sNoCurves;
  SmTArray<SmSurface*> sNoSurfaces;
  SmTArray<long> sNoTrees;
  SmTArray<SmBrep*> sBoxes;
  sBoxes.Add(pBox);
  SER(SmBrepData::WritePartToFile(_T("OutputFiles/oversized_count_box.smp"), sNoCurves, sNoSurfaces, sNoTrees, sBoxes, SM_ASCII, TRUE));

  std::vector<std::string> sLines;
  {
    std::ifstream sIn("OutputFiles/oversized_count_box.smp");
    for (std::string sLine; std::getline(sIn, sLine); ) { sLines.push_back(sLine); }
  }

  // each replacement for a line: the tree node and Brep counts, and every attribute count line
  const std::string sAttrs = "            ";
  std::vector<std::pair<size_t, std::string>> sEdits;
  for (size_t lRow = 0; lRow < sLines.size(); lRow++)
    {
      const std::string & rLine = sLines[lRow];
      if (rLine.find(" Boolean Tree Nodes") != std::string::npos) { sEdits.push_back({lRow, "//   (3) 200000000 Boolean Tree Nodes"}); }
      if (rLine.find(" Breps") != std::string::npos)              { sEdits.push_back({lRow, "//   (4) 200000000 Breps"}); }
      if (rLine == sAttrs + "0 ")
        {
          sEdits.push_back({lRow, sAttrs + "200000000 "});
          sEdits.push_back({lRow, sAttrs + "1 200000000 "});
          sEdits.push_back({lRow, sAttrs + "1 " + std::to_string((ULONG)-1) + " "}); // index + 1 wraps to 0
          sEdits.push_back({lRow, sAttrs + "2 0 200000000 "}); // a placeholder exists for index 0 when 200000000 fails
        }
    }

  for (const auto & rEdit : sEdits)
    {
      {
        std::ofstream sOut("OutputFiles/oversized_count.smp");
        for (size_t ii = 0; ii < sLines.size(); ii++) { sOut << (ii == rEdit.first ? rEdit.second : sLines[ii]) << '\n'; }
      }
      SmTArray<SmCurve*> sCurves;
      SmTArray<SmSurface*> sSurfaces;
      SmTArray<long> sTrees;
      SmTArray<SmBrep*> sBreps;
      SmObjsDelete<SmCurve*> sCurveCleanup(&sCurves);
      SmObjsDelete<SmSurface*> sSurfaceCleanup(&sSurfaces);
      SmObjsDelete<SmBrep*> sBrepCleanup(&sBreps);
      AERN(SmBrepData::ReadPartFromFile(sContext, _T("OutputFiles/oversized_count.smp"), sCurves, sSurfaces, sTrees, sBreps) == SM_ERR_INVALID_INPUT, SM_ERR);
    }
  AERN(sEdits.size() > 20, SM_ERR);
  return SM_SUCCESS;
}

static SmStatus my_test_validate_required_pointers()
{
  SmContext sContext ;
  SmBrep * pEmpty = new(sContext) SmBrep() ;
  SmAssertArray sEmptyAsserts ;
  if(   pEmpty->ValidatePointers(&sEmptyAsserts, SM_LEVEL_0, NULL) != SM_SUCCESS
     || sEmptyAsserts.GetSize() != 0)
    {
      delete pEmpty ;
      return SM_ERR ;
    }
  delete pEmpty ;

  SmBrep * pWireBrep = new(sContext) SmBrep() ;
  SmShell * pWireShell = NULL ;
  SmVertex * pWireVertex = NULL ;
  if(pWireBrep->MakeShellVertex(pWireBrep->GetInfiniteRegion(), SmPoint3d(0,0,0), pWireShell, pWireVertex) != SM_SUCCESS)
    {
      delete pWireBrep ;
      return SM_ERR ;
    }
  SmAssertArray sWireAsserts ;
  if(   pWireBrep->ValidatePointers(&sWireAsserts, SM_LEVEL_0, NULL) != SM_SUCCESS
     || sWireAsserts.GetSize() != 0)
    {
      delete pWireBrep ;
      return SM_ERR ;
    }
  delete pWireBrep ;

  SmBrep * pBrep = new(sContext) SmBrep() ;
  SmPrimitiveCreation sPrimitive(pBrep->GetInfiniteRegion()) ;
  if(sPrimitive.CreateBox(1.0, 1.0, 1.0, SmAxis2Placement()) != SM_SUCCESS)
    {
      delete pBrep ;
      return SM_ERR ;
    }

  SmAssertArray sValidAsserts ;
  if(   pBrep->ValidatePointers(&sValidAsserts, SM_LEVEL_2, NULL) != SM_SUCCESS
     || sValidAsserts.GetSize() != 0)
    {
      delete pBrep ;
      return SM_ERR ;
    }

  SmTArray<SmEdge*> sEdges ;
  pBrep->GetEdges(sEdges) ;
  SmEdgeuse * pEdgeuse = sEdges[0]->GetPrimaryEdgeuse() ;

  SmStatus eRtn = SM_SUCCESS ;
  {
    SmOwningTopology * pOldOwner = pEdgeuse->GetOwner() ;
    pEdgeuse->SetListOwner(NULL) ;

    SmAssertArray sNullOwnerAsserts ;
    if(   pBrep->ValidatePointers(&sNullOwnerAsserts, SM_LEVEL_0, NULL) != SM_ERR
       || !sm_HasAssertReport(sNullOwnerAsserts, SM_LIST_1, 135, pEdgeuse))
      { eRtn = SM_ERR ; }

    pEdgeuse->SetListOwner(pOldOwner) ;
  }

  {
    SmTArray<SmFace*> sFaces ;
    pBrep->GetFaces(sFaces) ;
    SmFace * pFace = sFaces[0] ;
    SmFaceuse * pFaceuse1 = NULL ;
    SmFaceuse * pFaceuse2 = NULL ;
    pFace->GetFaceuses(pFaceuse1, pFaceuse2) ;
    pFace->SetFaceuse(NULL) ;

    SmAssertArray sNullFaceuseAsserts ;
    if(   pBrep->ValidatePointers(&sNullFaceuseAsserts, SM_LEVEL_0, NULL) != SM_ERR
       || !sm_HasAssertReport(sNullFaceuseAsserts, SM_LIST_1, 122, pFace))
      { eRtn = SM_ERR ; }

    pFace->SetFaceuse(pFaceuse1) ;
  }

  {
    SmTArray<SmVertex*> sVertices ;
    pBrep->GetVertices(sVertices) ;
    SmVertex * pVertex = sVertices[0] ;
    SmOwningTopology * pOldEdgeuseOwner = pEdgeuse->GetOwner() ;
    SmOwningTopology * pOldVertexOwner = pVertex->GetOwner() ;
    pEdgeuse->SetListOwner(NULL) ;
    pVertex->SetListOwner(NULL) ;

    SmAssertArray sFailFastAsserts ;
    if(   pBrep->ValidatePointers(&sFailFastAsserts, SM_LEVEL_0, NULL) != SM_ERR
       || !sm_HasAssertReport(sFailFastAsserts, SM_LIST_1, 135, pEdgeuse)
       || sm_HasAssertReport(sFailFastAsserts, SM_LIST_1, 142, pVertex))
      { eRtn = SM_ERR ; }

    pVertex->SetListOwner(pOldVertexOwner) ;
    pEdgeuse->SetListOwner(pOldEdgeuseOwner) ;
  }

  delete pBrep ;
  return eRtn ;
}

// Keep the records alive past SmBrepData's destructor so missing cleanup is
// observable without a leak checker. Only the outer record storage is borrowed;
// each populated attribute-index array owns its allocation.
static SmStatus my_test_brep_data_attribute_cleanup()
{
  MYPRINTF(_T("\n********** Entered: my_test_brep_data_attribute_cleanup"));
  const ULONG lCounts[] = {0, 1, 3};
  for(int iBorrowGeometry=0; iBorrowGeometry<2; ++iBorrowGeometry)
    for(ULONG lCount : lCounts)
      {
        SmEdgeData sEdges[3];
        SmLoopData sLoops[3];
        SmEUData sEdgeuses[3];
        {
          SmBrepData sData;
          sData.m_bIsGeomBorrowed = iBorrowGeometry ? TRUE : FALSE;
          sData.m_vEdges.SetArray(3, sEdges, lCount);
          sData.m_vLoops.SetArray(3, sLoops, lCount);
          sData.m_vEdgeuses.SetArray(3, sEdgeuses, lCount);
          for(ULONG ii=0; ii<lCount; ++ii)
            {
              // Leave the middle record empty, as in partially read data.
              if(ii == 1) { continue; }
              SmTArray<ULONG> * apAttributes[] = {
                &sEdges[ii].m_sAttributes,
                &sLoops[ii].m_sAttributes,
                &sLoops[ii].m_sLUUpperAttributes,
                &sLoops[ii].m_sLULowerAttributes,
                &sEdgeuses[ii].m_sAttributes,
                &sEdgeuses[ii].m_sMateAttributes
              };
              for(SmTArray<ULONG> * pAttributes : apAttributes)
                {
                  AERN(pAttributes->SetSize(ii+1) != SM_BIG_ULONG, SM_ERR);
                  pAttributes->SetAll(ii);
                }
            }
        } // destroy SmBrepData before the borrowed records

        for(ULONG ii=0; ii<3; ++ii)
          {
            SmTArray<ULONG> * apAttributes[] = {
              &sEdges[ii].m_sAttributes,
              &sLoops[ii].m_sAttributes,
              &sLoops[ii].m_sLUUpperAttributes,
              &sLoops[ii].m_sLULowerAttributes,
              &sEdgeuses[ii].m_sAttributes,
              &sEdgeuses[ii].m_sMateAttributes
            };
            for(SmTArray<ULONG> * pAttributes : apAttributes)
              {
                AERN_MSG(pAttributes->GetSize() == 0 && pAttributes->GetDataArray() == NULL,
                         SM_ERR, _T("SmBrepData left a nested attribute-index array allocated"));
              }
          }
      }
  return SM_SUCCESS;
}

// A part file holding an attribute value count too big to allocate is rejected, in ASCII and binary, and so is
// one whose attribute total differs from the attributes its Breps use.
static SmStatus my_test_read_part_rejects_bad_attribute_counts()
{
  MYPRINTF(_T("\n********** Entered: my_test_read_part_rejects_bad_attribute_counts"));

  std::vector<std::string> sLines;
  {
    std::ifstream sIn("../../TestFiles/pt_TestFiles/ss_2adj_planes.smp");
    for (std::string sLine; std::getline(sIn, sLine); ) { sLines.push_back(sLine); }
  }
  size_t lAttributeRow = std::find(sLines.begin(), sLines.end(), "Attribute #2") - sLines.begin() + 1; // "100 0 0 3 0"
  size_t lTotalRow = std::find(sLines.begin(), sLines.end(), "6 // Total number of attributes") - sLines.begin();
  AERN(lAttributeRow < sLines.size() && sLines[lAttributeRow] == "100 0 0 3 0" && lTotalRow < sLines.size(), SM_ERR);

  // the ASCII file as is, with the attribute's long count set too big, and with the attribute total set to 4
  for (int iCase = 0; iCase < 3; iCase++)
    {
      {
        std::ofstream sOut("OutputFiles/bad_attribute.smp");
        for (size_t ii = 0; ii < sLines.size(); ii++)
          { sOut << (ii == lAttributeRow && iCase == 1 ? "100 0 300000000 3 0"
                     : ii == lTotalRow && iCase == 2     ? "4 // Total number of attributes"
                                                         : sLines[ii]) << '\n'; }
      }
      SmContext sContext;
      SmTArray<SmCurve*> s3DCurves;
      SmTArray<SmSurface*> sSurfaces;
      SmTArray<long> sBooleanTrees;
      SmTArray<SmBrep*> sBreps;
      SmObjsDelete<SmBrep*> sCleanB(&sBreps);
      SmObjsDelete<SmCurve*> sCleanC(&s3DCurves);
      SmObjsDelete<SmSurface*> sCleanS(&sSurfaces);
      SmStatus sStatus = SmBrepData::ReadPartFromFile(sContext, _T("OutputFiles/bad_attribute.smp"),
                                                      s3DCurves, sSurfaces, sBooleanTrees, sBreps, SM_ASCII);
      AERN(sStatus == (iCase == 0 ? SM_SUCCESS : SM_ERR_INVALID_INPUT), SM_ERR);

      // write the unchanged part as binary for the binary case below
      if (iCase == 0)
        {
          SER(SmBrepData::WritePartToFile("OutputFiles/bad_attribute_binary.smp", s3DCurves, sSurfaces, sBooleanTrees,
                                          sBreps, SM_BINARY, TRUE));
        }
    }

  // the binary file, with the same attribute's long count (the third of its five 8-byte longs) set too big
  std::string sBytes;
  {
    std::ifstream sIn("OutputFiles/bad_attribute_binary.smp", std::ios::binary);
    sBytes.assign(std::istreambuf_iterator<char>(sIn), std::istreambuf_iterator<char>());
  }
  const long long sRecord[5] = { 100, 0, 0, 3, 0 };
  size_t lAt = sBytes.find(std::string(reinterpret_cast<const char *>(sRecord), sizeof(sRecord)));
  AERN(lAt != std::string::npos, SM_ERR);
  const long long llTooBig = 300000000;
  sBytes.replace(lAt + 2 * sizeof(long long), sizeof(llTooBig), reinterpret_cast<const char *>(&llTooBig), sizeof(llTooBig));
  {
    std::ofstream sOut("OutputFiles/bad_attribute_binary.smp", std::ios::binary);
    sOut.write(sBytes.data(), (std::streamsize)sBytes.size());
  }
  SmContext sContext;
  SmTArray<SmCurve*> s3DCurves;
  SmTArray<SmSurface*> sSurfaces;
  SmTArray<long> sBooleanTrees;
  SmTArray<SmBrep*> sBreps;
  SmObjsDelete<SmBrep*> sCleanB(&sBreps);
  SmObjsDelete<SmCurve*> sCleanC(&s3DCurves);
  SmObjsDelete<SmSurface*> sCleanS(&sSurfaces);
  AERN(SmBrepData::ReadPartFromFile(sContext, _T("OutputFiles/bad_attribute_binary.smp"), s3DCurves, sSurfaces,
                                    sBooleanTrees, sBreps, SM_BINARY) == SM_ERR_INVALID_INPUT, SM_ERR);
  return SM_SUCCESS;
}

static SmStatus my_test_stale_edgeuse_owner()
{
  SmContext sContext ;
  SmBrep * pBrep = new(sContext) SmBrep() ;
  SmBrep * pOtherBrep = new(sContext) SmBrep() ;
  SmPrimitiveCreation sPrimitive(pBrep->GetInfiniteRegion()) ;
  SmPrimitiveCreation sOtherPrimitive(pOtherBrep->GetInfiniteRegion()) ;
  SER(sPrimitive.CreateBox(1.0, 1.0, 1.0, SmAxis2Placement())) ;
  SER(sOtherPrimitive.CreateBox(1.0, 1.0, 1.0, SmAxis2Placement())) ;

  const SmAssertTestLevel sLevels[2] = { SM_LEVEL_0, SM_LEVEL_2 } ;
  SmAssertArray sValidAsserts ;
  if(   !pBrep->AssertValid(&sValidAsserts, SM_LEVEL_2, SM_WALK)
     || sValidAsserts.GetSize() != 0)
    {
      delete pBrep ;
      delete pOtherBrep ;
      return SM_ERR ;
    }

  SmTArray<SmEdge*> sEdges ;
  SmTArray<SmEdge*> sOtherEdges ;
  pBrep->GetEdges(sEdges) ;
  pOtherBrep->GetEdges(sOtherEdges) ;
  SmEdgeuse * pEdgeuse = sEdges[0]->GetPrimaryEdgeuse() ;
  SmLoopuse * pStaleOwner = sOtherEdges[0]->GetPrimaryEdgeuse()->GetLoopuse() ;
  SmTopology * pOldOwner = SmBrepValidationTestAccess::SetEdgeuseOwner(pEdgeuse, pStaleOwner) ;

  SmStatus eRtn = SM_SUCCESS ;
  for(ULONG ii=0; ii<2; ii++)
    {
      SmAssertArray sPointerAsserts ;
      if(   pBrep->ValidatePointers(&sPointerAsserts, sLevels[ii], NULL) != SM_ERR
         || !sm_HasAssertReport(sPointerAsserts, 98, pEdgeuse))
        { eRtn = SM_ERR ; }

      SmAssertArray sWalkAsserts ;
      if(   pBrep->AssertValid(&sWalkAsserts, sLevels[ii], SM_WALK)
         || !sm_HasAssertReport(sWalkAsserts, 98, pEdgeuse))
        { eRtn = SM_ERR ; }
    }

  SmBrepValidationTestAccess::SetEdgeuseOwner(pEdgeuse, pOldOwner) ;
  delete pBrep ;
  delete pOtherBrep ;
  return eRtn ;
}

/*******************************************************************//**
PURPOSE: Squeezing an isolated strut leaves one vertexuse per loopuse.
***********************************************************************/
static SmStatus my_test_squeeze_isolated_strut()
{
  SmContext sContext;
  SmBrep *pBrep = sm_make_xy_sheet(sContext,20.0);
  NER(pBrep);
  SmObjDelete sCleanup(pBrep);
  pBrep->m_bEditingEnabled = TRUE;
  SmTArray<SmFace*> sFaces;
  pBrep->GetFaces(sFaces);
  SmFace   *pFace = sFaces[0];
  SmLoop   *pLoop = NULL;
  SmVertex *pStart = NULL, *pEnd = NULL;
  SER(pBrep->MakeVertexLoop(pFace,SmPoint3d(7,7,0),pLoop,pStart));
  SER(pBrep->MakeVertexLoop(pFace,SmPoint3d(12,7,0),pLoop,pEnd));

  // Joining two interior point loops makes a strut traversed twice per loopuse.
  SmBSplineCurve *pLine = NULL;
  SER(SmBSplineCurve::CreateLineSegment(sContext,3,pStart->GetPoint(),pEnd->GetPoint(),pLine));
  SmFace *pNewFace = NULL;
  SmEdge *pStrut   = NULL;
  SER(pBrep->MakeEdgeInFace (pFace, pStart, pEnd, pLine, NULL, pLine->GetNaturalInterval(),
                             SM_OT_SAME, pBrep->GetTolerance(), pStrut, pLoop, pNewFace));
  SER(pBrep->SqueezeEdge(pStrut,pStart));

  SmTArray<SmVertexuse*> sUses;
  pStart->GetVertexuses(sUses);
  AERN_MSG(sUses.GetSize() == 2,SM_ERR,_T("A squeezed strut should leave two vertexuses"));
  AERN_MSG(sUses[0]->IsLoopVertexuse() && sUses[1]->IsLoopVertexuse() && pStart->CheckPointers(),
           SM_ERR,_T("Each vertexuse should own a reciprocal connection to its point loopuse"));
  return SM_SUCCESS;
}

static SmStatus my_test_squeeze_edge_tracks_removal()
{
  SmContext sContext ;
  SmBrep * pBrep = new(sContext) SmBrep() ;
  SmPrimitiveCreation sPrimitive(pBrep->GetInfiniteRegion()) ;
  SER(sPrimitive.CreateBox(1.0, 1.0, 1.0, SmAxis2Placement())) ;

  SmTArray<SmEdge*> sEdges ;
  pBrep->GetEdges(sEdges) ;
  SmEdge * pRemovedEdge = sEdges[0] ;
  SmVertex * pSurvivingVertex = pRemovedEdge->GetVertex() ;

  SmStatus eRtn = SM_SUCCESS ;
  {
    SmHealData sHealData ;
    SmEdgeProps * pRemovedProps = new SmEdgeProps(&sContext) ;
    pRemovedProps->m_pEdge = pRemovedEdge ;
    sHealData.m_pBrep = pBrep ;
    sHealData.m_sTgtEdges.Add(pRemovedEdge) ;
    sHealData.m_sTgtEdgeProps.Add(pRemovedProps) ;
#ifdef SM_DEBUG_CODE
    ++sHealData.m_lPropsAllocCount ; // Match the manually allocated property above.
#endif

    SmTrackTopologyChanges sChanges(pBrep, TRUE) ;
    eRtn = pBrep->SqueezeEdge(pRemovedEdge, pSurvivingVertex) ;
    sChanges.StopTracking() ;

    ULONG lIndex ;
    if(   eRtn != SM_SUCCESS
       || !sChanges.GetRmList()->FindElement(pRemovedEdge, lIndex)
       || pBrep->IsLiveTopologyMember(pRemovedEdge)
       || sHealData.UpdateTargetLists(sChanges, SM_HO_FIX_COIN_VERTICES) != SM_SUCCESS
       || sHealData.m_sTgtEdges.FindElement(pRemovedEdge, lIndex))
      { eRtn = SM_ERR ; }
  }

  delete pBrep ;
  return eRtn ;
}

static SmStatus my_test_tracks_changed_objects()
{
  SmContext sContext ;
  SmBrep * pBrep = new(sContext) SmBrep() ;
  SmPrimitiveCreation sPrimitive(pBrep->GetInfiniteRegion()) ;
  SER(sPrimitive.CreateBox(1.0, 1.0, 1.0, SmAxis2Placement())) ;

  SmTArray<SmVertex*> sVertices ;
  SmTArray<SmFace*> sFaces ;
  SmTArray<SmLoop*> sLoops ;
  pBrep->GetVertices(sVertices) ;
  pBrep->GetFaces(sFaces) ;
  sFaces[0]->GetLoops(sLoops) ;

  SmStatus eRtn = SM_SUCCESS ;
  {
    SmTrackTopologyChanges sChanges(pBrep, TRUE) ;
    sVertices[0]->SetPoint(sVertices[0]->GetPoint()) ;
    sChanges.StopTracking() ;

    if(   sChanges.GetRmList()->GetSize() != 0
       || sChanges.GetAddList()->GetSize() != 0
       || sChanges.GetChgList()->GetSize() != 1
       || !sChanges.IsInChgList(sVertices[0]))
      { eRtn = SM_ERR ; }

    SmHealData sHealData ;
    sHealData.m_pBrep = pBrep ;
    if(   sHealData.UpdateTargetLists(sChanges, SM_HO_NONE) != SM_SUCCESS
       || sHealData.m_sTgtVertices.GetSize() != 0
       || sHealData.m_sTgtEdges.GetSize() != 0
       || sHealData.m_sTgtFaces.GetSize() != 0)
      { eRtn = SM_ERR ; }

    sChanges.StartTracking() ;
    SmSurface * pSurface = sFaces[0]->GetSurface() ;
    pSurface->Notify(SM_NO_POST_EDIT, pSurface, SM_NO_GET_OWNER(pSurface), NULL) ;
    if(!sChanges.IsInChgList(sFaces[0]))
      { eRtn = SM_ERR ; }

    if(   sLoops[0]->FlipLoopOrientation() != SM_SUCCESS
       || sLoops[0]->FlipLoopOrientation() != SM_SUCCESS)
      { eRtn = SM_ERR ; }
    sChanges.StopTracking() ;

    if(   sChanges.GetRmList()->GetSize() != 1
       || sChanges.GetAddList()->GetSize() != 1
       || sChanges.GetChgList()->GetSize() != 1
       || !sChanges.IsInRmList(sFaces[0])
       || !sChanges.IsInAddList(sFaces[0])
       || !sChanges.IsInChgList(sFaces[0])
       || !pBrep->AssertValid())
      { eRtn = SM_ERR ; }

    sChanges.StartTracking() ;
    if(sFaces[0]->RemoveLoop(sLoops[0]) != SM_SUCCESS)
      { eRtn = SM_ERR ; }
    if(   sLoops[0]->GetLoopuse()->GetFaceuse() != NULL
       || sLoops[0]->FlipLoopOrientation() != SM_SUCCESS
       || sLoops[0]->FlipLoopOrientation() != SM_SUCCESS)
      { eRtn = SM_ERR ; }
    if(sFaces[0]->InsertLoop(sLoops[0]) != SM_SUCCESS)
      { eRtn = SM_ERR ; }
    sChanges.StopTracking() ;
    if(!pBrep->AssertValid())
      { eRtn = SM_ERR ; }
  }

  delete pBrep ;
  return eRtn ;
}


static SmStatus my_test_tracks_nested_geometry_and_resets()
{
  SmContext sContext ;
  SmBrep * pBrep = new(sContext) SmBrep() ;
  SmObjDelete sCleanBrep(pBrep) ;
  SmPrimitiveCreation sPrimitive(pBrep->GetInfiniteRegion()) ;
  SER(sPrimitive.CreateRectangle(1.0, 1.0, SmAxis2Placement())) ;
  SmTArray<SmFace*> sFaces ;
  SmTArray<SmEdge*> sEdges ;
  pBrep->GetFaces(sFaces) ;
  pBrep->GetEdges(sEdges) ;
  SmFace * pFace = sFaces[0] ;
  SmEdge * pEdge = sEdges[0] ;

  SmCurve * pBaseCurve = NULL ;
  SER(pEdge->GetCurve()->Copy(sContext, pBaseCurve)) ;
  SmOffsetCurve * pInnerCurve = new(sContext) SmOffsetCurve(3, *pBaseCurve,
      pBaseCurve->GetNaturalInterval(), SmVector3d(0,0,1), 0.0, TRUE) ;
  SmOffsetCurve * pOuterCurve = new(sContext) SmOffsetCurve(3, *pInnerCurve,
      pInnerCurve->GetNaturalInterval(), SmVector3d(0,0,1), 0.0, TRUE) ;
  pOuterCurve->SetOwner(pEdge) ;
  pEdge->SetCurve(pOuterCurve, TRUE) ;

  SmBSplineCurve * pGenerator = NULL ;
  SER(SmBSplineCurve::CreateLineSegment(sContext, 3, SmPoint3d(0,0,0), SmPoint3d(1,0,0), pGenerator)) ;
  SmSurfOfExtrusion * pBaseSurface = NULL ;
  SER(SmSurfOfExtrusion::CreateCanonical(sContext, pGenerator, SmVector3d(0,1,0), pBaseSurface)) ;
  SER(pBaseSurface->AdjustSTEPUVDomain(SmExtent2d(0,0,1,1))) ;
  SmOffsetSurface * pInnerSurface = new(sContext) SmOffsetSurface(0.0, *pBaseSurface, TRUE) ;
  SmOffsetSurface * pOuterSurface = new(sContext) SmOffsetSurface(0.0, *pInnerSurface, TRUE) ;
  pFace->SetSurface(pOuterSurface, TRUE) ;

  SmTrackTopologyChanges sChanges(pBrep, TRUE) ;
  pBaseCurve->Notify(SM_NO_POST_EDIT, pBaseCurve, SM_NO_GET_OWNER(pBaseCurve), NULL) ;
  pBaseSurface->Notify(SM_NO_POST_EDIT, pBaseSurface, SM_NO_GET_OWNER(pBaseSurface), NULL) ;
  if(   pBaseCurve->GetEdge() != pEdge
     || pBaseSurface->GetFace() != pFace
     || !sChanges.IsInChgList(pEdge)
     || !sChanges.IsInChgList(pFace))
    { return SM_ERR ; }
#ifdef SM_DEBUG_CODE
  SmTopologyChangeCallback * pCallback = (SmTopologyChangeCallback *)sContext.GetSysNotifyCallback() ;
  if(pCallback->m_pChgListIndx->GetSize() != sChanges.GetChgList()->GetSize())
    { return SM_ERR ; }
#endif

  sChanges.ReSetChgList() ;
  if(sChanges.GetChgList()->GetSize() != 0)
    { return SM_ERR ; }
#ifdef SM_DEBUG_CODE
  if(pCallback->m_pChgListIndx->GetSize() != 0)
    { return SM_ERR ; }
#endif
  // A generator curve reaches its face through both curve and surface ownership.
  pGenerator->Notify(SM_NO_POST_EDIT, pGenerator, SM_NO_GET_OWNER(pGenerator), NULL) ;
  if(sChanges.GetChgList()->GetSize() != 1 || !sChanges.IsInChgList(pFace))
    { return SM_ERR ; }

  sChanges.StopTracking() ;
  sChanges.StartTracking() ;
  if(   sChanges.GetChgList()->GetSize() != 0
     || sChanges.GetRmList()->GetSize() != 0
     || sChanges.GetAddList()->GetSize() != 0
     || sChanges.GetNotifyEvents()->GetSize() != 0)
    { return SM_ERR ; }
#ifdef SM_DEBUG_CODE
  if(   pCallback->m_pRmListIndx->GetSize() != 0
     || pCallback->m_pAddListIndx->GetSize() != 0
     || pCallback->m_pChgListIndx->GetSize() != 0)
    { return SM_ERR ; }
#endif
  pBaseSurface->Notify(SM_NO_POST_EDIT, pBaseSurface, SM_NO_GET_OWNER(pBaseSurface), NULL) ;
  SmTemporaryChangeValue<SmBoolean> sEditing(pBrep->m_bEditingEnabled, TRUE) ;
  SER(pBrep->DeleteFace(pFace, TRUE)) ;
  sChanges.StopTracking() ;
  if(   !sChanges.IsInRmList(pFace)
     || sChanges.IsInChgList(pFace)
     || sChanges.IsInAddList(pFace)
     || pBrep->IsLiveTopologyMember(pFace))
    { return SM_ERR ; }
#ifdef SM_DEBUG_CODE
  if(   pCallback->m_pRmListIndx->GetSize() != sChanges.GetRmList()->GetSize()
     || pCallback->m_pAddListIndx->GetSize() != sChanges.GetAddList()->GetSize()
     || pCallback->m_pChgListIndx->GetSize() != sChanges.GetChgList()->GetSize())
    { return SM_ERR ; }
#endif
  return SM_SUCCESS ;
}


/***********************************************************************
PURPOSE ---

USAGE NOTES ---
***********************************************************************/
SmStatus my_test_tsurf_cyl_creation_fast
  (const SmContext & crContext,
   SmBrep *& rpNewBrep,
   SmBoolean bDoFast)
{
    // Allocate a new brep object to hold the trimmed surface.
    SmBrep *pBrep = new (crContext) SmBrep();
    pBrep->SetTolerance(0.0001);

    // Create the surface for the face - a 10x10 plane
    SmBSplineSurface *pCyl = NULL ;
    SmAxis2Placement sRefFrame;
    SER(SmBSplineSurface::CreateConePatch(crContext,sRefFrame,10.0,
        5.0,0.0,180.0,10,SM_CO_QUADRATIC,pCyl));

    SmExtent2d sNewDomain(SmPoint2d(0,0),SmPoint2d(10,10));

    pCyl->Reparameterize(sNewDomain);

    // Declare arrays to hold curves and curve orientations
    SmTArray<SmBSplineCurve*> sUVCurves;
    SmTArray<SmOrientType> sCurveOrients;

    // Now create the outer loop - it is a square with a knotch in
    // the upper right hand corner.  The loop orientation needs to be
    // counter clockwise.

    SmBSplineCurve * pCurve = NULL ;
    SER(SmBSplineCurve::CreateLineSegment(crContext,
        2,SmPoint3d(0,0,0),SmPoint3d(1,0,0),pCurve));
    sUVCurves.Add(pCurve);
    sCurveOrients.Add(SM_OT_SAME);  // curve orientation same as loop

    SER(SmBSplineCurve::CreateLineSegment(crContext,
        2,SmPoint3d(1,.5,0),SmPoint3d(1,0,0),pCurve));
    sUVCurves.Add(pCurve);
    sCurveOrients.Add(SM_OT_OPPOSITE);  // curve orientation opposite to loop

    SER(SmBSplineCurve::CreateLineSegment(crContext,
        2,SmPoint3d(1,.5,0),SmPoint3d(.5,.5,0),pCurve));
    sUVCurves.Add(pCurve);
    sCurveOrients.Add(SM_OT_SAME);  // curve orientation same as loop

    SER(SmBSplineCurve::CreateLineSegment(crContext,
        2,SmPoint3d(.5,.5,0),SmPoint3d(.5,1,0),pCurve));
    sUVCurves.Add(pCurve);
    sCurveOrients.Add(SM_OT_SAME);  // curve orientation same as loop

    SER(SmBSplineCurve::CreateLineSegment(crContext,
        2,SmPoint3d(.5,1,0),SmPoint3d(0,1,0),pCurve));
    sUVCurves.Add(pCurve);
    sCurveOrients.Add(SM_OT_SAME);  // curve orientation same as loop
    
    SER(SmBSplineCurve::CreateLineSegment(crContext,
        2,SmPoint3d(0,1,0),SmPoint3d(0,0,0),pCurve));
    sUVCurves.Add(pCurve);
    sCurveOrients.Add(SM_OT_SAME);  // curve orientation same as loop
    
    // Now create first inner loop - make it a clockwise list of 3
    // lines
    SER(SmBSplineCurve::CreateLineSegment(crContext,
        2,SmPoint3d(.1,.5,0),SmPoint3d(.1,.8,0),pCurve));
    sUVCurves.Add(pCurve);
    sCurveOrients.Add(SM_OT_SAME);  // curve orientation same as loop

    SER(SmBSplineCurve::CreateLineSegment(crContext,
        2,SmPoint3d(.1,.8,0),SmPoint3d(.4,.5,0),pCurve));
    sUVCurves.Add(pCurve);
    sCurveOrients.Add(SM_OT_SAME);  // curve orientation same as loop

    SER(SmBSplineCurve::CreateLineSegment(crContext,
        2,SmPoint3d(.4,.5,0),SmPoint3d(.1,.5,0),pCurve));
    sUVCurves.Add(pCurve);
    sCurveOrients.Add(SM_OT_SAME);  // curve orientation same as loop

    // Now Create second inner loop which is a closed curve (circle)
    // Please note that the creation of the circle will be counter clockwise
    // therefore we have to reverse it to display it.
    sRefFrame.SetCanonical(SmPoint3d(.6,.25,0),SmVector3d(-1,0,0),SmVector3d(0,-1,0));
    SER(SmBSplineCurve::CreateCircleSegment(crContext,2,sRefFrame,.15,0.0,360.0,
        SM_CO_QUADRATIC,pCurve));
    sUVCurves.Add(pCurve);
    sCurveOrients.Add(SM_OT_OPPOSITE);  // Curve orientation opposite of loop

    // Now set up loops - count of the curve number in each loop
    SmTArray<ULONG> sLoops;
    sLoops.Add(6);  // 6 curves in outer loop
    sLoops.Add(3);  // 3 curves in first inner loop
    sLoops.Add(1);  // 1 curve in last inner loop


    // Now make the face in the infinite region of the brep.
    SmTArray<SmPoint3d> sLoopPoints;
    SmRegion *pNewRegion;
    SmShell *pNewShell;
    SmFace *pNewFace;

if ( bDoFast ) {
    SER(pBrep->MakeFaceWithCurvesFast(
        pBrep->GetInfiniteRegion(),   // Get the infinite region of the Brep
        sLoops,  // Loops
        sUVCurves, // UV curves
        sCurveOrients, // Orientation for each curve
        sLoopPoints,   // No single loop vertex points
        pCyl,        // Surface
        pCyl->GetNaturalUVDomain(), // Natural domain of surface
        SM_OT_SAME,    // Outer loop is input counterclockwise relative
                       // to the top of the surface.  
        pNewRegion, // Will be returned NULL,
        pNewShell,  // New shell created for the face
        pNewFace)); // New Face created with the three loops
    SmObjsDelete<SmBSplineCurve*> sCleanUV( &sUVCurves );

} else {

    SER(pBrep->MakeFaceWithCurves(
        pBrep->GetInfiniteRegion(),   // Get the infinite region of the Brep
        sLoops,  // Loops
        NULL,       // 3D curves
        &sUVCurves, // UV curves
        sCurveOrients, // Orientation for each curve
        sLoopPoints,   // No single loop vertex points
        pCyl,        // Surface
        pCyl->GetNaturalUVDomain(), // Natural domain of surface
        SM_OT_SAME,    // Outer loop is input counterclockwise relative
                       // to the top of the surface.  
        pNewRegion, // Will be returned NULL,
        pNewShell,  // New shell created for the face
        pNewFace)); // New Face created with the three loops
}

    rpNewBrep = pBrep;    

    return SM_SUCCESS;

} // end my_test_tsurf_cyl_creation_fast

class SmCrvOnSurfTestAccess : public SmCrvOnSurf
{
public:
  static ULONG GetOwnerFlag(const SmCrvOnSurf *cpCurve)
    { return cpCurve->*(&SmCrvOnSurfTestAccess::m_lOwnerFlag); }
};

// The fast path's edge curves borrow the face surface (owner flag 1). A Brep
// copy must give each copied curve its own owned surface, so it neither leaks
// it nor points at the original's surface once the original is deleted.
static SmStatus my_test_copy_crvonsurf_edges()
{
  MYPRINTF(_T("\n********** Entered: my_test_copy_crvonsurf_edges"));
  SmContext sContext;
  SmBrep   *pBrep = NULL;
  SER(my_test_tsurf_cyl_creation_fast(sContext,pBrep,TRUE));
  SmObjDelete sCleanup(pBrep);
  SmTArray<SmFace*> sFaces;
  pBrep->GetFaces(sFaces);
  const SmSurface *pOrigSurface = sFaces[0]->GetSurface();

  SmBrep     *pCopy = new(sContext) SmBrep(*pBrep);
  SmObjDelete sCleanupCopy(pCopy);
  SmTArray<SmEdge*> sEdges;
  pCopy->GetEdges(sEdges);
  if(sEdges.GetSize() == 0) { return SM_ERR; }
  for(ULONG ii=0; ii<sEdges.GetSize(); ++ii)
    {
      const SmCurve *pCurve = sEdges[ii]->GetCurve();
      if(   !pCurve->IsKindOf(SmCrvOnSurf_TYPE)
         || ((const SmCrvOnSurf*)pCurve)->GetBaseSurface() == pOrigSurface
         || SmCrvOnSurfTestAccess::GetOwnerFlag((const SmCrvOnSurf*)pCurve) != 2) { return SM_ERR; }
    }

  sCleanup.DeleteObj();
  for(ULONG ii=0; ii<sEdges.GetSize(); ++ii)
    {
      SmPoint3d sPoint;
      SER(sEdges[ii]->GetCurve()->EvaluatePoint(sEdges[ii]->GetInterval().GetMid(),sPoint));
    }
  return SM_SUCCESS;
}

/***********************************************************************
PURPOSE ---

USAGE NOTES ---
***********************************************************************/
SmStatus my_test_tsurf_cyl_creation_2d
  (const SmContext & crContext,
   SmBrep *& rpNewBrep)
{
    // Allocate a new brep object to hold the trimmed surface.
    SmBrep *pBrep = new (crContext) SmBrep();
    pBrep->SetTolerance(0.0001);

    // Create the surface for the face - a 10x10 plane
    SmBSplineSurface *pCyl = NULL ;
    SmAxis2Placement sRefFrame;
    SER(SmBSplineSurface::CreateConePatch(crContext,sRefFrame,10.0,
        5.0,0.0,180.0,10,SM_CO_QUADRATIC,pCyl));

    SmExtent2d sNewDomain(SmPoint2d(0,0),SmPoint2d(10,10));

    pCyl->Reparameterize(sNewDomain);

    // Declare arrays to hold curves and curve orientations
    SmTArray<SmBSplineCurve*> s3DCurves;
    SmTArray<SmOrientType> sCurveOrients;

    // Now create the outer loop - it is a square with a knotch in
    // the upper right hand corner.  The loop orientation needs to be
    // counter clockwise.

    SmBSplineCurve * pCurve = NULL ;
    SER(SmBSplineCurve::CreateLineSegment(crContext,
        2,SmPoint3d(0,0,0),SmPoint3d(1,0,0),pCurve));
    s3DCurves.Add(pCurve);
    sCurveOrients.Add(SM_OT_SAME);  // curve orientation same as loop

    SER(SmBSplineCurve::CreateLineSegment(crContext,
        2,SmPoint3d(1,.5,0),SmPoint3d(1,0,0),pCurve));
    s3DCurves.Add(pCurve);
    sCurveOrients.Add(SM_OT_OPPOSITE);  // curve orientation opposite to loop

    SER(SmBSplineCurve::CreateLineSegment(crContext,
        2,SmPoint3d(1,.5,0),SmPoint3d(.5,.5,0),pCurve));
    s3DCurves.Add(pCurve);
    sCurveOrients.Add(SM_OT_SAME);  // curve orientation same as loop

    SER(SmBSplineCurve::CreateLineSegment(crContext,
        2,SmPoint3d(.5,.5,0),SmPoint3d(.5,1,0),pCurve));
    s3DCurves.Add(pCurve);
    sCurveOrients.Add(SM_OT_SAME);  // curve orientation same as loop

    SER(SmBSplineCurve::CreateLineSegment(crContext,
        2,SmPoint3d(.5,1,0),SmPoint3d(0,1,0),pCurve));
    s3DCurves.Add(pCurve);
    sCurveOrients.Add(SM_OT_SAME);  // curve orientation same as loop
    
    SER(SmBSplineCurve::CreateLineSegment(crContext,
        2,SmPoint3d(0,1,0),SmPoint3d(0,0,0),pCurve));
    s3DCurves.Add(pCurve);
    sCurveOrients.Add(SM_OT_SAME);  // curve orientation same as loop
    
    // Now create first inner loop - make it a clockwise list of 3
    // lines
    SER(SmBSplineCurve::CreateLineSegment(crContext,
        2,SmPoint3d(.1,.5,0),SmPoint3d(.1,.8,0),pCurve));
    s3DCurves.Add(pCurve);
    sCurveOrients.Add(SM_OT_SAME);  // curve orientation same as loop

    SER(SmBSplineCurve::CreateLineSegment(crContext,
        2,SmPoint3d(.1,.8,0),SmPoint3d(.4,.5,0),pCurve));
    s3DCurves.Add(pCurve);
    sCurveOrients.Add(SM_OT_SAME);  // curve orientation same as loop

    SER(SmBSplineCurve::CreateLineSegment(crContext,
        2,SmPoint3d(.4,.5,0),SmPoint3d(.1,.5,0),pCurve));
    s3DCurves.Add(pCurve);
    sCurveOrients.Add(SM_OT_SAME);  // curve orientation same as loop

    // Now Create second inner loop which is a closed curve (circle)
    // Please note that the creation of the circle will be counter clockwise
    // therefore we have to reverse it to display it.
    sRefFrame.SetCanonical(SmPoint3d(.6,.25,0),SmVector3d(-1,0,0),SmVector3d(0,-1,0));
    SER(SmBSplineCurve::CreateCircleSegment(crContext,2,sRefFrame,.15,0.0,360.0,
        SM_CO_QUADRATIC,pCurve));
    s3DCurves.Add(pCurve);
    sCurveOrients.Add(SM_OT_OPPOSITE);  // Curve orientation opposite of loop

    // Now set up loops - count of the curve number in each loop
    SmTArray<ULONG> sLoops;
    sLoops.Add(6);  // 6 curves in outer loop
    sLoops.Add(3);  // 3 curves in first inner loop
    sLoops.Add(1);  // 1 curve in last inner loop


    // Now make the face in the infinite region of the brep.
    SmTArray<SmPoint3d> sLoopPoints;
    SmRegion *pNewRegion;
    SmShell *pNewShell;
    SmFace *pNewFace;

    SER(pBrep->MakeFaceWithCurves(
        pBrep->GetInfiniteRegion(),   // Get the infinite region of the Brep
        sLoops,  // Loops
        NULL,
        &s3DCurves, // 3D curves
        sCurveOrients, // Orientation for each curve
        sLoopPoints,   // No single loop vertex points
        pCyl,        // Surface
        pCyl->GetNaturalUVDomain(), // Natural domain of surface
        SM_OT_SAME,    // Outer loop is input counterclockwise relative
                       // to the top of the surface.  
        pNewRegion, // Will be returned NULL,
        pNewShell,  // New shell created for the face
        pNewFace)); // New Face created with the three loops

    rpNewBrep = pBrep;    

    return SM_SUCCESS;

} // end my_test_tsurf_cyl_creation_2d

/***********************************************************************
PURPOSE ---

USAGE NOTES ---
***********************************************************************/
SmStatus my_test_tsurf_cyl_creation_3d
  (const SmContext & crContext,
   SmBrep *& rpNewBrep)
{
    // Allocate a new brep object to hold the trimmed surface.
    SmBrep *pBrep = new (crContext) SmBrep();
    pBrep->SetTolerance(0.0001);

    // Create the surface for the face - a 10x10 plane
    SmBSplineSurface *pCyl = NULL ;
    SmAxis2Placement sRefFrame;
    SER(SmBSplineSurface::CreateConePatch(crContext,sRefFrame,10.0,
        5.0,0.0,180.0,10,SM_CO_QUADRATIC,pCyl));

    SmExtent2d sNewDomain(SmPoint2d(0,0),SmPoint2d(10,10));

    pCyl->Reparameterize(sNewDomain);

    // Declare arrays to hold curves and curve orientations
    SmTArray<SmCurve*> s3DCurves;
    SmTArray<SmOrientType> sCurveOrients;

    // Now create the outer loop - it is a square with a knotch in
    // the upper right hand corner.  The loop orientation needs to be
    // counter clockwise.

    SmBSplineCurve * pCurve = NULL ;
    SER(SmBSplineCurve::CreateLineSegment(crContext,
        2,SmPoint3d(0,0,0),SmPoint3d(10,0,0),pCurve));
    s3DCurves.Add(pCurve);
    sCurveOrients.Add(SM_OT_SAME);  // curve orientation same as loop

    SER(SmBSplineCurve::CreateLineSegment(crContext,
        2,SmPoint3d(10,5,0),SmPoint3d(10,0,0),pCurve));
    s3DCurves.Add(pCurve);
    sCurveOrients.Add(SM_OT_OPPOSITE);  // curve orientation opposite to loop

    SER(SmBSplineCurve::CreateLineSegment(crContext,
        2,SmPoint3d(10,5,0),SmPoint3d(5,5,0),pCurve));
    s3DCurves.Add(pCurve);
    sCurveOrients.Add(SM_OT_SAME);  // curve orientation same as loop

    SER(SmBSplineCurve::CreateLineSegment(crContext,
        2,SmPoint3d(5,5,0),SmPoint3d(5,10,0),pCurve));
    s3DCurves.Add(pCurve);
    sCurveOrients.Add(SM_OT_SAME);  // curve orientation same as loop

    SER(SmBSplineCurve::CreateLineSegment(crContext,
        2,SmPoint3d(5,10,0),SmPoint3d(0,10,0),pCurve));
    s3DCurves.Add(pCurve);
    sCurveOrients.Add(SM_OT_SAME);  // curve orientation same as loop
    
    SER(SmBSplineCurve::CreateLineSegment(crContext,
        2,SmPoint3d(0,10,0),SmPoint3d(0,0,0),pCurve));
    s3DCurves.Add(pCurve);
    sCurveOrients.Add(SM_OT_SAME);  // curve orientation same as loop
    
    // Now create first inner loop - make it a clockwise list of 3
    // lines
    SER(SmBSplineCurve::CreateLineSegment(crContext,
        2,SmPoint3d(1,5,0),SmPoint3d(1,8,0),pCurve));
    s3DCurves.Add(pCurve);
    sCurveOrients.Add(SM_OT_SAME);  // curve orientation same as loop

    SER(SmBSplineCurve::CreateLineSegment(crContext,
        2,SmPoint3d(1,8,0),SmPoint3d(4,5,0),pCurve));
    s3DCurves.Add(pCurve);
    sCurveOrients.Add(SM_OT_SAME);  // curve orientation same as loop

    SER(SmBSplineCurve::CreateLineSegment(crContext,
        2,SmPoint3d(4,5,0),SmPoint3d(1,5,0),pCurve));
    s3DCurves.Add(pCurve);
    sCurveOrients.Add(SM_OT_SAME);  // curve orientation same as loop

    // Now Create second inner loop which is a closed curve (circle)
    // Please note that the creation of the circle will be counter clockwise
    // therefore we have to reverse it to display it.
    sRefFrame.SetCanonical(SmPoint3d(6,2.5,0),SmVector3d(-1,0,0),SmVector3d(0,-1,0));
    SER(SmBSplineCurve::CreateCircleSegment(crContext,2,sRefFrame,1.5,0.0,360.0,
        SM_CO_QUADRATIC,pCurve));
    s3DCurves.Add(pCurve);
    sCurveOrients.Add(SM_OT_OPPOSITE);  // Curve orientation opposite of loop

    // Now set up loops - count of the curve number in each loop
    SmTArray<ULONG> sLoops;
    sLoops.Add(6);  // 6 curves in outer loop
    sLoops.Add(3);  // 3 curves in first inner loop
    sLoops.Add(1);  // 1 curve in last inner loop


    // Now make the face in the infinite region of the brep.
    SmTArray<SmPoint3d> sLoopPoints;
    SmRegion *pNewRegion;
    SmShell *pNewShell;
    SmFace *pNewFace;

    SER(pBrep->MakeFaceWithCurves(
        pBrep->GetInfiniteRegion(),   // Get the infinite region of the Brep
        sLoops,  // Loops
        &s3DCurves, // 3D curves
        NULL,
        sCurveOrients, // Orientation for each curve
        sLoopPoints,   // No single loop vertex points
        pCyl,        // Surface
        pCyl->GetNaturalUVDomain(), // Natural domain of surface
        SM_OT_SAME,    // Outer loop is input counterclockwise relative
                       // to the top of the surface.  
        pNewRegion, // Will be returned NULL,
        pNewShell,  // New shell created for the face
        pNewFace)); // New Face created with the three loops

    rpNewBrep = pBrep;    

    return SM_SUCCESS;

} // end my_test_tsurf_cyl_creation_3d


/***********************************************************************
PURPOSE --- Create analytic trimmed surfaces and do intersecting.

USAGE NOTES ---
 
***********************************************************************/
SmStatus my_test_analytic_tsurf_creation
  (const SmContext & crContext)
{
    // Allocate a new brep object to hold the trimmed surface.
    SmBrep *pBrep1 = new (crContext) SmBrep();
    SmObjDelete sClean1( pBrep1 );
    pBrep1->SetTolerance(0.00001);

    // Create the surface for the face #1 - a 10x10 plane
    SmPoint3d sOrigin(0.0,0.0,0.0);
    SmVector3d sX(1.0,0.0,0.0);
    SmVector3d sY(0.0,1.0,0.0);
    SmAxis2Placement sPos;
    sPos.SetCanonical(sOrigin,sX,sY);
    SmPlane * pNewPlane = NULL;
    SER(SmPlane::CreateCanonical(crContext,sPos,pNewPlane));
    SmExtent2d sUVDomain(SmPoint2d(-10.0,-10.0),SmPoint2d(10.0,10.0));
    SER(pNewPlane->AdjustSTEPUVDomain(sUVDomain));

    // Declare arrays to hold curves and curve orientations
    SmTArray<SmCurve*> s3DCurves;
    SmTArray<SmOrientType> sCurveOrients;

    SmPoint3d sLinePoint;
    SmVector3d sLineVector;
    SmLine * pLine = NULL;
    sLinePoint = SmPoint3d(-10.0,-10.0,0.0);
    sLineVector = SmVector3d(1.0,0.0,0.0);
    SER(SmLine::CreateCanonical(crContext,sLinePoint,sLineVector,pLine));
    SER(pLine->AdjustSTEPInterval(SmExtent1d(0.0,20.0)));
    s3DCurves.Add(pLine);
    sCurveOrients.Add(SM_OT_SAME);

    sLinePoint = SmPoint3d(10.0,-10.0,0.0);
    sLineVector = SmVector3d(0.0,1.0,0.0);
    SER(SmLine::CreateCanonical(crContext,sLinePoint,sLineVector,pLine));
    SER(pLine->AdjustSTEPInterval(SmExtent1d(0.0,20.0)));
    s3DCurves.Add(pLine);
    sCurveOrients.Add(SM_OT_SAME);

    sLinePoint = SmPoint3d(10.0,10.0,0.0);
    sLineVector = SmVector3d(-1.0,0.0,0.0);
    SER(SmLine::CreateCanonical(crContext,sLinePoint,sLineVector,pLine));
    SER(pLine->AdjustSTEPInterval(SmExtent1d(0.0,20.0)));
    s3DCurves.Add(pLine);
    sCurveOrients.Add(SM_OT_SAME);

    sLinePoint = SmPoint3d(-10.0,10.0,0.0);
    sLineVector = SmVector3d(0.0,-1.0,0.0);
    SER(SmLine::CreateCanonical(crContext,sLinePoint,sLineVector,pLine));
    SER(pLine->AdjustSTEPInterval(SmExtent1d(0.0,20.0)));
    s3DCurves.Add(pLine);
    sCurveOrients.Add(SM_OT_SAME);

    // Now make the face in the infinite region of the brep.
    SmTArray<ULONG> sLoops;
    sLoops.Add(4);  // 4 curves in outer loop
    SmTArray<SmPoint3d> sLoopPoints;
    SmRegion *pNewRegion;
    SmShell *pNewShell;
    SmFace *pNewFace;

    SER(pBrep1->MakeFaceWithCurves(pBrep1->GetInfiniteRegion(),
        sLoops,&s3DCurves,NULL,sCurveOrients,sLoopPoints,pNewPlane,
        pNewPlane->GetNaturalUVDomain(),SM_OT_SAME,pNewRegion,pNewShell,
        pNewFace)); // New Face created with the loop       

    // Allocate a new brep object to hold the trimmed surface.
    s3DCurves.ReSet();
    sCurveOrients.ReSet();

    SmBrep *pBrep2 = new (crContext) SmBrep();
    SmObjDelete sClean2( pBrep2 );
    pBrep2->SetTolerance(SM_ZONE_TOL_3D);

    // Create the surface for the face #2 - a cone
    sOrigin = SmPoint3d(0.0,0.0,0.0);
    sX = SmVector3d(1.0,0.0,0.0);
    sY = SmVector3d(0.0,1.0,0.0);
    sPos.SetCanonical(sOrigin,sX,sY);
    SmCylinder * pNewCylinder = NULL;
    SER(SmCylinder::CreateCanonical(crContext,sPos,2.0,pNewCylinder));
    sUVDomain = SmExtent2d(SmPoint2d(0.0,-1.0),SmPoint2d(360.0,1.0));
    SER(pNewCylinder->AdjustSTEPUVDomain(sUVDomain));

    sLinePoint = SmPoint3d(2.0,0.0,1.0);
    sLineVector = SmVector3d(0.0,0.0,-1.0);
    SER(SmLine::CreateCanonical(crContext,sLinePoint,sLineVector,pLine));
    SER(pLine->AdjustSTEPInterval(SmExtent1d(0.0,2.0)));
    s3DCurves.Add(pLine);
    sCurveOrients.Add(SM_OT_SAME);

    sOrigin = SmPoint3d(0.0,0.0,-1.0);
    sX = SmVector3d(1.0,0.0,0.0);
    sY = SmVector3d(0.0,1.0,0.0);
    sPos.SetCanonical(sOrigin,sX,sY);
    SmCircle * pCircle = NULL;
    SER(SmCircle::CreateCanonical(crContext,sPos,2.0,pCircle));
    SER(pCircle->AdjustSTEPInterval(SmExtent1d(0.0,90.0)));
    s3DCurves.Add(pCircle);
    sCurveOrients.Add(SM_OT_SAME);

    sLinePoint = SmPoint3d(0.0,2.0,-1.0);
    sLineVector = SmVector3d(0.0,0.0,1.0);
    SER(SmLine::CreateCanonical(crContext,sLinePoint,sLineVector,pLine));
    SER(pLine->AdjustSTEPInterval(SmExtent1d(0.0,2.0)));
    s3DCurves.Add(pLine);
    sCurveOrients.Add(SM_OT_SAME);

    sOrigin = SmPoint3d(0.0,0.0,1.0);
    sX = SmVector3d(0.0,1.0,0.0);
    sY = SmVector3d(1.0,0.0,0.0);
    sPos.SetCanonical(sOrigin,sX,sY);
    SER(SmCircle::CreateCanonical(crContext,sPos,2.0,pCircle));
    SER(pCircle->AdjustSTEPInterval(SmExtent1d(0.0,90.0)));
    s3DCurves.Add(pCircle);
    sCurveOrients.Add(SM_OT_SAME);

    SmTemporaryChangeValue< SmBoolean > sDoingBool( SM_CONST_CAST(SmContext*, &crContext)->GetDoingBooleanRef(), TRUE );

    SER(pBrep2->MakeFaceWithCurves(pBrep1->GetInfiniteRegion(),
        sLoops,&s3DCurves,NULL,sCurveOrients,sLoopPoints,pNewCylinder,
        pNewCylinder->GetNaturalUVDomain(),SM_OT_SAME,pNewRegion,pNewShell,
        pNewFace)); // New Face created with the loop

    SmTopologyIntersector sTI(crContext,pBrep1,pBrep2,
        smos_Max(pBrep1->GetTolerance(),pBrep2->GetTolerance()),
        20.0*SM_PI/180.0);

    SER(sTI.IntersectInsertRelate());


#ifdef SM_DEBUG_CODE
SmBoolean bDebugMe = FALSE;
    if (bDebugMe) {
        smgfx_Erase();
        smgfx_SetColor(0,1,0);
        pBrep1->Draw();
        sm_GraphicsLoop();
        smgfx_SetColor(1,0,0);
        pBrep2->Draw();
        sm_GraphicsLoop();
    }
#endif

    return SM_SUCCESS;

} // end my_test_analytic_tsurf_creation


    
 /***********************************************************************
 PURPOSE --- Create a trimmed surface and corresponding brep from a
 surface (Plane) and curves.  This trimmed surface will have two
 inner loops, one triangle and one circle.
    
  __________________
  |                |
  |                |
  |                |
  |   |\           |
  |   |  \         |
  |   |    \       |
  |   |     \      |
  |   |       \    |
  |   |_________\  |_________________
  |                                  |
  |                                  |
  |              /---\               |
  |             /     \              |
  |            |       |             |
  |            |       |             |
  |             \     /              |
  |               \__/               |
  |                                  |
  |__________________________________|

USAGE NOTES --- 
***********************************************************************/
SmStatus my_test_tsurf_creation
  (const SmContext & crContext,
   SmBrep *& rpNewBrep)
{
  // Allocate a new brep object to hold the trimmed surface.
  SmBrep *pBrep = new (crContext) SmBrep();
  pBrep->SetTolerance(0.0001);

  // Create the surface for the face - a 10x10 plane
  SmBSplineSurface *pPlane = NULL ;
  SER(SmBSplineSurface::CreateBilinearSurface(crContext,
      SmPoint3d(0,0,0),SmPoint3d(10,0,0),SmPoint3d(0,10,0),SmPoint3d(10,10,0),
      pPlane));

  SmSurface *pSurface;
  SER(pPlane->CopyAndAddAnalytics(crContext,pSurface));
  SM_ASSERT(pPlane != NULL) ; delete pPlane; pPlane = NULL ;
  pPlane = SM_CAST_PTR(SmBSplineSurface,pSurface);

  // Declare arrays to hold curves and curve orientations
  SmTArray<SmCurve*> s3DCurves;
  SmTArray<SmOrientType> sCurveOrients;

  // Now create the outer loop - it is a square with a knotch in
  // the upper right hand corner.  The loop orientation needs to be
  // counter clockwise.

  SmBSplineCurve * pCurve = NULL ;
  SER(SmBSplineCurve::CreateLineSegment(crContext,
      3,SmPoint3d(0,0,0),SmPoint3d(10,0,0),pCurve));
  s3DCurves.Add(pCurve); pCurve = NULL ;
  sCurveOrients.Add(SM_OT_SAME);  // curve orientation same as loop

  SER(SmBSplineCurve::CreateLineSegment(crContext,
      3,SmPoint3d(10,5,0),SmPoint3d(10,0,0),pCurve));
  s3DCurves.Add(pCurve); pCurve = NULL ;
  sCurveOrients.Add(SM_OT_OPPOSITE);  // curve orientation opposite to loop

  SER(SmBSplineCurve::CreateLineSegment(crContext,
      3,SmPoint3d(10,5,0),SmPoint3d(5,5,0),pCurve));
  s3DCurves.Add(pCurve); pCurve = NULL ;
  sCurveOrients.Add(SM_OT_SAME);  // curve orientation same as loop

  SER(SmBSplineCurve::CreateLineSegment(crContext,
      3,SmPoint3d(5,5,0),SmPoint3d(5,10,0),pCurve));
  s3DCurves.Add(pCurve); pCurve = NULL ;
  sCurveOrients.Add(SM_OT_SAME);  // curve orientation same as loop

  SER(SmBSplineCurve::CreateLineSegment(crContext,
      3,SmPoint3d(5,10,0),SmPoint3d(0,10,0),pCurve));
  s3DCurves.Add(pCurve); pCurve = NULL ;
  sCurveOrients.Add(SM_OT_SAME);  // curve orientation same as loop
  
  SER(SmBSplineCurve::CreateLineSegment(crContext,
      3,SmPoint3d(0,10,0),SmPoint3d(0,0,0),pCurve));
  s3DCurves.Add(pCurve); pCurve = NULL ;
  sCurveOrients.Add(SM_OT_SAME);  // curve orientation same as loop
  
  // Now create first inner loop - make it a clockwise list of 3
  // lines
  SER(SmBSplineCurve::CreateLineSegment(crContext,
      3,SmPoint3d(1,5,0),SmPoint3d(1,8,0),pCurve));
  s3DCurves.Add(pCurve); pCurve = NULL ;
  sCurveOrients.Add(SM_OT_SAME);  // curve orientation same as loop

  SER(SmBSplineCurve::CreateLineSegment(crContext,
      3,SmPoint3d(1,8,0),SmPoint3d(4,5,0),pCurve));
  s3DCurves.Add(pCurve); pCurve = NULL ;
  sCurveOrients.Add(SM_OT_SAME);  // curve orientation same as loop

  SER(SmBSplineCurve::CreateLineSegment(crContext,
      3,SmPoint3d(4,5,0),SmPoint3d(1,5,0),pCurve));
  s3DCurves.Add(pCurve); pCurve = NULL ;
  sCurveOrients.Add(SM_OT_SAME);  // curve orientation same as loop

  // Now Create second inner loop which is a closed curve (circle)
  // Please note that the creation of the circle will be counter clockwise
  // therefore we have to reverse it to display it.
  SmAxis2Placement sRefFrame;
  sRefFrame.SetCanonical(SmPoint3d(6,2.5,0),SmVector3d(-1,0,0),SmVector3d(0,-1,0));
  SER(SmBSplineCurve::CreateCircleSegment(crContext,3,sRefFrame,1.5,0.0,360.0,
      SM_CO_QUADRATIC,pCurve));
  s3DCurves.Add(pCurve); pCurve = NULL ;
  sCurveOrients.Add(SM_OT_OPPOSITE);  // Curve orientation opposite of loop

  // Now set up loops - count of the curve number in each loop
  SmTArray<ULONG> sLoops;
  sLoops.Add(6);  // 6 curves in outer loop
  sLoops.Add(3);  // 3 curves in first inner loop
  sLoops.Add(1);  // 1 curve in last inner loop


  // Now make the face in the infinite region of the brep.
  SmTArray<SmPoint3d> sLoopPoints;
  SmRegion *pNewRegion;
  SmShell *pNewShell;
  SmFace *pNewFace;

  SER(pBrep->MakeFaceWithCurves
        (pBrep->GetInfiniteRegion(),   // Get the infinite region of the Brep
         sLoops,                       // Loops
         &s3DCurves,                   // 3D curves
         NULL,                         // No UV Curves
         sCurveOrients,                // Orientation for each curve
         sLoopPoints,                  // No single loop vertex points
         pPlane,                       // Surface
         pPlane->GetNaturalUVDomain(), // Natural domain of surface
         SM_OT_SAME,                   // Outer loop is input counterclockwise relative
                                       // to the top of the surface.  
         pNewRegion,                   // Will be returned NULL,
         pNewShell,                    // New shell created for the face
         pNewFace));                   // New Face created with the three loops


  rpNewBrep = pBrep;    

  return SM_SUCCESS;

} // end my_test_tsurf_creation


/***********************************************************************
 PURPOSE --- Create a trimmed surface and corresponding brep from a
 surface (Plane) and curves.  This trimmed surface will have two
 inner loops, one triangle and one circle.
    
  __________________
  |                |
  |                |
  |                |
  |   |\           |
  |   |  \         |
  |   |    \       |
  |   |     \      |
  |   |       \    |
  |   |_________\  |_________________
  |                                  |
  |                                  |
  |              /---\               |
  |             /     \              |
  |            |       |             |
  |            |       |             |
  |             \     /              |
  |               \__/               |
  |                                  |
  |__________________________________|

USAGE NOTES --- 
***********************************************************************/
SmStatus my_test_trimming_tools
  (const SmContext & crContext,
   SmBrep *& rpNewBrep)
{
    if (TRUE) {
    // Allocate a new brep object to hold the trimmed surface.
    SmBrep *pBrep = new (crContext) SmBrep();
    pBrep->SetTolerance(0.0001);

    // Create the surface for the face - a 10x10 plane
    SmBSplineSurface *pPlane = NULL ;
    SER(SmBSplineSurface::CreateBilinearSurface(crContext,
        SmPoint3d(0,0,0),SmPoint3d(10,0,0),SmPoint3d(0,10,0),SmPoint3d(10,10,0),
        pPlane));

    // Declare arrays to hold curves and curve orientations
    SmTArray<SmCurve*> s3DCurves;
    SmTArray<SmOrientType> sCurveOrients;

    // Now create the outer loop - it is a square with a knotch in
    // the upper right hand corner.  The loop orientation needs to be
    // counter clockwise.

    SmBSplineCurve * pCurve = NULL ;
    SER(SmBSplineCurve::CreateLineSegment(crContext,
        3,SmPoint3d(0,0,0),SmPoint3d(10,0,0),pCurve));
    s3DCurves.Add(pCurve);
    sCurveOrients.Add(SM_OT_SAME);  // curve orientation same as loop

    SER(SmBSplineCurve::CreateLineSegment(crContext,
        3,SmPoint3d(10,5,0),SmPoint3d(10,0,0),pCurve));
    s3DCurves.Add(pCurve);
    sCurveOrients.Add(SM_OT_OPPOSITE);  // curve orientation opposite to loop

    SER(SmBSplineCurve::CreateLineSegment(crContext,
        3,SmPoint3d(10,5,0),SmPoint3d(5,5,0),pCurve));
    s3DCurves.Add(pCurve);
    sCurveOrients.Add(SM_OT_SAME);  // curve orientation same as loop

    SER(SmBSplineCurve::CreateLineSegment(crContext,
        3,SmPoint3d(5,5,0),SmPoint3d(5,10,0),pCurve));
    s3DCurves.Add(pCurve);
    sCurveOrients.Add(SM_OT_SAME);  // curve orientation same as loop

    SER(SmBSplineCurve::CreateLineSegment(crContext,
        3,SmPoint3d(5,10,0),SmPoint3d(0,10,0),pCurve));
    s3DCurves.Add(pCurve);
    sCurveOrients.Add(SM_OT_SAME);  // curve orientation same as loop
    
    SER(SmBSplineCurve::CreateLineSegment(crContext,
        3,SmPoint3d(0,10,0),SmPoint3d(0,0,0),pCurve));
    s3DCurves.Add(pCurve);
    sCurveOrients.Add(SM_OT_SAME);  // curve orientation same as loop
    
    // Now create first inner loop - make it a clockwise list of 3
    // lines
    SER(SmBSplineCurve::CreateLineSegment(crContext,
        3,SmPoint3d(1,5,0),SmPoint3d(1,8,0),pCurve));
    s3DCurves.Add(pCurve);
    sCurveOrients.Add(SM_OT_SAME);  // curve orientation same as loop

    SER(SmBSplineCurve::CreateLineSegment(crContext,
        3,SmPoint3d(1,8,0),SmPoint3d(4,5,0),pCurve));
    s3DCurves.Add(pCurve);
    sCurveOrients.Add(SM_OT_SAME);  // curve orientation same as loop

    SER(SmBSplineCurve::CreateLineSegment(crContext,
        3,SmPoint3d(4,5,0),SmPoint3d(1,5,0),pCurve));
    s3DCurves.Add(pCurve);
    sCurveOrients.Add(SM_OT_SAME);  // curve orientation same as loop

    // Now Create second inner loop which is a closed curve (circle)
    // Please note that the creation of the circle will be counter clockwise
    // therefore we have to reverse it to display it.
    SmAxis2Placement sRefFrame;
    sRefFrame.SetCanonical(SmPoint3d(6,2.5,0),SmVector3d(-1,0,0),SmVector3d(0,-1,0));
    SER(SmBSplineCurve::CreateCircleSegment(crContext,3,sRefFrame,1.5,0.0,360.0,
        SM_CO_QUADRATIC,pCurve));
    s3DCurves.Add(pCurve);
    sCurveOrients.Add(SM_OT_OPPOSITE);  // Curve orientation opposite of loop

    // Now set up loops - count of the curve number in each loop
    SmTArray<ULONG> sLoops;
    sLoops.Add(6);  // 6 curves in outer loop
    sLoops.Add(3);  // 3 curves in first inner loop
    sLoops.Add(1);  // 1 curve in last inner loop


    // Now make the face in the infinite region of the brep.
    SmTArray<SmPoint3d> sLoopPoints;

    SER(SmTrimmingTools::TrimSurfaceWithModelSpaceCurves(
        crContext,pBrep->GetInfiniteRegion(),
        0.00001,
        sLoops,  // Loops
        s3DCurves, // 3D curves
        sCurveOrients, // Orientation for each curve
        sLoopPoints,   // No single loop vertex points
        pPlane,        // Surface
        pPlane->GetNaturalUVDomain(), // Natural domain of surface
        SM_OT_SAME,    // Outer loop is input counterclockwise relative
                       // to the top of the surface.  
        FALSE, TRUE, TRUE)); 


    // rpNewBrep = pBrep;   
    
    SM_ASSERT_VALID( pBrep );
    delete pBrep; pBrep = NULL;
    }

    if (TRUE) {
        // Allocate a new brep object to hold the trimmed surface.
        SmBrep *pBrep = new (crContext) SmBrep();
        pBrep->SetTolerance(0.0001);
        
        // Create the surface for the face - a 10x10 plane
        SmBSplineSurface *pPlane = NULL ;
        SER(SmBSplineSurface::CreateBilinearSurface(crContext,
            SmPoint3d(-10,-10,0),SmPoint3d(10,-10,0),SmPoint3d(-10,10,0),SmPoint3d(10,10,0),
            pPlane));
        
        // Declare arrays to hold curves and curve orientations
        SmTArray<SmCurve*> s3DCurves;
        SmTArray<SmOrientType> sCurveOrients;
        
        // Now create the outer loop - it is a square with a knotch in
        // the upper right hand corner.  The loop orientation needs to be
        // counter clockwise.
        
        // Now Create second inner loop which is a closed curve (circle)
        // Please note that the creation of the circle will be counter clockwise
        // therefore we have to reverse it to display it.
        SmBSplineCurve * pCurve = NULL ;
        SmAxis2Placement sRefFrame;
        sRefFrame.SetCanonical(SmPoint3d(0,0,0),SmVector3d(1,0,0),SmVector3d(0,1,0));
        SER(SmBSplineCurve::CreateCircleSegment(crContext,3,sRefFrame,5.0,0.0,360.0,
            SM_CO_QUADRATIC,pCurve));
        s3DCurves.Add(pCurve);
        sCurveOrients.Add(SM_OT_SAME);  // Outer Loop circle
        
        SER(SmBSplineCurve::CreateCircleSegment(crContext,3,sRefFrame,3.0,0.0,360.0,
            SM_CO_QUADRATIC,pCurve));
        s3DCurves.Add(pCurve);
        sCurveOrients.Add(SM_OT_OPPOSITE);  // Inner Loop circle
        
        // Now set up loops - count of the curve number in each loop
        SmTArray<ULONG> sLoops;
        sLoops.Add(1);  // 1 curves in outer loop
        sLoops.Add(1);  // 1 curve in last inner loop
        
        
        // Now make the face in the infinite region of the brep.
        SmTArray<SmPoint3d> sLoopPoints;
        
        SER(SmTrimmingTools::TrimSurfaceWithModelSpaceCurves(
            crContext,pBrep->GetInfiniteRegion(),
            0.00001,
            sLoops,  // Loops
            s3DCurves, // 3D curves
            sCurveOrients, // Orientation for each curve
            sLoopPoints,   // No single loop vertex points
            pPlane,        // Surface
            pPlane->GetNaturalUVDomain(), // Natural domain of surface
            SM_OT_SAME,    // Outer loop is input counterclockwise relative
            // to the top of the surface.  
            FALSE, TRUE, TRUE)); 
        
        
        rpNewBrep = pBrep;   

        SM_ASSERT_VALID( pBrep );
    }
    return SM_SUCCESS;

} // end my_test_trimming_tools

/***********************************************************************
PURPOSE ---

USAGE NOTES ---
***********************************************************************/
SmStatus my_test_tsurf_insert_edge()
{

    {
        SmContext crContext;
        SmBrep *pBrep;
        SER( my_test_tsurf_creation( crContext, pBrep ) );
        pBrep->m_bEditingEnabled = TRUE;
        SmObjDelete sCleanup( pBrep );
        SmPlaneCutter sCutter( SmPoint3d( 5.1, 5.1, 0.0 ),
                               SmVector3d( -1, -1, 0 ) );

        SmBrepCutting sCutting( pBrep );

        SER( sCutting.DoCut( &sCutter, SM_ZONE_TOL_3D, TRUE ) );
        pBrep->m_bEditingEnabled = FALSE;
#ifdef SM_GFX_CODE
        if ( smGet_DoGraphics() )
        {
            pBrep->Draw();
            SmTArray<SmFace*> sFaces;
            pBrep->GetFaces( sFaces );
            for ( ULONG j = 0; j < sFaces.GetSize(); j++ )
            {
                sFaces[j]->DrawUV( 4 + j, 8 + j );
            }
        }
#endif

        SmPlaneCutter sCutter2( SmPoint3d( 6.5, 6.5, 0.0 ),
                                SmVector3d( 1, 1, 0 ) );

        pBrep->m_bEditingEnabled = TRUE;
        SER( sCutting.DoCut( &sCutter2, SM_ZONE_TOL_3D, TRUE ) );

        pBrep->m_bEditingEnabled = FALSE;
#ifdef SM_GFX_CODE
        if ( smGet_DoGraphics() )
        {
            pBrep->Draw();
            SmTArray<SmFace*> sFaces;
            pBrep->GetFaces( sFaces );
            for ( ULONG i = 0; i < sFaces.GetSize(); i++ )
            {
                sFaces[i]->DrawUV( 4 + i, 8 + i );
            }
        }
#endif // SM_GFX_CODE
   }

   {
        SmContext crContext;
        SmTemporaryChangeValue< SmBoolean > sDoingBool( (&crContext)->GetDoingBooleanRef(), TRUE );
        SmBrep *pBrep;
        SER(my_test_tsurf_creation(crContext,pBrep));
        SmObjDelete sCleanup(pBrep);
// Remove Composites
//        pBrep->SetMakeComposites(TRUE);
        pBrep->m_bEditingEnabled = TRUE;
        SmTArray<SmFace*> sFaces;
        pBrep->GetFaces(sFaces);
        SmFace *pFace = sFaces[0];
        SmSurface *pSurface = pFace->GetSurface();

        SmBSplineCurve *pLine = NULL ;
        SER(SmBSplineCurve::CreateLineSegment(crContext,3,
            SmPoint3d(0.0,5.5,0),SmPoint3d(10,5.5,0),
            pLine));
        SmTArray<SmCurve*> s3DCurves;
        SmObjsDelete<SmCurve*> sObjsClean(&s3DCurves);
        SmTArray<SmFace*> sNewFaces;
        s3DCurves.Add(pLine);

        SmTArray<SmEdge*> sEdges;
        SER(pBrep->MergeCurvesOnSurface(*pSurface,  // in : Surface must be owned by a face in this Brep.
                                         SM_ZONE_TOL_3D,    // in : 3D Tol for curves greater than MaxCrvSrfGap and MaxCrvTrimCrvGap.
                                         s3DCurves, // in : 3D Curves on surface not necessarily trimmed to face boundary.
                                                    //      Curves should not cross each other.
                                         NULL,      // in : associated UV Curves having a dim of 2.
                                         sNewFaces, // out: Newly created faces, if any.
                                         sEdges));  // out: Brep Edges for cr3DCurves (new and/or existing) 
                                                    //      ordered:[CurveParameritization]
                                                    // in : TRUE = use projection for intersections to allow for tolerances.
                                                    //      FALSE= no projections for faces already toleranced. default:[FALSE]
                                                    // in : OtherSurface when cr3DCurves are from surf/surf XSects. 
                                                    //      As curves are merged into Brep - surf/surf/surf XSects are
                                                    //      used for new verts and to improve Edge->Curve interpolation.
                                                    //      NULL to ignore, default:[NULL], NULL creates larger gaps.
                                                    // in : TRUE = try UVSpace Classification if 3Space try is dodgey (tolerant cases)
                                                    //      FALSE= don't try UVSpace because UVTrimCurves aren't yet valid, default:[TRUE]
        
        pBrep->m_bEditingEnabled = FALSE;
#ifdef SM_GFX_CODE
        if ( smGet_DoGraphics() )
        {
            pBrep->Draw();
            for ( ULONG i = 0; i < sNewFaces.GetSize(); i++ )
            {
                sNewFaces[i]->DrawUV( 30, 10 );
            }
            pFace->DrawUV( 11, 33 );
            //        sm_GraphicsLoop();
        }
#endif // SM_GFX_CODE
    }
        return SM_SUCCESS;

#if 0 // unreachable code
   { // Test copy and transform of brep
        SmContext crContext;
        SmBrep *pBrep;
        SER(my_test_tsurf_creation(crContext,pBrep));
        SmObjDelete sCleanup(pBrep);
        SmBrep *pCopy = new (crContext) SmBrep(*pBrep);
        SmObjDelete sClenaup2(pCopy);
        SmAxis2Placement sA2P;
        sA2P.Translate(SmVector3d(1.0,0.5,1.0));
        SmVector3d sScale(2.0,1.0,0.5);
        SER(pCopy->Transform(sA2P,&sScale));
#ifdef SM_GFX_CODE
//        smgfx_SetColor(0,0,0);
#endif
        SmBrep *pBrep2;
        SER(my_test_tsurf_creation(crContext,pBrep2));
        SmObjDelete sCleanup3(pBrep2);
        SER(pBrep->MergeBrep(*pBrep2));
#ifdef SM_GFX_CODE
        if ( smGet_DoGraphics() )
        {
            pBrep->Draw();
            smgfx_SetColor( 1, 0, 0 );
            pCopy->Draw();
        }
#endif
 //       sm_GraphicsLoop();
   }


   {
        SmContext crContext;
        SmBrep *pBrep;
        SER(my_test_tsurf_creation(crContext,pBrep));
        SmObjDelete sCleanup(pBrep);
        SmTArray<SmVertex*> sVertices;
        pBrep->GetVertices(sVertices);
        SmTArray<SmFace*> sFaces;
        pBrep->GetFaces(sFaces);
        SmFace *pFace = sFaces[0];

        SmLoop *pNewLoop;
        SmVertex *pNewVertex;
        SER(pBrep->MakeVertexLoop(pFace,SmPoint3d(3.0,4.0,0.0),
            pNewLoop,pNewVertex));


        SmBSplineCurve *pLine = NULL ;
        SER(SmBSplineCurve::CreateLineSegment(crContext,3,
            sVertices[8]->GetPoint(),pNewVertex->GetPoint(),
            pLine));
        SmEdge *pNewEdge;
        SmFace *pNewFace;
        SER(pBrep->MakeEdgeInFace(pFace,sVertices[8],pNewVertex,
            pLine, NULL, pLine->GetNaturalInterval(), SM_OT_SAME, SM_ZONE_TOL_3D, 
            pNewEdge, pNewLoop, pNewFace));

        
        SER(SmBSplineCurve::CreateLineSegment(crContext,3,
            sVertices[6]->GetPoint(),pNewVertex->GetPoint(),
            pLine));
        SER(pBrep->MakeEdgeInFace(pFace,sVertices[6],pNewVertex,
            pLine, NULL, pLine->GetNaturalInterval(), SM_OT_SAME, SM_ZONE_TOL_3D,
            pNewEdge, pNewLoop, pNewFace));

#ifdef SM_GFX_CODE
        if ( smGet_DoGraphics() )
        {
            pBrep->Draw();
            if ( pNewFace ) pNewFace->DrawUV( 30, 10 );
            pFace->DrawUV( 10, 30 );
            //     sm_GraphicsLoop();
        }
#endif
    }

    {
        SmContext crContext;
        SmBrep *pBrep;
        SER(my_test_tsurf_creation(crContext,pBrep));
        SmObjDelete sCleanup(pBrep);
        SmTArray<SmVertex*> sVertices;
        pBrep->GetVertices(sVertices);
        SmTArray<SmFace*> sFaces;
        pBrep->GetFaces(sFaces);
        SmFace *pFace = sFaces[0];

        SmLoop *pNewLoop;
        SmVertex *pNewVertex;
        SER(pBrep->MakeVertexLoop(pFace,SmPoint3d(3.0,4.0,0.0),
            pNewLoop,pNewVertex));


        SmBSplineCurve *pLine = NULL ;
        SER(SmBSplineCurve::CreateLineSegment(crContext,3,
            sVertices[8]->GetPoint(),pNewVertex->GetPoint(),
            pLine));
        SmEdge *pNewEdge;
        SmFace *pNewFace;
        SER(pBrep->MakeEdgeInFace(pFace,sVertices[8],pNewVertex,
            pLine, NULL, pLine->GetNaturalInterval(), SM_OT_SAME, SM_ZONE_TOL_3D,
            pNewEdge, pNewLoop, pNewFace));

        
        SER(SmBSplineCurve::CreateLineSegment(crContext,3,
            pNewVertex->GetPoint(),sVertices[6]->GetPoint(),
            pLine));
        SER(pBrep->MakeEdgeInFace(pFace,pNewVertex,sVertices[6],
            pLine, NULL, pLine->GetNaturalInterval(), SM_OT_SAME, SM_ZONE_TOL_3D,
            pNewEdge, pNewLoop, pNewFace));

#ifdef SM_GFX_CODE 
        if ( smGet_DoGraphics() )
        {
            pBrep->Draw();
            if ( pNewFace ) pNewFace->DrawUV( 30, 10 );
            pFace->DrawUV( 10, 30 );
            //     sm_GraphicsLoop();
        }
#endif
    }

    {
        SmContext crContext;
        SmBrep *pBrep;
        SER(my_test_tsurf_creation(crContext,pBrep));
        SmObjDelete sCleanup(pBrep);
        SmTArray<SmVertex*> sVertices;
        pBrep->GetVertices(sVertices);
        SmTArray<SmFace*> sFaces;
        pBrep->GetFaces(sFaces);
        SmFace *pFace = sFaces[0];
        SmBSplineCurve *pLine = NULL ;
        SER(SmBSplineCurve::CreateLineSegment(crContext,3,
            sVertices[5]->GetPoint(),sVertices[6]->GetPoint(),
            pLine));
        SmEdge *pNewEdge;
        SmLoop *pNewLoop;
        SmFace *pNewFace;
        SER(pBrep->MakeEdgeInFace(pFace,sVertices[5],sVertices[6],
            pLine, NULL, pLine->GetNaturalInterval(), SM_OT_SAME, SM_ZONE_TOL_3D,
            pNewEdge, pNewLoop, pNewFace));
#ifdef SM_GFX_CODE
        if ( smGet_DoGraphics() )
        {
            pBrep->Draw();
            if ( pNewFace ) pNewFace->DrawUV( 30, 10 );
            pFace->DrawUV( 10, 30 );
            //     sm_GraphicsLoop();
        }
#endif
    }

    {
        SmContext crContext;
        SmBrep *pBrep;
        SER(my_test_tsurf_creation(crContext,pBrep));
        SmObjDelete sCleanup(pBrep);
        SmTArray<SmVertex*> sVertices;
        pBrep->GetVertices(sVertices);
        SmTArray<SmFace*> sFaces;
        pBrep->GetFaces(sFaces);
        SmFace *pFace = sFaces[0];
        SmBSplineCurve *pLine = NULL ;
        SER(SmBSplineCurve::CreateLineSegment(crContext,3,
            sVertices[0]->GetPoint(),sVertices[3]->GetPoint(),
            pLine));
        SmEdge *pNewEdge;
        SmLoop *pNewLoop;
        SmFace *pNewFace;
        SER(pBrep->MakeEdgeInFace(pFace,sVertices[0],sVertices[3],
            pLine, NULL, pLine->GetNaturalInterval(), SM_OT_SAME, SM_ZONE_TOL_3D,
            pNewEdge, pNewLoop, pNewFace));
#ifdef SM_GFX_CODE
        if ( smGet_DoGraphics() )
        {
            pBrep->Draw();
            if ( pNewFace ) pNewFace->DrawUV( 30, 10 );
            pFace->DrawUV( 10, 30 );
            //      sm_GraphicsLoop();
        }
#endif
    }

    
    return SM_SUCCESS;
#endif // unreachable code

} // end my_test_tsurf_insert_edge


/***********************************************************************
PURPOSE --- This function tests planar section of the trimmed surfaces
    in a brep.  It computes a bunch of planes that span the box of the 
    brep.  It sections the brep with each plane and then draws the 3D 
    curves produced by the sectioning operation.

USAGE NOTES --- 
***********************************************************************/
SmStatus my_test_tsurf_section
  (const SmBrep * cpBrep,
   SmApproxTol3d dApproxTol,
   const SmVector3d & crPlaneNormal,
   ULONG lNumPlanes,
   ULONG & rlNumFound)
{
//    SmVector3d sXAx(-1.0,0,0),sYAx(0,1,0);
//    SmAxis2Placement sMirror;
//    SmPoint3d sMirrPnt(2280.8164281678269000,-1280.3485428928038000,4203.0064058561475000);
//    sMirror.SetCanonical(sMirrPnt,sXAx,sYAx);
//    SmBrep *pBrep = (SmBrep*)cpBrep;
//    pBrep->Mirror(sMirror);
//    pBrep->ValidatePointers();
//    return SM_SUCCESS;
    
    // Statistical stuff
    rlNumFound = 0;

    SmContext  sContext ;
    const SmContext *pContext = cpBrep->GetContext() ? cpBrep->GetContext() : &sContext ;
    SmExtent3d sBBox;
    SER(cpBrep->CalculateBoundingBox(sBBox)); // Get box of brep

    for (ULONG i=0; i<lNumPlanes; i++) {
        double dParam = (i*1.0) / (lNumPlanes-1.0);
        // Walk along the bounding box axis and get points for the plane
        SmPoint3d sPlanePoint = sBBox.Evaluate(dParam,dParam,dParam);
        SmTArray<SmCurve*> s3DCurves;  // Holds 3D model space curves
        SmTArray<SmCurve*> sUVCurves;  // Holds 2D parameter space curves

        // Create the planar section curves from the brep and the plane
        SER(cpBrep->CreatePlanarSectionCurves(*pContext,
                                              sPlanePoint,
                                              crPlaneNormal,
                                              &dApproxTol,
                                              NULL,
                                              &s3DCurves,
                                              &sUVCurves,
                                              NULL));

        // Draw the resulting section curves
        for (ULONG j=0; j<s3DCurves.GetSize(); j++) {
            rlNumFound ++;
            SmCurve *p3DCurve = s3DCurves[j] ;
            // SmCurve *pUVCurve = sUVCurves[j] ;
            SM_ASSERT(p3DCurve != NULL) ;  // not all intersections produce UVTrimCurves
#ifdef SM_GFX_CODE
            if ( smGet_DoGraphics() )
            {
                smgfx_SetColor( 1, 0, 0 );
                smgfx_ChangeColor();
                //            p3DCurve->DrawWDeriv(p3DCurve->GetNaturalInterval(),0);
                smgfx_SetLineWidth( 2.0 );
                ( SM_CAST_PTR( SmBSplineCurve, p3DCurve ) )->DrawWithKnots();
                smgfx_SetLineWidth( 1.0 );
                if ( FALSE )
                {
                    sUVCurves[j]->DrawWDeriv( sUVCurves[j]->GetNaturalInterval(), 0 );
                }
            }
#endif
            // Delete the curves once we are done drawing them
            SM_ASSERT(s3DCurves[j] != NULL) ; delete s3DCurves[j]; s3DCurves[j] = NULL ;
            if(sUVCurves[j]        != NULL) { delete sUVCurves[j]; sUVCurves[j] = NULL ; }
        }
    }

    return SM_SUCCESS;

} // end my_test_tsurf_section

/***********************************************************************
PURPOSE --- This function tests silhouette coputation of the trimmed surfaces
    in a brep.  It computes the untrimmed section curves and then trims
    them.

USAGE NOTES --- 
***********************************************************************/
SmStatus my_test_tsurf_silhouette
 (const SmBrep     * cpBrep,
  SmApproxTol3d      dApproxTol,
  const SmVector3d & crEyePointOrViewVector,
  SmBoolean          bPerspective,
  ULONG            & rlNumFound)
{
    // Statistical stuff
    rlNumFound = 0;

    const SmContext *pContext = cpBrep->GetContext();
    SmTArray<SmFace*> sFaces;
    cpBrep->GetFaces(sFaces);

    // Perform silhouette computation for each face in the Brep
    for (ULONG i=0; i<sFaces.GetSize(); i++) {
        SmFace *pFace = sFaces[i];
        SmTArray<SmCurve*> s3DCurves;  // Holds 3D model space curves
        SmTArray<SmCurve*> sUVCurves;  // Holds 2D parameter space curves
        SmObjsDelete<SmCurve*> sClean1(&s3DCurves);
        SmObjsDelete<SmCurve*> sClean2(&sUVCurves);

        SmBSplineSurface *pSurface = SM_CAST_PTR(SmBSplineSurface,pFace->GetSurface());
        NER(pSurface);
        SmExtent2d sUVDomain = pFace->GetUVDomain();
  
        double dAngleTol = SM_DEG2RAD(20.0);

        SmTArray<SmCurve*> sTrim3DCurves;
        SmTArray<SmCurve*> sTrimUVCurves;
        SmObjsDelete<SmCurve*> sClean3(&sTrim3DCurves);
        SmObjsDelete<SmCurve*> sClean4(&sTrimUVCurves);

        SmBoolean bHaveUntrimmed = FALSE;
        SmBoolean bHaveTrimmed = FALSE;
        SmSurfaceCache *pSC = smsurf_GetSurfaceCache(pSurface); NER(pSC);
        if (pSC->HasCachedCurves(*pContext,SM_AS_TRIMMED_SILHOUETTE,dApproxTol,
            dAngleTol,&crEyePointOrViewVector,
            &bPerspective, NULL, NULL, NULL,
            &sTrim3DCurves,&sTrimUVCurves)) {
            bHaveTrimmed = TRUE;
        }
        else if (pSC->HasCachedCurves(*pContext,SM_AS_SILHOUETTE,dApproxTol,
            dAngleTol,&crEyePointOrViewVector,
            &bPerspective, NULL, NULL, NULL,
            &s3DCurves,&sUVCurves)) {
            bHaveUntrimmed = TRUE;
        }

        if (!bHaveUntrimmed && !bHaveTrimmed) {
            // Create the planar section curves from the brep and the plane
            SER(pSurface->CreateSilhouetteCurves(*pContext,
                                                 sUVDomain,
                                                 crEyePointOrViewVector, 
                                                 bPerspective,
                                                 &dApproxTol,
                                                 &dAngleTol,
                                                 &s3DCurves,
                                                 &sUVCurves));
        }

static SmBoolean bDoTrim = TRUE;
        if (bDoTrim && !bHaveTrimmed) {
            SER(pFace->CreateCurvesByTrimming(*pContext, 
                                              &dApproxTol,
                                              &s3DCurves, 
                                              &sUVCurves, 
                                              &sTrim3DCurves, 
                                              &sTrimUVCurves));
            // Register trimmed curves and create copy by getting them again
            SER(pSC->AddCurvesToCache(SM_AS_TRIMMED_SILHOUETTE,
                                      dApproxTol,dAngleTol,&crEyePointOrViewVector,&bPerspective,
                                      NULL,NULL,NULL,&sTrim3DCurves,&sTrimUVCurves));
            if (!pSC->HasCachedCurves(*pContext,SM_AS_TRIMMED_SILHOUETTE,dApproxTol,
                dAngleTol,&crEyePointOrViewVector,
                &bPerspective, NULL, NULL, NULL,
                &sTrim3DCurves,&sTrimUVCurves)) {
                SER(SM_ERR);
            }
        }
        else if (!bHaveTrimmed) {
            SER(pSC->AddCurvesToCache(SM_AS_SILHOUETTE,
                dApproxTol,dAngleTol,&crEyePointOrViewVector,&bPerspective,
                NULL,NULL,NULL,&s3DCurves,&sUVCurves));
            if (!pSC->HasCachedCurves(*pContext,SM_AS_SILHOUETTE,dApproxTol,
                dAngleTol,&crEyePointOrViewVector,
                &bPerspective, NULL, NULL, NULL,
                &s3DCurves,&sUVCurves)) {
                SER(SM_ERR);
            }
            sClean1.Clear();
            sClean2.Clear();
            sTrim3DCurves.Append(s3DCurves);
            sTrimUVCurves.Append(sUVCurves);
        }

        // Draw the resulting section curves
        for (ULONG j=0; j<sTrim3DCurves.GetSize(); j++) {
            rlNumFound ++;
#ifdef SM_GFX_CODE
            SmCurve *pCurve = sTrim3DCurves[j];
            if ( smGet_DoGraphics() )
            {
                smgfx_SetColor( 1, 0, 0 );
                smgfx_SetLineWidth( 2.0 );
                smgfx_ChangeColor();
                //            pCurve->DrawWDeriv(pCurve->GetNaturalInterval(),0);
                ( SM_CAST_PTR( SmBSplineCurve, pCurve ) )->DrawWithKnots();
                smgfx_SetLineWidth( 1.0 );
                if ( FALSE )
                {
                    sUVCurves[j]->DrawWDeriv( sUVCurves[j]->GetNaturalInterval(), 0 );
                }
            }
#endif
        }
    }

    return SM_SUCCESS;

} // end my_test_tsurf_silhouette


/***********************************************************************
PURPOSE ---

USAGE NOTES ---
***********************************************************************/
SmStatus my_test_tsurf_projection
  (const SmBrep * cpBrep,
   SmApproxTol3d  dApproxTol,
   ULONG          lNumCurves,
   ULONG        & rlNumFound)
{
    rlNumFound = 0;

    SmExtent3d sBBox;

    SmContext sContext;
    const SmContext *pContext = cpBrep->GetContext() ? cpBrep->GetContext() : &sContext ;

    SER(cpBrep->CalculateBoundingBox(sBBox));
    SmPoint3d sCent = sBBox.Evaluate(0.5,0.5,1.0);
    SmVector3d sDir = sBBox.Evaluate(0.5,0.5,0.0) - sCent;
    SmVector3d sWidVec = sBBox.Evaluate(1,1,1) - sBBox.Evaluate(0,0,1);
    double dMaxRadius = smos_Max(sWidVec.x,sWidVec.y);

    for (ULONG i=1; i<=lNumCurves; i++) {
        double dCurrRad = (i*1.0)/(lNumCurves) * (dMaxRadius/2.1);
        SmBSplineCurve * pCurve = my_create_circle(*pContext,dCurrRad,sCent,SM_CO_QUADRATIC,0,0,1);
        NER(pCurve);
        SmObjDelete sCurveCleanup(pCurve);
        SmTArray<SmCurve*> s3DCurves;
        SmTArray<SmCurve*> sUVCurves;
        SER(cpBrep->CreateParallelProjectionCurves(*pContext,
                                                   *pCurve,
                                                   SmVector3d(0,0,-1),
                                                   NULL,
                                                   &dApproxTol,
                                                   NULL,
                                                   &s3DCurves,
                                                   &sUVCurves,
                                                   NULL));
        for (ULONG j=0; j<s3DCurves.GetSize(); j++) {
            rlNumFound ++;
#ifdef SM_GFX_CODE
            SmCurve *pCrv = s3DCurves[j];
            if ( smGet_DoGraphics() )
            {
                smgfx_SetColor( 1, 0, 0 );
                pCrv->DrawWDeriv( pCrv->GetNaturalInterval(), 0 );
                if ( FALSE )
                {
                    sUVCurves[j]->DrawWDeriv( sUVCurves[j]->GetNaturalInterval(), 0 );
                }
            }
#endif
            SM_ASSERT(s3DCurves[j] != NULL) ; delete s3DCurves[j]; s3DCurves[j] = NULL ;
            SM_ASSERT(sUVCurves[j] != NULL) ; delete sUVCurves[j]; sUVCurves[j] = NULL ;
        }
    }

    return SM_SUCCESS;

} // end my_test_tsurf_projection


/***********************************************************************
PURPOSE ---

USAGE NOTES ---
***********************************************************************/
SmStatus my_test_ssi
  (const SmBrep * cpBrep1,
   const SmBrep * cpBrep2,
   SmApproxTol3d  dApproxTol,
   ULONG        & rlNumFound)
{

    ULONG ii, jj;

    SmContext  sContext;
    const SmContext *pContext = cpBrep1->GetContext() ? cpBrep1->GetContext() : &sContext ;
    rlNumFound = 0;
    SmTArray<SmCurve*> s3DCurves;
    SmObjsDelete<SmCurve*> sClean1(&s3DCurves);
    SmTArray<SmCurve*> sUVCurves1;
    SmObjsDelete<SmCurve*> sClean2(&sUVCurves1);
    SmTArray<SmCurve*> sUVCurves2;
    SmObjsDelete<SmCurve*> sClean3(&sUVCurves2);
    SmTArray<double> sDeviations;
    SmTArray<SmTsectCurveType> sCurveTypes;
    SmTArray<SmFace*> sFaces1;
    cpBrep1->GetFaces(sFaces1);
    SmTArray<SmFace*> sFaces2;
    cpBrep2->GetFaces(sFaces2);
    for (ii=0; ii<sFaces1.GetSize(); ii++) {
        SmFace *pF1 = sFaces1[ii];
        for (jj=0; jj<sFaces2.GetSize(); jj++) {
            SmFace *pF2 = sFaces2[jj];
            SmBoolean bUseSurfaceEdges[2];
            bUseSurfaceEdges[0] = TRUE;
            bUseSurfaceEdges[1] = TRUE;
            SER(pF1->GetSurface()->GlobalSurfaceIntersect(*pContext,pF1->GetUVDomain(),
                                                          *pF2->GetSurface(),pF2->GetUVDomain(),bUseSurfaceEdges,
                                                          &dApproxTol,
                                                          NULL,
                                                          &s3DCurves,
                                                          &sUVCurves1,
                                                          &sUVCurves2,
                                                          &sCurveTypes,
                                                          &sDeviations));
            rlNumFound += s3DCurves.GetSize();
#ifdef SM_GFX_CODE
            if (smGet_DoGraphics()) {
                if (FALSE) {
                    smgfx_Erase();
                }

                smgfx_SetLook(2, 4, 1, 0, 0);
                for (ULONG kk = 0; kk < s3DCurves.GetSize(); kk++) {
                    (SM_CAST_PTR(SmBSplineCurve, s3DCurves[kk]))->DrawWithKnots();
                    sm_GraphicsLoop();
                }
            }
#endif

        }
    }

    return SM_SUCCESS;

} // end my_test_ssi   


/***********************************************************************
PURPOSE --- This function computes a grid of points in the box of a brep
    and invokes the topology solver to solve the given operation between
    a point and the brep with trimmed surfaces.  The operation may be
    minimization, maximization, normalization or intersection. 

USAGE NOTES --- 
***********************************************************************/
SmStatus my_test_tsurface_point_extrema
  (const SmBrep *cpBrep,
   SmSolverOperationType eSolverOperation,
   long lNumX,
   long lNumY,
   long lNumZ,
   const SmVector3d * cpOptVectors,
   ULONG & rlNumFound)
{
    // Statistical stuff
    rlNumFound = 0;
    ULONG lCount=0;

    // The following is a benchmark test for Quality Control Systems
    // It is currently turned off.
    if (TRUE) {
        SmTArray<SmPoint3d> sPoints;
        sPoints.Add(SmPoint3d(  2811.4739500810206, 590.21281639457879, 145.44695932094584 ));

        SmSolution aSols[10];
        SmSolutionArray sSolutions(10,aSols);

        TCHAR sBuff[SM_TBLOCK_SIZE];
        for (ULONG i=0; i<10; i++) {
            for (ULONG j=0; j<sPoints.GetSize(); j++) {
                SmPoint3d sClPt = sPoints[j];
                double dBestAnswer = SM_BIG_DOUBLE;
                SER(SmTopologySolver::BrepPointSolve(cpBrep,sClPt,SM_SO_MINIMIZE,
                    SM_SR_ALL,SM_ZONE_TOL_3D,dBestAnswer,NULL,sSolutions));
                if (sSolutions.GetSize() == 0) SER(SM_ERR);
                // Draw the result of the solve
                for (ULONG kk=0; kk<sSolutions.GetSize(); kk++) {
                    rlNumFound ++;
                    SmSolution sSolution = sSolutions[kk];
                    SmPoint3d sFndPnt;
                    sSolution.GetPoint( 0, sFndPnt );
                    SmVector3d sTo = sFndPnt - sClPt;
#ifdef SM_GFX_CODE
              if(smGet_DoGraphics())
              {
                smgfx_SetColor( 1, 0, 0 );
                sTo.Draw( &sClPt );
                sClPt.Draw();
              }
#endif
            } // For ea
            SmSolution & rSol = sSolutions[0];
            if(i == 0)
            {
              SM_SPRINTF( sBuff, _T( "Point = %lf, %lf, %lf, Distance = %lf\n" ),
                  sClPt.x, sClPt.y, sClPt.z, rSol.m_vStart.m_dSolutionValue );
              smos_WriteBuffer( sBuff );
            }

          }

        }
        return SM_SUCCESS;
    }


    // Compute the bounding box of the Brep
    SmExtent3d sBBox;
    SER(cpBrep->CalculateBoundingBox(sBBox));

    if (eSolverOperation == SM_SO_RAYFIRE) {
        lNumZ = 1;
    }

#ifdef SM_GFX_CODE
//    smgfx_Open(smgfx_GetRuleColor(this));
#endif

    // Traverse X, Y, and Z directions and create corresponding delta points
    for (long i=0; i<lNumX; i++) {
        double dX = (sBBox.GetMax().x - sBBox.GetMin().x) / (lNumX-1+SM_EFF_ZERO);
        if (dX < SM_EFF_ZERO) i=lNumX;
        if (lNumX < 2) dX = 0.0;
        for (long j=0; j<lNumY; j++) {
            double dY = (sBBox.GetMax().y - sBBox.GetMin().y) / (lNumY-1+SM_EFF_ZERO);
            if (dY < SM_EFF_ZERO) j=lNumY;
            if (lNumY < 2) dY = 0.0;
            for (long k=0; k<lNumZ; k++) {
                double dZ = (sBBox.GetMax().z - sBBox.GetMin().z) / (lNumZ-1+SM_EFF_ZERO);
                if (dZ < SM_EFF_ZERO) k=lNumZ;
                if (lNumZ < 2) dZ = 0.0;
                // Here is the point in the box we are going to use in solve
                SmPoint3d sClPt( sBBox.GetMin().x + i * dX,
                                 sBBox.GetMin().y + j * dY,
                                 sBBox.GetMin().z + k * dZ);

                // Here is a fast way to initialize the SmSolutionArray without 
                // invoking a malloc/free.  
                SmSolution aSols[10];
                SmSolutionArray sSolutions(10,aSols);

                // Just use the default for the best answer so far.
                double dBestAnswer = SM_BIG_DOUBLE;
                if (eSolverOperation == SM_SO_MAXIMIZE ||
                    eSolverOperation == SM_SO_PROJECTED_MAXIMIZE) dBestAnswer = 0.0;


//                if (eSolverOperation == SM_SO_RAYFIRE) {
//                    double dScale = (1.0 + sClPt.GetMaxDimension()) * 2.0;
//                    SER(cpBrep->RayIntersection(sClPt,&cpOptVectors[0],SM_EFF_ZERO*dScale,
//                        SM_EFF_ZERO*dScale,sSolutions));
//                }
//                else {
                // Solve for the global operation with a brep and point
                SER(SmTopologySolver::BrepPointSolve(cpBrep,sClPt,eSolverOperation,
                    SM_SR_ALL,1.0e-2,dBestAnswer,cpOptVectors,sSolutions)); 
//                }
                // Note that minimization and maximization always find answers
                if (eSolverOperation == SM_SO_MINIMIZE ||
                    eSolverOperation == SM_SO_MAXIMIZE) {
                    SM_ASSERT(sSolutions.GetSize() > 0);
                    if (sSolutions.GetSize() < 1) {
#ifdef SM_GFX_CODE
                        if ( smGet_DoGraphics() )
                        {
                            //sm_GraphicsLoop();
                            smgfx_SetColor( 1, 0, 0 );
                            sClPt.Draw();
                            if ( FALSE )
                            {
                                smgfx_SetColor( 0, 0, 0 );
                                cpBrep->Draw();
                            }
                            //sm_GraphicsLoop();
                        }
#endif
              }
                }
                lCount++;
                // Draw the result of the solve
                for (ULONG kk=0; kk<sSolutions.GetSize(); kk++) {
                    rlNumFound ++;
                    SmSolution sSolution = sSolutions[kk];
                    SmPoint3d sFndPnt;
                    sSolution.GetPoint( 0, sFndPnt );
                    SmVector3d sTo = sFndPnt - sClPt;
#ifdef SM_GFX_CODE
                    if ( smGet_DoGraphics() )
                    {
                        smgfx_SetColor( 1, 0, 0 );
                        sTo.Draw( &sClPt );
                        sClPt.Draw();
                    }
#endif
                } // For each answer
            }
        }
    }

#ifdef SM_GFX_CODE
//    smgfx_Close();
#endif
    // Write out statistical stuff

    return SM_SUCCESS;

} // end my_test_tsurface_point_extrema


/***********************************************************************
PURPOSE ---

USAGE NOTES ---
***********************************************************************/
SmStatus my_test_tsurface_point_intersect
  (const SmBrep *cpBrep,
   long lNumU,
   long lNumV,
   ULONG & rlNumFound)
{

    SmSolution aSols[10];
    SmSolutionArray sSolutions(10,aSols);

    ULONG lCount=0;
    
#ifdef SM_GFX_CODE
//    smgfx_Open(smgfx_GetRuleColor(this));
#endif
    
    
    rlNumFound = 0;
    SmTArray<SmFace*> sFaces;
    cpBrep->GetFaces(sFaces);
    for (ULONG k=0; k<sFaces.GetSize(); k++) {
        SmFace *pFace = sFaces[k];
        SmExtent2d sUVDomain = pFace->GetUVDomain();
        SmSurface *pSurface = pFace->GetSurface();

        for (long i=0; i<lNumU; i++) {
            for (long j=0; j<lNumV; j++) {
                SmPoint2d sUV = sUVDomain.Evaluate( i/(lNumU-1.0), j/(lNumV-1.0) );
                SmPoint3d sEvalPnt;
                pSurface->EvaluatePoint(sUV,sEvalPnt);
                double dBestAnswer = 0.0;
                SER(SmTopologySolver::BrepPointSolve(cpBrep,sEvalPnt,SM_SO_INTERSECT,
                    SM_SR_ALL,SM_ZONE_TOL_3D,dBestAnswer,NULL,sSolutions));
                lCount++;
                if (sSolutions.GetSize() != 0) {
                    rlNumFound ++;
#ifdef SM_GFX_CODE
                    if ( smGet_DoGraphics() )
                    {
                        smgfx_SetColor( 1, 0, 0 );
                        sEvalPnt.Draw();
                        smgfx_SetColor( 0, 0, 0 );
                    }
#endif
                }
                
            }
        }
    }

#ifdef SM_GFX_CODE
//    smgfx_Close();
#endif

    return SM_SUCCESS;

} // end my_test_tsurface_point_intersect


/***********************************************************************
PURPOSE --- This function computes a grid of lines and invokes the topology
    solver to solve the given operation between a curve and a brep with 
    trimmed surfaces.

USAGE NOTES --- 
***********************************************************************/
SmStatus my_test_tsurface_curve_solve
  (const SmBrep *cpBrep, 
   SmSolverOperationType eSolverOp,
   long lNumX,
   long lNumY,
   const SmVector3d * cpOptVectors,
   ULONG & rlNumFound)
{
    // Statistical stuff
    rlNumFound = 0;

    ULONG lCount=0;

    rlNumFound = 0;

    // Compute the bounding box of the Brep
    SmExtent3d sBBox;
    SER(cpBrep->CalculateBoundingBox(sBBox));

    SmVector3d sVectors[3];
    sVectors[0] = SmVector3d(0,0,1);

    // Here we declare the solution outside of the loop to
    // prevent memory allocations every time in the inner loop.
    SmSolutionArray sSolutions;

#ifdef SM_GFX_CODE
//    smgfx_Open(smgfx_GetRuleColor(this));
#endif

    // Now create an X, Y grid of lines which go from the minimum to the
    // maximum Z and call the solver on them.
    for (long i=0; i<lNumX; i++) {
        double dX = (sBBox.GetMax().x - sBBox.GetMin().x) / (lNumX-1+SM_EFF_ZERO);
        if (dX < SM_EFF_ZERO) i=lNumX;
        if (lNumX < 2) dX = 0.0;
        for (long j=0; j<lNumY; j++) {
            double dY = (sBBox.GetMax().y - sBBox.GetMin().y) / (lNumY-1+SM_EFF_ZERO);
            double dSize = 0.0; //(dX*lNumX + dY*lNumY) * 10000.0;
            SmPoint3d sStartPt( sBBox.GetMin().x + (i) * dX,
                    sBBox.GetMin().y + (j) * dY,
                    sBBox.GetMin().z-dSize);
            SmPoint3d sEndPt( sBBox.GetMin().x + (i) * dX,
                sBBox.GetMin().y + (j) * dY,
                sBBox.GetMax().z+dSize);
            if (sBBox.GetMax().z - sBBox.GetMin().z < SM_EFF_ZERO) {
                sStartPt.z -= 1.0;
                sEndPt.z += 1.0;
            }
            
            // Create the line to use in the solver
            SmCurve *pLine = my_create_line(*cpBrep->GetContext(),sStartPt,sEndPt,0.2,0,0.3);
            SmObjDelete sCleanup(pLine);
          
            double dBestAnswer = SM_BIG_DOUBLE;
            if (eSolverOp == SM_SO_MAXIMIZE ||
                eSolverOp == SM_SO_PROJECTED_MAXIMIZE) dBestAnswer = 0.0;

            // Invoke the Brep/Curve solver.
            sSolutions.ReSet();  
            SER(SmTopologySolver::BrepCurveSolve(cpBrep,*pLine,pLine->GetNaturalInterval(),
                eSolverOp,SM_SR_ALL,SM_ZONE_TOL_3D,dBestAnswer,cpOptVectors,sSolutions));
            
            lCount++;
                    
            if (FALSE) {
                sSolutions.Dump();
            }

            // Draw results returned from the solver.
            for (ULONG kk=0; kk<sSolutions.GetSize(); kk++) {
                rlNumFound++;
                SmSolution & rSolution = sSolutions[kk];
                SmPoint3d sFndPnt1;
                rSolution.GetPoint( 0, sFndPnt1 );
                SmPoint3d sFndPnt2;
                rSolution.GetPoint( 1, sFndPnt2 );
#ifdef SM_GFX_CODE
                if ( smGet_DoGraphics() )
                {
                    smgfx_SetColor( 1.0, 0.0, 0.0 );
                    sFndPnt1.Draw();
                    SmVector3d sDiff = sFndPnt1 - sFndPnt2;
                    sFndPnt2.Draw();
                    sDiff.Draw( &sFndPnt2 );
                    smgfx_SetColor( 0, 0, 0 );
                }
#endif
            }
        }
    }
    
    
#ifdef SM_GFX_CODE
//    smgfx_Close();
#endif
    
    return SM_SUCCESS;

} // end my_test_tsurface_curve_solve


/***********************************************************************
PURPOSE --- This function invokes the topology solver to solve for the 
   given operation between two breps which contain trimmed surfaces.

USAGE NOTES --- 
***********************************************************************/
SmStatus my_test_tsurface_tsurface_solve
  (const SmBrep *cpBrep1, const SmBrep *cpBrep2, 
   SmSolverOperationType eSolverOp,
   const SmVector3d * cpOptVectors,
   ULONG & rlNumFound)
{
    // Statistical stuff
    rlNumFound = 0;

    const SmContext *pContext = cpBrep1->GetContext();
    // Invoke the Brep/Brep topology solver
    SmSolutionArray sSolutions;
    double dBestAnswer = SM_BIG_DOUBLE;
    if (eSolverOp == SM_SO_MAXIMIZE ||
        eSolverOp == SM_SO_PROJECTED_MAXIMIZE) dBestAnswer = 0.0;

    SmVector3d sVectors[3];
    sVectors[0] = SmVector3d(0,0,1);
    sVectors[1] = SmVector3d(1,0,0);
    if (cpOptVectors) {
        sVectors[0] = cpOptVectors[0];
    }

    // Invoke the solver
    SER(SmTopologySolver::BrepBrepSolve(cpBrep1,cpBrep2,
        eSolverOp,SM_SR_ALL,SM_ZONE_TOL_3D,dBestAnswer,sVectors,sSolutions));
    
    if (FALSE) {
        sSolutions.Dump();
    }
    // Draw the points which were produced and a vector
    // between them.
    for (ULONG kk = 0; kk < sSolutions.GetSize(); kk++) {
        rlNumFound++;
        SmSolution & rSolution = sSolutions[kk];
        SmPoint3d sFndPnt1;
        rSolution.GetPoint( 0, sFndPnt1 );
        SmPoint3d sFndPnt2;
        rSolution.GetPoint( 1, sFndPnt2 );
#ifdef SM_GFX_CODE
        if (smGet_DoGraphics()) {
            if (FALSE) {
                smgfx_Erase();
                smgfx_SetLook(1, 2, 0, 0, 1); cpBrep1->Draw(TRUE); sm_GraphicsLoop();
                smgfx_SetLook(1, 2, 0, 1, 0); cpBrep2->Draw(TRUE); sm_GraphicsLoop();
            }
            smgfx_SetLook(4, 6, 1, 0, 0); sFndPnt1.Draw(); sm_GraphicsLoop();
            smgfx_SetLook(4, 6, 1, 0, 1); sFndPnt2.Draw(); sm_GraphicsLoop();
            SmVector3d sDiff = sFndPnt1 - sFndPnt2;
            smgfx_SetLook(1, 2, 0, 0, 0); sDiff.Draw(&sFndPnt2); sm_GraphicsLoop();
            sm_GraphicsLoop();
        }
#endif
    }
     
    // Do the same thing with the shape solver and make sure that
    // we get the same answers
    SmTArray<SmBrep*> sBreps;
    SmTArray<SmFace*> sFaces;
    SmTArray<SmEdge*> sEdges;
    SmTArray<SmVertex*> sVertices;
    sBreps.Add((SmBrep*)(void*)cpBrep1);
    SmShape *pShape1 = new (*pContext) SmShape(sBreps,sFaces,sEdges,sVertices); // increments an unused Mark value
    SmObjDelete sCleanShape(pShape1);
    sBreps.ReSet();
    sBreps.Add((SmBrep*)(void*)cpBrep2);
    SmShape *pShape2 = new (*pContext) SmShape(sBreps,sFaces,sEdges,sVertices); // increments an unused Mark value
    SmObjDelete sCleanShape2(pShape2);
    SER(SmTopologySolver::ShapeShapeSolve(pShape1,pShape2,
        eSolverOp,SM_SR_ALL,SM_ZONE_TOL_3D,dBestAnswer,sVectors,sSolutions));

    if (rlNumFound < 5) {
        SM_ASSERT(sSolutions.GetSize() == rlNumFound);
    }
    
    return SM_SUCCESS;

} // end my_test_tsurface_tsurface_solve


/***********************************************************************
PURPOSE --- This function tests point classification on all of the trimmed
   surfaces of a brep.  It creates a grid of lNumU by lNumV 2D points and
   calls the point classification on the face of the brep.

USAGE NOTES --- 
***********************************************************************/
PT_EXPORT SmStatus my_test_tsurface_point_classify
  (const SmBrep *cpBrep,
   long lNumU,
   long lNumV,
   ULONG & rlNumFound)
{
    // Statistical stuff
    rlNumFound = 0;


    // Get the faces of the brep
    SmTArray<SmFace*> sFaces;
    cpBrep->GetFaces(sFaces);
#ifdef SM_GFX_CODE
    if (smGet_DoGraphics()) {
        smgfx_Open(smgfx_GetRuleColor());
    }
#endif

    // For each face classify a grid of points
    for (ULONG kk=0; kk<sFaces.GetSize(); kk++) {
        const SmFace    * cpFace         = sFaces[kk];  
        const SmSurface & crSurface      = *cpFace->GetSurface();
        const SmExtent2d  crUVDomain     = cpFace->GetUVDomain();
        SmZoneTol3d       sFaceZoneTol3d = SmTol::GetZoneTol3d(cpFace) ;
        
        for (long i=0; i<lNumU; i++) {
            for (long j=0; j<lNumV; j++) {
                // Compute the 2D point
                SmPoint2d sUV = crUVDomain.Evaluate( i/(lNumU-1.0), j/(lNumV-1.0) );
                // Declare the point classification object which will 
                // contain the result of the classification.
                SmPointClassification sPointClass(sFaceZoneTol3d, cpBrep->GetContext()) ;

                // Do the actual work of classifying the point
                SER(cpFace->PointClassify(sUV,sFaceZoneTol3d, FALSE,TRUE,sPointClass));

                // If the point is not in the face continue on to the
                // next point
                if (sPointClass.GetPointClass() != SM_PC_FACE) continue;
                // If the point is in the face draw it
                rlNumFound ++;
                SmPoint3d sEvalPnt;
                crSurface.EvaluatePoint(sUV,sEvalPnt);
#ifdef SM_GFX_CODE
                if (smGet_DoGraphics()) {
                    smgfx_SetColor(1, 0, 0);
                    sEvalPnt.Draw();
                    smgfx_SetColor(0, 0, 0);
                }
#endif
            }
        }
    }

#ifdef SM_GFX_CODE
    if (smGet_DoGraphics()) {
        smgfx_Close();
    }
#endif

    return SM_SUCCESS;

} // end my_test_tsurface_point_classify

/***********************************************************************
PURPOSE --- This function classifies set of concentric ellipses in the 
   parameter space of a trimmed surface relative to the boundary of the 
   trimmed surface.

USAGE NOTES --- 
***********************************************************************/
PT_EXPORT SmStatus my_test_tsurface_curve_classify
  (const SmBrep *cpBrep, 
   ULONG lNum, 
   ULONG & rlNumFound)
{
    // Statistical stuff
    rlNumFound = 0;


#ifdef SM_GFX_CODE
    if (smGet_DoGraphics()) {
        smgfx_Open(smgfx_GetRuleColor());
    }
#endif
    // Get the faces of the brep
    SmContext sContext;
    SmTArray<SmFace*> sFaces;
    cpBrep->GetFaces(sFaces);
    // For each face create a set of concentric ellipses and 
    // classify them
    for (ULONG kk=0; kk<sFaces.GetSize(); kk++) {
        const SmFace    * cpFace   = sFaces[kk];  // Get the face
        const SmContext * pContext =   cpFace->GetContext() 
                                     ? cpFace->GetContext()
                                     : &sContext ;
        // Get the UV domain of the face
        SmExtent2d sUVDomain = cpFace->GetUVDomain();
        // Create a vector between the corners of the domain
        SmVector2d sDiff = sUVDomain.GetMax() - sUVDomain.GetMin();
        // Divide to get a vector that goes from the center to 
        // a corner of the domain.  This vector will be scaled 
        // and used to get the ellipse radii.
        sDiff = sDiff/2.0;

        // For each concentric ellipses
        for (ULONG i=1; i<lNum; i++) {
            // Get vector which defines radii of ellipse
            SmVector2d sVec = (i/((double)lNum)) * sDiff;
            SmBSplineCurve *pUVCurve = NULL ;
            // Make ellipse center at center of domain
            SmPoint3d sCenter(sUVDomain.GetMin() + sDiff);
            // Create a coordinate system using the center point
            SmAxis2Placement sA2P;
            sA2P.SetCanonical(sCenter,SmVector3d(1,0,0),SmVector3d(0,1,0));

            // Create an ellipse using the coordinate system and the 
            // radii vector.
            SmBSplineCurve::CreateEllipseSegment(*pContext,2,sA2P,sVec.x,sVec.y,0.0,360.0,
                                                  SM_CO_QUADRATIC,pUVCurve);
            // Automatic cleanup of curve
            SmObjDelete sCleanup(pUVCurve);
            // Initialize the curve classification object with the
            // domain of interest for the classification (all of it).
            SmCurveInterval pData[10];
            SmCurveClassification sCurveClass(pUVCurve,
                                              pUVCurve->GetNaturalInterval(),
                                              pUVCurve,
                                              SM_ZONE_TOL_3D*10.0,10,
                                              pData,
                                              FALSE,TRUE,
                                              cpFace->GetSurface());

            // Now do the real work of classifying the curve relative
            // to the face.  The resulting curve classification object
            // will tell you just about all you need to know about how
            // the curve interacts with the face.  However we only use
            // a little of that information to determine which portions 
            // of the curve are inside of the face to draw them.
            SE(cpFace->CurveOnClassify(TRUE,sCurveClass));

            // Draw the portions of the curve inside of the face
            for (ULONG ij=0; ij<sCurveClass.GetSize(); ij++) {
                SmCurveInterval & rCIvl = sCurveClass[ij];
                if (rCIvl.m_vMid.GetPointClass() == SM_PC_FACE) {
                    rlNumFound ++;
#ifdef SM_GFX_CODE
                    if (smGet_DoGraphics()) {
                        smgfx_SetColor(1, 0, 0);
                        // Create a temporary 3D curve which is defined by the
                        // mapping of the 2D curve through the surface to draw the results
                        // in 3D.
                        SmCrvOnSurf s3DCurve(*pUVCurve, *cpFace->GetSurface());
                        s3DCurve.SetContext(NULL);
                        s3DCurve.DrawWDeriv(rCIvl.m_vInterval, 0);
                        smgfx_SetColor(0, 0, 0);
                    }
#endif
                }
            }
        }
    }

#ifdef SM_GFX_CODE
    if (smGet_DoGraphics()) {
        smgfx_Close();
    }
#endif

    return SM_SUCCESS;

} // end my_test_tsurface_curve_classify


/***********************************************************************
PURPOSE ---

USAGE NOTES ---
***********************************************************************/
SmStatus my_topo_regression_test
  (SmBrep *pBrep, 
   ULONG lPointClass,
   ULONG lPointMin,
   ULONG lPointMax,
   ULONG lPointNorm,
   ULONG lPointIntersect,
   ULONG lCurveClass,
   ULONG lCurveSolveInt,
   ULONG lCurveSolveMin,
   ULONG lCurveSolveMax,
   ULONG lCrvProjection,
   ULONG lCrvSection)
{
    ULONG lNumFound;
    
#ifdef SM_GFX_CODE
    if (smGet_DoGraphics()) {
        smgfx_SetColor(0, 0, 0);
        pBrep->Draw();
    }
#endif

    SER(my_test_tsurface_point_classify(pBrep,33,33,lNumFound));
    SM_ASSERT(lNumFound == lPointClass);
    
    SER(my_test_tsurface_point_extrema(pBrep,SM_SO_MINIMIZE,
        10,10,2,NULL,lNumFound));
    SM_ASSERT(lNumFound == lPointMin);
    
    SER(my_test_tsurface_point_extrema(pBrep,SM_SO_MAXIMIZE,
        3,3,2,NULL,lNumFound));
    SM_ASSERT(lNumFound == lPointMax);
    
    SER(my_test_tsurface_point_extrema(pBrep,SM_SO_NORMALIZE,
        10,10,2,NULL,lNumFound));
    SM_ASSERT(lNumFound == lPointNorm);
    
    SER(my_test_tsurface_point_intersect(pBrep,33,33,lNumFound));
    SM_ASSERT(lNumFound == lPointIntersect);
    
    SER(my_test_tsurface_curve_classify(pBrep,20,lNumFound));
    SM_ASSERT(lNumFound == lCurveClass);
    
    SER(my_test_tsurface_curve_solve(pBrep,SM_SO_INTERSECT,
        5,5,NULL,lNumFound));
    SM_ASSERT(lNumFound == lCurveSolveInt);
    
    SER(my_test_tsurface_curve_solve(pBrep,SM_SO_MINIMIZE,
        5,5,NULL,lNumFound));
    SM_ASSERT(lNumFound == lCurveSolveMin);
    
    SER(my_test_tsurface_curve_solve(pBrep,SM_SO_MAXIMIZE,
        5,5,NULL,lNumFound));
    SM_ASSERT(lNumFound == lCurveSolveMax);
    
    SER(my_test_tsurf_projection(pBrep,0.0001,10,lNumFound));
    SM_ASSERT(lNumFound == lCrvProjection);

    SER(my_test_tsurf_section(pBrep,0.0001,SmVector3d(1,1,1),10,lNumFound));
    SM_ASSERT(lNumFound == lCrvSection);
    
#ifdef SM_GFX_CODE
    if (smGet_DoGraphics()) {
    }
#endif

    return SM_SUCCESS;

} // end my_topo_regression_test


/*******************************************************************//**
PURPOSE: Glue coincident vertices, then imprint a separating closed curve
         at the shared vertex. An edge loop supersedes a point loop on the
         same face. Two point loops on one face leave one point loop.
***********************************************************************/
static SmStatus my_test_glue_same_face_point_loops
  (SmBoolean bBoundary,       // in : glue onto the sheet corner or an interior point loop
   SmBoolean bKeepNewVertex)  // in : retain the newly created vertex or the original vertex
{
  SmContext sContext;
  SmBrep *pBrep = sm_make_xy_sheet(sContext,20.0);
  NER(pBrep);
  SmObjDelete sCleanup(pBrep);
  pBrep->m_bEditingEnabled = TRUE;
  SmTArray<SmFace*> sFaces;
  pBrep->GetFaces(sFaces);
  SmFace *pFace = sFaces[0];

  SmPoint3d sStart = bBoundary ? SmPoint3d(0,0,0) : SmPoint3d(5,5,0);
  SmLoop *pPointLoop = NULL;
  SmVertex *pOriginalVertex = NULL;
  if(bBoundary)
    {
      SmTArray<SmVertex*> sVertices;
      pBrep->GetVertices(sVertices);
      for(ULONG ii=0; ii<sVertices.GetSize(); ++ii)
        if(sVertices[ii]->GetPoint().DistanceBetween(sStart) < 1.0e-10)
          { pOriginalVertex = sVertices[ii]; break; }
      NER(pOriginalVertex);
    }
  else
    { SER(pBrep->MakeVertexLoop(pFace,sStart,pPointLoop,pOriginalVertex)); }

  SmVertex *pNewVertex = NULL;
  SER(pBrep->MakeVertexLoop(pFace,sStart,pPointLoop,pNewVertex));
  SmVertex *pVertex = bKeepNewVertex ? pNewVertex : pOriginalVertex;
  SER(pBrep->GlueVertices(pVertex,bKeepNewVertex ? pOriginalVertex : pNewVertex));

  // Check the remaining occurrences before the closed-edge insertion uses them.
  SmTArray<SmLoop*> sLoops;
  pFace->GetLoops(sLoops);
  AERN_MSG(sLoops.GetSize() == (bBoundary ? 1u : 2u),SM_ERR,
           _T("GlueVertices left redundant point loops on the face"));
  SmTArray<SmVertexuse*> sVertexuses;
  pVertex->GetVertexuses(sVertexuses);
  AERN_MSG(sVertexuses.GetSize() == 2,SM_ERR,_T("Expected a mated pair of surviving vertexuses"));
  for(ULONG ii=0; ii<sVertexuses.GetSize(); ++ii)
    {
      AERN_MSG(sVertexuses[ii]->GetFaceuse()->GetFace() == pFace &&
               sVertexuses[ii]->IsLoopVertexuse() == !bBoundary,SM_ERR,
               _T("The surviving vertexuse has the wrong face or boundary type"));
    }

  // This cubic encloses 2.25 square units. Its two tangents lie strictly
  // inside the corner sector, so both endpoint classifications are unambiguous.
  SmTArray<SmPoint3d> sPoints;
  sPoints.Add(sStart);
  sPoints.Add(sStart+SmVector3d(4,1,0));
  sPoints.Add(sStart+SmVector3d(1,4,0));
  sPoints.Add(sStart);
  SmTArray<ULONG> sMultiplicities;
  sMultiplicities.Add(4);
  sMultiplicities.Add(4);
  SmTArray<double> sKnots;
  sKnots.Add(0.0);
  sKnots.Add(1.0);
  SmBSplineCurve *pCurve = NULL;
  SER(SmBSplineCurve::CreateCanonical
    (sContext,                     // in : allocation context
     3,                            // in : dimension
     3,                            // in : degree
     sPoints,                      // in : cubic control polygon
     SM_CF_UNSPECIFIED,            // in : general curve form
     sMultiplicities,              // in : clamped ends
     sKnots,                       // in : knot values
     SM_KT_PIECEWISE_BEZIER_KNOTS, // in : single Bezier span
     NULL,                         // in : nonrational curve
     NULL,                         // in : use the natural interval
     pCurve));                     // out: closed 3D curve
  SmEdge *pNewEdge = NULL;
  SmLoop *pNewLoop = NULL;
  SmFace *pNewFace = NULL;
  SER(pBrep->MakeEdgeInFace
    (pFace,                        // in : sheet face
     pVertex,                      // in : start vertex
     pVertex,                      // in : end vertex
     pCurve,                       // in : consumed 3D curve
     NULL,                         // in : derive the UV curve
     pCurve->GetNaturalInterval(), // in : complete cubic
     SM_OT_SAME,                   // in : follow the 3D curve
     pBrep->GetTolerance(),        // in : gap tolerance
     pNewEdge,                     // out: separating edge
     pNewLoop,                     // out: loop on the new face
     pNewFace));                   // out: new face
  AERN_MSG(pNewFace && pNewLoop && pNewEdge && pBrep->GetNumFaces() == 2,SM_ERR,
           _T("The closed cubic should split the sheet into two faces"));
  AERN_MSG(pNewEdge->GetStartVertex() == pVertex && pNewEdge->GetEndVertex() == pVertex,SM_ERR,
           _T("The closed edge should retain the surviving vertex at both ends"));

  pNewEdge->GetFaces(sFaces);
  AERN_MSG(sFaces.GetSize() == 2,SM_ERR,_T("Both trimmed faces should use the new edge"));
  double adAreas[2];
  for(ULONG ii=0; ii<2; ++ii)
    {
      double dVolume;
      SmTArray<SmVector3d> sMoments;
      SER(sFaces[ii]->ComputePreciseProperties
        (SM_OT_SAME,  // in : surface orientation
         1.0e-9,      // in : desired accuracy
         sStart,      // in : integration origin
         400.0,       // in : estimated sheet area
         0.0,         // in : sheet thickness
         adAreas[ii], // out: trimmed face area
         dVolume,     // out: unused volume
         sMoments,    // out: unused moments
         SM_PPF_AREA)); // in : integrate area only
    }
  AERN_MSG(fabs(smos_Min(adAreas[0],adAreas[1])-2.25) < 1.0e-6 &&
           fabs(smos_Max(adAreas[0],adAreas[1])-397.75) < 1.0e-6,SM_ERR,
           _T("The cubic should bound a 2.25-area patch in the 400-area sheet"));

  if(bBoundary && bKeepNewVertex)
    {
      // Two point loops on opposite faces of the cut must both retain the
      // shared vertex. Place them just inside their faces, within glue tolerance.
      SmPoint3d sMid = sStart+SmVector3d(1.875,1.875,0);
      SmVertex *apPoints[2];
      SmLoop *apPointLoops[2];
      for(ULONG ii=0; ii<2; ++ii)
        {
          double dOffset = adAreas[ii] < 200.0 ? -1.0e-8 : 1.0e-8;
          SmPoint3d sPoint = sMid+SmVector3d(dOffset,dOffset,0);
          SER(pBrep->MakeVertexLoop(sFaces[ii],sPoint,apPointLoops[ii],apPoints[ii]));
        }
      SER(pBrep->GlueVertices(apPoints[0],apPoints[1]));
      for(ULONG ii=0; ii<2; ++ii)
        {
          ULONG lIndex;
          sFaces[ii]->GetLoops(sLoops);
          AERN_MSG(sLoops.FindElement(apPointLoops[ii],lIndex),SM_ERR,
                   _T("GlueVertices removed a point loop on a different face"));
          SmVertexuse *pUse = apPointLoops[ii]->GetLoopuse()->GetVertexuse();
          AERN_MSG(pUse && pUse->GetVertex() == apPoints[0],SM_ERR,
                   _T("Both point loops should refer to the surviving vertex"));
        }
    }
  return SM_SUCCESS;
}

static SmStatus my_test_separating_closed_edges()
{
  MYPRINTF(_T("\n********** Entered: my_test_separating_closed_edges"));
  for(ULONG lCase=0; lCase<2; ++lCase)
    {
      SmContext sContext;
      SmBrep *pBrep = lCase == 0 ? sm_make_xy_sheet(sContext,20.0) : new(sContext) SmBrep();
      SmObjDelete sCleanup(pBrep);
      pBrep->m_bEditingEnabled = TRUE;
      if(lCase == 1)
        {
          SmPrimitiveCreation sCreate(pBrep->GetInfiniteRegion());
          SER(sCreate.CreateCone
            (4.0,                  // in : height
             2.0,                  // in : base radius
             2.0,                  // in : top radius
             0.0,                  // in : start angle in degrees
             360.0,                // in : end angle in degrees
             SmAxis2Placement())); // in : placement
        }
      SmTArray<SmFace*> sFaces;
      pBrep->GetFaces(sFaces);
      SmFace *pFace = sFaces[0];
      if(lCase == 1)
        for(ULONG lPoint=0; lPoint<sFaces.GetSize(); ++lPoint)
          if(sFaces[lPoint]->GetSurface()->IsPeriodic(sFaces[lPoint]->GetSurface()->GetNaturalUVDomain(),SM_SP_U))
            { pFace = sFaces[lPoint]; break; }
      SmCurve *pCurve = NULL;
      if(lCase == 0)
        pCurve = new(sContext) SmCircle
          (SmPoint3d(10,10,0), // in : center
           SmVector3d(1,0,0),  // in : first axis
           SmVector3d(0,1,0),  // in : second axis
           SmExtent1d(0,360),  // in : angular interval in degrees
           2.0,                // in : radius
           3,                  // in : dimension
           &sContext);         // in : allocation context
      else
        {
          SmExtent2d sDomain = pFace->GetSurface()->GetNaturalUVDomain();
          double dV = (sDomain.GetMin().y+sDomain.GetMax().y)*0.5;
          SmLine sUV
            (SmPoint2d(sDomain.GetMin().x,dV), // in : start point
             SmPoint2d(sDomain.GetMax().x,dV), // in : end point
             2,                                // in : dimension
             &sContext);                       // in : allocation context
          pCurve = new(sContext) SmCrvOnSurf
            (sUV,                  // in : defining UV curve
             *pFace->GetSurface(), // in : base surface
             NULL,                 // in : natural surface domain
             2,                    // in : copy and own both inputs
             &sContext);           // in : allocation context
        }
      SmObjDelete sCurveCleanup(pCurve);
      SmCurveClassification sClass
        (pCurve,                       // in : defining curve
         pCurve->GetNaturalInterval(), // in : curve interval
         NULL,                         // in : no associated UV trim
         pBrep->GetTolerance(),        // in : source zone tolerance
         0,                            // in : no borrowed data capacity
         NULL,                         // in : no borrowed data
         FALSE,                        // in : keep curve ownership with caller
         TRUE,                         // in : curve is current
         pFace->GetSurface());         // in : base surface
      SER(pFace->CurveOnClassify
        (TRUE,   // in : classify nonintersecting curve points
         sClass, // i/o: curve classification
         FALSE,  // in : use standard intersection tolerance
         TRUE,   // in : check 3D intersection distances
         NULL,   // out: curve modification flag not needed
         TRUE)); // in : allow UV classification fallback
      SmTArray<SmFace*> sNewFaces;
      SmTArray<SmEdge*> sNewEdges;
      SmTArray<SmVertex*> sNewVertices;
      SER(sClass.MergeIntervals
        (&sNewFaces,    // out: new faces
         &sNewEdges,    // out: new edges
         &sNewVertices, // out: new vertices
         pFace));       // in : original face
      if(sNewFaces.GetSize() != 1 || pBrep->GetNumFaces() != sFaces.GetSize()+1) { return SM_ERR; }
      SmAssertArray sPointers,sValid;
      if(pBrep->ValidatePointers(&sPointers,SM_LEVEL_2,NULL) != SM_SUCCESS || sPointers.GetSize()
         || !pBrep->AssertValid(&sValid,SM_LEVEL_2,SM_WALK) || sValid.GetSize()) { return SM_ERR; }
    }
  MYPRINTF(_T("\nSeparating closed edges: plane and cylinder passed"));
  return SM_SUCCESS;
}


// NURB uv box of the half-cylinder (radius dR about z, angles 0..180 from +x)
// between dZ0 and dZ1. Corners are dropped with the face midpoint as the guess
// so a corner on the seam stays on the face's side of it.
static SmExtent2d sm_coaxial_face_uv_box
  (SmSurface * pSurf,
   double      dR,
   double      dZ0,
   double      dZ1)
{
  SmExtent2d sBox ;
  SmExtent2d sDom = pSurf->GetNaturalUVDomain() ;
  SmBoolean bOk = FALSE ;
  SmBoolean bMulti = FALSE ;
  double dGap = 0.0 ;
  SmPoint2d sMid, sUV ;
  pSurf->DropPoint(SmPoint3d(0.0, dR, 0.5 * (dZ0 + dZ1)), sDom, NULL, bOk, sMid, dGap, bMulti) ;
  const double daX[2] = { dR, -dR } ;
  const double daZ[2] = { dZ0, dZ1 } ;
  for(int ii=0; ii<2; ii++)
    {
      for(int jj=0; jj<2; jj++)
        {
          pSurf->DropPoint(SmPoint3d(daX[ii], 0.0, daZ[jj]), sDom, &sMid, bOk, sUV, dGap, bMulti) ;
          sBox.AddPoint2d(sUV) ;
        }
    }
  return sBox ;
}

static SmBrep * sm_combine_protoedge_box(const SmContext & crCtx, double dX, double dY, double dZ)
{
  SmBrep * pBrep = new(crCtx) SmBrep() ;
  SmPrimitiveCreation sPC(pBrep->GetInfiniteRegion()) ;
  SmAxis2Placement sFrame(SmPoint3d(dX, dY, dZ), SmVector3d(1.0, 0.0, 0.0), SmVector3d(0.0, 1.0, 0.0)) ;
  if(sPC.CreateBox(10.0, 10.0, 10.0, sFrame) != SM_SUCCESS)
    {
      delete pBrep ;
      return NULL ;
    }
  return pBrep ;
}

static SmEdgeDefinition * sm_combine_protoedge_ed(const SmContext & crCtx, SmProtoTopologyManager * pMgr,
                                                  SmProtoEdge * pPE, SmFace * pF1, SmFace * pF2)
{
  SmLine * pLine = new(crCtx) SmLine(SmPoint3d(0.0, 0.0, 10.0), SmPoint3d(10.0, 0.0, 10.0), 3, &crCtx) ;
  SmExtent1d sIvl = pLine->GetNaturalInterval() ;
  SmEdgeDefinition * pED = new(pMgr) SmEdgeDefinition(pLine, sIvl, pF1, pF2, 1.0e-6, NULL, NULL, pPE) ;
  pPE->AddEdgeDefinition(pED) ;
  return pED ;
}

static SmBoolean sm_combine_protoedge_pf_lists(SmProtoFace * pPF, SmProtoEdge * pPE)
{
  ULONG lIdx ;
  return pPF->GetCoincProtoEdges()->FindElement(pPE, lIdx) ;
}

/*******************************************************************//**
PURPOSE: CombineProtoEdge moves every EdgeDefinition and the coincident ProtoFace.

NOTES: Two ProtoEdges share the line (0,0,10)-(10,0,10). PE1 has one EdgeDefinition
       and PE2 has three, from different face pairs. A ProtoFace lists PE2 only.
       The range branch then combines, removes, and deletes PE2. Same-source overlaps
       never reach that branch, so this builds the proto topology directly.
***********************************************************************/
static SmStatus my_test_combine_protoedge()
{
  SmContext sCtx ;
  SmBrep * pA = sm_combine_protoedge_box(sCtx, 0.0, 0.0, 0.0) ;
  SmObjDelete sCleanA(pA) ;
  SmBrep * pB = sm_combine_protoedge_box(sCtx, 0.0, -5.0, 0.0) ;
  SmObjDelete sCleanB(pB) ;
  NER(pA) ;
  NER(pB) ;
  SmTArray<SmFace*> sFA ;
  SmTArray<SmFace*> sFB ;
  pA->GetFaces(sFA) ;
  pB->GetFaces(sFB) ;
  if(sFA.GetSize() < 3 || sFB.GetSize() < 3)
    { return SM_ERR ; }

  SmTopologyIntersector sTI(sCtx, pA, pB, 1.0e-6, 0.1) ;
  SmProtoTopologyManager * pMgr = new(pA) SmProtoTopologyManager(pA, pB, &sTI, 1.0e-3, 1.0e-6) ;
  SmObjDelete sCleanMgr(pMgr) ;

  SmProtoVertex * pPV0 = new(pMgr) SmProtoVertex(SmPoint3d(0.0, 0.0, 10.0), 1.0e-6, pMgr) ;
  SmProtoVertex * pPV1 = new(pMgr) SmProtoVertex(SmPoint3d(10.0, 0.0, 10.0), 1.0e-6, pMgr) ;
  pMgr->AddProtoVertex(pPV0) ;
  pMgr->AddProtoVertex(pPV1) ;

  SmExtent1d sIvl(0.0, 1.0) ;
  SmProtoEdge * pPE1 = new(pMgr) SmProtoEdge(pPV0, pPV1, sIvl, pMgr) ;
  SmProtoEdge * pPE2 = new(pMgr) SmProtoEdge(pPV0, pPV1, sIvl, pMgr) ;
  pMgr->AddProtoEdge(pPE1) ;
  pMgr->AddProtoEdge(pPE2) ;
  pPV0->AddProtoEdge(pPE1) ;
  pPV1->AddProtoEdge(pPE1) ;
  pPV0->AddProtoEdge(pPE2) ;
  pPV1->AddProtoEdge(pPE2) ;

  sm_combine_protoedge_ed(sCtx, pMgr, pPE1, sFA[0], sFB[0]) ;
  SmEdgeDefinition * apED2[3] ;
  apED2[0] = sm_combine_protoedge_ed(sCtx, pMgr, pPE2, sFA[1], sFB[0]) ;
  apED2[1] = sm_combine_protoedge_ed(sCtx, pMgr, pPE2, sFA[0], sFB[1]) ;
  apED2[2] = sm_combine_protoedge_ed(sCtx, pMgr, pPE2, sFA[1], sFB[1]) ;

  SmTArray<SmProtoEdge*> sNoPEs ;
  SmProtoFace * pPF = new(pMgr) SmProtoFace(sFA[2], sFB[2], sNoPEs, pMgr) ;
  pMgr->AddProtoFace(pPF) ;
  pPF->RelateCoincidentPF(pPE2) ;

  pPE1->CombineProtoEdge(pPE2) ;

  if(pPE1->GetNumEdgeDefinitions() != 4 || pPE2->GetNumEdgeDefinitions() != 0)
    { return SM_ERR ; }
  for(int ii=0; ii<3; ii++)
    {
      if(apED2[ii]->GetProtoEdge() != pPE1)
        { return SM_ERR ; }
    }
  if(   !sm_combine_protoedge_pf_lists(pPF, pPE1)
     || sm_combine_protoedge_pf_lists(pPF, pPE2)
     || pPE1->GetCoincProtoFaces()->GetSize() != 1)
    { return SM_ERR ; }

  SmProtoEdge * pDeleted = pPE2 ;
  pMgr->RemoveProtoEdge(pPE2) ;
  delete pPE2 ;
  pPE2 = NULL ;
  if(sm_combine_protoedge_pf_lists(pPF, pDeleted))
    { return SM_ERR ; }

  SmTArray<SmEdgeDefinition *> & rEDs = pPE1->GetEdgeDefinitions() ;
  for(ULONG ii=0; ii<rEDs.GetSize(); ii++)
    { rEDs[ii]->Destruct() ; }

  MYPRINTF(_T("\nOKAY: CombineProtoEdge keeps every EdgeDefinition and the ProtoFace link")) ;
  return SM_SUCCESS ;
}

// Counts the lines made and deleted, copies included, and fails the Nth evaluation or copy of any of
// them, noting whether an edge already owned the failing line.
struct SmLineTally
{
  ULONG lMade = 0, lDeleted = 0, lCalls = 0, lFailAt = 0, lFailedOwned = 0;
  SmBoolean Fail(const SmCurve * cpLine)
    {
      if (++lCalls != lFailAt) { return FALSE; }
      if (cpLine->GetOwner()) { lFailedOwned++; }
      return TRUE;
    }
};

class SmTalliedLine : public SmLine
{
public:
  SmTalliedLine(const SmPoint3d & crStart, const SmPoint3d & crEnd, const SmContext & crContext, SmLineTally * pTally, ULONG lDim = 3)
    : SmLine(crStart, crEnd, lDim, &crContext), m_pTally(pTally)
    {
      m_pTally->lMade++;
    }
  SmTalliedLine(const SmTalliedLine & crOther) : SmLine(crOther), m_pTally(crOther.m_pTally)
    {
      m_pTally->lMade++;
    }
  ~SmTalliedLine() override
    {
      m_pTally->lDeleted++;
    }
  using SmLine::Copy;
  SmStatus Copy(const SmContext & crContext, SmCurve *& rpNewCurve) const override
    {
      rpNewCurve = m_pTally->Fail(this) ? NULL : new (crContext) SmTalliedLine(*this);
      return rpNewCurve ? SM_SUCCESS : SM_ERR;
    }
  SmStatus EvaluatePoint(double dParameter, SmPoint3d & rPoint) const override
    { return m_pTally->Fail(this) ? SM_ERR : SmLine::EvaluatePoint(dParameter, rPoint); }
private:
  SmLineTally * m_pTally;
};

static SmFace * sm_top_face(SmBrep * pBrep)
{
  SmTArray<SmFace*> sFaces;
  pBrep->GetFaces(sFaces);
  for (ULONG ii = 0; ii < sFaces.GetSize(); ii++)
    {
      SmExtent3d sBox;
      if (sFaces[ii]->CalculateBoundingBox(sBox, TRUE) == SM_SUCCESS && sBox.GetMin().z > 10.0 - 1.0e-6)
        { return sFaces[ii]; }
    }
  return NULL;
}

/*******************************************************************//**
PURPOSE: Merging a curve into a face frees every copy no edge took, whichever
  evaluation or copy fails.
***********************************************************************/
static SmStatus my_test_merge_curve_frees_unadopted_copies()
{
  SmLineTally sTotals;
  for (ULONG lFailAt = 0; lFailAt == 0 || lFailAt <= sTotals.lCalls; lFailAt++)  // run 0 counts the evaluations
    {
      SmContext sCtx;
      SmLineTally sTally;
      sTally.lFailAt = lFailAt;
      SmBrep * pBrep = sm_combine_protoedge_box(sCtx, 0.0, 0.0, 0.0);
      NER(pBrep);
      pBrep->m_bEditingEnabled = TRUE;
      SmFace * pTop = sm_top_face(pBrep);
      NER(pTop);
      SmPlane * pPlane = SM_CAST_PTR(SmPlane, pTop->GetSurface());
      NER(pPlane);
      SmPoint2d sUV0, sUV1;
      pPlane->ProjectPointToUVDomain(SmPoint3d(2,5,10), sUV0);
      pPlane->ProjectPointToUVDomain(SmPoint3d(8,5,10), sUV1);
      SmTArray<SmCurve*> sCurves, sUVCurves;
      sCurves.Add(new (sCtx) SmTalliedLine(SmPoint3d(2,5,10), SmPoint3d(8,5,10), sCtx, &sTally));
      sUVCurves.Add(new (sCtx) SmTalliedLine(SmPoint3d(sUV0.x,sUV0.y,0), SmPoint3d(sUV1.x,sUV1.y,0), sCtx, &sTally, 2));
      SmTArray<SmFace*> sNewFaces;
      SmTArray<SmEdge*> sNewEdges;
      SmStatus eStat = pBrep->MergeCurvesOnSurface(*pPlane, SM_ZONE_TOL_3D, sCurves, &sUVCurves, sNewFaces, sNewEdges);
      delete sCurves[0];
      delete sUVCurves[0];
      delete pBrep;
      if (lFailAt == 0)
        {
          SER(eStat);
          sTotals.lCalls = sTally.lCalls;
        }
      if (sTally.lMade != sTally.lDeleted)
        {
          MSG(_T("curve copy leaked or deleted twice"));
          return SM_ERR;
        }
    }

  MYPRINTF(_T("\nOKAY: merging a curve frees the copies no edge took, on every failure"));
  return SM_SUCCESS;
}

/*******************************************************************//**
PURPOSE: When imprinting an EdgeDefinition fails, the curves an edge took stay on
  it and the others are freed, whichever evaluation or copy fails, including
  after Brep1's edge has taken the curve.
***********************************************************************/
static SmStatus my_test_imprint_failure_keeps_adopted_curves()
{
  SmLineTally sTotals;
  for (ULONG lFailAt = 0; lFailAt == 0 || lFailAt <= sTotals.lCalls; lFailAt++)  // run 0 counts the evaluations
    {
      SmContext sCtx;
      SmLineTally sTally;
      sTally.lFailAt = lFailAt;
      {
        SmBrep * pA = sm_combine_protoedge_box(sCtx, 0.0, 0.0, 0.0);
        SmObjDelete sCleanA(pA);
        SmBrep * pB = sm_combine_protoedge_box(sCtx, 0.0, -5.0, 0.0);
        SmObjDelete sCleanB(pB);
        NER(pA);
        NER(pB);
        SmFace * pTopA = sm_top_face(pA);
        SmFace * pTopB = sm_top_face(pB);
        NER(pTopA);
        NER(pTopB);

        // a line in both top faces
        SmTemporaryChangeValue<SmBoolean> sEditA(pA->m_bEditingEnabled, TRUE);
        SmTemporaryChangeValue<SmBoolean> sEditB(pB->m_bEditingEnabled, TRUE);
        SmTopologyIntersector sTI(sCtx, pA, pB, 1.0e-6, 0.1);
        SmProtoTopologyManager * pMgr = new(pA) SmProtoTopologyManager(pA, pB, &sTI, 1.0e-3, 1.0e-6);
        SmObjDelete sCleanMgr(pMgr);
        SmProtoVertex * apPV[2];
        for (ULONG ii = 0; ii < 2; ii++)
          {
            SmPoint3d sPos(ii ? 8 : 2, 2, 10);
            apPV[ii] = new(pMgr) SmProtoVertex(sPos, 1.0e-6, pMgr);
            pMgr->AddProtoVertex(apPV[ii]);
            SmVertexDefinition * pVD = NULL;
            SER(apPV[ii]->AddVertexDefinition(pTopA, pTopB, sPos, pVD));
            SmLoop * pLoop = NULL;
            SmVertex * pV1 = NULL;
            SmVertex * pV2 = NULL;
            SER(pA->MakeVertexLoop(pTopA, sPos, pLoop, pV1));
            SER(pB->MakeVertexLoop(pTopB, sPos, pLoop, pV2));
            pVD->SetFinalVertex(1, pV1);
            pVD->SetFinalVertex(2, pV2);
          }
        SmProtoVertex * pPV0 = apPV[0], * pPV1 = apPV[1];
        SmTalliedLine * pLine = new (sCtx) SmTalliedLine(SmPoint3d(2,2,10), SmPoint3d(8,2,10), sCtx, &sTally);
        SmExtent1d sIvl = pLine->GetNaturalInterval();
        SmProtoEdge * pPE = new(pMgr) SmProtoEdge(pPV0, pPV1, sIvl, pMgr);
        pMgr->AddProtoEdge(pPE);
        pPV0->AddProtoEdge(pPE);
        pPV1->AddProtoEdge(pPE);
        SmEdgeDefinition * pED = new(pMgr) SmEdgeDefinition(pLine, sIvl, pTopA, pTopB, 1.0e-6, NULL, NULL, pPE);
        pPE->AddEdgeDefinition(pED);

        SmStatus eStat = pED->Imprint();
        if (eStat != SM_SUCCESS) { pED->Destruct(); }  // as the callers do
        if (lFailAt == 0)
          {
            SER(eStat);
            sTotals.lCalls = sTally.lCalls;
          }
      } // deletes the manager and both Breps, and the curves their edges took
      if (sTally.lMade != sTally.lDeleted)
        {
          MSG(_T("curve leaked or deleted twice"));
          return SM_ERR;
        }
      sTotals.lFailedOwned += sTally.lFailedOwned;
    }
  if (sTotals.lFailedOwned == 0)
    {
      MSG(_T("no failure after Brep1's edge took the curve"));
      return SM_ERR;
    }

  MYPRINTF(_T("\nOKAY: a failed imprint keeps adopted curves and frees the rest, on every failure"));
  return SM_SUCCESS;
}

static SmBoolean sm_box_near(const SmExtent3d & crBox, const SmPoint3d & crMin, const SmPoint3d & crMax)
{
  return    crBox.GetMin().DistanceBetween(crMin) < 1.0e-6
         && crBox.GetMax().DistanceBetween(crMax) < 1.0e-6 ;
}

static SmBoolean sm_overlap_pf_lists_live(SmProtoTopologyManager * pMgr, SmProtoFace * pPF)
{
  SmTArray<SmProtoEdge*> * pCoinPEs = pPF->GetCoincProtoEdges() ;
  for(ULONG ii=0; ii<pCoinPEs->GetSize(); ii++)
    {
      ULONG lIdx ;
      if(!pMgr->GetProtoEdges().FindElement((*pCoinPEs)[ii], lIdx))
        { return FALSE ; }
    }
  return TRUE ;
}

/*******************************************************************//**
PURPOSE: ResolveOverlappingProtoEdges refreshes every ProtoFace that lists
         a ProtoEdge of an overlapping group.

NOTES: Three overlapping ProtoEdges lie on the edge (0,0,10)-(10,0,10) of box A,
       which lies in the top face of box B. Both faces of that edge get a ProtoFace
       listing the group. The group is deleted and replaced by a ProtoEdge from the
       edge/face classification; both ProtoFaces must then list only live ProtoEdges.
       The check compares pointers only, so a stale entry never gets dereferenced.
***********************************************************************/
static SmStatus my_test_overlap_group_on_two_protofaces()
{
  SmContext sCtx ;
  SmBrep * pA = sm_combine_protoedge_box(sCtx, 0.0, 0.0, 0.0) ;
  SmObjDelete sCleanA(pA) ;
  SmBrep * pB = sm_combine_protoedge_box(sCtx, 0.0, -5.0, 0.0) ;
  SmObjDelete sCleanB(pB) ;
  NER(pA) ;
  NER(pB) ;

  SmEdge * pEdgeA = NULL ;
  SmTArray<SmEdge*> sEA ;
  pA->GetEdges(sEA) ;
  for(ULONG ii=0; ii<sEA.GetSize(); ii++)
    {
      SmExtent3d sBox ;
      sEA[ii]->CalculateTightBoundingBox(&sBox) ;
      if(sm_box_near(sBox, SmPoint3d(0.0, 0.0, 10.0), SmPoint3d(10.0, 0.0, 10.0)))
        { pEdgeA = sEA[ii] ; }
    }
  SmFace * pTopB = NULL ;
  SmTArray<SmFace*> sFB ;
  pB->GetFaces(sFB) ;
  for(ULONG ii=0; ii<sFB.GetSize(); ii++)
    {
      SmExtent3d sBox ;
      sFB[ii]->CalculateTightBoundingBox(sBox) ;
      if(sm_box_near(sBox, SmPoint3d(0.0, -5.0, 10.0), SmPoint3d(10.0, 5.0, 10.0)))
        { pTopB = sFB[ii] ; }
    }
  NER(pEdgeA) ;
  NER(pTopB) ;
  SmTArray<SmFace*> sEdgeFaces ;
  pEdgeA->GetFaces(sEdgeFaces) ;
  if(sEdgeFaces.GetSize() != 2)
    { return SM_ERR ; }

  SmTopologyIntersector sTI(sCtx, pA, pB, 1.0e-6, 0.1) ;
  SmProtoTopologyManager * pMgr = new(pA) SmProtoTopologyManager(pA, pB, &sTI, 1.0e-3, 1.0e-6) ;
  SmObjDelete sCleanMgr(pMgr) ;

  // overlapping spans along x: [0,10], [0,6], [4,10]
  const double daStart[3] = { 0.0, 0.0,  4.0 } ;
  const double daEnd  [3] = { 10.0, 6.0, 10.0 } ;
  SmProtoEdge * apPE[3] ;
  for(int ii=0; ii<3; ii++)
    {
      SmPoint3d sP0(daStart[ii], 0.0, 10.0) ;
      SmPoint3d sP1(daEnd[ii],   0.0, 10.0) ;
      SmProtoVertex * pPV0 = new(pMgr) SmProtoVertex(sP0, 1.0e-6, pMgr) ;
      SmProtoVertex * pPV1 = new(pMgr) SmProtoVertex(sP1, 1.0e-6, pMgr) ;
      pMgr->AddProtoVertex(pPV0) ;
      pMgr->AddProtoVertex(pPV1) ;

      SmLine * pLine = new(sCtx) SmLine(sP0, sP1, 3, &sCtx) ;
      SmExtent1d sIvl = pLine->GetNaturalInterval() ;
      apPE[ii] = new(pMgr) SmProtoEdge(pPV0, pPV1, sIvl, pMgr) ;
      pMgr->AddProtoEdge(apPE[ii]) ;
      pPV0->AddProtoEdge(apPE[ii]) ;
      pPV1->AddProtoEdge(apPE[ii]) ;
      SmEdgeDefinition * pED = new(pMgr) SmEdgeDefinition(pLine, sIvl, pEdgeA, pTopB, 1.0e-6, NULL, NULL, apPE[ii]) ;
      apPE[ii]->AddEdgeDefinition(pED) ;
    }
  for(int ii=0; ii<3; ii++)
    {
      for(int jj=0; jj<3; jj++)
        {
          if(ii != jj)
            { apPE[ii]->AddOverlappingPE(apPE[jj]) ; }
        }
    }

  SmTArray<SmProtoEdge*> sNoPEs ;
  SmProtoFace * apPF[2] ;
  for(int ii=0; ii<2; ii++)
    {
      apPF[ii] = new(pMgr) SmProtoFace(sEdgeFaces[ii], pTopB, sNoPEs, pMgr) ;
      pMgr->AddProtoFace(apPF[ii]) ;
      for(int jj=0; jj<3; jj++)
        { apPF[ii]->RelateCoincidentPF(apPE[jj]) ; }
    }

  SER(pMgr->ResolveOverlappingProtoEdges()) ;

  for(int ii=0; ii<2; ii++)
    {
      if(!sm_overlap_pf_lists_live(pMgr, apPF[ii]))
        {
          MYPRINTF(_T("\nERROR: ResolveOverlappingProtoEdges left a deleted ProtoEdge on a ProtoFace")) ;
          return SM_ERR ;
        }
    }
  SmTArray<SmProtoEdge*> * pCoin0 = apPF[0]->GetCoincProtoEdges() ;
  SmTArray<SmProtoEdge*> * pCoin1 = apPF[1]->GetCoincProtoEdges() ;
  if(pCoin0->GetSize() == 0 || pCoin0->GetSize() != pCoin1->GetSize())
    { return SM_ERR ; }
  for(ULONG ii=0; ii<pCoin0->GetSize(); ii++)
    {
      ULONG lIdx ;
      if(!pCoin1->FindElement((*pCoin0)[ii], lIdx))
        { return SM_ERR ; }
    }

  SmTArray<SmProtoEdge*> & rPEs = pMgr->GetProtoEdges() ;
  for(ULONG ii=0; ii<rPEs.GetSize(); ii++)
    {
      SmTArray<SmEdgeDefinition *> & rEDs = rPEs[ii]->GetEdgeDefinitions() ;
      for(ULONG jj=0; jj<rEDs.GetSize(); jj++)
        { rEDs[jj]->Destruct() ; }
    }

  MYPRINTF(_T("\nOKAY: ResolveOverlappingProtoEdges refreshes every ProtoFace of an overlapping group")) ;
  return SM_SUCCESS ;
}

static SmStatus my_test_coaxial_cylinder_merge()
{
  // Two faces on one cylinder (r = 50 about z), both over 0..180 deg from +x:
  //   A  z in [-10, 10] on a 360 deg cylinder, seam at +x, height -20..20
  //   B  z in [ 10, 13] on a second cylinder, per variant
  // RemoveTopologicalEdgesAndVertices must leave one valid face. Variants 2 and 3
  // put B's seam away from A's; covering the other surface's natural domain fails
  // there, covering the other face's uv box does not.
  const double dR = 50.0 ;
  const SmVector3d sZ(0.0, 0.0, 1.0) ;
  struct Variant
    {
      SmVector3d sSeam ;
      double dStart ;
      double dEnd ;
      double dZ0 ;
      double dZ1 ;
    } ;
  const Variant aVariant[4] =
    {
      { SmVector3d( 1.0,  0.0, 0.0),   0.0, 180.0,   10.0,  13.0 },
      { SmVector3d( 0.0, -1.0, 0.0),   0.0, 356.0, -100.0, 100.0 },
      { SmVector3d( 0.0, -1.0, 0.0),   0.0, 360.0, -100.0, 100.0 },
      { SmVector3d( 1.0,  0.0, 0.0),   0.0, 360.0, -100.0, 100.0 }
    } ;

  for(int iVariant=0; iVariant<4; iVariant++)
    {
      const Variant & crV = aVariant[iVariant] ;
      SmContext sContext ;
      SmVector3d sXA(1.0, 0.0, 0.0) ;
      SmVector3d sYA = sZ * sXA ;
      SmCylinder * pA = new(sContext) SmCylinder(SmPoint3d(0.0, 0.0, -20.0), sXA, sYA, dR,
                                                0.0, 360.0, 40.0, FALSE, FALSE, FALSE, &sContext) ;
      SmVector3d sXB = crV.sSeam ;
      SmVector3d sYB = sZ * sXB ;
      SmCylinder * pB = new(sContext) SmCylinder(SmPoint3d(0.0, 0.0, crV.dZ0), sXB, sYB, dR,
                                                crV.dStart, crV.dEnd, crV.dZ1 - crV.dZ0,
                                                FALSE, FALSE, FALSE, &sContext) ;
      NER(pA) ;
      NER(pB) ;

      SmBrep * pBrep = new(sContext) SmBrep() ;
      SmObjDelete sClean(pBrep) ;
      pBrep->m_bEditingEnabled = TRUE ;
      SmFace * pFaceA = NULL ;
      SmFace * pFaceB = NULL ;
      SmExtent2d sBoxA = sm_coaxial_face_uv_box(pA, dR, -10.0, 10.0) ;
      SmExtent2d sBoxB = sm_coaxial_face_uv_box(pB, dR, 10.0, 13.0) ;
      SER(pBrep->CreateFaceFromSurface(pA, sBoxA, pFaceA)) ;
      SER(pBrep->CreateFaceFromSurface(pB, sBoxB, pFaceB)) ;
      SER(pBrep->StitchAndOrient()) ;

      SmTArray<SmFace*> sFaces ;
      pBrep->GetFaces(sFaces) ;
      if(sFaces.GetSize() != 2)
        { return SM_ERR ; }

      SER(pBrep->RemoveTopologicalEdgesAndVertices()) ;
      pBrep->GetFaces(sFaces) ;
      SmAssertArray sAsserts ;
      SmBoolean bValid = pBrep->AssertValid(&sAsserts, SM_LEVEL_2, SM_WALK, NULL) ;
      if(sFaces.GetSize() != 1 || !bValid || sAsserts.GetSize() != 0)
        { return SM_ERR ; }

      SmTArray<SmVertex*> sVertices ;
      pBrep->GetVertices(sVertices) ;
      SmExtent3d sBox ;
      for(ULONG ii=0; ii<sVertices.GetSize(); ii++)
        { sBox.AddPoint3d(sVertices[ii]->GetPoint()) ; }
      if(sVertices.GetSize() != 4)
        { return SM_ERR ; }
      if(   smos_Fabs(sBox.GetMin().x + 50.0) > 1.0e-4
         || smos_Fabs(sBox.GetMax().x - 50.0) > 1.0e-4
         || smos_Fabs(sBox.GetMin().y) > 1.0e-4
         || smos_Fabs(sBox.GetMax().y) > 1.0e-4
         || smos_Fabs(sBox.GetMin().z + 10.0) > 1.0e-4
         || smos_Fabs(sBox.GetMax().z - 13.0) > 1.0e-4)
        { return SM_ERR ; }
    }

  MYPRINTF(_T("\nOKAY: coaxial cylinder faces merge across different seams")) ;
  return SM_SUCCESS ;
}

/*******************************************************************//**
PURPOSE: Keep the mapped face domain through successive coaxial merges.

NOTES: Each surface is much larger than its face. Test both insertion orders
       and broad input domains, which require the trim-derived fallback.
***********************************************************************/
static SmStatus my_test_coaxial_merge_domain()
{
  for(int iReverse=0; iReverse<2; iReverse++)
    {
      for(int iBroad=0; iBroad<2; iBroad++)
        {
          SmContext sContext;
          SmBrep *pBrep = new(sContext) SmBrep();
          SmObjDelete sClean(pBrep);
          pBrep->m_bEditingEnabled = TRUE;
          for(int ii=0; ii<3; ii++)
            {
              int iFace = iReverse ? 2-ii : ii;
              SmVector3d sX = iFace == 1 ? SmVector3d(0.0,-1.0,0.0) : SmVector3d(1.0,0.0,0.0);
              SmVector3d sY = SmVector3d(0.0,0.0,1.0) * sX;
              SmCylinder *pSurface = new(sContext) SmCylinder(SmPoint3d(0.0,0.0,-100.0),
                  sX, sY, 50.0, 0.0, 360.0, 200.0, FALSE, FALSE, FALSE, &sContext);
              SmExtent2d sFaceDomain = sm_coaxial_face_uv_box(pSurface, 50.0, iFace, iFace+1.0);
              SmFace *pFace = NULL;
              SER(pBrep->CreateFaceFromSurface(pSurface, sFaceDomain, pFace));
              if(iBroad)
                { pFace->SetUVDomain(pSurface->GetNaturalUVDomain()); }
            }
          SER(pBrep->StitchAndOrient());

          // The second pass must not change the result or lose the saved bounds.
          for(int iPass=0; iPass<2; iPass++)
            {
              SER(pBrep->RemoveTopologicalEdgesAndVertices());
              SmTArray<SmFace*> sFaces;
              pBrep->GetFaces(sFaces);
              if(sFaces.GetSize() != 1)
                { return SM_ERR; }
              SmFace *pFace = sFaces[0];
              SmExtent2d sDomain = pFace->GetUVDomain();
              SmExtent2d sSTEPDomain;
              SER(pFace->GetSurface()->ConvertDomainFromNURBSToSTEP(sDomain, sSTEPDomain));
              // Expected angular width is 180 degrees and height is 3; allow
              // the existing coverage sampler's conservative expansion.
              if(sSTEPDomain.GetSize().x > 200.0 || sSTEPDomain.GetSize().y > 4.0)
                { return SM_ERR; }
              SmExtent2d sTrimDomain;
              SER(pFace->CalculateUVDomainFromUVTrimCurves(sTrimDomain, TRUE));
              if(!sTrimDomain.IsContainedBy(sDomain, 1.0e-7))
                { return SM_ERR; }
              SmAssertArray sAsserts;
              if(!pBrep->AssertValid(&sAsserts, SM_LEVEL_2, SM_WALK, NULL) || sAsserts.GetSize() != 0)
                { return SM_ERR; }
            }
        }
    }
  MYPRINTF(_T("\nOKAY: coaxial merges retain mapped face domains and refine broad inputs"));
  return SM_SUCCESS;
}

/*******************************************************************//**
PURPOSE: Preserve full-surface coverage and support optional domain subsets.
***********************************************************************/
static SmStatus my_test_surface_cover_domains()
{
  SmContext sContext;
  // Keep the legacy four-argument call: coincident planes cover, offset ones do not.
  for(int iCase=0; iCase<2; iCase++)
    {
      SmPlane sFirst(SmPoint3d(0,0,0), SmVector3d(1,0,0), SmVector3d(0,1,0),
                     SmVector2d(1,1), SmExtent2d(0,0,1,1), &sContext);
      SmPlane sOther(SmPoint3d(0,0,iCase), SmVector3d(1,0,0), SmVector3d(0,1,0),
                     SmVector2d(1,1), SmExtent2d(0,0,2,2), &sContext);
      SmSurface *pCover = NULL;
      double dMaxDist;
      SER(sFirst.CoverOtherCoincidentSurface(&sOther, 1.0e-7, dMaxDist, pCover));
      if(iCase == 0 ? (pCover != &sFirst || dMaxDist > 1.0e-7) : pCover != NULL)
        { return SM_ERR; }
    }
  // Full domains cross the other cylinder's seam; their face subsets do not.
  SmCylinder *pFirst = new(sContext) SmCylinder(SmPoint3d(0,0,-100), SmVector3d(1,0,0), SmVector3d(0,1,0),
                    50, 0, 360, 200, FALSE, FALSE, FALSE, &sContext);
  SmCylinder *pOther = new(sContext) SmCylinder(SmPoint3d(0,0,-100), SmVector3d(0,-1,0), SmVector3d(1,0,0),
                    50, 0, 360, 200, FALSE, FALSE, FALSE, &sContext);
  SmObjDelete sCleanFirst(pFirst), sCleanOther(pOther);
  SmSurface *pCover = NULL;
  double dMaxDist;
  SER(pFirst->CoverOtherCoincidentSurface(pOther, 1.0e-7, dMaxDist, pCover));
  if(pCover != NULL)
    { return SM_ERR; }
  SmExtent2d sFirstDomain = sm_coaxial_face_uv_box(pFirst, 50, -10, 10);
  SmExtent2d sOtherDomain = sm_coaxial_face_uv_box(pOther, 50, 10, 13);
  // Domain-limited coverage must also work without requesting the merged output.
  SER(pFirst->CoverOtherCoincidentSurface(pOther, 1.0e-7, dMaxDist, pCover,
                                        &sFirstDomain, &sOtherDomain));
  if(pCover != pFirst || dMaxDist > 1.0e-7)
    { return SM_ERR; }
  MYPRINTF(_T("\nOKAY: shared surface coverage supports natural domains and optional subsets"));
  return SM_SUCCESS;
}

/*******************************************************************//**
PURPOSE: Exercise end-tolerance and UV-interval repairs in ValidateGeometry.
***********************************************************************/
static SmStatus my_test_edge_geometry_repairs()
{
  // Observe the interval handed to the real distance routine. A straight trim
  // can still measure zero distance with stale bounds, so that numeric result
  // alone does not prove ValidateGeometry used the repaired interval.
  class IntervalCheckingCurve : public SmBSplineCurve
  {
  public:
    mutable ULONG m_lChecks = 0;
    mutable SmBoolean m_bIntervalsMatch = TRUE;
    IntervalCheckingCurve(const SmBSplineCurve &crCurve) : SmBSplineCurve(crCurve) {}
    SmStatus CurveMaxDistanceBetween(const SmExtent1d &crInterval, const SmCurve &crOther,
        double dOtherStart, double dOtherEnd, ULONG lNumSamples, double *pOptMaxDistance,
        double &rMaxDistance, double *pOptCurveT, double *pOptOtherT,
        SmBoolean *pOptIncorrectDir) const override
    {
      m_lChecks++;
      SmExtent1d sOtherInterval = crOther.GetNaturalInterval();
      m_bIntervalsMatch = m_bIntervalsMatch
          && SM_ARE_SAME(dOtherStart, sOtherInterval.GetMin())
          && SM_ARE_SAME(dOtherEnd, sOtherInterval.GetMax());
      return SmBSplineCurve::CurveMaxDistanceBetween(crInterval, crOther, dOtherStart,
          dOtherEnd, lNumSamples, pOptMaxDistance, rMaxDistance, pOptCurveT,
          pOptOtherT, pOptIncorrectDir);
    }
  };

  SmContext sContext;
  SmBrep *pBrep = new(sContext) SmBrep();
  SmObjDelete sClean(pBrep);
  SmShell *pShell = NULL;
  SmVertex *pStart = NULL, *pEnd = NULL;
  SmEdge *pEdge = NULL;
  SmBSplineCurve *pLine = NULL;
  SER(pBrep->MakeShellVertex(pBrep->GetInfiniteRegion(), SmPoint3d(0,0,0), pShell, pStart));
  SER(SmBSplineCurve::CreateLineSegment(sContext, 3, SmPoint3d(0,0,0), SmPoint3d(10,0,0), pLine));
  SER(pBrep->MakeWireEdgeVertex(pBrep->GetInfiniteRegion(), pStart, pLine,
      pLine->GetNaturalInterval(), SM_OT_SAME, SmPoint3d(10,0,0), pEdge, pEnd));
  pStart->SetTolerance(1.0e-4, FALSE);
  pEnd->SetTolerance(1.0e-4, FALSE);
  SER(pEdge->ValidateGeometry(FALSE));
  pEnd->SetPoint(SmPoint3d(10,1.0e-3,0));
  SER(pEdge->ValidateGeometry(TRUE));
  if(smos_Fabs(pEnd->GetTolerance() - 2.0e-3) > 1.0e-10
     || smos_Fabs(pStart->GetTolerance() - 1.0e-4) > 1.0e-10)
    { return SM_ERR; }
  SER(pEdge->ValidateGeometry(FALSE));
  MYPRINTF(_T("\nOKAY: end-gap repair uses the end distance without changing start tolerance"));

  SmBrep *pSheet = new(sContext) SmBrep();
  SmObjDelete sCleanSheet(pSheet);
  SmPlane *pPlane = new(sContext) SmPlane(SmPoint3d(0,0,0), SmVector3d(1,0,0),
      SmVector3d(0,1,0), SmVector2d(1,1), SmExtent2d(0,0,10,10), &sContext);
  SmFace *pFace = NULL;
  SER(pSheet->CreateFaceFromSurface(pPlane, pPlane->GetNaturalUVDomain(), pFace));
  SmTArray<SmLoopuse*> sLoopuses;
  pFace->GetUpwardLoopuses(sLoopuses);
  if(sLoopuses.GetSize() != 1)
    { return SM_ERR; }
  SmTArray<SmEdgeuse*> sEdgeuses;
  sLoopuses[0]->GetEdgeuses(sEdgeuses);
  if(sEdgeuses.GetSize() != 4)
    { return SM_ERR; }
  SmEdgeuse *pEU = sEdgeuses[0];
  pEdge = pEU->GetEdge();
  SmBSplineCurve *pOldCurve = SM_CAST_PTR(SmBSplineCurve, pEdge->GetCurve());
  NER(pOldCurve);
  IntervalCheckingCurve *pCheckingCurve = new(sContext) IntervalCheckingCurve(*pOldCurve);
  pEdge->SetCurve(pCheckingCurve, TRUE);
  pCheckingCurve->SetOwner(pEdge);
  SmBSplineCurve *pUV = NULL;
  SER(pEU->GetOrCreateUVTrimCurve(pUV));
  SER(pEdge->ValidateGeometry(FALSE));
  SER(pUV->EditParameterization(SmExtent1d(2,5)));
  pCheckingCurve->m_lChecks = 0;
  pCheckingCurve->m_bIntervalsMatch = TRUE;
  SER(pEdge->ValidateGeometry(TRUE));
  if(pCheckingCurve->m_lChecks == 0 || !pCheckingCurve->m_bIntervalsMatch
     || !SM_ARE_SAME(pUV->GetNaturalInterval().GetMin(), pEdge->GetInterval().GetMin())
     || !SM_ARE_SAME(pUV->GetNaturalInterval().GetMax(), pEdge->GetInterval().GetMax()))
    { return SM_ERR; }
  SmAssertArray sAsserts;
  if(!pSheet->AssertValid(&sAsserts, SM_LEVEL_0, SM_WALK, NULL) || sAsserts.GetSize() != 0)
    { return SM_ERR; }
  sAsserts.ReSet();
  if(!pSheet->AssertValid(&sAsserts, SM_LEVEL_2, SM_WALK, NULL) || sAsserts.GetSize() != 0)
    { return SM_ERR; }
  MYPRINTF(_T("\nOKAY: UV distance check receives the repaired trim-curve interval"));
  return SM_SUCCESS;
}

// A trim line that counts its deletions and can fail its Nth point evaluation.
class SmTrackedTrimLine : public SmLine
{
public:
  SmTrackedTrimLine(const SmPoint3d & crStart, const SmPoint3d & crEnd, const SmContext & crContext,
                    ULONG * plDeleted, ULONG * plCalls, ULONG lFailAtCall)
    : SmLine(crStart, crEnd, 3, &crContext), m_plDeleted(plDeleted), m_plCalls(plCalls), m_lFailAtCall(lFailAtCall) {}
  ~SmTrackedTrimLine() override { (*m_plDeleted)++; }
  SmStatus EvaluatePoint(double dParameter, SmPoint3d & rPoint) const override
    { return (m_plCalls && ++(*m_plCalls) == m_lFailAtCall) ? SM_ERR : SmLine::EvaluatePoint(dParameter, rPoint); }
private:
  ULONG * m_plDeleted, * m_plCalls;
  ULONG   m_lFailAtCall;
};

class SmDegeneratePlane : public SmPlane
{
public:
  using SmPlane::SmPlane;
  SmBoolean IsDegeneratePoint(double, const SmExtent2d *) const override { return TRUE; }
};

/*******************************************************************//**
PURPOSE: MakeFaceWithCurves consumes its trims on every error: each one is
  deleted exactly once, by the call or by the edge that adopted it.
***********************************************************************/
static SmStatus my_test_make_face_with_curves_consumes_trims()
{
  // An outer triangle and a clockwise inner one
  const SmPoint3d asCorners[6] = { SmPoint3d(0.2,0.2,0), SmPoint3d(0.8,0.2,0), SmPoint3d(0.5,0.8,0),
                                   SmPoint3d(0.4,0.35,0), SmPoint3d(0.5,0.55,0), SmPoint3d(0.6,0.35,0) };
  SmTArray<ULONG> sLoops; sLoops.Add(3); sLoops.Add(3);
  SmTArray<SmOrientType> sOrients; sOrients.SetSize(6); sOrients.SetAll(SM_OT_SAME);
  SmTArray<SmPoint3d> sLoopPoints;
  SmRegion *pNewRegion; SmShell *pNewShell; SmFace *pNewFace;
  ULONG lEvaluations = 0, lBeforeAdoption = 0, lAfterAdoption = 0;

  // Run -1: a degenerate surface is rejected on entry, deleting the 3D and UV trims but not the surface.
  // Run 0 counts the evaluations of the outer loop's closing trim; run N fails its Nth, before or after its
  // edge adopts it, with the first edges made and the inner loop not yet processed.
  for (long lRun = -1; lRun <= (long)lEvaluations; lRun++)
    {
      SmContext sContext;
      ULONG lDeleted = 0, lCalls = 0;
      SmBrep *pBrep = new (sContext) SmBrep();
      SmPlane *pPlane = lRun < 0 ? new (sContext) SmDegeneratePlane(SmPoint3d(0,0,0), SmVector3d(1,0,0), SmVector3d(0,1,0), SmVector2d(1,1),
                                                                    SmExtent2d(SmPoint2d(0,0), SmPoint2d(1,1)), &sContext)
                                 : new (sContext) SmPlane(SmPoint3d(0,0,0), SmVector3d(1,0,0), SmVector3d(0,1,0), SmVector2d(1,1),
                                                          SmExtent2d(SmPoint2d(0,0), SmPoint2d(1,1)), &sContext);
      SmTArray<SmCurve*> s3DCurves; SmTArray<SmBSplineCurve*> sUVCurves;
      for (ULONG ii = 0; ii < 6; ii++)
        {
          const SmPoint3d & crEnd = asCorners[ii/3*3 + (ii+1)%3];
          s3DCurves.Add(new (sContext) SmTrackedTrimLine(asCorners[ii], crEnd, sContext, &lDeleted, ii == 2 ? &lCalls : NULL, lRun < 0 ? 0 : lRun));
          if (lRun < 0) { sUVCurves.Add(new (sContext) SmTrackedTrimLine(asCorners[ii], crEnd, sContext, &lDeleted, NULL, 0)); }
        }
      SmStatus eStat = pBrep->MakeFaceWithCurves(NULL, sLoops, &s3DCurves, lRun < 0 ? &sUVCurves : NULL, sOrients, sLoopPoints,
                                                 pPlane, pPlane->GetNaturalUVDomain(), SM_OT_SAME, pNewRegion, pNewShell, pNewFace);
      if (lRun == 0) { SER(eStat); lEvaluations = lCalls; }
      if (lRun < 0 && (eStat == SM_SUCCESS || lDeleted != 12)) { MSG(_T("degenerate surface: trims not deleted")); return SM_ERR; }
      if (lRun > 0 && eStat != SM_SUCCESS)
        {
          // a trim still in the array is on an edge; the call deleted the others
          ULONG lLive = 0;
          for (ULONG ii = 0; ii < 6; ii++)
            {
              if (s3DCurves[ii] && s3DCurves[ii]->GetOwner() == NULL) { MSG(_T("trim left without an owner")); return SM_ERR; }
              lLive += s3DCurves[ii] ? 1 : 0;
            }
          if (lDeleted + lLive != 6) { MSG(_T("trim deleted twice or lost")); return SM_ERR; }
          (s3DCurves[2] ? lAfterAdoption : lBeforeAdoption)++;
        }
      // deleting the Brep deletes the adopted trims: each trim is deleted exactly once
      if (pPlane->GetOwner() == NULL) { delete pPlane; }
      delete pBrep;
      if (lRun >= 0 && lDeleted != 6) { MSG(_T("trims not deleted exactly once")); return SM_ERR; }
    }
  if (lBeforeAdoption == 0 || lAfterAdoption == 0) { MSG(_T("failures not on both sides of adoption")); return SM_ERR; }

  MYPRINTF(_T("\nOKAY: MakeFaceWithCurves consumes its trims on every failure of a loop's closing trim"));
  return SM_SUCCESS;
}

/*******************************************************************//**
PURPOSE: Join lines whose NURBS and analytic parameter directions differ.
***********************************************************************/
static SmStatus my_test_reversed_line_join()
{
  for(int iCase=0; iCase<16; iCase++)
    {
      SmContext sContext;
      SmBoolean bInsideOut = (iCase & 1) != 0;
      SmBoolean bOtherInsideOut = (iCase & 2) != 0;
      ULONG lJoinEndThis = (iCase >> 2) & 1;
      ULONG lJoinEndOther = (iCase >> 3) & 1;
      SmLine sLine(SmPoint3d(0,0,0), SmVector3d(1,0,0), SmExtent1d(2,7),
                   2.0, 3, &sContext, NULL, bInsideOut);
      SmPoint3d sStart, sEnd;
      sLine.GetEnds(sStart, sEnd);
      SmPoint3d sCommon = lJoinEndThis ? sEnd : sStart;
      SmPoint3d sFar(sCommon.x + (sCommon.x > 9.0 ? 6.0 : -6.0), 0, 0);
      SmPoint3d sOtherStart = lJoinEndOther ? sFar : sCommon;
      SmPoint3d sOtherEnd = lJoinEndOther ? sCommon : sFar;
      SmVector3d sDirection = bOtherInsideOut ? sOtherStart-sOtherEnd : sOtherEnd-sOtherStart;
      SmLine sOther(bOtherInsideOut ? sOtherEnd : sOtherStart, sDirection,
                    SmExtent1d(0,2), 3.0, 3, &sContext, NULL, bOtherInsideOut);
      double dTol = 1.0e-7;
      SER(sLine.JoinWith(lJoinEndThis, &sOther, lJoinEndOther, &dTol));
      SmPoint3d sNewStart, sNewEnd;
      sLine.GetEnds(sNewStart, sNewEnd);
      if(sNewStart.DistanceBetween(lJoinEndThis ? sStart : sFar) > dTol
         || sNewEnd.DistanceBetween(lJoinEndThis ? sFar : sEnd) > dTol)
        { return SM_ERR; }
      sOther.GetEnds(sNewStart, sNewEnd);
      if(sNewStart.DistanceBetween(sOtherStart) > dTol || sNewEnd.DistanceBetween(sOtherEnd) > dTol)
        { return SM_ERR; }
    }
  MYPRINTF(_T("\nOKAY: line joins preserve endpoints for both parameter directions"));
  return SM_SUCCESS;
}

/*******************************************************************//**
PURPOSE: Validate coaxial cleanup with swapped and reversed surface parameters.
***********************************************************************/
static SmStatus my_test_coaxial_merge_orientation()
{
  // Independently vary each surface's swap/inside-out flags and creation order.
  for(int iCase=0; iCase<32; iCase++)
    {
      SmContext sContext;
      SmBrep *pBrep = new(sContext) SmBrep();
      SmObjDelete sClean(pBrep);
      pBrep->m_bEditingEnabled = TRUE;
      for(int ii=0; ii<2; ii++)
        {
          int iFace = (iCase & 16) ? 1-ii : ii;
          SmVector3d sX = iFace ? SmVector3d(0,-1,0) : SmVector3d(1,0,0);
          SmVector3d sY = SmVector3d(0,0,1) * sX;
          SmBoolean bSwap = (iCase & (1 << iFace)) != 0;
          SmBoolean bInsideOut = (iCase & (4 << iFace)) != 0;
          SmCylinder *pSurface = new(sContext) SmCylinder(SmPoint3d(0,0,-100),
              sX, sY, 50.0, 0.0, 360.0, 200.0, bSwap, bInsideOut, FALSE, &sContext);
          SmExtent2d sDomain = sm_coaxial_face_uv_box(pSurface, 50.0, iFace ? 10.0 : -10.0,
                                                    iFace ? 13.0 : 10.0);
          SmExtent2d sSTEPDomain, sRoundTripDomain;
          SER(pSurface->ConvertDomainFromNURBSToSTEP(sDomain, sSTEPDomain));
          SER(pSurface->ConvertDomainFromSTEPToNURBS(sSTEPDomain, sRoundTripDomain));
          if(sDomain.GetMin().DistanceBetween(sRoundTripDomain.GetMin()) > 1.0e-7
             || sDomain.GetMax().DistanceBetween(sRoundTripDomain.GetMax()) > 1.0e-7)
            { return SM_ERR; }
          SmFace *pFace = NULL;
          SER(pBrep->CreateFaceFromSurface(pSurface, sDomain, pFace));
        }
      SER(pBrep->StitchAndOrient());
      // Validate before cleanup, after cleanup, and after an idempotent repeat.
      for(int iPass=0; iPass<3; iPass++)
        {
          if(iPass != 0)
            { SER(pBrep->RemoveTopologicalEdgesAndVertices()); }
          SmAssertArray sAsserts;
          if(!pBrep->AssertValid(&sAsserts, SM_LEVEL_0, SM_WALK, NULL) || sAsserts.GetSize() != 0)
            { return SM_ERR; }
          sAsserts.ReSet();
          if(!pBrep->AssertValid(&sAsserts, SM_LEVEL_2, SM_WALK, NULL) || sAsserts.GetSize() != 0)
            { return SM_ERR; }
          SmTArray<SmFace*> sFaces;
          pBrep->GetFaces(sFaces);
          if(sFaces.GetSize() != (iPass == 0 ? 2u : 1u))
            { return SM_ERR; }
          double dArea = 0.0;
          for(ULONG ii=0; ii<sFaces.GetSize(); ii++)
            {
              double dFaceArea = 0.0, dVolume = 0.0;
              SmTArray<SmVector3d> sMoments;
              SER(sFaces[ii]->ComputePreciseProperties(SM_OT_SAME, 1.0e-8, SmPoint3d(0,0,0),
                  10000, 0, dFaceArea, dVolume, sMoments, SM_PPF_AREA));
              dArea += dFaceArea;
            }
          // Allow numerical integration error; AssertValid separately checks
          // the edge/vertex/surface agreement at the modeling tolerance.
          double dExpectedArea = 50.0 * SM_PI * 23.0;
          if(smos_Fabs(dArea - dExpectedArea) > 1.0e-6 * dExpectedArea)
            { return SM_ERR; }
        }
    }
  MYPRINTF(_T("\nOKAY: coaxial cleanup preserves geometry for swapped/reversed surface parameters"));
  return SM_SUCCESS;
}





// A vertex-only face can connect wire components that survive its deletion.
static SmStatus my_test_delete_vertex_face_with_wires
  (ULONG     lWireCount,           // in : number of separate attached wires
   SmBoolean bSqueeze,             // in : remove the face through SqueezeFace
   SmBoolean bDeleteEdgesVertices) // in : DeleteFace removes newly isolated topology
{
  SmContext         sContext;
  SmBrepConstructor sBuilder;
  SmBrep           *pBrep = sBuilder.StartBrep(sContext);
  NER(pBrep);
  SmObjDelete sCleanup(pBrep);
  SmShell *pOuter = NULL, *pInner = NULL;
  SER(sBuilder.StartShell(pOuter,pInner));
  SmFace *pFace = sBuilder.StartFace(SM_OT_SAME);
  NER(pFace);
  SmPlane *pPlane = NULL;
  SER(SmPlane::CreateCanonical(sContext,SmAxis2Placement(),pPlane));
  SER(sBuilder.SetFaceSurface(pPlane,SmExtent2d(SmPoint2d(-1.,-1.),SmPoint2d(5.,1.))));
  for(ULONG lWire=0; lWire<lWireCount; ++lWire)
    { NER(sBuilder.StartAndEndSingleVertexLoop(SmPoint3d(4.*lWire,0.,0.))); }
  SER(sBuilder.EndFace());
  SER(sBuilder.EndShell(FALSE));
  SER(sBuilder.EndBrep());

  SmTemporaryChangeValue<SmBoolean> sEditing(pBrep->m_bEditingEnabled,TRUE);
  SmTArray<SmVertex*> sOriginalVertices, sWireEnds;
  SmTArray<SmEdge*>   sWires;
  pFace->GetVertices(sOriginalVertices);
  for(ULONG lWire=0; lWire<lWireCount; ++lWire)
    {
      SmVertex       *pStart = sOriginalVertices[lWire];
      SmVertex       *pEnd   = NULL;
      SmEdge         *pWire  = NULL;
      SmBSplineCurve *pLine  = NULL;
      SmPoint3d       sEnd   = pStart->GetPoint()+SmVector3d(0.,0.,2.);
      SER(SmBSplineCurve::CreateLineSegment(sContext,3,pStart->GetPoint(),sEnd,pLine));
      SER(pBrep->MakeWireEdgeVertex
        (pBrep->GetInfiniteRegion(),  // in : owning region
         pStart,                      // in : vertex shared with the face
         pLine,                       // in : wire curve
         pLine->GetNaturalInterval(), // in : curve interval
         SM_OT_SAME,                  // in : curve direction
         sEnd,                        // in : new endpoint
         pWire,                       // out: new edge
         pEnd));                      // out: new vertex
      sWires.Add(pWire);
      sWireEnds.Add(pEnd);
    }

  if(bSqueeze)
    {
      SER(pBrep->SqueezeFace
        (pFace,   // in : target face
         NULL,    // in : use the Brep stitching tolerance
         NULL,    // out: deleted vertices (unused)
         NULL,    // out: new edges (unused)
         NULL));  // out: deleted edges (unused)
    }
  else
    {
      SmTArray<SmTopology*> sDeletedTopology;
      SER(pBrep->DeleteFace
        (pFace,                  // in : target face
         bDeleteEdgesVertices,   // in : remove newly isolated topology
         TRUE,                   // in : update regions and shells
         &sDeletedTopology));    // out: deleted edges and vertices
      // The wires existed before deletion and remain attached to the vertices.
      if(sDeletedTopology.GetSize() != 0) { return SM_ERR; }
    }

  if(   pBrep->GetNumFaces() != 0
     || pBrep->GetNumEdges() != lWireCount
     || pBrep->GetNumVertices() != 2*lWireCount) { return SM_ERR; }
  SmTArray<SmShell*> sShells;
  pBrep->GetShells(sShells);
  if(sShells.GetSize() != lWireCount) { return SM_ERR; }
  for(ULONG lWire=0; lWire<lWireCount; ++lWire)
    {
      if(   !pBrep->IsLiveTopologyMember(sWires[lWire])
         || !pBrep->IsLiveTopologyMember(sOriginalVertices[lWire])
         || !pBrep->IsLiveTopologyMember(sWireEnds[lWire])) { return SM_ERR; }
      SmEdgeuse *pEdgeuse = sWires[lWire]->GetPrimaryEdgeuse();
      SmShell   *pShell  = pEdgeuse->GetShell();
      if(   !sWires[lWire]->IsWire()
         || !pShell->IsWireShell()
         || pShell->GetList() == NULL
         || pShell->GetRegion() != pBrep->GetInfiniteRegion()
         || pEdgeuse->GetMate()->GetShell() != pShell
         || sWires[lWire]->GetOtherVertex(sOriginalVertices[lWire]) != sWireEnds[lWire])
        { return SM_ERR; }
    }
  SmAssertArray sReports;
  SER(pBrep->ValidatePointers(&sReports));
  if(sReports.GetSize() || !pBrep->AssertValid(&sReports,SM_LEVEL_2,SM_WALK) || sReports.GetSize())
    { return SM_ERR; }
  return SM_SUCCESS;
}

static SmStatus my_test_delete_face_wire_shell_transition()
{
  // Run every independent test and retain the first failure in either build mode.
  SmStatus sResult = SM_SUCCESS;

  for(ULONG lWireCount=1; lWireCount<=2; ++lWireCount)
    {
      PT_RUN(sResult, my_test_delete_vertex_face_with_wires(lWireCount,FALSE,FALSE));
      PT_RUN(sResult, my_test_delete_vertex_face_with_wires(lWireCount,FALSE,TRUE));
      PT_RUN(sResult, my_test_delete_vertex_face_with_wires(lWireCount,TRUE,FALSE));
    }
  return sResult;
}


static SmStatus my_test_torus_seam_insertion_with_vertex_loops()
{
  MYPRINTF(_T("\n********** Entered: my_test_torus_seam_insertion_with_vertex_loops"));
  for(ULONG lCase=0; lCase<20; ++lCase)
    {
      SmContext sContext;
      SmObjDelete sCleanup; // Destroy seam classifications before their supporting brep.
      SmTorusVertexLoopTestCase sCase;
      SER(sm_MakeTorusVertexLoopCase(sContext,lCase,sCase));
      sCleanup.SetObj(sCase.m_pBrep);
      SER(sm_InsertTorusVertexLoopSeams(sContext,lCase,sCase));
    }
  MYPRINTF(_T("\nDirect torus seam insertion: twenty cases passed"));
  return SM_SUCCESS;
}

static SmStatus my_test_unlinked_seam_evidence()
{
  MYPRINTF(_T("\n********** Entered: my_test_unlinked_seam_evidence"));
  SmContext   sContext;
  SmBrep     *pBrep = new(sContext) SmBrep();
  SmObjDelete sCleanup(pBrep);
  SmSphere   *pSphere = NULL;
  SmFace     *pFace   = NULL;
  SER(SmSphere::CreateCanonical(sContext,SmAxis2Placement(),1.,pSphere));
  SER(pBrep->CreateFaceFromSurface(pSphere,pSphere->GetNaturalUVDomain(),pFace));
  SmTArray<SmLoop*> sLoops;
  pFace->GetLoops(sLoops);
  SmTArray<SmEdgeuse*> sUses;
  sLoops[0]->GetEdgeuses(sUses);
  NER(sUses[0]);
  SER(SmBrepValidationTestAccess::CheckUnlinkedSeamEvidence(sUses[0]));
  return SM_SUCCESS;
}

/*******************************************************************//**
PURPOSE: An ASCII Brep file with an over-long header or object-type label
  must fail to read rather than overrun the reader's fixed buffers.
***********************************************************************/
static SmStatus my_test_read_long_token()
{
  MYPRINTF(_T("\n********** Entered: my_test_read_long_token"));
  namespace fs = std::filesystem;
  const fs::path sPath = fs::temp_directory_path() /
    ("sm_read_long_token_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) + ".smb");
  SmContext sContext;
  {
    SmBrep *pBox = new(sContext) SmBrep();
    SmObjDelete sCleanup(pBox);
    SmPrimitiveCreation sPrimitive(pBox->GetInfiniteRegion());
    SER(sPrimitive.CreateBox(1.0, 1.0, 1.0, SmAxis2Placement()));
    SER(pBox->WriteToFile(sPath.string<TCHAR>().c_str()));
  }
  std::string sText;
  {
    std::ifstream sIn(sPath, std::ios::binary);
    sText.assign(std::istreambuf_iterator<char>(sIn), std::istreambuf_iterator<char>());
  }

  // Unchanged file reads; each label lengthened to 2000 characters must not.
  SmStatus eRtn = SM_SUCCESS;
  for(const char *cpLabel : {"", "Version", "Healer", "Object"})
    {
      std::string sBad = sText;
      if(*cpLabel)
        {
          size_t lPos = sBad.find(cpLabel);
          if(lPos == std::string::npos)
            {
              eRtn = SM_ERR;
              break;
            }
          sBad.replace(lPos, strlen(cpLabel), cpLabel[0] + std::string(1999, 'x'));
        }
      std::ofstream(sPath, std::ios::binary) << sBad;
      SmBrep *pRead = new(sContext) SmBrep();
      SmObjDelete sCleanup(pRead);
      SmStatus eRead = pRead->ReadFromFile(sContext, sPath.string<TCHAR>().c_str());
      if(eRead != (*cpLabel ? SM_ERR_INVALID_INPUT : SM_SUCCESS))
        {
          eRtn = SM_ERR;
          break;
        }
    }
  std::error_code sErrCode;
  fs::remove(sPath, sErrCode);
  return eRtn;
}

// A Brep file holding an out-of-range index, an unknown edgeuse type or a link to an unbuilt entity is rejected.
static SmStatus my_test_read_brep_rejects_bad_indices()
{
  MYPRINTF(_T("\n********** Entered: my_test_read_brep_rejects_bad_indices"));

  // section, record index, column, replacement value, whether to mark the Brep not manifold
  struct BadValue { const char * cpSection; size_t lRecord; size_t lColumn; std::string sValue; bool bNonManifold = false; };
  const BadValue sBadValues[] =
    {
      { "//Region Data",  0, 5, "1000"  },  // first shell
      { "//Shell Data",   0, 7, "1000"  },  // start faceuse
      { "//Faceuse Data", 0, 4, "1000"  },  // face
      { "//Faceuse Data", 5, 4, "0"     },  // face already used by a faceuse of the same orientation
      { "//Faceuse Data", 0, 5, "12"    },  // orientation of a faceuse not yet used
      { "//Face Data",    0, 5, "1000"  },  // surface
      { "//Face Data",    0, 6, "1000"  },  // outer loop
      { "//Loop Data",    0, 6, "1000"  },  // start edgeuse
      { "//Edgeuse Data", 0, 7, "1000"  },  // edgeuse type
      { "//Edgeuse Data", 3, 7, "1"     },  // vertex edgeuse in an edge loop
      { "//Edgeuse Data", 0, 7, "2"     },  // wire edgeuse first in an edge loop
      { "//Edgeuse Data", 0, 8, "1000"  },  // edge
      { "//Edgeuse Data", 0, 9, "1000"  },  // loop
      { "//Edgeuse Data", 0, 11, "1000" },  // UV curve
      { "//Edge Data",    0, 5, "1000"  },  // curve
      { "//Edge Data",    0, 6, "1000"  },  // start vertex
      { "//Edge Data",    0, 7, "1000"  },  // end vertex
      { "//Edge Data",    0, 8, "-1000" },  // primary edgeuse, negative for the mate
      { "//Edgeuse Data", 0, 12, "-1000000000", true },           // radial next edgeuse, negative for the mate
      { "//Edgeuse Data", 0, 13, std::to_string(LONG_MIN), true },  // radial mate next edgeuse
    };

  SmContext sContext;
  SmBrep * pBox = new(sContext) SmBrep();
  SmObjDelete sBoxCleanup(pBox);
  SmPrimitiveCreation sPrimitive(pBox->GetInfiniteRegion());
  SER(sPrimitive.CreateBox(10.0, 10.0, 10.0, SmAxis2Placement()));
  SER(pBox->WriteToFile(_T("OutputFiles/bad_index_box.smb")));

  std::vector<std::string> sLines;
  {
    std::ifstream sIn("OutputFiles/bad_index_box.smb");
    for (std::string sLine; std::getline(sIn, sLine); )
      {
        sLines.push_back(sLine);
      }
  }

  for (const BadValue & rBad : sBadValues)
    {
      // record's first line after the section's count and comment lines; a record can span two lines
      size_t lRow = std::find(sLines.begin(), sLines.end(), rBad.cpSection) - sLines.begin() + 1;
      while (lRow < sLines.size() && (   sLines[lRow].rfind("//", 0) == 0
                                      || sLines[lRow].find(" In Brep") != std::string::npos
                                      || sLines[lRow].find(" - ") != std::string::npos))
        { lRow++; }
      while (   lRow < sLines.size() && sLines[lRow].rfind("//", 0) != 0
             && sLines[lRow].substr(0, sLines[lRow].find(' ')) != std::to_string(rBad.lRecord))
        {
          lRow++;
        }
      AERN(lRow < sLines.size() && sLines[lRow].rfind("//", 0) != 0, SM_ERR);

      std::istringstream sRowIn(sLines[lRow]);
      std::vector<std::string> sValues;
      for (std::string sValue; sRowIn >> sValue; )
        {
          sValues.push_back(sValue);
        }
      AERN(rBad.lColumn < sValues.size(), SM_ERR);
      sValues[rBad.lColumn] = rBad.sValue;

      {
        std::ofstream sOut("OutputFiles/bad_index.smb");
        for (size_t ii = 0; ii < sLines.size(); ii++)
          {
            if (ii == lRow)
              {
                for (const std::string & rValue : sValues)
                  {
                    sOut << rValue << ' ';
                  }
                sOut << '\n';
              }
            else if (rBad.bNonManifold && sLines[ii].find(" - is Manifold") == 1)
              {
                // the radial edgeuse links are read only for a Brep that is not manifold
                sOut << '0' << sLines[ii].substr(1) << '\n';
              }
            else
              {
                sOut << sLines[ii] << '\n';
              }
          }
      }

      SmBrep * pRead = new(sContext) SmBrep();
      SmObjDelete sReadCleanup(pRead);
      AERN(pRead->ReadFromFile(sContext, _T("OutputFiles/bad_index.smb")) == SM_ERR_INVALID_INPUT, SM_ERR);
    }
  return SM_SUCCESS;
}


static SmStatus sm_TestBrepAnalyticMirror(ULONG lShape, SmBoolean bTransform)
{
  TCHAR sMessage[256];
  SM_SPRINTF(sMessage, _T("\nBrep analytic mirror: shape=%lu transform=%d"), lShape, bTransform);
  MYPRINTF(sMessage);
  SmContext        sContext;
  SmAxis2Placement sFrame, sPlane;
  SER(sFrame.SetCanonical(SmPoint3d(3, -2, 7), SmVector3d(0, 1, 0), SmVector3d(0, 0, 1)));
  SER(sPlane.SetCanonical(SmPoint3d(2, 1, -3), SmVector3d(1, 2, 0), SmVector3d(-2, 1, 3)));
  SmBrep *pBrep = new (sContext) SmBrep();
  SmObjDelete sCleanup(pBrep);
  SmPrimitiveCreation sPrimitive(pBrep->GetInfiniteRegion());
  if (lShape == 0)      { SER(sPrimitive.CreateBox(3.0, 4.0, 5.0, sFrame)); }
  else if (lShape == 1) { SER(sPrimitive.CreateCylinder(10.0, 4.0, sFrame)); }
  else if (lShape == 2) { SER(sPrimitive.CreateCone(10.0, 4.0, 2.0, 0.0, 360.0, sFrame)); }
  else if (lShape == 3) { SER(sPrimitive.CreateSphere(4.0, 0.0, 360.0, sFrame)); }
  else                 { SER(sPrimitive.CreateTorus(6.0, 2.0, 0.0, 360.0, sFrame)); }

  SmTArray<SmFace *> sFaces;
  pBrep->GetFaces(sFaces);
  if (lShape == 0)
    {
      SmBSplineSurface *pNurb = new (sContext) SmBSplineSurface(*(SmBSplineSurface *)sFaces[0]->GetSurface());
      SER(pBrep->ReplaceSurface(sFaces[0], pNurb, FALSE));
    }
  SmTArray<SM_TYPE>    sTypes;
  SmTArray<SmExtent2d> sDomains;
  SmTArray<SmPoint3d>  sPoints;
  for (ULONG ii = 0; ii < sFaces.GetSize(); ii++)
    {
      SmSurface *pSurface = sFaces[ii]->GetSurface();
      SmExtent2d sDomain  = pSurface->GetNaturalUVDomain();
      SmPoint3d  sPoint;
      SER(pSurface->EvaluatePoint(sDomain.Evaluate(0.37, 0.61), sPoint));
      sTypes.Add(pSurface->GetType());
      sDomains.Add(sDomain);
      sPoints.Add(sPoint);
    }
  SmMassPropertyBehavior sBehavior;
  SmTArray<SmVector3d>   sMoments;
  double dArea, dVolume, dMass, dOriginalVolume;
  SER(pBrep->ComputePreciseProperties(1.0e-5, sFrame.GetOriginRef(), sBehavior,
                                      dArea, dOriginalVolume, dMass, sMoments));
  AERN(dOriginalVolume > 0.0, SM_ERR);
  for (ULONG lPass = 0; lPass < 2; lPass++)
    {
      if (bTransform)
        {
          double aMatrix[4][4];
          double *apRows[4] = {aMatrix[0], aMatrix[1], aMatrix[2], aMatrix[3]};
          sPlane.GetMirrorMatrix(apRows);
          // GetMirrorMatrix uses column vectors; SmBrep::Transform uses row vectors.
          double aTranspose[4][4];
          for (ULONG ii = 0; ii < 4; ii++)
            {
              for (ULONG jj = 0; jj < 4; jj++)
                {
                  aTranspose[ii][jj] = aMatrix[jj][ii];
                }
            }
          SER(pBrep->Transform(aTranspose, TRUE));
        }
      else { SER(pBrep->Mirror(sPlane)); }
      AERN(pBrep->AssertValid(NULL, SM_LEVEL_2), SM_ERR);
      AERN(pBrep->IsManifoldSolid(), SM_ERR);
      SER(pBrep->ComputePreciseProperties(1.0e-5, sFrame.GetOriginRef(), sBehavior,
                                          dArea, dVolume, dMass, sMoments));
      // Independent adaptive integrations need a few multiples of their requested accuracy.
      if (smos_Fabs(dVolume - dOriginalVolume) >= 5.0e-5 * dOriginalVolume)
        {
          SM_SPRINTF(sMessage, _T("\nMirror volume: before=%.15g after=%.15g pass=%lu"),
                       dOriginalVolume, dVolume, lPass);
          MYPRINTF(sMessage);
          return SM_ERR;
        }
      for (ULONG ii = 0; ii < sFaces.GetSize(); ii++)
        {
          SmSurface *pSurface = sFaces[ii]->GetSurface();
          AERN(pSurface->GetType() == sTypes[ii], SM_ERR);
          AERN(pSurface->GetNaturalUVDomain().AreEqual(sDomains[ii]), SM_ERR);
          SmPoint3d sPoint, sExpected = sPoints[ii];
          SER(pSurface->EvaluatePoint(sDomains[ii].Evaluate(0.37, 0.61), sPoint));
          if (lPass == 0) { sPlane.MirrorPoint(sExpected, sExpected); }
          AERN(sExpected.DistanceBetween(sPoint) < 1.0e-8, SM_ERR);
        }
    }
  return SM_SUCCESS;
}

static SmStatus my_test_brep_analytic_mirrors()
{
  MYPRINTF(_T("\nEntered my_test_brep_analytic_mirrors"));
  SmStatus sResult = SM_SUCCESS;
  for (ULONG ii = 0; ii < 5; ii++)
    {
      PT_RUN(sResult, sm_TestBrepAnalyticMirror(ii, FALSE));
      PT_RUN(sResult, sm_TestBrepAnalyticMirror(ii, TRUE));
    }
  return sResult;
}

// The number of edges of pBrep whose curve is of type eType
static ULONG sm_EdgesOfType(const SmBrep * pBrep, SM_TYPE eType)
{
  SmTArray<SmEdge*> sEdges;
  pBrep->GetEdges(sEdges);
  ULONG lCount = 0;
  for (ULONG ii = 0; ii < sEdges.GetSize(); ii++)
    {
      if (sEdges[ii]->GetCurve()->GetType() == eType)
        { lCount++; }
    }
  return lCount;
}

// Mirroring a Brep keeps its SmLine edges as SmLine, and a B-spline edge as a B-spline
static SmStatus my_test_mirror_keeps_line_edges()
{
  MYPRINTF(_T("\n********** Entered: my_test_mirror_keeps_line_edges"));

  // by the reflection matrix SmBrep::Transform sends through Mirror, and by Mirror itself (plane x = 0)
  for (int ii = 0; ii < 2; ii++)
    {
      SmContext sContext;
      SmBrep * pBox = new(sContext) SmBrep();
      SmObjDelete sBoxCleanup(pBox);
      SER(SmPrimitiveCreation(pBox->GetInfiniteRegion()).CreateBox(10.0, 10.0, 10.0, SmAxis2Placement()));

      // one edge made a degree-1 B-spline
      SmTArray<SmEdge*> sEdges;
      pBox->GetEdges(sEdges);
      SmEdge * pEdge = sEdges[0];
      SmExtent1d sInterval = pEdge->GetCurve()->GetNaturalInterval();
      SmPoint3d sStart, sEnd;
      SER(pEdge->GetCurve()->EvaluatePoint(sInterval.GetMin(), sStart));
      SER(pEdge->GetCurve()->EvaluatePoint(sInterval.GetMax(), sEnd));
      SmBSplineCurve * pSpline = NULL;
      SER(SmBSplineCurve::CreateLineSegment(sContext, 3, sStart, sEnd, pSpline));
      NER(pSpline);
      SER(pSpline->EditParameterization(sInterval));
      pEdge->SetCurve(pSpline, TRUE);  // TRUE = delete the edge's SmLine
      pSpline->SetOwner(pEdge);
      AERN(sm_EdgesOfType(pBox, SmLine_TYPE) == 11 && sm_EdgesOfType(pBox, SmBSplineCurve_TYPE) == 1, SM_ERR);

      if (ii == 0)
        {
          const double aMirror[4][4] = { {-1,0,0,0}, {0,1,0,0}, {0,0,1,0}, {0,0,0,1} };
          SER(pBox->Transform(aMirror, TRUE));
        }
      else
        {
          SmAxis2Placement sPlane;
          SER(sPlane.SetCanonical(SmPoint3d(0,0,0), SmVector3d(0,1,0), SmVector3d(0,0,1)));
          SER(pBox->Mirror(sPlane));
        }
      AERN(sm_EdgesOfType(pBox, SmLine_TYPE) == 11 && sm_EdgesOfType(pBox, SmBSplineCurve_TYPE) == 1, SM_ERR);
    }
  return SM_SUCCESS;
}

// Mirroring a Brep keeps circles as SmCircle and a cylinder as SmCylinder.
static SmStatus my_test_mirror_keeps_circles_and_cylinders()
{
  MYPRINTF(_T("\n********** Entered: my_test_mirror_keeps_circles_and_cylinders"));

  // 0 = cylinder, 1 = cone, 2 = sphere: circle edges and the SurfType of the curved face, before and after
  for (int shape = 0; shape < 3; shape++)
    {
      SmContext sContext;
      SmAxis2Placement sRefFrame;
      SER(sRefFrame.SetCanonical(SmPoint3d(3,1,2), SmVector3d(0,0,1), SmVector3d(1,0,0)));
      SmBrep * pBrep = new(sContext) SmBrep();
      SmObjDelete sBrepCleanup(pBrep);
      SmPrimitiveCreation sPrimitive(pBrep->GetInfiniteRegion());
      if (shape == 0)      { SER(sPrimitive.CreateCylinder(10.0, 4.0, sRefFrame)); }
      else if (shape == 1) { SER(sPrimitive.CreateCone(10.0, 4.0, 2.0, 0.0, 360.0, sRefFrame)); }
      else                 { SER(sPrimitive.CreateSphere(5.0, 0.0, 360.0, sRefFrame)); }

      for (int pass = 0; pass < 2; pass++)
        {
          AERN(sm_EdgesOfType(pBrep, SmCircle_TYPE) == (shape == 2 ? 1UL : 2UL), SM_ERR);

          SmTArray<SmFace*> sFaces;
          pBrep->GetFaces(sFaces);
          SM_TYPE eCurved = (shape == 0) ? SmCylinder_TYPE : (shape == 1) ? SmCone_TYPE : SmSphere_TYPE;
          ULONG lCurved = 0;
          for (ULONG ii = 0; ii < sFaces.GetSize(); ii++)
            { if (sFaces[ii]->GetSurface()->GetType() == eCurved) { lCurved++; } }
          AERN(lCurved == 1, SM_ERR);

          if (pass == 0)
            {
              SmAxis2Placement sPlane;
              SER(sPlane.SetCanonical(SmPoint3d(0,0,0), SmVector3d(0,1,0), SmVector3d(0,0,1)));  // the plane x = 0
              SER(pBrep->Mirror(sPlane));
              AERN(pBrep->AssertValid(), SM_ERR);
            }
        }
    }

  // a circle far from the origin: its axes must survive the reflection
  {
    SmContext sContext;
    SmAxis2Placement sFarFrame, sPlane;
    SER(sFarFrame.SetCanonical(SmPoint3d(1.0e16,1.0e16,0), SmVector3d(1,0,0), SmVector3d(0,1,0)));
    SER(sPlane.SetCanonical(SmPoint3d(0,0,0), SmVector3d(0,1,0), SmVector3d(0,0,1)));  // the plane x = 0
    SmCircle * pFarCircle = NULL;
    SER(SmCircle::CreateCanonical(sContext, sFarFrame, 1024.0, pFarCircle));
    NER(pFarCircle);
    SmObjDelete sFarCleanup(pFarCircle);
    SmCurve * pMirrored = NULL;
    SER(pFarCircle->CreateMirrorCurve(sContext, sPlane, pMirrored));
    NER(pMirrored);
    SmObjDelete sMirroredCleanup(pMirrored);
    AERN(pMirrored->GetType() == SmCircle_TYPE, SM_ERR);
  }

  return SM_SUCCESS;
}

// Mirroring a line keeps its copyable attributes: SmFace::SwapUV mirrors the UV trim lines of a box face
static SmStatus my_test_mirrored_line_keeps_attributes()
{
  MYPRINTF(_T("\n********** Entered: my_test_mirrored_line_keeps_attributes"));

  SmContext sContext;
  SmBrep * pBox = new(sContext) SmBrep();
  SmObjDelete sBoxCleanup(pBox);
  SER(SmPrimitiveCreation(pBox->GetInfiniteRegion()).CreateBox(1.0, 2.0, 3.0, SmAxis2Placement()));
  SmTArray<SmFace*> sFaces;
  pBox->GetFaces(sFaces);
  SmTArray<SmLoop*> sLoops;
  sFaces[0]->GetLoops(sLoops);
  SmTArray<SmEdgeuse*> sEdgeuses;
  sLoops[0]->GetEdgeuses(sEdgeuses);
  ULONG lTagged = 0;
  for (ULONG ii = 0; ii < sEdgeuses.GetSize(); ii++)
    {
      SmBSplineCurve * pUV = sEdgeuses[ii]->GetUVTrimCurve();
      if (pUV && pUV->IsKindOf(SmLine_TYPE))
        {
          pUV->AddAttribute(new(sContext) SmLongAttribute(SM_AI_USER_1, 42));
          lTagged++;
        }
    }
  AERN(lTagged > 0, SM_ERR);
  SER(sFaces[0]->SwapUV());
  ULONG lKept = 0;
  for (ULONG ii = 0; ii < sEdgeuses.GetSize(); ii++)
    {
      SmBSplineCurve * pUV = sEdgeuses[ii]->GetUVTrimCurve();
      SmLongAttribute * pUVAttr = pUV ? (SmLongAttribute *)pUV->FindAttribute(SM_AI_USER_1) : NULL;
      if (pUVAttr && pUVAttr->GetValue() == 42)
        { lKept++; }
    }
  AERN(lKept == lTagged, SM_ERR);
  return SM_SUCCESS;
}

// Mirroring a cylinder patch with its own NURBS domain keeps that domain, and each UV maps to the mirrored point,
// also with swapped UV and inside out
static SmStatus my_test_mirrored_cylinder_keeps_domain()
{
  MYPRINTF(_T("\n********** Entered: my_test_mirrored_cylinder_keeps_domain"));

  SmAxis2Placement sPlane;
  SER(sPlane.SetCanonical(SmPoint3d(0,0,0), SmVector3d(0,1,0), SmVector3d(0,0,1)));   // plane x = 0
  const SmExtent2d sDomain(SmExtent1d(2.0, 4.0), SmExtent1d(5.0, 8.0));
  for (int iFlags = 0; iFlags < 4; iFlags++)
    {
      SmContext sContext;
      SmBrep * pBrep = new(sContext) SmBrep();
      SmObjDelete sBrepCleanup(pBrep);
      SmCylinder * pCyl = new(sContext) SmCylinder(SmPoint3d(3,1,2), SmVector3d(1,0,0), SmVector3d(0,1,0), 4.0,
                                                   -30.0, 210.0, 10.0, (iFlags & 1) ? TRUE : FALSE,
                                                   (iFlags & 2) ? TRUE : FALSE, FALSE, &sContext);
      SER(pCyl->Reparameterize(sDomain));
      SmFace * pFace = NULL;
      SER(pBrep->CreateFaceFromSurface(pCyl, sDomain, pFace));
      SmPoint3d sBefore;
      SER(pCyl->EvaluatePoint(SmPoint2d(3.0, 6.5), sBefore));

      SER(pBrep->Mirror(sPlane));

      SmTArray<SmFace*> sFaces;
      pBrep->GetFaces(sFaces);
      AERN(sFaces.GetSize() == 1 && sFaces[0]->GetSurface()->IsKindOf(SmCylinder_TYPE), SM_ERR);
      const SmExtent2d sAfter = sFaces[0]->GetSurface()->GetNaturalUVDomain();
      AERN(sAfter.AreEqual(sDomain), SM_ERR);
      SmPoint3d sPoint;
      SER(sFaces[0]->GetSurface()->EvaluatePoint(SmPoint2d(3.0, 6.5), sPoint));
      AERN((sPoint - SmPoint3d(-sBefore.x, sBefore.y, sBefore.z)).Length() < 1.0e-9, SM_ERR);
    }
  return SM_SUCCESS;
}

// A transformed torus keeps positive tolerances. A torus has a single vertex, so the model size cannot come
// from the vertices alone.
static SmStatus my_test_transform_torus_tolerance()
{
  MYPRINTF(_T("\n********** Entered: my_test_transform_torus_tolerance"));

  // a reflection, a quarter turn about z and a uniform scale by 2
  const double aMirror[4][4]  = { {-1,0,0,0}, {0,1,0,0}, {0,0,1,0}, {0,0,0,1} };
  const double aQuarter[4][4] = { {0,1,0,0}, {-1,0,0,0}, {0,0,1,0}, {0,0,0,1} };
  const double aScale[4][4]   = { {2,0,0,0}, {0,2,0,0}, {0,0,2,0}, {0,0,0,1} };
  const double (*aMatrices[3])[4] = { aMirror, aQuarter, aScale };

  for (int ii = 0; ii < 3; ii++)
    {
      SmContext sContext;
      SmAxis2Placement sRefFrame;
      SER(sRefFrame.SetCanonical(SmPoint3d(0,0,0), SmVector3d(1,0,0), SmVector3d(0,1,0)));
      SmBrep * pTorus = new(sContext) SmBrep();
      SmObjDelete sTorusCleanup(pTorus);
      SER(SmPrimitiveCreation(pTorus->GetInfiniteRegion()).CreateTorus(10.0, 3.0, 0.0, 360.0, sRefFrame));
      const double dBrepTol = pTorus->GetTolerance();
      AERN(dBrepTol > 0.0, SM_ERR);

      SER(pTorus->Transform(aMatrices[ii], TRUE));

      // every tolerance is positive; a transform that does not scale leaves the Brep tolerance as it was
      AERN(pTorus->GetTolerance() > 0.0, SM_ERR);
      if (ii < 2)
        { AERN(smos_Fabs(pTorus->GetTolerance() - dBrepTol) <= 1.0e-9 * dBrepTol, SM_ERR); }
      SmTArray<SmVertex*> sVertices;
      pTorus->GetVertices(sVertices);
      for (ULONG jj = 0; jj < sVertices.GetSize(); jj++)
        { AERN(sVertices[jj]->GetTolerance() > 0.0, SM_ERR); }
      SmTArray<SmEdge*> sEdges;
      pTorus->GetEdges(sEdges);
      for (ULONG jj = 0; jj < sEdges.GetSize(); jj++)
        { AERN(sEdges[jj]->GetTolerance() > 0.0, SM_ERR); }
      SmTArray<SmFace*> sFaces;
      pTorus->GetFaces(sFaces);
      for (ULONG jj = 0; jj < sFaces.GetSize(); jj++)
        { AERN(sFaces[jj]->GetTolerance() > 0.0, SM_ERR); }
    }

  // a flat cylinder: its two vertices are only as far apart as it is high, far less than its width,
  // so the model size must come from the whole body
  {
    SmContext sContext;
    SmAxis2Placement sRefFrame;
    SER(sRefFrame.SetCanonical(SmPoint3d(0,0,0), SmVector3d(1,0,0), SmVector3d(0,1,0)));
    SmBrep * pDisc = new(sContext) SmBrep();
    SmObjDelete sDiscCleanup(pDisc);
    SER(SmPrimitiveCreation(pDisc->GetInfiniteRegion()).CreateCylinder(1.0e-6, 100.0, sRefFrame));
    const double dBrepTol = pDisc->GetTolerance();
    SER(pDisc->Transform(aQuarter, TRUE));
    AERN(smos_Fabs(pDisc->GetTolerance() - dBrepTol) <= 1.0e-9 * dBrepTol, SM_ERR);
    SER(pDisc->Transform(aScale, TRUE));
    AERN(pDisc->GetTolerance() > 0.0, SM_ERR);
    AERN(pDisc->AssertValid(), SM_ERR);
  }

  // a reflection (-1,1,1) and a half turn (-1,-1,1), each given as a matrix and as the signed scale vector
  // SmApiScale passes: the Brep tolerance and distinct local tolerances stay exactly as they were
  const SmVector3d aUnitScales[2] = { SmVector3d(-1,1,1), SmVector3d(-1,-1,1) };
  for (int ii = 0; ii < 4; ii++)
    {
      const SmVector3d & rScale = aUnitScales[ii / 2];
      SmContext sContext;
      SmAxis2Placement sRefFrame;
      SER(sRefFrame.SetCanonical(SmPoint3d(0,0,0), SmVector3d(1,0,0), SmVector3d(0,1,0)));
      SmBrep * pTorus = new(sContext) SmBrep();
      SmObjDelete sTorusCleanup(pTorus);
      SER(SmPrimitiveCreation(pTorus->GetInfiniteRegion()).CreateTorus(10.0, 3.0, 0.0, 360.0, sRefFrame));
      SmTArray<SmVertex*> sVertices;
      SmTArray<SmEdge*> sEdges;
      SmTArray<SmFace*> sFaces;
      pTorus->GetVertices(sVertices);
      pTorus->GetEdges(sEdges);
      pTorus->GetFaces(sFaces);
      for (ULONG jj = 0; jj < sVertices.GetSize(); jj++)
        { sVertices[jj]->SetTolerance(8.0e-4, FALSE, FALSE); }
      for (ULONG jj = 0; jj < sEdges.GetSize(); jj++)
        { sEdges[jj]->SetTolerance(6.0e-4, FALSE, FALSE); }
      for (ULONG jj = 0; jj < sFaces.GetSize(); jj++)
        { sFaces[jj]->SetTolerance(4.0e-4, FALSE, FALSE); }
      const double dBrepTol = pTorus->GetTolerance();

      if (ii % 2 == 0)
        {
          const double aMatrix[4][4] = { {rScale.x,0,0,0}, {0,rScale.y,0,0}, {0,0,rScale.z,0}, {0,0,0,1} };
          SER(pTorus->Transform(aMatrix, TRUE));
        }
      else
        { SER(pTorus->Transform(SmAxis2Placement(), &rScale, TRUE)); }

      AERN(pTorus->GetTolerance() == dBrepTol, SM_ERR);
      pTorus->GetVertices(sVertices);
      pTorus->GetEdges(sEdges);
      pTorus->GetFaces(sFaces);
      for (ULONG jj = 0; jj < sVertices.GetSize(); jj++)
        { AERN(sVertices[jj]->GetTolerance() == 8.0e-4, SM_ERR); }
      for (ULONG jj = 0; jj < sEdges.GetSize(); jj++)
        { AERN(sEdges[jj]->GetTolerance() == 6.0e-4, SM_ERR); }
      for (ULONG jj = 0; jj < sFaces.GetSize(); jj++)
        { AERN(sFaces[jj]->GetTolerance() == 4.0e-4, SM_ERR); }
    }

  return SM_SUCCESS;
}

// An attribute that counts its RemoveUser() calls
static ULONG s_lRemoveUserCalls = 0;
class SmCountingAttribute : public SmAttribute
{
public:
  SmCountingAttribute() : SmAttribute(SM_AI_USER_1, SM_AB_REFERENCE) { }
  virtual void RemoveUser(SmAObject * pUser, SmBoolean bDoNotDelete = FALSE)
    {
      s_lRemoveUserCalls++;
      SmAttribute::RemoveUser(pUser, bDoNotDelete);
    }
};

// Deleting the two faces that own an attribute calls its RemoveUser() for both, the last one too (GitHub #45)
static SmStatus my_test_deleted_owner_calls_remove_user()
{
  MYPRINTF(_T("\n********** Entered: my_test_deleted_owner_calls_remove_user"));

  SmContext sContext;
  {
    SmBrep * pBox = new(sContext) SmBrep();
    SmObjDelete sBoxCleanup(pBox);
    SER(SmPrimitiveCreation(pBox->GetInfiniteRegion()).CreateBox(1.0, 1.0, 1.0, SmAxis2Placement()));
    SmTArray<SmFace*> sFaces;
    pBox->GetFaces(sFaces);
    SmCountingAttribute * pAttr = new(sContext) SmCountingAttribute();
    sFaces[0]->AddAttribute(pAttr);
    sFaces[1]->AddAttribute(pAttr);
    s_lRemoveUserCalls = 0;
  } // deleting the box deletes both owners
  AERN(s_lRemoveUserCalls == 2, SM_ERR);
  return SM_SUCCESS;
}

SmStatus my_test_topology()
{
  // Run every independent test and retain the first failure in either build mode.
  SmStatus sResult = SM_SUCCESS;

  SmContext sContext;
  SmBrep   * pBrep = new(sContext) SmBrep();
  SmShell  * pNewShell;
  SmVertex * pNewVertex;

  MYPRINTF(_T("\n\n"));
  MYPRINTF(_T("********** Entered: my_test_topology"));

  PT_RUN(sResult, my_test_faces());
  PT_RUN(sResult, my_test_unlinked_seam_evidence());
  PT_RUN(sResult, my_test_read_long_token());
  PT_RUN(sResult, my_test_torus_seam_insertion_with_vertex_loops());

  PT_RUN(sResult, my_test_delete_face_wire_shell_transition());
  PT_RUN(sResult, my_test_separating_closed_edges());
  PT_RUN(sResult, my_test_glue_same_face_point_loops(TRUE,TRUE));
  PT_RUN(sResult, my_test_glue_same_face_point_loops(TRUE,FALSE));
  PT_RUN(sResult, my_test_glue_same_face_point_loops(FALSE,TRUE));
  PT_RUN(sResult, my_test_glue_same_face_point_loops(FALSE,FALSE));

  PT_RUN(sResult, my_test_stale_edgeuse_owner());
  PT_RUN(sResult, my_test_brep_data_attribute_cleanup());
  PT_RUN(sResult, my_test_read_part_rejects_bad_attribute_counts());
  PT_RUN(sResult, my_test_loop_closure_excess());
  PT_RUN(sResult, my_test_validate_required_pointers());
  PT_RUN(sResult, my_test_read_brep_rejects_bad_data());
  PT_RUN(sResult, my_test_read_brep_rejects_value_too_big());
  PT_RUN(sResult, my_test_read_part_rejects_oversized_counts());
  PT_RUN(sResult, my_test_squeeze_isolated_strut());
  PT_RUN(sResult, my_test_squeeze_edge_tracks_removal());
  PT_RUN(sResult, my_test_tracks_changed_objects());
  PT_RUN(sResult, my_test_tracks_nested_geometry_and_resets());
  PT_RUN(sResult, my_test_coaxial_cylinder_merge());
  PT_RUN(sResult, my_test_combine_protoedge());
  PT_RUN(sResult, my_test_merge_curve_frees_unadopted_copies());
  PT_RUN(sResult, my_test_imprint_failure_keeps_adopted_curves());
  PT_RUN(sResult, my_test_overlap_group_on_two_protofaces());
  PT_RUN(sResult, my_test_coaxial_merge_domain());
  PT_RUN(sResult, my_test_surface_cover_domains());
  PT_RUN(sResult, my_test_edge_geometry_repairs());
  PT_RUN(sResult, my_test_reversed_line_join());
  PT_RUN(sResult, my_test_make_face_with_curves_consumes_trims());
  PT_RUN(sResult, my_test_coaxial_merge_orientation());
  PT_RUN(sResult, my_test_copy_crvonsurf_edges());
  PT_RUN(sResult, my_test_read_brep_rejects_bad_indices());
  PT_RUN(sResult, my_test_brep_analytic_mirrors());
  PT_RUN(sResult, my_test_mirror_keeps_line_edges());
  PT_RUN(sResult, my_test_mirror_keeps_circles_and_cylinders());
  PT_RUN(sResult, my_test_mirrored_line_keeps_attributes());
  PT_RUN(sResult, my_test_mirrored_cylinder_keeps_domain());
  PT_RUN(sResult, my_test_transform_torus_tolerance());
  PT_RUN(sResult, my_test_deleted_owner_calls_remove_user());

  // Test Shell vertex creation
  SER(pBrep->MakeShellVertex(pBrep->GetInfiniteRegion(),SmPoint3d(0,0,0),pNewShell,pNewVertex));
  SmVertex *pNewVertex2;
  SER(pBrep->MakeShellVertex(pBrep->GetInfiniteRegion(),SmPoint3d(1,1,1),pNewShell,pNewVertex2));

  SmTArray<SmEdgeuse*> sEdgeuses;

  // Test wire edge creation with vertex
  SmEdge         * pNewEdge;
  SmVertex       * pNewVertex3;
  SmBSplineCurve * pLine = NULL ;
  SER(SmBSplineCurve::CreateLineSegment(sContext,3,pNewVertex->GetPoint(),SmPoint3d(1,0,0),pLine));
  SER(pBrep->MakeWireEdgeVertex(pBrep->GetInfiniteRegion(),pNewVertex,
                                pLine,pLine->GetNaturalInterval(),
                                SM_OT_SAME,SmPoint3d(1,0,0),pNewEdge,pNewVertex3));
  sEdgeuses.Add(pNewEdge->GetPrimaryEdgeuse());

  // Test wire edge creation between vertices
  SER(SmBSplineCurve::CreateLineSegment(sContext,3,
                                        pNewVertex3->GetPoint(),
                                        pNewVertex2->GetPoint(),pLine));
  SER(pBrep->MakeWireEdge(pBrep->GetInfiniteRegion(),pNewVertex3,pNewVertex2,
                          pLine,pLine->GetNaturalInterval(),SM_OT_SAME,pNewEdge));
  sEdgeuses.Add(pNewEdge->GetPrimaryEdgeuse());

  SER(pBrep->MakeEdgeTopology(pBrep->GetInfiniteRegion(),pNewVertex2,pNewVertex,pNewEdge));
  SER(SmBSplineCurve::CreateLineSegment(sContext,3,pNewVertex2->GetPoint(),pNewVertex->GetPoint(),pLine));
  pNewEdge->SetCurve(pLine, TRUE ) ; // TRUE = delete preExisting Edge->Curve - expect none here
                                     // side effect: delete current pSurviveEdge->UVTrimCurve
  pLine->SetOwner( pNewEdge );  // memory leak otherwise
  pNewEdge->SetInterval(pLine->GetNaturalInterval());
  pNewEdge->SetOrientation(SM_OT_SAME);
  sEdgeuses.Add(pNewEdge->GetPrimaryEdgeuse());

  // Now Make a face
  SmTArray<ULONG> sLoops;
  sLoops.Add(3);
//    SmTArray<SmVertex*> sVertexLoops;
//    SmRegion *pNewR;
//    SmShell *pNewS;
//    SmFace *pNewF;
//    SER(pBrep->MakeFaceTopology(pBrep->GetInfiniteRegion(),sLoops,sEdgeuses,sVertexLoops  // increments unlocked mark value
//        pNewR,pNewS,pNewF));


  // Make another vertex and two edges
  SmVertex *pNewVertex4;
  // Test Shell vertex creation
  SER(pBrep->MakeShellVertexTopology(pBrep->GetInfiniteRegion(),pNewShell,pNewVertex4));
  pNewVertex4->SetPoint(SmPoint3d(0,1,0));

  SER(pBrep->MakeEdgeTopology(pBrep->GetInfiniteRegion(),pNewVertex2,pNewVertex4,pNewEdge));
  SER(SmBSplineCurve::CreateLineSegment(sContext,3,
                                        pNewVertex2->GetPoint(),
                                        pNewVertex4->GetPoint(),
                                        pLine));
  pNewEdge->SetCurve(pLine, TRUE ) ; // TRUE = delete preExisting Edge->Curve - expect none here
                                     // side effect: delete current pSurviveEdge->UVTrimCurve
  pLine->SetOwner( pNewEdge );  // memory leak otherwise
  pNewEdge->SetInterval(pLine->GetNaturalInterval());
  pNewEdge->SetOrientation(SM_OT_SAME);
  SmTArray<SmEdgeuse*> sEdgeuses2;
  SmEdgeuse *pEU = (SmEdgeuse*)sEdgeuses[2];
  sEdgeuses2.Add(pEU->GetMate());
  sEdgeuses2.Add(pNewEdge->GetPrimaryEdgeuse());

  SER(pBrep->MakeEdgeTopology(pBrep->GetInfiniteRegion(),pNewVertex4,pNewVertex,pNewEdge));
  SER(SmBSplineCurve::CreateLineSegment(sContext,3,
                                        pNewVertex4->GetPoint(),
                                        pNewVertex->GetPoint(),
                                        pLine));
  pNewEdge->SetCurve(pLine, TRUE ) ; // TRUE = delete preExisting Edge->Curve - expect none here
                                     // side effect: delete current pSurviveEdge->UVTrimCurve
  pLine->SetOwner( pNewEdge );  // memory leak otherwise
  pNewEdge->SetInterval(pLine->GetNaturalInterval());
  pNewEdge->SetOrientation(SM_OT_SAME);
  sEdgeuses2.Add(pNewEdge->GetPrimaryEdgeuse());

#ifdef SM_GFX_CODE
  if (smGet_DoGraphics()) {
      pBrep->Draw();
  }
#endif
  SM_ASSERT(pBrep != NULL) ; delete pBrep; pBrep = NULL ;
  return sResult;

} // end my_test_topology

/***********************************************************************
PURPOSE ---

USAGE NOTES ---
***********************************************************************/
SmStatus my_test_trim_surfaces()
{
    SmContext sContext;
    
    if (TRUE) {
        SmBrep *pNewBrep;
        ULONG ii;

        clock_t start = clock();

        // Was 1000  iters: don't need to wait that long, 100 is plenty.
        // But sm_PrintTime() goes only to the nearest whole second,
        // and 1000 works well for that ... but adds almost a minute to the run.
        // So: Just do 100 then multiply the time by 10.
        for (ii=0; ii<100; ii++) {
            SER(my_test_tsurf_cyl_creation_fast(sContext,pNewBrep, TRUE ));
            delete pNewBrep; pNewBrep=NULL;
        }
        clock_t finish = clock();
        // Multiply the time by 10.
        finish = start + 10 * ( finish - start );
        sm_PrintTime(_T("\nFast Creation: "),start,finish);

        start = clock();

        for (ii=0; ii<100; ii++) {
            SER(my_test_tsurf_cyl_creation_fast(sContext,pNewBrep, FALSE ));
            delete pNewBrep; pNewBrep=NULL;
        }
        finish = clock();
        finish = start + 10 * ( finish - start );
        sm_PrintTime(_T("Not-Fast Creation: "),start,finish);

        start = clock();
 
        for (ii=0; ii<100; ii++) {
            SER(my_test_tsurf_cyl_creation_2d(sContext,pNewBrep));
            delete pNewBrep; pNewBrep=NULL;
        }
        finish = clock();
        finish = start + 10 * ( finish - start );
        sm_PrintTime(_T("Normal 2D Creation: "),start,finish);

        start = clock();
 
        for (ii=0; ii<100; ii++) {
            SER(my_test_tsurf_cyl_creation_3d(sContext,pNewBrep));
            delete pNewBrep; pNewBrep=NULL;
        }
        finish = clock();
        finish = start + 10 * ( finish - start );
        sm_PrintTime(_T("Normal 3D Creation: "),start,finish);
//        return SM_SUCCESS;
    }

    if (TRUE) {
        SmBrep *pBrep;
        SER(my_test_trimming_tools(sContext,pBrep));
        // dumped in the test routine:    pBrep->Dump();
        SM_ASSERT(pBrep != NULL) ; delete pBrep; pBrep = NULL ;
    }


    if (TRUE) {
        SmStatus sm_status;
        
        SmBSplineSurface *sm_surf = NULL ;
        
        SmContext crContext;
        
        SE(SmBSplineSurface::CreateBilinearSurface(
            crContext,
            SmPoint3d(0,0,0),
            SmPoint3d(1,0,0),
            SmPoint3d(0,1,0),
            SmPoint3d(1,1,0),
            sm_surf));
        
        SmTArray<SmBSplineCurve*> sUVCurves;
        SmTArray<SmOrientType> sCurveOrients;
        
        SmTArray<SmPoint2d> sm_points;
        /*
        // case 1
        sm_points.Add(SmPoint2d(0,0));
        sm_points.Add(SmPoint2d(0.5,0));
        sm_points.Add(SmPoint2d(0.5,0.5));
        sm_points.Add(SmPoint2d(0,0.5));
        */
        // case 2
        sm_points.Add(SmPoint2d(0,0));
        sm_points.Add(SmPoint2d(0,0.5));
        sm_points.Add(SmPoint2d(0.5,0.5));
        sm_points.Add(SmPoint2d(0.5,0));
        
        for (ULONG i=0;i<sm_points.GetSize();i++)
        {
            ULONG i1 = i+1;
            if (i1>=sm_points.GetSize())
                i1 = 0;
            
            SmBSplineCurve * pCurve = NULL ;
            
            SE(SmBSplineCurve::CreateLineSegment(crContext,2,sm_points[i],sm_points[i1],pCurve));
            
            sUVCurves.Add(pCurve);
            sCurveOrients.Add(SM_OT_SAME);
        }
        
        SmBrep *sm_brep = new (crContext) SmBrep;
        SmObjDelete sClean( sm_brep );
        sm_brep->SetTolerance(0.001);
        
        SmTArray<ULONG> sCurveLoops;
        sCurveLoops.Add(sUVCurves.GetSize());
        
        SmTArray<SmPoint3d> sLoopPoints;
        SmRegion *pNewRegion;
        SmShell *pNewShell;
        SmFace *pNewFace;
        
        sm_status = sm_brep->MakeFaceWithCurves(
            sm_brep->GetInfiniteRegion(),
            sCurveLoops,
            NULL,
            &sUVCurves,
            sCurveOrients,
            sLoopPoints,
            sm_surf,
            sm_surf->GetNaturalUVDomain(),
            // case 1
            //� SM_OT_SAME,
            // case 2
            SM_OT_OPPOSITE,
            pNewRegion, pNewShell, pNewFace);

        SM_ASSERT(sm_status==SM_SUCCESS);
        SM_ASSERT_VALID( sm_brep );
    }

    
    if (FALSE) {
        SmBrep *pBrep = new (sContext) SmBrep();
        

        SER(pBrep->ReadFromFile(sContext,_T("blue.sm")));

        SmBSplineCurve *pCurve = NULL ;
        SER(SmBSplineCurve::ReadFromFile(sContext,_T("blueCurve1.sm"),pCurve));
        
        SmPoint3d sReferencePoint(944.604, 270.463, 1057.45);        
#ifdef SM_GFX_CODE
        if (smGet_DoGraphics()) {
            smgfx_SetColor(0, 0, 0);
            pBrep->Draw();
            smgfx_SetColor(1, 0, 0);
            pCurve->DrawWDeriv(pCurve->GetNaturalInterval(), 0);
            sReferencePoint.Draw();
            sm_GraphicsLoop();
        }
#endif
        
        SE(pBrep->ProjectAndTrim(*pCurve,             // can increment an unused Mark value
                                  SmVector3d(0,0,1),
                                  sReferencePoint,
                                  SM_TT_KEEP_POINT,
                                  NULL,NULL));
        
#ifdef SM_GFX_CODE
        if (smGet_DoGraphics()) {
            smgfx_Erase();
            smgfx_SetColor(0, 0, 1);
            smgfx_SetLineWidth(4.0);
            pBrep->Draw();
            sm_GraphicsLoop();
        }
#endif
        return SM_SUCCESS;
    }

    SmBrep *pBrep;
    SE(my_test_tsurf_creation(sContext,pBrep));
    SmTArray<SmCurve*> s3DCurves;
    SmTArray<SmFace*> sFaces;
    SmTArray<SmSurface*> sSurfaces;
    // Create a curve and project it down to the brep
    SmBSplineCurve * pCurve = NULL;
    SmTArray<SmPoint3d> sPnts;
    sPnts.Add(SmPoint3d(2,-2,0.5));sPnts.Add(SmPoint3d(3,4,1.0));
    sPnts.Add(SmPoint3d(1,6,1.0));sPnts.Add(SmPoint3d(2,12,0.5));
    pCurve = my_create_nurb(sContext,SmPoint3d(0,0,0),sPnts,3,1,1,0);
    SmObjDelete sCU(pCurve);

    SmPoint3d sReferencePoint(-10,0.5,0.5);

#ifdef SM_GFX_CODE
    if (smGet_DoGraphics()) {
        smgfx_SetColor(0, 0, 0);
        pBrep->Draw();
        smgfx_SetColor(1, 0, 0);
        pCurve->DrawWDeriv(pCurve->GetNaturalInterval(), 0);
        sReferencePoint.Draw();
        //    sm_GraphicsLoop();
    }
#endif

    SE(pBrep->ProjectAndTrim(*pCurve,             // can increment an unused Mark value
                             SmVector3d(0,0,-1),
                             sReferencePoint,
                             SM_TT_KEEP_POINT,
                             NULL,NULL));

#ifdef SM_GFX_CODE
    if (smGet_DoGraphics()) {
        smgfx_Erase();
        smgfx_SetColor(0, 0, 1);
        smgfx_SetLineWidth(4.0);
        pBrep->Draw();
        //    sm_GraphicsLoop();
    }
#endif


//    SE(pBrep->CreateParallelProjectionCurves(sContext,*pCurve,
//       SmVector3d(0,0,-1),NULL,NULL,NULL,&s3DCurves,NULL,&sFaces));
//    for (ULONG j=0; j<sFaces.GetSize(); j++) {
//        sSurfaces.Add(sFaces[j]->GetSurface());
//    }

//    SE(pBrep->TrimSurfaces(s3DCurves,sSurfaces,sReferencePoint,SM_TT_DELETE_POINT));
//    SE(pBrep->TrimSurfaces(s3DCurves,sSurfaces,sReferencePoint,SM_TT_KEEP_POINT));
    SM_ASSERT_VALID( pBrep );
    SM_ASSERT(pBrep != NULL) ; delete pBrep; pBrep = NULL ;

    return SM_SUCCESS;

} // end my_test_trim_surfaces

/***********************************************************************
PURPOSE --- Stress test the various MakeFace routines in SmBrep

USAGE NOTES ---  This is a growing collection of tests inspired by the
    Alias connector
***********************************************************************/
PT_EXPORT SmStatus my_test_MakeFace()
{
    SmContext sContext;
    SmTArray<SmSurface*> sSurfaces;
    SmTArray<SmCurve*> sCurves;
    SmTArray<SmBrep*> sBreps;
    SmTArray<long> sTree;
    SmStatus eStat = SM_SUCCESS;

    // Import single surface, make a naturally trimmed face.
    // Surface is not an exact sphere, it has approximate poles
    {
        if (SM_SUCCESS == SmBrepData::ReadPartFromFile(sContext, _T("../../TestFiles/pt_TestFiles/MakeFace/ApproximateSphere.smp"), sCurves, sSurfaces, sTree, sBreps, SM_ASCII) )
        {
            SM_ASSERT(sSurfaces.GetSize() == 1 && sCurves.GetSize() == 4 && sBreps.GetSize() == 0);

            SmSurface* pSurface = sSurfaces[0];

            SmBrep* pBrep = new (sContext) SmBrep();
            SmFace* pNewFace;
            pBrep->CreateFaceFromSurface(pSurface, pSurface->GetNaturalUVDomain(), pNewFace);

            if (SM_SUCCESS != pBrep->ValidateCounts(1, 1, 2, 0, 0, 1, 2, 2))
            { eStat = SM_ERR; }
        }
        else
        { eStat = SM_ERR; }

    }

    return eStat;
} // end my_test_MakeFace()

/***********************************************************************
PURPOSE --- Stress test the various Brep building algorithms.
    Intended to test imports of non-solid models utilizing
        * MakeFaceWithCurves
        * MakeFacesWithCurves
        * StitchAndOrient
        * ...

USAGE NOTES ---  This is a growing collection of tests inspired by the
    Alias connector
***********************************************************************/
PT_EXPORT SmStatus my_test_brep_import()
{
    SmStatus eStat = SM_SUCCESS;

    if (SM_SUCCESS != my_test_MakeFace() )
    { eStat = SM_ERR; }

    return eStat;
} // end my_test_brep_import
