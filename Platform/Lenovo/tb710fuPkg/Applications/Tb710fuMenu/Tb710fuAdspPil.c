/** @file
  TB710FU Path A (pure UEFI PD fast charge): ADSP PIL + SMP2P + PMIC GLINK + UCSI.

  PD on SM8650 TB710FU is NOT driven by an external FUSB302: it is UCSI over
  PMIC-GLink rpmsg hosted by ADSP (ucsi_glink.c, owner=32779). To negotiate a
  9V PDO in UEFI off-mode charging we must first bring ADSP out of reset via
  TrustZone PIL (PAS_INIT_IMAGE / PAS_MEM_SETUP / PAS_AUTH_AND_RESET).

  Firmware files are loaded from ESP \EFI\TB710FU\ADSP.MBN (pas_id=1) and
  ADSP_DTB.MBN (pas_id=0x24). Gated by ESP \EFI\TB710FU\PD_ENABLE.flag so
  normal boot and charger UI are unaffected until explicitly enabled.

  SPDX-License-Identifier: BSD-2-Clause-Patent
**/

#include <Uefi.h>
#include <PiDxe.h>
#include <Library/BaseLib.h>
#include <Library/BaseMemoryLib.h>
#include <Library/DebugLib.h>
#include <Library/DxeServicesTableLib.h>
#include <Library/IoLib.h>
#include <Library/MemoryAllocationLib.h>
#include <Library/PrintLib.h>
#include <Library/TimerLib.h>
#include <Library/UefiBootServicesTableLib.h>
#include <Library/UefiRuntimeServicesTableLib.h>
#include "Library/Tb710fuPmicLib.h"
#include "Protocol/Tb710fuBattery.h"
#include <Guid/FileInfo.h>
#include <Protocol/SimpleFileSystem.h>
#include <Protocol/EFIScm.h>
#include <Protocol/scm_sip_interface.h>

#define TB_ADSP_PAS_ID        1U
#define TB_ADSP_DTB_PAS_ID    0x24U
#define TB_ADSP_FILE          L"\\EFI\\TB710FU\\ADSP.MBN"
#define TB_ADSP_DTB_FILE      L"\\EFI\\TB710FU\\ADSP_DTB.MBN"
#define TB_PD_ENABLE_FLAG     L"\\EFI\\TB710FU\\PD_ENABLE.flag"
#define TB_PAS_INIT_ONLY_FLAG L"\\EFI\\TB710FU\\PD_PAS_INIT_ONLY.flag"
#define TB_PAS_MEM_ONLY_FLAG  L"\\EFI\\TB710FU\\PD_PAS_MEM_ONLY.flag"
#define TB_SKIP_DTB_FLAG      L"\\EFI\\TB710FU\\PD_SKIP_DTB.flag"
#define TB_PIL_STATUS_FILE    L"\\EFI\\TB710FU\\pil_status.txt"
#define TB_FORCE_CHARGER_FLAG L"\\EFI\\TB710FU\\FORCE_CHARGER.flag"
#define TB_SMP2P_FLAG         L"\\EFI\\TB710FU\\PD_SMP2P.flag"
#define TB_UCSI_PD_FLAG       L"\\EFI\\TB710FU\\PD_UCSI_PD.flag"
#define TB_QRTR_FLAG          L"\\EFI\\TB710FU\\PD_QRTR.flag"
#define TB_CHG_DIAG_FLAG       L"\\EFI\\TB710FU\\PD_CHG_DIAG.flag"
#define TB_QMP_FLAG           L"\\EFI\\TB710FU\\PD_QMP.flag"
#define TB_DTB_AUTH_FLAG      L"\\EFI\\TB710FU\\PD_DTB_AUTH.flag"
#define TB_AUTO_EXIT_FLAG     L"\\EFI\\TB710FU\\PD_AUTO_EXIT.flag"
#define TB_RPMH_TEST_FLAG     L"\\EFI\\TB710FU\\PD_RPMH_TEST.flag"
#define TB_RPMH_VOTE_FLAG     L"\\EFI\\TB710FU\\PD_RPMH_VOTE.flag"
#define TB_SCM_PROBE_FLAG     L"\\EFI\\TB710FU\\PD_SCM_PROBE.flag"
#define TB_GLINK_PROBE_FLAG   L"\\EFI\\TB710FU\\PD_GLINK_PROBE.flag"
#define TB_GLINK_OPEN_FLAG    L"\\EFI\\TB710FU\\PD_GLINK_OPEN.flag"

STATIC VOID TbEspWriteStatus (IN CONST CHAR8 *Text);
STATIC BOOLEAN TbEspFileExists (IN CONST CHAR16 *FileName);
STATIC EFI_STATUS TbSmemAllocAdsp (IN UINT16 Item, IN UINT32 Size, OUT UINT32 *Phys);

/* Cache every ESP PD_* flag once before ADSP is released from reset: after
 * PAS_AUTH_AND_RESET, extra FAT directory lookups have been observed to stall
 * (§781ci/§781cj). Status appends (TbEspWriteStatus) remain for diagnostics. */
STATIC BOOLEAN mPdCached = FALSE;
STATIC BOOLEAN mPdEnable;
STATIC BOOLEAN mPasInitOnly;
STATIC BOOLEAN mPasMemOnly;
STATIC BOOLEAN mSkipDtb;
STATIC BOOLEAN mRpmhTest;
STATIC BOOLEAN mRpmhVote;
STATIC BOOLEAN mScmProbe;
STATIC BOOLEAN mGlinkProbe;
STATIC BOOLEAN mSmp2p;
STATIC BOOLEAN mGlinkOpen;
STATIC BOOLEAN mUcsiPd;
STATIC BOOLEAN mQmp;
STATIC BOOLEAN mDtbAuth;
STATIC BOOLEAN mAutoExit;
STATIC BOOLEAN mQrtr;
STATIC BOOLEAN mChgDiag;
STATIC UINT16  mIpcRtrRcid = 0U;
STATIC UINT16  mIpcRtrLcid = 0U;
STATIC UINT32  mIntentIid[8];
STATIC UINT16  mChanLcid[8];

VOID
Tb710fuCachePath2Flags (
  VOID
  )
{
  /* Production off-mode PD charging: full ADSP PIL/QMP/SMP2P/GLINK bring-up
   * is always enabled when the UEFI charger UI is active; all PD_* test
   * switches and ESP pil_status.txt diagnostics are closed. */
  mPdEnable     = TRUE;
  mPasInitOnly  = FALSE;
  mPasMemOnly   = FALSE;
  mSkipDtb      = FALSE;
  mRpmhTest     = FALSE;
  mRpmhVote     = TRUE;
  mScmProbe     = FALSE;
  mGlinkProbe   = FALSE;
  mSmp2p        = TRUE;
  mGlinkOpen    = TRUE;
  mUcsiPd       = FALSE;
  mQmp          = TRUE;
  mDtbAuth      = TRUE;
  mAutoExit     = FALSE;
  mQrtr         = FALSE;
  mChgDiag      = FALSE;
  mPdCached     = TRUE;
}

/* ELF32 (MDT header is an ELF32 image with hashes appended) */
#define ELF32_ET_EXEC         2U
#define ELF32_EM_HEXAGON      164U   /* adsp.mbn: Hexagon DSP ELF32 */
#define ELF32_EM_DTB          1U     /* adsp_dtb.mbn: DTB payload ELF32 */
#define ELF32_PT_LOAD         1U

typedef struct {
  UINT8   e_ident[16];
  UINT16  e_type;
  UINT16  e_machine;
  UINT32  e_version;
  UINT32  e_entry;
  UINT32  e_phoff;
  UINT32  e_shoff;
  UINT32  e_flags;
  UINT16  e_ehsize;
  UINT16  e_phentsize;
  UINT16  e_phnum;
  UINT16  e_shentsize;
  UINT16  e_shnum;
  UINT16  e_shstrndx;
} TB_ELF32_EHDR;

typedef struct {
  UINT32  p_type;
  UINT32  p_offset;
  UINT32  p_vaddr;
  UINT32  p_paddr;
  UINT32  p_filesz;
  UINT32  p_memsz;
  UINT32  p_flags;
  UINT32  p_align;
} TB_ELF32_PHDR;

STATIC
EFI_STATUS
TbEspReadFile (
  IN  CONST CHAR16   *FileName,
  OUT VOID          **Buffer,
  OUT UINTN          *Size
  )
{
  EFI_STATUS                       Status;
  EFI_HANDLE                      *Handles = NULL;
  UINTN                            Count = 0;
  UINTN                            Index;
  EFI_SIMPLE_FILE_SYSTEM_PROTOCOL *Fs;
  EFI_FILE_PROTOCOL               *Root;
  EFI_FILE_PROTOCOL               *File;
  VOID                            *Data;
  UINTN                            ReadSize;
  UINTN                            Total;
  UINT8                           *Cursor;
  CHAR8                            Line[160];

  *Buffer = NULL;
  *Size = 0;

  Status = gBS->LocateHandleBuffer (ByProtocol,
                  &gEfiSimpleFileSystemProtocolGuid, NULL, &Count, &Handles);
  if (EFI_ERROR (Status) || (Count == 0U)) {
    return EFI_NOT_FOUND;
  }
  for (Index = 0; Index < Count; Index++) {
    Status = gBS->HandleProtocol (Handles[Index],
                   &gEfiSimpleFileSystemProtocolGuid, (VOID **)&Fs);
    if (EFI_ERROR (Status)) {
      continue;
    }
    Status = Fs->OpenVolume (Fs, &Root);
    if (EFI_ERROR (Status)) {
      continue;
    }
    Status = Root->Open (Root, &File, (CHAR16 *)FileName, EFI_FILE_MODE_READ, 0);
    Root->Close (Root);
    if (EFI_ERROR (Status)) {
      AsciiSPrint (Line, sizeof (Line), "TB-PIL OPEN fail %llu\n", (UINT64)Status);
      TbEspWriteStatus (Line);
      continue;
    }
    /* Read in 1 MiB chunks up to 128 MiB; avoids File->GetInfo() size queries. */
    Data = AllocatePool (128U * 1024U * 1024U);
    if (Data == NULL) {
      File->Close (File);
      FreePool (Handles);
      return EFI_OUT_OF_RESOURCES;
    }
    Total = 0;
    Cursor = (UINT8 *)Data;
    while (Total < 128U * 1024U * 1024U) {
      ReadSize = 1024U * 1024U;
      Status = File->Read (File, &ReadSize, Cursor);
      if (EFI_ERROR (Status) || (ReadSize == 0U)) {
        break;
      }
      Total += ReadSize;
      Cursor += ReadSize;
    }
    File->Close (File);
    FreePool (Handles);
    AsciiSPrint (Line, sizeof (Line), "TB-PIL CHUNK read=%llu status=%llu\n",
                 (UINT64)Total, (UINT64)Status);
    TbEspWriteStatus (Line);
    if ((Total == 0U) || (EFI_ERROR (Status))) {
      FreePool (Data);
      return EFI_DEVICE_ERROR;
    }
    *Buffer = Data;
    *Size = Total;
    return EFI_SUCCESS;
  }
  FreePool (Handles);
  return EFI_NOT_FOUND;
}

STATIC
VOID
TbEspWriteStatus (
  IN CONST CHAR8   *Text
  )
{
  EFI_STATUS                       Status;
  EFI_HANDLE                      *Handles = NULL;
  UINTN                            Count = 0;
  UINTN                            Index;
  EFI_SIMPLE_FILE_SYSTEM_PROTOCOL *Fs;
  EFI_FILE_PROTOCOL               *Root;
  EFI_FILE_PROTOCOL               *File;
  UINTN                            Len;

  /* Production: ESP status log disabled. */
  return;
  Len = AsciiStrLen (Text);
  Status = gBS->LocateHandleBuffer (ByProtocol,
                  &gEfiSimpleFileSystemProtocolGuid, NULL, &Count, &Handles);
  if (EFI_ERROR (Status) || (Count == 0U)) {
    return;
  }
  for (Index = 0; Index < Count; Index++) {
    Status = gBS->HandleProtocol (Handles[Index],
                   &gEfiSimpleFileSystemProtocolGuid, (VOID **)&Fs);
    if (EFI_ERROR (Status)) {
      continue;
    }
    Status = Fs->OpenVolume (Fs, &Root);
    if (EFI_ERROR (Status)) {
      continue;
    }
    Status = Root->Open (Root, &File, (CHAR16 *)TB_PIL_STATUS_FILE,
                         EFI_FILE_MODE_CREATE | EFI_FILE_MODE_WRITE | EFI_FILE_MODE_READ,
                         EFI_FILE_ARCHIVE);
    Root->Close (Root);
    if (EFI_ERROR (Status)) {
      continue;
    }
    Status = File->SetPosition (File, 0xFFFFFFFFFFFFFFFFULL);
    if (!EFI_ERROR (Status)) {
      Status = File->Write (File, &Len, (VOID *)Text);
    }
    File->Close (File);
    break;
  }
  FreePool (Handles);
}

STATIC
BOOLEAN
TbEspFileExists (
  IN CONST CHAR16   *FileName
  )
{
  EFI_STATUS                       Status;
  EFI_HANDLE                      *Handles = NULL;
  UINTN                            Count = 0;
  UINTN                            Index;
  EFI_SIMPLE_FILE_SYSTEM_PROTOCOL *Fs;
  EFI_FILE_PROTOCOL               *Root;
  EFI_FILE_PROTOCOL               *File;
  BOOLEAN                          Found = FALSE;

  Status = gBS->LocateHandleBuffer (ByProtocol,
                  &gEfiSimpleFileSystemProtocolGuid, NULL, &Count, &Handles);
  if (EFI_ERROR (Status) || (Count == 0U)) {
    return FALSE;
  }
  for (Index = 0; Index < Count; Index++) {
    Status = gBS->HandleProtocol (Handles[Index],
                   &gEfiSimpleFileSystemProtocolGuid, (VOID **)&Fs);
    if (EFI_ERROR (Status)) {
      continue;
    }
    Status = Fs->OpenVolume (Fs, &Root);
    if (EFI_ERROR (Status)) {
      continue;
    }
    Status = Root->Open (Root, &File, (CHAR16 *)FileName, EFI_FILE_MODE_READ, 0);
    Root->Close (Root);
    if (!EFI_ERROR (Status)) {
      File->Close (File);
      Found = TRUE;
      break;
    }
  }
  FreePool (Handles);
  return Found;
}

STATIC
BOOLEAN
TbPdEnabled (
  VOID
  )
{
  /* PD_ENABLE.flag is a zero-byte sentinel: check existence, not file size. */
  return mPdCached ? mPdEnable : TbEspFileExists (TB_PD_ENABLE_FLAG);
}

/** Direct ARM SMCCC SMC64 call into QSEE. Matches Linux qcom_scm-smc.c:
 *  x0 = ARM_SMCCC_CALL_VAL(STD_CALL, SMC_64, SIP(2), (svc<<8)|cmd)
 *     = 0x42000000 | (svc<<8) | cmd
 *  x1 = param_id (arg count + buffer type encoding), x2..x4 = args.
 *  x0 return: 0 on success, negative errno otherwise.
**/
STATIC
UINT64
TbPilSmc64 (
  IN UINT32  SmcId,
  IN UINT32  ParamId,
  IN UINT64  Arg0,
  IN UINT64  Arg1,
  IN UINT64  Arg2
  )
{
  register UINT64  x0 asm ("x0") = (UINT64)SmcId;
  register UINT64  x1 asm ("x1") = (UINT64)ParamId;
  register UINT64  x2 asm ("x2") = Arg0;
  register UINT64  x3 asm ("x3") = Arg1;
  register UINT64  x4 asm ("x4") = Arg2;

  /* Linux qcom_scm-smc.c: retry while x0 == QCOM_SCM_INTERRUPTED (1). */
  UINTN Retry;
  for (Retry = 0; Retry < 32U; Retry++) {
    __asm__ volatile ("smc #0"
                      : "+r" (x0), "+r" (x1), "+r" (x2), "+r" (x3), "+r" (x4)
                      :
                      : "memory");
    if (x0 != 1ULL) {
      break;
    }
  }
  return x0;
}

STATIC
EFI_STATUS
TbPilCall (
  IN UINT32              SmcId,
  IN UINT32              ParamId,
  IN UINT64              Arg0,
  IN UINT64              Arg1,
  IN UINT64              Arg2
  )
{
  UINT64      Ret;
  UINT32      Smc64 = 0x42000000U | (SmcId & 0x00FFFFFFU);
  CHAR8       Line[160];

  AsciiSPrint (Line, sizeof (Line),
    "TB-PIL BEFORE smc=0x%08x param=0x%08x arg0=%llu arg1=%llu arg2=%llu\n",
    Smc64, ParamId, Arg0, Arg1, Arg2);
  TbEspWriteStatus (Line);

  Ret = TbPilSmc64 (Smc64, ParamId, Arg0, Arg1, Arg2);

  AsciiSPrint (Line, sizeof (Line),
    "TB-PIL AFTER smc=0x%08x ret=%llu\n", Smc64, Ret);
  TbEspWriteStatus (Line);
  DEBUG ((DEBUG_INFO, "TB-PIL: smc=0x%08x param=0x%08x ret=%llu\n", Smc64, ParamId, Ret));
  return (Ret == 0ULL) ? EFI_SUCCESS : EFI_DEVICE_ERROR;
}

/** Allocate a 4K-aligned, physically contiguous, <4 GiB, non-cacheable buffer
 *  for QSEE PAS metadata. Houji (SM8650) empirically: >4 GiB -> 0xffcfffbb,
 *  own SHM bridge -> 0xffcffff6; metadata must be <4 GiB normal non-cacheable
 *  and remain allocated for the lifetime of the temporary ADSP boot.
**/
STATIC
EFI_PHYSICAL_ADDRESS
TbAllocLowUcMetadata (
  IN UINTN  Pages
  )
{
  EFI_MEMORY_DESCRIPTOR *Map = NULL;
  UINTN                  MapSize = 0;
  UINTN                  MapKey;
  UINTN                  DescSize;
  UINT32                 DescVer;
  EFI_MEMORY_DESCRIPTOR *Desc;
  UINTN                  Index;
  EFI_PHYSICAL_ADDRESS   Base = 0;
  EFI_STATUS             Status;

  Status = gBS->GetMemoryMap (&MapSize, Map, &MapKey, &DescSize, &DescVer);
  MapSize += 4096U;
  Map = AllocatePool (MapSize);
  if (Map == NULL) {
    return 0ULL;
  }
  Status = gBS->GetMemoryMap (&MapSize, Map, &MapKey, &DescSize, &DescVer);
  if (EFI_ERROR (Status)) {
    FreePool (Map);
    return 0ULL;
  }
  Desc = Map;
  for (Index = 0; Index < MapSize / DescSize; Index++) {
    EFI_PHYSICAL_ADDRESS Candidate = Desc->PhysicalStart;
    if ((Desc->Type == EfiConventionalMemory) &&
        (Desc->NumberOfPages >= Pages) &&
        (Candidate + Pages * 4096U <= 0x100000000ULL)) {
      Status = gBS->AllocatePages (AllocateAddress, EfiBootServicesData,
                                   Pages, &Candidate);
      if (!EFI_ERROR (Status)) {
        Status = gDS->SetMemorySpaceAttributes (Candidate, Pages * 4096U, EFI_MEMORY_UC);
        {
          CHAR8  Line[128];
          AsciiSPrint (Line, sizeof (Line),
            "TB-PIL UC attr phys=0x%llx -> %llu\n", Candidate, (UINT64)Status);
          TbEspWriteStatus (Line);
        }
        Base = Candidate;
        break;
      }
    }
    Desc = (EFI_MEMORY_DESCRIPTOR *)((UINT8 *)Desc + DescSize);
  }
  FreePool (Map);
  return Base;
}

STATIC
EFI_STATUS
TbPilLoadImage (
  IN UINT32              PasId,
  IN CONST CHAR16       *FileName
  )
{
  EFI_STATUS       Status;
  VOID            *Image;
  UINTN            Size;
  TB_ELF32_EHDR   *Ehdr;
  TB_ELF32_PHDR   *Phdr;
  UINTN            Index;
  UINTN            SegSize;

  {
    CHAR8  Line[128];
    AsciiSPrint (Line, sizeof (Line), "TB-PIL LOAD pas=%u file=%s\n", PasId, "ESP");
    TbEspWriteStatus (Line);
  }
  Status = TbEspReadFile (FileName, &Image, &Size);
  {
    CHAR8  Line[128];
    AsciiSPrint (Line, sizeof (Line), "TB-PIL READ pas=%u size=%llu status=%llu\n",
                 PasId, (UINT64)Size, (UINT64)Status);
    TbEspWriteStatus (Line);
  }
  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_WARN, "TB-PIL: cannot load %s (%r)\n", FileName, Status));
    return Status;
  }
  if (Size < sizeof (TB_ELF32_EHDR)) {
    FreePool (Image);
    return EFI_INVALID_PARAMETER;
  }
  Ehdr = (TB_ELF32_EHDR *)Image;
  if ((Ehdr->e_ident[0] != 0x7FU) || (Ehdr->e_ident[1] != 'E') ||
      (Ehdr->e_ident[2] != 'L') || (Ehdr->e_ident[3] != 'F') ||
      (Ehdr->e_type != ELF32_ET_EXEC) ||
      ((Ehdr->e_machine != ELF32_EM_HEXAGON) && (Ehdr->e_machine != ELF32_EM_DTB)) ||
      (Ehdr->e_phnum == 0U) || (Ehdr->e_phentsize != sizeof (TB_ELF32_PHDR))) {
    CHAR8  Line[128];
    AsciiSPrint (Line, sizeof (Line),
      "TB-PIL BAD ELF pas=%u magic=%02x%02x%02x%02x type=%u mach=%u phnum=%u phent=%u\n",
      PasId, Ehdr->e_ident[0], Ehdr->e_ident[1], Ehdr->e_ident[2], Ehdr->e_ident[3],
      Ehdr->e_type, Ehdr->e_machine, Ehdr->e_phnum, Ehdr->e_phentsize);
    TbEspWriteStatus (Line);
    DEBUG ((DEBUG_WARN, "TB-PIL: %s bad ELF32 header\n", FileName));
    FreePool (Image);
    return EFI_UNSUPPORTED;
  }
  if ((UINTN)Ehdr->e_phoff + (UINTN)Ehdr->e_phnum * sizeof (TB_ELF32_PHDR) > Size) {
    FreePool (Image);
    return EFI_INVALID_PARAMETER;
  }

  /* 1. PAS_INIT_IMAGE: authenticate MDT header in <4 GiB non-cacheable memory,
   *    physically contiguous 4K aligned, no SHM bridge (houji SM8650 r263). */
  {
    EFI_PHYSICAL_ADDRESS MdtPhys = TbAllocLowUcMetadata (16U); /* 64 KiB */
    CHAR8                Line[160];
    UINTN                MdtSize = (Size < 65536U) ? Size : 65536U;
    if (MdtPhys == 0ULL) {
      TbEspWriteStatus ("TB-PIL NO LOW UC MEMORY <4GiB\n");
      FreePool (Image);
      return EFI_OUT_OF_RESOURCES;
    }
    /* Linux qcom_mdt_read_metadata(): ELF header + phdrs immediately followed
     * by the QCOM_MDT_TYPE_HASH segment (flags bit24 == 2), no padding between. */
    {
      TB_ELF32_PHDR *Ph = (TB_ELF32_PHDR *)((UINT8 *)Image + Ehdr->e_phoff);
      UINT32 EhdrSize = Ph[0].p_filesz;
      UINT32 HashOff = 0U, HashSize = 0U;
      UINTN  J;
      for (J = 1; J < Ehdr->e_phnum; J++) {
        if (((Ph[J].p_flags >> 24U) & 7U) == 2U) {
          HashOff = Ph[J].p_offset;
          HashSize = Ph[J].p_filesz;
          break;
        }
      }
      MdtSize = 0U;
      if ((EhdrSize >= sizeof (TB_ELF32_EHDR)) &&
          (EhdrSize <= 65536U) &&
          (HashOff != 0U) && (HashSize != 0U) &&
          (EhdrSize + HashSize <= 65536U) &&
          ((UINTN)HashOff + HashSize <= Size)) {
        CopyMem ((VOID *)(UINTN)MdtPhys, Image, EhdrSize);
        CopyMem ((VOID *)(UINTN)(MdtPhys + EhdrSize), (UINT8 *)Image + HashOff, HashSize);
        MdtSize = EhdrSize + HashSize;
      }
      AsciiSPrint (Line, sizeof (Line),
        "TB-PIL MDT pas=%u phys=0x%llx (<4GiB UC) ehdr=%u hash=0x%x/%u mdt=%u\\n",
        PasId, MdtPhys, EhdrSize, HashOff, HashSize, (UINT32)MdtSize);
      TbEspWriteStatus (Line);
      if (MdtSize == 0U) {
        FreePool (Image);
        return EFI_INVALID_PARAMETER;
      }
    }
    Status = TbPilCall (TZ_PIL_INIT_ID, TZ_PIL_INIT_ID_PARAM_ID,
                        (UINT64)PasId, MdtPhys, 0ULL);
  }
  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_ERROR, "TB-PIL: PAS_INIT_IMAGE pas=%u failed %r\n", PasId, Status));
    FreePool (Image);
    return Status;
  }

  if (mPasInitOnly) {
    TbEspWriteStatus ("TB-PIL STEP1 INIT_ONLY (no MEM_SETUP/AUTH_RESET)\n");
    FreePool (Image);
    return EFI_SUCCESS;
  }

  /* 2. Follow Linux drivers/soc/qcom/mdt_loader.c: compute min/max/relocate,
   *    call PAS_MEM_SETUP once with carveout base when relocatable, and copy
   *    each loadable PT_LOAD segment to its carveout-relative destination. */
  {
    UINT32       MinAddr = 0xFFFFFFFFU;
    UINT32       MaxAddr = 0U;
    BOOLEAN      Relocate = FALSE;
    UINT32       Carveout = (PasId == TB_ADSP_PAS_ID) ? 0x9DF00000U : 0x9DE80000U;
    CHAR8        Line[160];

    Phdr = (TB_ELF32_PHDR *)((UINT8 *)Image + Ehdr->e_phoff);
    for (Index = 0; Index < Ehdr->e_phnum; Index++) {
      const TB_ELF32_PHDR *P = &Phdr[Index];
      UINT32 FlagType = P->p_flags & (7U << 24);
      if ((P->p_type != ELF32_PT_LOAD) || (FlagType == (2U << 24)) || (P->p_memsz == 0U)) {
        continue;
      }
      if (P->p_flags & (1U << 27)) {
        Relocate = TRUE;
      }
      if (P->p_paddr < MinAddr) {
        MinAddr = P->p_paddr;
      }
      if (P->p_paddr + P->p_memsz > MaxAddr) {
        MaxAddr = (P->p_paddr + P->p_memsz + 4095U) & ~4095U;
      }
    }
    AsciiSPrint (Line, sizeof (Line),
      "TB-PIL MDT pas=%u relocate=%u min=0x%08x max=0x%08x span=0x%08x carveout=0x%08x\n",
      PasId, (UINT32)Relocate, MinAddr, MaxAddr, MaxAddr - MinAddr, Carveout);
    TbEspWriteStatus (Line);

    if (Relocate) {
      Status = TbPilCall (TZ_PIL_MEM_ID, TZ_PIL_MEM_ID_PARAM_ID,
                          (UINT64)PasId, (UINT64)Carveout, (UINT64)(MaxAddr - MinAddr));
      if (EFI_ERROR (Status)) {
        FreePool (Image);
        return Status;
      }
    }
    for (Index = 0; Index < Ehdr->e_phnum; Index++) {
      const TB_ELF32_PHDR *P = &Phdr[Index];
      UINT32 FlagType = P->p_flags & (7U << 24);
      UINT32 Dst;
      if ((P->p_type != ELF32_PT_LOAD) || (FlagType == (2U << 24)) || (P->p_memsz == 0U)) {
        continue;
      }
      if ((UINTN)P->p_offset + P->p_filesz > Size) {
        FreePool (Image);
        return EFI_INVALID_PARAMETER;
      }
      Dst = Relocate ? (Carveout + (P->p_paddr - MinAddr)) : P->p_paddr;
      if (P->p_filesz != 0U) {
        CopyMem ((VOID *)(UINTN)Dst,
                 (VOID *)((UINT8 *)Image + P->p_offset), P->p_filesz);
      }
      if (P->p_memsz > P->p_filesz) {
        ZeroMem ((VOID *)(UINTN)(Dst + P->p_filesz), P->p_memsz - P->p_filesz);
      }
      SegSize = P->p_memsz;
      AsciiSPrint (Line, sizeof (Line),
        "TB-PIL SEG pas=%u idx=%u dst=0x%08x filesz=0x%x memsz=0x%x\n",
        PasId, (UINT32)Index, Dst, P->p_filesz, SegSize);
      TbEspWriteStatus (Line);
    }
  }

  if (mPasMemOnly) {
    TbEspWriteStatus ("TB-PIL STEP2 MEM_SETUP done (no AUTH_RESET)\n");
    FreePool (Image);
    return EFI_SUCCESS;
  }

  /* 3. PAS_AUTH_AND_RESET: authenticate all segments and release from reset. */
  Status = TbPilCall (TZ_PIL_AUTH_RESET_ID, TZ_PIL_AUTH_RESET_ID_PARAM_ID,
                      (UINT64)PasId, 0ULL, 0ULL);
  DEBUG ((DEBUG_INFO, "TB-PIL: %s pas=%u auth_and_reset -> %r\n", FileName, PasId, Status));
  FreePool (Image);
  return Status;
}

/**
  Bring up ADSP + ADSP_DTB via QSEE PIL. Called only when
  \EFI\TB710FU\PD_ENABLE.flag exists (Path A PD fast-charge bring-up).
**/
EFI_STATUS
Tb710fuAdspPilBringUp (
  VOID
  )
{
  EFI_STATUS         Status;

  TbEspWriteStatus ("TB-PIL ENTER\n");
  if (!TbPdEnabled ()) {
    TbEspWriteStatus ("TB-PIL PD_ENABLE.flag missing\n");
    return EFI_NOT_FOUND;
  }
  TbEspWriteStatus ("TB-PIL flag found; direct SMC64\n");

  if (mDtbAuth || !mSkipDtb) {
    Status = TbPilLoadImage (TB_ADSP_DTB_PAS_ID, TB_ADSP_DTB_FILE);
    if (EFI_ERROR (Status)) {
      DEBUG ((DEBUG_WARN, "TB-PIL: ADSP_DTB load failed %r (continuing)\n", Status));
    }
  }
  Status = TbPilLoadImage (TB_ADSP_PAS_ID, TB_ADSP_FILE);
  {
    CHAR8  Line[96];
    AsciiSPrint (Line, sizeof (Line), "TB-PIL FINAL ADSP bring-up -> %llu\n", (UINT64)Status);
    TbEspWriteStatus (Line);
  }
  DEBUG ((DEBUG_INFO, "TB-PIL: ADSP bring-up -> %r\n", Status));
  return Status;
}

/**
  One-shot development hook: if \EFI\TB710FU\FORCE_CHARGER.flag exists, delete
  it and return TRUE so UefiMain enters RunUefiChargerUi() directly. Lets us
  iterate on Path A (ADSP PIL / GLink / UCSI) without depending on a physical
  charger-insertion PON trigger.
**/
BOOLEAN
Tb710fuForceChargerOnce (
  VOID
  )
{
  /* Test interface closed in production. */
  return FALSE;

  EFI_STATUS                       Status;
  EFI_HANDLE                      *Handles = NULL;
  UINTN                            Count = 0;
  UINTN                            Index;
  EFI_SIMPLE_FILE_SYSTEM_PROTOCOL *Fs;
  EFI_FILE_PROTOCOL               *Root;
  EFI_FILE_PROTOCOL               *File;

  Status = gBS->LocateHandleBuffer (ByProtocol,
                  &gEfiSimpleFileSystemProtocolGuid, NULL, &Count, &Handles);
  if (EFI_ERROR (Status) || (Count == 0U)) {
    return FALSE;
  }
  for (Index = 0; Index < Count; Index++) {
    Status = gBS->HandleProtocol (Handles[Index],
                   &gEfiSimpleFileSystemProtocolGuid, (VOID **)&Fs);
    if (EFI_ERROR (Status)) {
      continue;
    }
    Status = Fs->OpenVolume (Fs, &Root);
    if (EFI_ERROR (Status)) {
      continue;
    }
    Status = Root->Open (Root, &File, (CHAR16 *)TB_FORCE_CHARGER_FLAG,
                         EFI_FILE_MODE_READ | EFI_FILE_MODE_WRITE, 0);
    Root->Close (Root);
    if (EFI_ERROR (Status)) {
      continue;
    }
    File->Delete (File);   /* FatDelete() closes the handle itself */
    FreePool (Handles);
    DEBUG ((DEBUG_INFO, "TB-PIL: FORCE_CHARGER.flag consumed\n"));
    return TRUE;
  }
  FreePool (Handles);
  return FALSE;
}

/* -------------------------------------------------------------------------
 * D0a: read-only cmd-db probe (no RSC writes, no PAS SMC, zero crash risk).
 * SM8650 cmd-db reserved-memory @ 0x81C60000, size 0x20000 (DTB qcom,cmd-db).
 * Gated by \EFI\TB710FU\PD_RPMH_TEST.flag; results in pil_status.txt.
 * ------------------------------------------------------------------------- */
#define TB_CMDDB_BASE         0x81C60000U
#define TB_CMDDB_SIZE         0x20000U
#define TB_CMDDB_MAX_SLV      8U

typedef struct {
  UINT16  SlvId;
  UINT16  HeaderOffset;
  UINT16  DataOffset;
  UINT16  Cnt;
  UINT16  Version;
  UINT16  Reserved[3];
} TB_CMDDB_RSC_HDR;

typedef struct {
  UINT8   Id[8];
  UINT32  Priority[2];
  UINT32  Addr;
  UINT16  Len;
  UINT16  Offset;
} TB_CMDDB_ENTRY;

STATIC
UINT32
TbCmdDbReadAddr (
  IN CONST UINT8  *Db,
  IN CONST CHAR8  *Name
  )
{
  CONST UINT8           *Data;
  CONST TB_CMDDB_RSC_HDR *Hdr;
  CONST TB_CMDDB_ENTRY  *Ent;
  UINT8                  Key[8];
  UINTN                  Index;
  UINTN                  Len;
  UINTN                  J;

  ZeroMem (Key, sizeof (Key));
  Len = AsciiStrLen (Name);
  if (Len > sizeof (Key)) {
    Len = sizeof (Key);
  }
  CopyMem (Key, Name, Len);

  Data = Db + sizeof (UINT32) + 4U + TB_CMDDB_MAX_SLV * sizeof (TB_CMDDB_RSC_HDR);
  Hdr  = (CONST TB_CMDDB_RSC_HDR *)(Db + sizeof (UINT32) + 4U);
  for (Index = 0; Index < TB_CMDDB_MAX_SLV; Index++) {
    if (Hdr[Index].SlvId == 0U) {
      break;
    }
    Ent = (CONST TB_CMDDB_ENTRY *)(Data + Hdr[Index].HeaderOffset);
    for (J = 0; J < Hdr[Index].Cnt; J++, Ent++) {
      if (CompareMem (Ent->Id, Key, sizeof (Key)) == 0) {
        return Ent->Addr;
      }
    }
  }
  return 0U;
}

VOID
Tb710fuRpmhProbe (
  VOID
  )
{
  /* Test interface closed in production. */
  return;

  CONST UINT8 *Db = (CONST UINT8 *)(UINTN)TB_CMDDB_BASE;
  STATIC CONST CHAR8 *Names[] = {
    "lcx.lvl", "lmx.lvl", "cx.lvl", "mx.lvl", "cxo_clk",
    "ddr.lvl", "lpass_lpicx_noc", "mc_virt", "lpass.lvl"
  };
  CHAR8  Line[160];
  UINTN  Index;

  if (!mRpmhTest) {
    return;
  }
  TbEspWriteStatus ("=== D0a RPMH cmd-db probe ===\n");
  AsciiSPrint (Line, sizeof (Line), "CMDDB magic=%02x%02x%02x%02x ver=%u\n",
    Db[4], Db[5], Db[6], Db[7], *(CONST UINT32 *)Db);
  TbEspWriteStatus (Line);
  if ((Db[4] != 0xdbU) || (Db[5] != 0x30U) || (Db[6] != 0x03U) || (Db[7] != 0x0cU)) {
    TbEspWriteStatus ("CMDDB BAD MAGIC\n");
    return;
  }
  for (Index = 0; Index < ARRAY_SIZE (Names); Index++) {
    UINT32 Addr = TbCmdDbReadAddr (Db, Names[Index]);
    AsciiSPrint (Line, sizeof (Line), "CMDDB %a -> 0x%08x\n", Names[Index], Addr);
    TbEspWriteStatus (Line);
  }
  /* Raw dump of cmd-db entries (read-only) to verify table layout. */
  {
    CONST TB_CMDDB_RSC_HDR *Hdr = (CONST TB_CMDDB_RSC_HDR *)(Db + 8U);
    CONST UINT8            *Data = Db + 8U + TB_CMDDB_MAX_SLV * sizeof (TB_CMDDB_RSC_HDR);
    for (Index = 0; Index < TB_CMDDB_MAX_SLV; Index++) {
      UINTN J;
      UINTN Cnt = Hdr[Index].Cnt;
      CONST TB_CMDDB_ENTRY *Ent;
      if (Hdr[Index].SlvId == 0U) {
        break;
      }
      AsciiSPrint (Line, sizeof (Line), "CMDDB slv=%u hdr_off=%u data_off=%u cnt=%u\n",
        Hdr[Index].SlvId, Hdr[Index].HeaderOffset, Hdr[Index].DataOffset, (UINT32)Cnt);
      TbEspWriteStatus (Line);
      Ent = (CONST TB_CMDDB_ENTRY *)(Data + Hdr[Index].HeaderOffset);
      for (J = 0; J < Cnt && J < 16U; J++, Ent++) {
        AsciiSPrint (Line, sizeof (Line),
          "  %02x%02x%02x%02x%02x%02x%02x%02x addr=0x%08x len=%u\n",
          Ent->Id[0], Ent->Id[1], Ent->Id[2], Ent->Id[3],
          Ent->Id[4], Ent->Id[5], Ent->Id[6], Ent->Id[7], Ent->Addr, Ent->Len);
        TbEspWriteStatus (Line);
      }
    }
  }
  AsciiSPrint (Line, sizeof (Line),
    "RSC drv0=0x17a00000 drv1=0x17a10000 drv2=0x17a20000 tcs_off=0xd00 drv_id=2\n");
  TbEspWriteStatus (Line);
}

/* -------------------------------------------------------------------------
 * D0b: minimal RPMH RSC AMC active-only votes (still NO PAS SMC).
 * Mirrors Linux drivers/soc/qcom/rpmh-rsc.c on apps_rsc drv-2 @ 0x17a20000,
 * qcom,tcs-offset=0xd00, ACTIVE_TCS=tcs_id 0 (qcom,tcs-config <2 3> first).
 * Gated by \EFI\TB710FU\PD_RPMH_VOTE.flag.
 * ------------------------------------------------------------------------- */
#define TB_RSC_DRV2_BASE      0x17A20000U
#define TB_RSC_TCS_BASE_OFF   0xD00U
#define TB_RSC_TCS_STRIDE     672U        /* RSC_DRV_TCS_OFFSET ver_3_0 */
#define TB_RSC_CMD_STRIDE_V3  24U
#define TB_RSC_CMD_STRIDE_V2  20U
#define TB_TCS_AMC_ENABLE     BIT16
#define TB_TCS_AMC_TRIGGER    BIT24
#define TB_CMD_MSGID_WRITE    BIT16
#define TB_CMD_MSGID_RESP     BIT8
#define TB_CMD_STATUS_COMPL   BIT16

typedef struct {
  UINT32  IrqEnable;
  UINT32  IrqStatus;
  UINT32  IrqClear;
  UINT32  Ctrl;
  UINT32  CmdEnable;
  UINT32  MsgId;
  UINT32  Addr;
  UINT32  Data;
  UINT32  Status;
  UINT32  CmdStride;
} TB_RSC_REGS;

STATIC
VOID
TbRscInitRegs (
  OUT TB_RSC_REGS *R
  )
{
  UINT32  DrvId = MmioRead32 (TB_RSC_DRV2_BASE + 0U);
  UINTN   Tcs = TB_RSC_DRV2_BASE + TB_RSC_TCS_BASE_OFF; /* ACTIVE_TCS id=0 */

  R->CmdStride = ((DrvId >> 16U) & 0xFFU) >= 3U
                   ? TB_RSC_CMD_STRIDE_V3 : TB_RSC_CMD_STRIDE_V2;
  R->IrqEnable = (UINT32)(Tcs + 0x00U);   /* RSC_DRV_IRQ_ENABLE */
  R->IrqStatus = (UINT32)(Tcs + 0x04U);   /* RSC_DRV_IRQ_STATUS */
  R->IrqClear  = (UINT32)(Tcs + 0x08U);   /* RSC_DRV_IRQ_CLEAR */
  R->Ctrl      = (UINT32)(Tcs + 0x24U);   /* ver_3_0 RSC_DRV_CONTROL */
  R->CmdEnable = (UINT32)(Tcs + 0x2CU);   /* ver_3_0 RSC_DRV_CMD_ENABLE */
  R->MsgId     = (UINT32)(Tcs + 0x34U);   /* ver_3_0 RSC_DRV_CMD_MSGID */
  R->Addr      = (UINT32)(Tcs + 0x38U);   /* ver_3_0 RSC_DRV_CMD_ADDR */
  R->Data      = (UINT32)(Tcs + 0x3CU);   /* ver_3_0 RSC_DRV_CMD_DATA */
  R->Status    = (UINT32)(Tcs + 0x40U);   /* ver_3_0 RSC_DRV_CMD_STATUS */
  if (R->CmdStride == TB_RSC_CMD_STRIDE_V2) {
    R->IrqEnable = (UINT32)(Tcs + 0x00U);
    R->IrqStatus = (UINT32)(Tcs + 0x04U);
    R->IrqClear  = (UINT32)(Tcs + 0x08U);
    R->Ctrl      = (UINT32)(Tcs + 0x14U);
    R->CmdEnable = (UINT32)(Tcs + 0x1CU);
    R->MsgId     = (UINT32)(Tcs + 0x30U);
    R->Addr      = (UINT32)(Tcs + 0x34U);
    R->Data      = (UINT32)(Tcs + 0x38U);
    R->Status    = (UINT32)(Tcs + 0x3CU);
  }
}

STATIC
EFI_STATUS
TbRpmhVoteActive (
  IN CONST TB_RSC_REGS *R,
  IN UINT32             Addr,
  IN UINT32             Data
  )
{
  UINT32  Ctrl;
  UINT32  Timeout;

  /* 1. Clear AMC trigger then enable (HW requirement before re-arming). */
  Ctrl = MmioRead32 (R->Ctrl);
  MmioWrite32 (R->Ctrl, Ctrl & ~TB_TCS_AMC_TRIGGER);
  for (Timeout = 0; Timeout < 10000U; Timeout++) {
    if ((MmioRead32 (R->Ctrl) & ~TB_TCS_AMC_TRIGGER) ==
        (Ctrl & ~TB_TCS_AMC_TRIGGER)) {
      break;
    }
  }
  Ctrl = MmioRead32 (R->Ctrl);
  MmioWrite32 (R->Ctrl, Ctrl & ~TB_TCS_AMC_ENABLE);
  for (Timeout = 0; Timeout < 10000U; Timeout++) {
    if ((MmioRead32 (R->Ctrl) & TB_TCS_AMC_ENABLE) == 0U) {
      break;
    }
  }

  /* 2. Enable TCS0 IRQ and program cmd slot 0 (WRITE, LEN=8, RESP_REQ). */
  MmioWrite32 (R->IrqClear, BIT0);
  MmioWrite32 (R->IrqEnable, MmioRead32 (R->IrqEnable) | BIT0);
  MmioWrite32 (R->MsgId, TB_CMD_MSGID_WRITE | TB_CMD_MSGID_RESP | 8U);
  MmioWrite32 (R->Addr, Addr);
  MmioWrite32 (R->Data, Data);
  MmioWrite32 (R->CmdEnable, MmioRead32 (R->CmdEnable) | BIT0);

  /* 3. Arm AMC and trigger. */
  MmioWrite32 (R->Ctrl, TB_TCS_AMC_ENABLE);
  for (Timeout = 0; Timeout < 10000U; Timeout++) {
    if ((MmioRead32 (R->Ctrl) & TB_TCS_AMC_ENABLE) != 0U) {
      break;
    }
  }
  MmioWrite32 (R->Ctrl, TB_TCS_AMC_ENABLE | TB_TCS_AMC_TRIGGER);

  /* 4. Wait for IRQ_STATUS bit0 (matches Linux tcs_tx_done), then reclaim TCS. */
  for (Timeout = 0; Timeout < 1000000U; Timeout++) {
    if ((MmioRead32 (R->IrqStatus) & BIT0) != 0U) {
      Ctrl = MmioRead32 (R->Ctrl);
      MmioWrite32 (R->Ctrl, Ctrl & ~TB_TCS_AMC_TRIGGER);
      MmioWrite32 (R->Ctrl, Ctrl & ~(TB_TCS_AMC_TRIGGER | TB_TCS_AMC_ENABLE));
      MmioWrite32 (R->CmdEnable, 0U);
      MmioWrite32 (R->IrqClear, BIT0);
      return EFI_SUCCESS;
    }
  }
  return EFI_TIMEOUT;
}

VOID
Tb710fuRpmhVote (
  VOID
  )
{
  TB_RSC_REGS  R;
  CHAR8        Line[160];
  UINT32       DrvId;
  UINTN        Index;
  STATIC CONST struct { CONST CHAR8 *Name; UINT32 Addr; UINT32 Data; } Votes[] = {
    { "lcx.lvl", 0x30030U, 0x180U },
    { "lmx.lvl", 0x30040U, 0x180U },
    { "cx.lvl",  0x30000U, 0x80U  },
    { "xo.lvl",  0x300D0U, 0x80U  },
    /* coreboot bluey CL90851/90852: BCM LP0 vote 0x60004001 required for LPASS;
       SM8650 cmd-db address for LP0 is 0x50050 (verified from debugfs). */
    { "LP0(bcm)", 0x50050U, 0x60004001U },
  };

  if (!mRpmhVote) {
    return;
  }
  DrvId = MmioRead32 (TB_RSC_DRV2_BASE);
  TbRscInitRegs (&R);
  AsciiSPrint (Line, sizeof (Line),
    "=== D0b RPMH drv2=0x17a20000 id=0x%08x ver=%u cmd_stride=%u ===\n",
    DrvId, (DrvId >> 16U) & 0xFFU, R.CmdStride);
  TbEspWriteStatus (Line);
  for (Index = 0; Index < ARRAY_SIZE (Votes); Index++) {
    EFI_STATUS Status = TbRpmhVoteActive (&R, Votes[Index].Addr, Votes[Index].Data);
    AsciiSPrint (Line, sizeof (Line), "VOTE %a 0x%08x=0x%08x -> %llu\n",
      Votes[Index].Name, Votes[Index].Addr, Votes[Index].Data, (UINT64)Status);
    TbEspWriteStatus (Line);
  }
  TbEspWriteStatus ("D0b DONE (no PAS SMC called)\n");
}

/* -------------------------------------------------------------------------
 * D0c: read-only QSEE ABI calibration (IS_CALL_AVAIL, no PAS SMC).
 * Linux __qcom_scm_is_call_available(): x0=0x42000601, x1=1,
 * x2=(SIP<<24)|(svc<<8)|cmd; x0=1 if available, 0 if not.
 * Gated by \EFI\TB710FU\PD_SCM_PROBE.flag.
 * ------------------------------------------------------------------------- */
#define TB_SCM_INFO_AVAIL    0x42000601U

VOID
Tb710fuScmAbiProbe (
  VOID
  )
{
  /* Test interface closed in production. */
  return;

  STATIC CONST struct { UINT32 CallId; UINT32 Query; } Queries[] = {
    { 0x42000601U, 0x02000601U },  /* ARM_64 self */
    { 0x02000601U, 0x02000601U },  /* ARM_32 self */
    { 0x02000601U, 0x02000201U },  /* ARM_32 PIL INIT */
    { 0x02000601U, 0x02000202U },  /* ARM_32 PIL MEM */
    { 0x02000601U, 0x02000205U },  /* ARM_32 PIL AUTH_RESET */
    { 0x42000601U, 0x02000201U },  /* ARM_64 PIL INIT */
  };
  CHAR8   Line[160];
  UINTN   Index;

  if (!mScmProbe) {
    return;
  }
  TbEspWriteStatus ("=== D0c QSEE IS_CALL_AVAIL probe (read-only) ===\n");
  {
    UINT64 Ver = TbPilSmc64 (0x80000000U, 0ULL, 0ULL, 0ULL, 0ULL);
    AsciiSPrint (Line, sizeof (Line), "SMCCC VERSION 0x80000000 -> 0x%llx (expect 0x10000)\n", Ver);
    TbEspWriteStatus (Line);
  }
  for (Index = 0; Index < ARRAY_SIZE (Queries); Index++) {
    UINT64 Ret = TbPilSmc64 (Queries[Index].CallId, 1U,
                             (UINT64)Queries[Index].Query, 0ULL, 0ULL);
    AsciiSPrint (Line, sizeof (Line),
      "AVAIL call=0x%08x query=0x%08x -> ret=%llu\n",
      Queries[Index].CallId, Queries[Index].Query, Ret);
    TbEspWriteStatus (Line);
  }
  TbEspWriteStatus ("D0c DONE (no PAS called)\n");
}

/* -------------------------------------------------------------------------
 * A2a: read-only SMEM / GLINK descriptor probe (no writes, no SMC).
 * SM8650 SMEM @ 0x81D00000 + 0x200000 (DTB reserved-memory).
 * Header: proc_comm[4](64B) + version[32](128B) + 4 u32(16B) + toc[512]
 *   => toc[0] at 0xD0; each toc entry = {allocated, offset, size, aux_base}.
 * GLINK native xprt items: 478=32B descriptor, 479=16K TX FIFO, 480=16K RX FIFO.
 * Gated by \EFI\TB710FU\PD_GLINK_PROBE.flag.
 * ------------------------------------------------------------------------- */
#define TB_SMEM_BASE          0x81D00000U
#define TB_SMEM_TOC_OFF       0xD0U

VOID
Tb710fuGlinkProbe (
  VOID
  )
{
  /* Test interface closed in production. */
  return;

  CHAR8  Line[160];
  CONST UINT32 *Desc = (CONST UINT32 *)(UINTN)0x81E9F030U;

  if (!mGlinkProbe) {
    return;
  }
  TbEspWriteStatus ("=== A2a fixed-address SMEM/GLINK probe ===\n");
  AsciiSPrint (Line, sizeof (Line),
    "GLINK desc@0x81e9f030 tx_tail=%u tx_head=%u rx_tail=%u rx_head=%u\n",
    Desc[0], Desc[1], Desc[2], Desc[3]);
  TbEspWriteStatus (Line);
  AsciiSPrint (Line, sizeof (Line),
    "SMEM init=0x%08x free=0x%08x avail=0x%08x\n",
    MmioRead32 (TB_SMEM_BASE + 0xC0U),
    MmioRead32 (TB_SMEM_BASE + 0xC4U),
    MmioRead32 (TB_SMEM_BASE + 0xC8U));
  TbEspWriteStatus (Line);
  TbEspWriteStatus ("A2a DONE (read-only)\n");
}

/* -------------------------------------------------------------------------
 * Path 2: SMP2P ready + SMEM private allocator + GLINK native + UCSI/PMIC GLINK.
 *
 * Authoritative TB710FU/SM8650 parameters (Linux sm8650.dtsi + live SMEM probe):
 *   SMP2P APSS(0):ADSP(2)  qcom,smem = <443 inbound>, <429 outbound>
 *   SMP2P header "$SMP" (0x504d5324), 340 bytes = 20B hdr + 16*(16B name+4B val)
 *   IPCC @ 0x406000, SEND_ID @ +0x0C = (client<<16)|signal:
 *     client 3 (LPASS), signal 0 (GLINK_QMP) = 0x00030000
 *     client 3 (LPASS), signal 2 (SMP2P)     = 0x00030002
 *   GLINK SMEM items: 478=32B desc [tx_tail,tx_head,rx_tail,rx_head],
 *                     479=16KiB TX FIFO, 480=16KiB RX FIFO
 *   PMIC GLINK rpmsg channel: "PMIC_RTR_ADSP_APPS" (NOT "pmic_glink")
 *   UCSI owner = 32779, type = 1 (REQ_RESP), opcode 0x11 READ_BUF / 0x12 WRITE_BUF
 * All PD_* flags are cached by Tb710fuCachePath2Flags() before ADSP reset release.
 * ------------------------------------------------------------------------- */
#define TB_GLINK_FIFO_SIZE    16384U
#define TB_IPCC_SEND_ID       0x40600CU
#define TB_IPCC_SMP2P         0x00030002U
#define TB_IPCC_ADSP_GLINK    0x00030000U
#define TB_IPCC_RECV_CLEAR     0x40601CU   /* WRITE-ONLY (qcom-ipcc.c) */
#define TB_IPCC_RECV_ENABLE    0x406014U   /* WRITE-ONLY (qcom_ipcc_unmask_irq) */
#define TB_GLINK_LCID         1U
#define TB_PMIC_GLINK_CH      "PMIC_RTR_ADSP_APPS"

#define GLINK_CMD_VERSION        0U
#define GLINK_CMD_VERSION_ACK    1U
#define GLINK_CMD_OPEN           2U
#define GLINK_CMD_CLOSE          3U
#define GLINK_CMD_OPEN_ACK       4U
#define GLINK_CMD_INTENT         5U
#define GLINK_CMD_RX_DONE        6U
#define GLINK_CMD_RX_INTENT_REQ  7U
#define GLINK_CMD_RX_INTENT_REQ_ACK 8U
#define GLINK_CMD_TX_DATA        9U
#define GLINK_CMD_CLOSE_ACK      11U
#define GLINK_CMD_TX_DATA_CONT   12U
#define GLINK_CMD_READ_NOTIF     13U
#define GLINK_CMD_SIGNALS        15U
#define GLINK_VERSION_1          1U
#define GLINK_FEATURE_INTENTLESS (1U << 1)
#define GLINK_FEATURE_INTENT_REUSE (1U << 0) /* Linux qcom_glink_smem.c */

#define SMP2P_MAGIC     0x504D5324U   /* "$SMP" */
#define SMP2P_SIZE      340U
#define SMP2P_FEATURE_SSR_ACK 1U

STATIC UINT32   mGlinkDesc = 0U;
STATIC UINT32   mGlinkTxFifo = 0U;
STATIC UINT32   mGlinkRxFifo = 0U;
STATIC UINT16   mPmicRcid = 0U;
STATIC UINT16   mPmicLcid = 0U;
STATIC UINT16   mGlinkNextLcid = 1U;
STATIC BOOLEAN  mPmicOpen = FALSE;
STATIC UINT32   mSmp2pOutPhys = 0U;
STATIC BOOLEAN  mSmemPtableLogged = FALSE;

STATIC
VOID
TbGlinkFifoRead (
  IN  UINT32  FifoBase,
  IN  UINT32  Tail,
  OUT VOID   *Dst,
  IN  UINTN   Len
  )
{
  UINT8 *Out = (UINT8 *)Dst;
  UINTN  First = TB_GLINK_FIFO_SIZE - Tail;
  if (First > Len) {
    First = Len;
  }
  CopyMem (Out, (VOID *)(UINTN)(FifoBase + Tail), First);
  if (Len > First) {
    CopyMem (Out + First, (VOID *)(UINTN)FifoBase, Len - First);
  }
}

STATIC
VOID
TbGlinkFifoWrite (
  IN  UINT32        FifoBase,
  IN  UINT32        Head,
  IN CONST VOID    *Src,
  IN  UINTN         Len
  )
{
  CONST UINT8 *In = (CONST UINT8 *)Src;
  UINTN        First = TB_GLINK_FIFO_SIZE - Head;
  if (First > Len) {
    First = Len;
  }
  CopyMem ((VOID *)(UINTN)(FifoBase + Head), In, First);
  if (Len > First) {
    CopyMem ((VOID *)(UINTN)FifoBase, In + First, Len - First);
  }
}

STATIC
EFI_STATUS
TbGlinkTx (
  IN CONST VOID *Data,
  IN UINTN       Len
  )
{
  volatile UINT32 *Desc = (volatile UINT32 *)(UINTN)mGlinkDesc;
  UINT32           Tail = Desc[0];
  UINT32           Head = Desc[1];
  UINT32           Avail = (Tail <= Head)
                             ? (TB_GLINK_FIFO_SIZE - Head + Tail)
                             : (Tail - Head);
  UINTN            Aligned = (Len + 7U) & ~7U;
  if ((Avail < 16U) || (Aligned > Avail - 16U)) {
    return EFI_OUT_OF_RESOURCES;
  }
  TbGlinkFifoWrite (mGlinkTxFifo, Head, Data, Aligned);
  Head = (Head + (UINT32)Aligned) % TB_GLINK_FIFO_SIZE;
  __asm__ volatile ("dmb sy" ::: "memory");
  Desc[1] = Head;
  __asm__ volatile ("dmb sy" ::: "memory");
  MmioWrite32 (TB_IPCC_SEND_ID, TB_IPCC_ADSP_GLINK);
  MmioWrite32 (TB_IPCC_RECV_CLEAR, TB_IPCC_ADSP_GLINK);
  /* Retry doorbell with 2ms spacing (IPCC edge re-trigger) if ADSP RX idle. */
  {
    UINT32 Kick;
    UINT32 Before = Desc[0];
    for (Kick = 0; Kick < 500U; Kick++) {
      if (Desc[0] >= Head) {
        break;
      }
      if ((Kick == 100U) || (Kick == 200U) || (Kick == 300U) || (Kick == 400U)) {
        MmioWrite32 (TB_IPCC_SEND_ID, TB_IPCC_ADSP_GLINK);
      }
      MicroSecondDelay (10U);
    }
    {
      CHAR8 Line[160];
      CONST UINT32 *W = (CONST UINT32 *)Data;
      AsciiSPrint (Line, sizeof (Line),
        "GLINK TX cmd=%u p1=%u p2=%u len=%u tail %u->%u head=%u kick=%u\n",
        (UINT32)*(CONST UINT16 *)Data, (UINT32)*(CONST UINT16 *)(Data + 2U),
        (Len >= 4U) ? W[1] : 0U, (UINT32)Len, Before, Desc[0], Head, Kick);
      TbEspWriteStatus (Line);
    }
  }
  return EFI_SUCCESS;
}

/* Frame length is command-dependent: payload length is NOT param2 for control
 * frames (param2 holds features/priority). This was the A2b0 RX framing bug. */
STATIC
UINTN
TbGlinkFrameLen (
  IN UINT16  Cmd,
  IN UINT32  Param2,
  IN CONST UINT8 *Frame,
  IN UINTN   MaxLen
  )
{
  switch (Cmd) {
  case GLINK_CMD_OPEN:
    return 8U + (((Param2 & 0xFFFFU) + 7U) & ~7U);
  case GLINK_CMD_INTENT:
    return 8U + (Param2 * 8U);
  case GLINK_CMD_TX_DATA:
  case GLINK_CMD_TX_DATA_CONT:
    if (MaxLen < 16U) {
      return 0U;
    }
    return 16U + ((UINTN)*(CONST UINT32 *)(Frame + 8U));
  case GLINK_CMD_VERSION:
  case GLINK_CMD_VERSION_ACK:
  case GLINK_CMD_OPEN_ACK:
  case GLINK_CMD_CLOSE:
  case GLINK_CMD_CLOSE_ACK:
  case GLINK_CMD_RX_DONE:
  case GLINK_CMD_RX_INTENT_REQ:
  case GLINK_CMD_RX_INTENT_REQ_ACK:
  case GLINK_CMD_READ_NOTIF:
  case GLINK_CMD_SIGNALS:
  default:
    return 8U;
  }
}

STATIC
EFI_STATUS
TbGlinkRx (
  OUT VOID   *Data,
  OUT UINTN  *Len,
  IN  UINTN   MaxLen,
  IN  UINT32  TimeoutMs
  )
{
  volatile UINT32 *Desc = (volatile UINT32 *)(UINTN)mGlinkDesc;
  UINT32           Iter;
  UINT8           *Hdr = (UINT8 *)Data;
  UINT16           Cmd;
  UINT32           Param2;
  UINTN            Total;
  UINT32           Tail;

  for (Iter = 0; Iter < TimeoutMs; Iter++) {
    if (Desc[3] != Desc[2]) {
      break;
    }
    MicroSecondDelay (1000U);
  }
  if (Desc[3] == Desc[2]) {
    return EFI_TIMEOUT;
  }
  Tail = Desc[2];
  if (MaxLen < 8U) {
    return EFI_BUFFER_TOO_SMALL;
  }
  TbGlinkFifoRead (mGlinkRxFifo, Tail, Hdr, 8U);
  Cmd    = *(UINT16 *)(Hdr + 0U);
  Param2 = *(UINT32 *)(Hdr + 4U);
  Total  = TbGlinkFrameLen (Cmd, Param2, Hdr, MaxLen);
  if ((Total < 8U) || (Total > MaxLen)) {
    return EFI_BUFFER_TOO_SMALL;
  }
  if (Total > 8U) {
    TbGlinkFifoRead (mGlinkRxFifo, (Tail + 8U) % TB_GLINK_FIFO_SIZE,
                     Hdr + 8U, Total - 8U);
  }
  Desc[2] = (Tail + (UINT32)Total) % TB_GLINK_FIFO_SIZE;
  __asm__ volatile ("dmb sy" ::: "memory");
  *Len = Total;
  return EFI_SUCCESS;
}

/* Allocate/find an item in the APSS(0):ADSP(2) private SMEM partition.
 * Mirrors Linux qcom_smem_alloc_private(): bounded scan of every valid $PRT
 * partition first (existing items return their pointer, like -EEXIST), then
 * allocate in the partition whose hosts are (0,2), preferring it. */
STATIC
EFI_STATUS
TbSmemAllocAdsp (
  IN  UINT16   Item,
  IN  UINT32   Size,
  OUT UINT32  *Phys
  )
{
  CONST UINT8 *Base = (CONST UINT8 *)(UINTN)TB_SMEM_BASE;
  CONST UINT8 *Ptable = Base + 0x200000U - 0x1000U;
  UINT32       NEntries;
  UINT32       Pe;
  UINT32       AlignedSize = (Size + 7U) & ~7U;
  UINT32       BestPe = 0xFFFFFFFFU;
  CHAR8        Line[160];

  *Phys = 0U;
  if ((Ptable[0] != '$') || (Ptable[1] != 'T') ||
      (Ptable[2] != 'O') || (Ptable[3] != 'C')) {
    return EFI_NOT_FOUND;
  }
  NEntries = *(CONST UINT32 *)(Ptable + 8U);
  if (NEntries > 16U) {
    NEntries = 16U;
  }
  if (!mSmemPtableLogged) {
    AsciiSPrint (Line, sizeof (Line), "SMEM PTABLE entries=%u\n", NEntries);
    TbEspWriteStatus (Line);
    for (Pe = 0; Pe < NEntries; Pe++) {
      CONST UINT8 *E = Ptable + 32U + Pe * 48U;
      UINT32 POff = *(CONST UINT32 *)(E + 0U);
      UINT32 PSize = *(CONST UINT32 *)(E + 4U);
      UINT16 H0 = *(CONST UINT16 *)(E + 12U);
      UINT16 H1 = *(CONST UINT16 *)(E + 14U);
      /* SMEM region is 2 MiB; PTABLE occupies the last 4 KiB (0x1FF000). */
      if ((POff == 0U) || (PSize == 0U) ||
          (POff > 0x1FF000U) || (PSize > 0x1FF000U) ||
          (POff + PSize > 0x1FF000U)) {
        continue;
      }
      AsciiSPrint (Line, sizeof (Line),
        "SMEM PART[%u] off=0x%x size=0x%x h0=%u h1=%u\n",
        Pe, POff, PSize, H0, H1);
      TbEspWriteStatus (Line);
    }
    mSmemPtableLogged = TRUE;
  }

  /* 1. Look for an existing item in any valid partition. */
  for (Pe = 0; Pe < NEntries; Pe++) {
    CONST UINT8 *E = Ptable + 32U + Pe * 48U;
    UINT32 POff = *(CONST UINT32 *)(E + 0U);
    UINT32 PSize = *(CONST UINT32 *)(E + 4U);
    UINT16 H0 = *(CONST UINT16 *)(E + 12U);
    UINT16 H1 = *(CONST UINT16 *)(E + 14U);
    UINT8 *Part;
    UINT32 FreeOff;
    UINT32 CachedOff;
    UINT32 Off;
    UINT32 Iter;

    /* Only the exact APSS(0):ADSP(2) private partition may be touched. */
    if ((POff < 32U) || (PSize < 64U) || (H0 != 0U) || (H1 != 2U) ||
        (POff > 0x1FF000U) || (PSize > 0x1FF000U) ||
        (POff + PSize > 0x1FF000U)) {
      continue;
    }
    Part = (UINT8 *)(Base + POff);
    if ((Part[0] != '$') || (Part[1] != 'P') ||
        (Part[2] != 'R') || (Part[3] != 'T')) {
      continue;
    }
    FreeOff = *(CONST UINT32 *)(Part + 12U);
    CachedOff = *(CONST UINT32 *)(Part + 16U);
    if ((FreeOff < 32U) || (FreeOff > PSize) ||
        (CachedOff > PSize) || (FreeOff > CachedOff)) {
      continue;
    }
    Off = 32U;
    for (Iter = 0; (Iter < 256U) && (Off + 16U <= FreeOff); Iter++) {
      UINT16 Canary = *(CONST UINT16 *)(Part + Off + 0U);
      UINT16 It = *(CONST UINT16 *)(Part + Off + 2U);
      UINT32 Sz = *(CONST UINT32 *)(Part + Off + 4U);
      UINT16 Pad = *(CONST UINT16 *)(Part + Off + 10U);
      if (Canary != 0xA5A5U) {
        break;
      }
      if (It == Item) {
        *Phys = (UINT32)(UINTN)(Part + Off + 16U + Pad);
        return EFI_SUCCESS;
      }
      if ((Sz == 0U) && (Pad == 0U)) {
        break;
      }
      if ((Sz > PSize) || (Pad > Sz) || (Off > PSize - 16U - Pad - Sz)) {
        break;
      }
      Off += 16U + Pad + Sz;
    }
    if ((H0 == 0U) && (H1 == 2U)) {
      BestPe = Pe;
      break;
    }
  }

  if (BestPe == 0xFFFFFFFFU) {
    return EFI_NOT_FOUND;
  }
  {
    CONST UINT8 *E = Ptable + 32U + BestPe * 48U;
    UINT32 POff = *(CONST UINT32 *)(E + 0U);
    UINT32 PSize = *(CONST UINT32 *)(E + 4U);
    UINT8 *Part = (UINT8 *)(Base + POff);
    UINT32 FreeOff = *(CONST UINT32 *)(Part + 12U);
    UINT32 CachedOff = *(CONST UINT32 *)(Part + 16U);
    UINT32 Off = FreeOff;
    if ((Off + 16U + AlignedSize > CachedOff) ||
        (Off + 16U + AlignedSize > PSize)) {
      return EFI_OUT_OF_RESOURCES;
    }
    *(UINT16 *)(Part + Off + 0U) = 0xA5A5U;
    *(UINT16 *)(Part + Off + 2U) = Item;
    *(UINT32 *)(Part + Off + 4U) = AlignedSize;
    *(UINT16 *)(Part + Off + 8U) = (UINT16)(AlignedSize - Size);
    *(UINT16 *)(Part + Off + 10U) = 0U;
    *(UINT32 *)(Part + Off + 12U) = 0U;
    ZeroMem (Part + Off + 16U, AlignedSize);
    __asm__ volatile ("dmb sy" ::: "memory");
    *(UINT32 *)(Part + 12U) = Off + 16U + AlignedSize;
    *Phys = (UINT32)(UINTN)(Part + Off + 16U);
    AsciiSPrint (Line, sizeof (Line),
      "SMEM ALLOC item=%u part=%u phys=0x%08x size=%u\n",
      Item, BestPe, *Phys, Size);
    TbEspWriteStatus (Line);
    return EFI_SUCCESS;
  }
}

/* AOSS QMP (0x0C300000, 0x400): qcom_aoss.c qmp_open() + qmp_send().
 * Linux q6v5_prepare() must send "{class: image, res: load_state, name: adsp,
 * val: on}" BEFORE PAS_AUTH_AND_RESET; without it AOSS holds ADSP in load
 * state and no firmware executes (PAS returns 0, SMP2P/GLINK stay zero).
 * Doorbell: IPCC (client=0 AOP, signal=0 GLINK_QMP) => SEND_ID = 0x00000000. */
#define TB_QMP_BASE         0x0C300000U
#define TB_IPCC_AOP_QMP     0x00000000U
#define QMP_MAGIC           0x4D41494CU    /* "mail" */
#define QMP_VERSION         1U
#define QMP_STATE_UP        0x0000FFFFU
#define QMP_MSG_LEN         64U
/* Descriptor word indices (byte offset / 4) */
#define Q_UCORE_LINK        3U   /* 0x0c */
#define Q_UCORE_LINK_ACK    4U   /* 0x10 */
#define Q_UCORE_CH          5U   /* 0x14 */
#define Q_UCORE_CH_ACK      6U   /* 0x18 */
#define Q_MCORE_LINK        9U   /* 0x24 */
#define Q_MCORE_LINK_ACK    10U  /* 0x28 */
#define Q_MCORE_CH          11U  /* 0x2c */
#define Q_MCORE_CH_ACK      12U  /* 0x30 */
#define Q_MCORE_MBOX_SIZE   13U  /* 0x34 */
#define Q_MCORE_MBOX_OFF    14U  /* 0x38 */

/* SMEM (0x81D00000, 2 MiB) is "no-map" in Linux DT and accessed via
 * ioremap_wc; UEFI must mark it EFI_MEMORY_UC before any GLINK/SMP2P FIFO
 * CopyMem(), otherwise TX payload stays in WB cache and ADSP sees stale data. */
VOID
Tb710fuSetSmemUc (
  VOID
  )
{
  EFI_STATUS Status;
  CHAR8      Line[128];

  if (!mPdCached || !mPdEnable) {
    return;
  }
  Status = gDS->SetMemorySpaceAttributes (0x81D00000ULL, 0x200000ULL, EFI_MEMORY_UC);
  AsciiSPrint (Line, sizeof (Line), "SMEM UC 0x81D00000+0x200000 -> %llu\n", (UINT64)Status);
  TbEspWriteStatus (Line);
}

VOID
Tb710fuAossQmpPrepare (
  VOID
  )
{
  volatile UINT32 *Q = (volatile UINT32 *)(UINTN)TB_QMP_BASE;
  UINT32           Off;
  UINT32           Size;
  UINT32           Wait;
  CHAR8            Line[160];
  UINT32           Words[QMP_MSG_LEN / 4U];
  CONST CHAR8     *Msg = "{class: image, res: load_state, name: adsp, val: on}";
  UINT32           MsgLen;
  UINT32           Index;

  if (!mQmp) {
    return;
  }
  TbEspWriteStatus ("=== P2 AOSS QMP prepare (load_state adsp on) ===\n");
  AsciiSPrint (Line, sizeof (Line),
    "QMP magic=%08x ver=%u uc_link=%08x u_link_ack=%08x m_link=%08x m_link_ack=%08x\n",
    Q[0], Q[1], Q[Q_UCORE_LINK], Q[Q_UCORE_LINK_ACK], Q[Q_MCORE_LINK], Q[Q_MCORE_LINK_ACK]);
  TbEspWriteStatus (Line);
  Off = Q[Q_MCORE_MBOX_OFF];
  Size = Q[Q_MCORE_MBOX_SIZE];
  AsciiSPrint (Line, sizeof (Line),
    "QMP mbox off=0x%x size=0x%x uc_ch=%08x uc_ch_ack=%08x m_ch=%08x m_ch_ack=%08x\n",
    Off, Size, Q[Q_UCORE_CH], Q[Q_UCORE_CH_ACK], Q[Q_MCORE_CH], Q[Q_MCORE_CH_ACK]);
  TbEspWriteStatus (Line);
  if ((Q[0] != QMP_MAGIC) || (Q[1] != QMP_VERSION) ||
      (Off < 0x40U) || (Size < QMP_MSG_LEN) ||
      (Off + Size > 0x400U)) {
    TbEspWriteStatus ("QMP descriptor invalid\n");
    return;
  }

  /* qmp_open(): ack UCORE link, raise MCORE link, kick, wait ack */
  Q[Q_UCORE_LINK_ACK] = Q[Q_UCORE_LINK];
  Q[Q_MCORE_LINK] = QMP_STATE_UP;
  MmioWrite32 (TB_IPCC_SEND_ID, TB_IPCC_AOP_QMP);
  for (Wait = 0; Wait < 1000U; Wait++) {
    if (Q[Q_MCORE_LINK_ACK] == QMP_STATE_UP) {
      break;
    }
    MicroSecondDelay (1000U);
  }
  if (Q[Q_MCORE_LINK_ACK] != QMP_STATE_UP) {
    AsciiSPrint (Line, sizeof (Line), "QMP link ack timeout wait=%ums\n", Wait);
    TbEspWriteStatus (Line);
    return;
  }
  Q[Q_MCORE_CH] = QMP_STATE_UP;
  MmioWrite32 (TB_IPCC_SEND_ID, TB_IPCC_AOP_QMP);
  for (Wait = 0; Wait < 1000U; Wait++) {
    if (Q[Q_UCORE_CH] == QMP_STATE_UP) {
      break;
    }
    MicroSecondDelay (1000U);
  }
  if (Q[Q_UCORE_CH] != QMP_STATE_UP) {
    AsciiSPrint (Line, sizeof (Line), "QMP ucore ch timeout wait=%ums\n", Wait);
    TbEspWriteStatus (Line);
    return;
  }
  Q[Q_UCORE_CH_ACK] = Q[Q_UCORE_CH];
  MmioWrite32 (TB_IPCC_SEND_ID, TB_IPCC_AOP_QMP);
  for (Wait = 0; Wait < 1000U; Wait++) {
    if (Q[Q_MCORE_CH_ACK] == QMP_STATE_UP) {
      break;
    }
    MicroSecondDelay (1000U);
  }
  if (Q[Q_MCORE_CH_ACK] != QMP_STATE_UP) {
    AsciiSPrint (Line, sizeof (Line), "QMP mcore ch ack timeout wait=%ums\n", Wait);
    TbEspWriteStatus (Line);
    return;
  }
  TbEspWriteStatus ("QMP OPEN ok\n");

  /* qmp_send(): 32-bit only message RAM; first word = length (64), then data */
  MsgLen = (UINT32)AsciiStrLen (Msg);
  if (MsgLen >= QMP_MSG_LEN) {
    return;
  }
  ZeroMem (Words, sizeof (Words));
  CopyMem (Words, Msg, MsgLen);
  for (Index = 0; Index < QMP_MSG_LEN / 4U; Index++) {
    MmioWrite32 (TB_QMP_BASE + Off + 4U + Index * 4U, Words[Index]);
  }
  MmioWrite32 (TB_QMP_BASE + Off, QMP_MSG_LEN);
  __asm__ volatile ("dmb sy" ::: "memory");
  MmioWrite32 (TB_IPCC_SEND_ID, TB_IPCC_AOP_QMP);
  for (Wait = 0; Wait < 1000U; Wait++) {
    if (MmioRead32 (TB_QMP_BASE + Off) == 0U) {
      break;
    }
    MicroSecondDelay (1000U);
  }
  AsciiSPrint (Line, sizeof (Line),
    "QMP SEND load_state adsp on wait=%ums len=%u\n",
    Wait, MmioRead32 (TB_QMP_BASE + Off));
  TbEspWriteStatus (Line);
}

/* Read-only search for an existing item in the exact APSS(0):ADSP(2) private
 * partition. ADSP writes inbound SMP2P item 443 itself; AP must NOT preallocate
 * it (topaz-woa Pas.c: stale 443/480 => require full power-off). */
STATIC
EFI_STATUS
TbSmemFindAdsp (
  IN  UINT16   Item,
  OUT UINT32  *Phys
  )
{
  CONST UINT8 *Base = (CONST UINT8 *)(UINTN)TB_SMEM_BASE;
  CONST UINT8 *Ptable = Base + 0x200000U - 0x1000U;
  UINT32       NEntries;
  UINT32       Pe;

  *Phys = 0U;
  if ((Ptable[0] != '$') || (Ptable[1] != 'T') ||
      (Ptable[2] != 'O') || (Ptable[3] != 'C')) {
    return EFI_NOT_FOUND;
  }
  NEntries = *(CONST UINT32 *)(Ptable + 8U);
  if (NEntries > 16U) {
    NEntries = 16U;
  }
  for (Pe = 0; Pe < NEntries; Pe++) {
    CONST UINT8 *E = Ptable + 32U + Pe * 48U;
    UINT32 POff = *(CONST UINT32 *)(E + 0U);
    UINT32 PSize = *(CONST UINT32 *)(E + 4U);
    UINT16 H0 = *(CONST UINT16 *)(E + 12U);
    UINT16 H1 = *(CONST UINT16 *)(E + 14U);
    UINT8 *Part;
    UINT32 FreeOff;
    UINT32 Off;
    UINT32 Iter;

    if ((POff < 32U) || (PSize < 64U) || (H0 != 0U) || (H1 != 2U) ||
        (POff > 0x1FF000U) || (PSize > 0x1FF000U) ||
        (POff + PSize > 0x1FF000U)) {
      continue;
    }
    Part = (UINT8 *)(Base + POff);
    if ((Part[0] != '$') || (Part[1] != 'P') ||
        (Part[2] != 'R') || (Part[3] != 'T')) {
      continue;
    }
    FreeOff = *(CONST UINT32 *)(Part + 12U);
    if ((FreeOff < 32U) || (FreeOff > PSize)) {
      continue;
    }
    Off = 32U;
    for (Iter = 0; (Iter < 256U) && (Off + 16U <= FreeOff); Iter++) {
      UINT16 Canary = *(CONST UINT16 *)(Part + Off + 0U);
      UINT16 It = *(CONST UINT16 *)(Part + Off + 2U);
      UINT32 Sz = *(CONST UINT32 *)(Part + Off + 4U);
      UINT16 Pad = *(CONST UINT16 *)(Part + Off + 10U);
      if (Canary != 0xA5A5U) {
        break;
      }
      if (It == Item) {
        *Phys = (UINT32)(UINTN)(Part + Off + 16U + Pad);
        return EFI_SUCCESS;
      }
      if ((Sz == 0U) && (Pad == 0U)) {
        break;
      }
      if ((Sz > PSize) || (Pad > Sz) || (Off > PSize - 16U - Pad - Sz)) {
        break;
      }
      Off += 16U + Pad + Sz;
    }
  }
  return EFI_NOT_FOUND;
}

/* SMP2P outbound (APSS:0 -> ADSP:2) item 429 must be valid BEFORE ADSP is
 * released from reset; ADSP waits for "$SMP" + version + "master-kernel". */
VOID
Tb710fuSmp2pInit (
  VOID
  )
{
  UINT8  *Out;
  UINT32  S1;
  UINT32  InPre = 0U;
  CHAR8   Line[160];

  if (!mSmp2p) {
    return;
  }
  TbEspWriteStatus ("=== P2 SMP2P init (before PAS_AUTH_RESET) ===\n");
  S1 = TbSmemAllocAdsp (429U, SMP2P_SIZE, &mSmp2pOutPhys);
  TbSmemFindAdsp (443U, &InPre);        /* read-only; ADSP must allocate 443 */
  AsciiSPrint (Line, sizeof (Line),
    "SMP2P ALLOC out=0x%08x(%llu) in_preexist=0x%08x\n",
    mSmp2pOutPhys, (UINT64)S1, InPre);
  TbEspWriteStatus (Line);
  if ((mSmp2pOutPhys == 0U) || EFI_ERROR (S1)) {
    return;
  }
  Out = (UINT8 *)(UINTN)mSmp2pOutPhys;
  ZeroMem (Out, SMP2P_SIZE);
  *(UINT32 *)(Out + 0U) = SMP2P_MAGIC;
  Out[4] = 1U;                          /* version = 1 */
  Out[5] = SMP2P_FEATURE_SSR_ACK;       /* features[23:0] = 1 */
  *(UINT16 *)(Out + 8U) = 0U;           /* local_pid = APSS */
  *(UINT16 *)(Out + 10U) = 2U;          /* remote_pid = ADSP */
  *(UINT16 *)(Out + 12U) = 16U;         /* total_entries */
  *(UINT16 *)(Out + 14U) = 3U;          /* master-kernel, rdbg, sleepstate */
  *(UINT32 *)(Out + 16U) = 0U;          /* flags */
  CopyMem (Out + 20U,  "master-kernel", 13U);
  *(UINT32 *)(Out + 36U) = 0U;          /* stop bit clear */
  CopyMem (Out + 40U,  "rdbg", 4U);
  *(UINT32 *)(Out + 56U) = 0U;
  CopyMem (Out + 60U,  "sleepstate", 10U);
  *(UINT32 *)(Out + 76U) = 1U;          /* bit0 = apps awake (topaz Pas.c) */
  __asm__ volatile ("dmb sy" ::: "memory");
  MmioWrite32 (TB_IPCC_SEND_ID, TB_IPCC_SMP2P);
  AsciiSPrint (Line, sizeof (Line),
    "SMP2P OUT magic=%08x hdr=%08x %08x entries=3 sleepstate=1\n",
    *(UINT32 *)(Out + 0U), *(UINT32 *)(Out + 4U), *(UINT32 *)(Out + 8U));
  TbEspWriteStatus (Line);
}

VOID
Tb710fuSmp2pWait (
  VOID
  )
{
  UINT8  *In;
  UINT32  Wait;
  UINT32  InPhys = 0U;
  UINT32  SlaveVal = 0U;
  CHAR8   Line[160];

  if (!mSmp2p) {
    return;
  }
  TbEspWriteStatus ("=== P2 SMP2P wait ADSP inbound (443) ===\n");
  for (Wait = 0; Wait < 5000U; Wait++) {
    if (!EFI_ERROR (TbSmemFindAdsp (443U, &InPhys))) {
      In = (UINT8 *)(UINTN)InPhys;
      if ((*(volatile UINT32 *)(In + 0U) == SMP2P_MAGIC) &&
          (In[4] != 0U) &&
          (*(volatile UINT16 *)(In + 14U) != 0U)) {
        UINT16 VCnt = *(volatile UINT16 *)(In + 14U);
        UINT16 Vi;
        if (VCnt > 16U) {
          VCnt = 16U;
        }
        SlaveVal = 0U;
        for (Vi = 0; Vi < VCnt; Vi++) {
          UINT8 *E = In + 20U + Vi * 20U;
          if (AsciiStrCmp ((CONST CHAR8 *)E, "slave-kernel") == 0) {
            SlaveVal = *(volatile UINT32 *)(E + 16U);
          }
        }
        if ((SlaveVal & 0x6U) == 0x6U) {
          break;
        }
      }
    }
    if ((Wait % 200U) == 0U) {
      MmioWrite32 (TB_IPCC_SEND_ID, TB_IPCC_SMP2P);
    }
    MicroSecondDelay (1000U);
  }
  if (InPhys != 0U) {
    In = (UINT8 *)(UINTN)InPhys;
    AsciiSPrint (Line, sizeof (Line),
      "SMP2P IN wait=%ums phys=0x%08x magic=%08x ver=%u hdr=%08x %08x slave=0x%x\n",
      Wait, InPhys, *(volatile UINT32 *)(In + 0U), In[4],
      *(volatile UINT32 *)(In + 8U), *(volatile UINT32 *)(In + 12U), SlaveVal);
    TbEspWriteStatus (Line);
  } else {
    AsciiSPrint (Line, sizeof (Line), "SMP2P IN wait=%ums not allocated\n", Wait);
    TbEspWriteStatus (Line);
  }
  MmioWrite32 (TB_IPCC_SEND_ID, TB_IPCC_SMP2P);
}

VOID
Tb710fuGlinkOpen (
  VOID
  )
{
  UINT8        Tx[80];
  UINT8        Rx[256];
  CHAR8        Name[32];
  UINTN        Len;
  UINT32       Iter;
  UINT32       VersionDone = 0U;
  UINT16       NameLen;
  UINT32       Logged = 0U;
  UINT16       Lcid;
  CHAR8        Line[160];
  UINT32       Wait;
  volatile UINT32 *Desc;

  if (!mGlinkOpen) {
    return;
  }
  TbEspWriteStatus ("=== P2 GLINK open probe (PMIC_RTR_ADSP_APPS) ===\n");
  {
    EFI_STATUS S1 = TbSmemAllocAdsp (478U, 32U, &mGlinkDesc);
    EFI_STATUS S2 = TbSmemAllocAdsp (479U, 16384U, &mGlinkTxFifo);
    EFI_STATUS S3 = TbSmemAllocAdsp (480U, 16384U, &mGlinkRxFifo);
    AsciiSPrint (Line, sizeof (Line),
      "GLINK ALLOC desc=0x%08x(%llu) tx=0x%08x(%llu) rx=0x%08x(%llu)\n",
      mGlinkDesc, (UINT64)S1, mGlinkTxFifo, (UINT64)S2, mGlinkRxFifo, (UINT64)S3);
    TbEspWriteStatus (Line);
    if ((mGlinkDesc == 0U) || (mGlinkTxFifo == 0U) || (mGlinkRxFifo == 0U)) {
      return;
    }
    MmioWrite32 (TB_IPCC_SEND_ID, TB_IPCC_ADSP_GLINK);
    MmioWrite32 (TB_IPCC_RECV_ENABLE, TB_IPCC_ADSP_GLINK);
    MmioWrite32 (TB_IPCC_RECV_ENABLE, TB_IPCC_SMP2P);
  }
  Desc = (volatile UINT32 *)(UINTN)mGlinkDesc;
  AsciiSPrint (Line, sizeof (Line),
    "GLINK DESC before tx_tail=%u tx_head=%u rx_tail=%u rx_head=%u\n",
    Desc[0], Desc[1], Desc[2], Desc[3]);
  TbEspWriteStatus (Line);

  for (Wait = 0; Wait < 2500U; Wait++) {
    if ((Desc[1] != 0U) || (Desc[3] != 0U) ||
        (Desc[0] != 0U) || (Desc[2] != 0U)) {
      break;
    }
    MicroSecondDelay (1000U);
  }
  AsciiSPrint (Line, sizeof (Line),
    "GLINK ready wait=%ums desc=%u,%u,%u,%u\n",
    Wait, Desc[0], Desc[1], Desc[2], Desc[3]);
  TbEspWriteStatus (Line);

  /* 1. GLINK_CMD_VERSION (intentless), mirrors qcom_glink_send_version() */
  ZeroMem (Tx, sizeof (Tx));
  *(UINT16 *)(Tx + 0) = (UINT16)GLINK_CMD_VERSION;
  *(UINT16 *)(Tx + 2) = GLINK_VERSION_1;
  *(UINT32 *)(Tx + 4) = GLINK_FEATURE_INTENT_REUSE;
  if (EFI_ERROR (TbGlinkTx (Tx, 8U))) {
    TbEspWriteStatus ("P2 TX VERSION failed\n");
    return;
  }
  {
    CHAR8 D[160];
    AsciiSPrint (D, sizeof (D),
      "P2 DESC after TX VERSION: %u,%u,%u,%u\n", Desc[0], Desc[1], Desc[2], Desc[3]);
    TbEspWriteStatus (D);
  }
  TbEspWriteStatus ("P2 TX VERSION ok\n");

  /* 2. Poll ADSP-initiated OPEN of "PMIC_RTR_ADSP_APPS" (Linux
   *    qcom_glink_create_remote(): OPEN_ACK(rcid) -> OPEN(lcid=1) ->
   *    wait OPEN_ACK(1)). Generic channels are ACKed and logged only. */
  for (Iter = 0; Iter < 25000U; Iter++) {
    UINT16 Cmd;
    UINT16 P1;
    UINT32 P2;
    MmioWrite32 (TB_IPCC_RECV_CLEAR, TB_IPCC_ADSP_GLINK); /* qcom_ipcc_irq_fn() */
    Len = 0U;
    if (EFI_ERROR (TbGlinkRx (Rx, &Len, sizeof (Rx), 1U))) {
      continue;
    }
    Cmd = *(UINT16 *)(Rx + 0);
    P1  = *(UINT16 *)(Rx + 2);
    P2  = *(UINT32 *)(Rx + 4);
    if ((Iter % 5000U) == 0U) {
      AsciiSPrint (Line, sizeof (Line),
        "P2 GLINK wait=%u pmichan=%u rcid=%u desc=%u,%u,%u,%u\n",
        Iter, mPmicOpen, mPmicRcid, Desc[0], Desc[1], Desc[2], Desc[3]);
      TbEspWriteStatus (Line);
    }
    if (Logged < 96U) {
      AsciiSPrint (Line, sizeof (Line),
        "P2 RX cmd=%u p1=%u p2=%u len=%u\n", Cmd, P1, P2, (UINT32)Len);
      TbEspWriteStatus (Line);
      Logged++;
    }
    if (Cmd == GLINK_CMD_INTENT) {
      /* Remote RX intent advertisement: [cmd=5, lcid, count, size, liid] */
      if ((P1 > 0U) && (P1 < 8U) && (P2 >= 1U) && (Len >= 16U)) {
        mIntentIid[P1] = *(UINT32 *)(Rx + 12U);
      }
    }
    if ((Cmd == GLINK_CMD_VERSION) || (Cmd == GLINK_CMD_VERSION_ACK)) {
      VersionDone = 1U;
      if (Cmd == GLINK_CMD_VERSION) {
        ZeroMem (Tx, sizeof (Tx));
        *(UINT16 *)(Tx + 0) = (UINT16)GLINK_CMD_VERSION_ACK;
        *(UINT16 *)(Tx + 2) = GLINK_VERSION_1;
        *(UINT32 *)(Tx + 4) = GLINK_FEATURE_INTENT_REUSE;
        TbGlinkTx (Tx, 8U);
      }
    } else if (Cmd == GLINK_CMD_OPEN) {
      UINT16 OrigNameLen = (UINT16)(P2 & 0xFFFFU);
      UINT16 PayloadLen = (OrigNameLen + 7U) & ~7U;
      NameLen = OrigNameLen;
      if (NameLen >= sizeof (Name)) {
        NameLen = (UINT16)(sizeof (Name) - 1U);
      }
      CopyMem (Name, Rx + 8U, NameLen);
      Name[NameLen] = '\0';
      if (mGlinkNextLcid > 16U) {
        continue;
      }
      Lcid = mGlinkNextLcid++;
      if ((P1 > 0U) && (P1 < 8U)) {
        mChanLcid[P1] = Lcid;
      }
      /* qcom_glink_create_remote(): OPEN_ACK(rcid=P1) then our OPEN(Lcid) */
      ZeroMem (Tx, sizeof (Tx));
      *(UINT16 *)(Tx + 0) = (UINT16)GLINK_CMD_OPEN_ACK;
      *(UINT16 *)(Tx + 2) = P1;
      *(UINT32 *)(Tx + 4) = 0U;
      TbGlinkTx (Tx, 8U);
      MicroSecondDelay (2000U);
      ZeroMem (Tx, sizeof (Tx));
      *(UINT16 *)(Tx + 0) = (UINT16)GLINK_CMD_OPEN;
      *(UINT16 *)(Tx + 2) = Lcid;
      *(UINT32 *)(Tx + 4) = (UINT32)OrigNameLen;
      if ((PayloadLen != 0U) && (8U + PayloadLen <= sizeof (Tx))) {
        CopyMem (Tx + 8U, Rx + 8U, PayloadLen);
      }
      {
        EFI_STATUS TxSt = TbGlinkTx (Tx, 8U + PayloadLen);
        AsciiSPrint (Line, sizeof (Line),
          "P2 CH OPEN name=%a rcid=%u lcid=%u namelen=%u tx=%llu desc=%u,%u,%u,%u\n",
          Name, P1, Lcid, OrigNameLen, (UINT64)TxSt,
          Desc[0], Desc[1], Desc[2], Desc[3]);
      }
      TbEspWriteStatus (Line);
      if (AsciiStrCmp (Name, TB_PMIC_GLINK_CH) == 0) {
        mPmicRcid = P1;
        mPmicLcid = Lcid;
      }
      if (AsciiStrCmp (Name, "IPCRTR") == 0) {
        mIpcRtrRcid = P1;
        mIpcRtrLcid = Lcid;
      }
    } else if (Cmd == GLINK_CMD_RX_INTENT_REQ) {
      /* Linux qcom_glink_send_intent_req_ack() + qcom_glink_advertise_intent() */
      ZeroMem (Tx, sizeof (Tx));
      *(UINT16 *)(Tx + 0) = (UINT16)GLINK_CMD_RX_INTENT_REQ_ACK;
      *(UINT16 *)(Tx + 2) = ((P1 > 0U) && (P1 < 8U)) ? mChanLcid[P1] : TB_GLINK_LCID;
      *(UINT32 *)(Tx + 4) = 1U;             /* granted */
      TbGlinkTx (Tx, 8U);
      ZeroMem (Tx, sizeof (Tx));
      *(UINT16 *)(Tx + 0) = (UINT16)GLINK_CMD_INTENT;
      *(UINT16 *)(Tx + 2) = ((P1 > 0U) && (P1 < 8U)) ? mChanLcid[P1] : TB_GLINK_LCID;
      *(UINT32 *)(Tx + 4) = 1U;             /* count */
      *(UINT32 *)(Tx + 8) = P2;             /* size requested */
      *(UINT32 *)(Tx + 12) = 1U;            /* liid */
      TbGlinkTx (Tx, 16U);
    } else if (Cmd == GLINK_CMD_OPEN_ACK) {
      if ((mPmicLcid != 0U) && (P1 == mPmicLcid)) {
        mPmicOpen = TRUE;
        AsciiSPrint (Line, sizeof (Line),
          "P2 PMIC GLINK CHANNEL READY rcid=%u lcid=%u\n", mPmicRcid, mPmicLcid);
        TbEspWriteStatus (Line);
        break;
      }
    }
  }
  AsciiSPrint (Line, sizeof (Line),
    "P2 GLINK RESULT iter=%u version=%u pmichan=%u rcid=%u desc=%u,%u,%u,%u\n",
    Iter, VersionDone, mPmicOpen, mPmicRcid, Desc[0], Desc[1], Desc[2], Desc[3]);
  TbEspWriteStatus (Line);
}

/* PMIC GLINK / UCSI minimal exchange over the open GLINK channel.
 * GLINK TX_DATA frame = 8B glink hdr + 4B chunk_size + 4B left_size + payload;
 * payload = 12B pmic_glink_hdr (owner=32779, type=1, opcode) + command data. */
#define PMIC_GLINK_OWNER_USBC  32779U
#define PMIC_GLINK_REQ_RESP    1U
#define UC_UCSI_READ_BUF_REQ   0x11U
#define UC_UCSI_WRITE_BUF_REQ  0x12U
#define UC_UCSI_NOTIFY_IND     0x13U
#define UCSI_BUF_V1_SIZE       56U
#define UCSI_CONTROL_OFF       8U
#define UCSI_MESSAGE_IN_OFF    16U
#define UCSI_CMD_ACK_CC_CI     0x04ULL
#define UCSI_CMD_SET_PDR       0x0bULL
#define UCSI_CMD_GET_CONSTAT   0x12ULL
#define UCSI_CMD_GET_PDOS      0x10ULL
#define UCSI_CCI_CMD_COMPLETE  BIT31
#define UCSI_CCI_ERROR         BIT30

STATIC
EFI_STATUS
Tb710fuUcsiXfer (
  IN  UINT32        Opcode,
  IN CONST VOID    *Req,
  IN  UINTN         ReqLen,
  OUT VOID         *Resp,
  IN  UINTN         RespMax,
  OUT UINTN        *RespLen
  )
{
  UINT8   Tx[80];
  UINT8   Rx[256];
  UINTN   Iter;
  UINTN   Total;
  UINTN   PayloadLen;
  UINT32  Chunk;
  UINT32  RespOpcode;
  UINT16  Cmd;
  UINT32  P2;

  if ((mGlinkDesc == 0U) || (!mPmicOpen)) {
    return EFI_NOT_READY;
  }
  ZeroMem (Tx, sizeof (Tx));
  *(UINT16 *)(Tx + 0) = (UINT16)GLINK_CMD_TX_DATA;
  *(UINT16 *)(Tx + 2) = mPmicLcid;
  *(UINT32 *)(Tx + 4) = mIntentIid[mPmicRcid < 8U ? mPmicRcid : 0U];
  PayloadLen = 12U + ReqLen;
  Chunk = (UINT32)((PayloadLen + 7U) & ~7U);
  *(UINT32 *)(Tx + 8) = Chunk;
  *(UINT32 *)(Tx + 12) = 0U;
  *(UINT32 *)(Tx + 16) = PMIC_GLINK_OWNER_USBC;
  *(UINT32 *)(Tx + 20) = PMIC_GLINK_REQ_RESP;
  *(UINT32 *)(Tx + 24) = Opcode;
  if (ReqLen != 0U) {
    CopyMem (Tx + 28U, Req, ReqLen);
  }
  if (EFI_ERROR (TbGlinkTx (Tx, 16U + Chunk))) {
    return EFI_DEVICE_ERROR;
  }
  for (Iter = 0; Iter < 2500U; Iter++) {
    Total = 0U;
    if (EFI_ERROR (TbGlinkRx (Rx, &Total, sizeof (Rx), 1U))) {
      continue;
    }
    Cmd = *(UINT16 *)(Rx + 0);
    P2 = *(UINT32 *)(Rx + 4);
    (VOID)P2;
    if ((Cmd != GLINK_CMD_TX_DATA) && (Cmd != GLINK_CMD_TX_DATA_CONT)) {
      continue;
    }
    if (Total < 28U) {
      continue;
    }
    RespOpcode = *(UINT32 *)(Rx + 24U);
    if (RespOpcode != Opcode) {
      continue;
    }
    PayloadLen = Total - 28U;
    if (PayloadLen > RespMax) {
      PayloadLen = RespMax;
    }
    CopyMem (Resp, Rx + 28U, PayloadLen);
    *RespLen = PayloadLen;
    return EFI_SUCCESS;
  }
  return EFI_TIMEOUT;
}

STATIC
EFI_STATUS
Tb710fuUcsiReadBuf (
  OUT UINT8   *Buf,
  IN  UINTN    BufMax,
  OUT UINT32  *Cci,
  OUT UINTN   *Len
  )
{
  UINT8   Resp[128];
  UINTN   RespLen = 0U;
  UINTN   Cpy;
  EFI_STATUS Status;

  *Len = 0U;
  Status = Tb710fuUcsiXfer (UC_UCSI_READ_BUF_REQ, NULL, 0U,
                            Resp, sizeof (Resp), &RespLen);
  if (EFI_ERROR (Status)) {
    return Status;
  }
  /* Response: buf[UCSI_BUF_V1_SIZE] + u32 ret_code */
  if (RespLen < UCSI_BUF_V1_SIZE + 4U) {
    return EFI_DEVICE_ERROR;
  }
  if (*(UINT32 *)(Resp + UCSI_BUF_V1_SIZE) != 0U) {
    return EFI_DEVICE_ERROR;
  }
  Cpy = (BufMax < UCSI_BUF_V1_SIZE) ? BufMax : UCSI_BUF_V1_SIZE;
  CopyMem (Buf, Resp, Cpy);
  *Cci = *(UINT32 *)(Buf + 4U);
  *Len = Cpy;
  return EFI_SUCCESS;
}

STATIC
EFI_STATUS
Tb710fuUcsiWriteBuf (
  IN CONST UINT8 *Buf,
  IN  UINTN       BufLen
  )
{
  UINT8  Req[UCSI_BUF_V1_SIZE + 4U];
  UINT8  Resp[16];
  UINTN  RespLen = 0U;

  if ((BufLen > UCSI_BUF_V1_SIZE) || (Buf == NULL)) {
    return EFI_INVALID_PARAMETER;
  }
  ZeroMem (Req, sizeof (Req));
  CopyMem (Req, Buf, BufLen);
  if (EFI_ERROR (Tb710fuUcsiXfer (UC_UCSI_WRITE_BUF_REQ, Req, sizeof (Req),
                                  Resp, sizeof (Resp), &RespLen))) {
    return EFI_DEVICE_ERROR;
  }
  if ((RespLen < 4U) || (*(UINT32 *)Resp != 0U)) {
    return EFI_DEVICE_ERROR;
  }
  return EFI_SUCCESS;
}

STATIC
EFI_STATUS
TbUcsiCmd (
  IN  UINT64            UcsiControl,
  OUT UINT32           *Cci
  )
{
  UINT8   Payload[UCSI_BUF_V1_SIZE];
  UINTN   Len;
  UINT32  Iter;
  CHAR8   Line[160];

  ZeroMem (Payload, sizeof (Payload));
  *(UINT64 *)(Payload + UCSI_CONTROL_OFF) = UcsiControl;
  if (EFI_ERROR (Tb710fuUcsiWriteBuf (Payload, sizeof (Payload)))) {
    return EFI_DEVICE_ERROR;
  }
  for (Iter = 0; Iter < 2000U; Iter++) {
    UINT32 CciVal = 0U;
    if (EFI_ERROR (Tb710fuUcsiReadBuf (Payload, sizeof (Payload), &CciVal, &Len))) {
      continue;
    }
    if (Cci != NULL) {
      *Cci = CciVal;
    }
    if ((CciVal & (UCSI_CCI_CMD_COMPLETE | UCSI_CCI_ERROR)) != 0U) {
      AsciiSPrint (Line, sizeof (Line),
        "UCSI cmd=0x%llx cci=0x%08x msg_in=%08x %08x\n",
        UcsiControl, CciVal,
        *(UINT32 *)(Payload + UCSI_MESSAGE_IN_OFF),
        *(UINT32 *)(Payload + UCSI_MESSAGE_IN_OFF + 4U));
      TbEspWriteStatus (Line);
      return ((CciVal & UCSI_CCI_ERROR) != 0U) ? EFI_DEVICE_ERROR : EFI_SUCCESS;
    }
    MicroSecondDelay (1000U);
  }
  TbEspWriteStatus ("UCSI cmd timeout waiting CCI\n");
  return EFI_TIMEOUT;
}

/* Minimal AP-side qrtr-ns (net/qrtr/ns.c) + QMI PDR listener over IPCRTR.
 * Goal: trigger ADSP to open PMIC_RTR_ADSP_APPS so qcom-battmgr QMI can be
 * used for true USB input power / SOC in off-mode charging. */
#define QRTR_PORT_CTRL        0U
#define QRTR_TYPE_DATA        1U
#define QRTR_TYPE_HELLO       2U
#define QRTR_TYPE_NEW_SERVER  4U
#define QRTR_HDR_V1_SIZE      32U
#define QMI_REQ               0U
#define QMI_RESPONSE          2U
#define SERVREG_LOC_SERVICE   64U     /* 0x40 */
#define SERVREG_NOTIF_SERVICE 66U     /* 0x42 */
#define SERVREG_INSTANCE      74U
#define QMI_REGISTER_LISTENER 0x20U
#define QRTR_ADSP_NODE        5U

STATIC UINT32 mServregNode = 0U;
STATIC UINT32 mServregPort = 0U;

/* Send a raw QRTR v1 packet via intent-based GLINK TX_DATA on IPCRTR. */
STATIC
EFI_STATUS
TbQrtrTx (
  IN UINT32        Type,
  IN UINT32        SrcPort,
  IN UINT32        DstNode,
  IN UINT32        DstPort,
  IN CONST VOID   *Payload,
  IN UINT32        PayloadLen
  )
{
  UINT8   Pkt[128];
  UINT8   Frame[192];
  UINT32 *H = (UINT32 *)Pkt;
  UINT32  Aligned;

  if ((mIpcRtrRcid == 0U) || (PayloadLen > 80U)) {
    return EFI_NOT_READY;
  }
  Aligned = (QRTR_HDR_V1_SIZE + PayloadLen + 7U) & ~7U;
  ZeroMem (Pkt, sizeof (Pkt));
  H[0] = 1U;                /* QRTR_PROTO_VER_1 */
  H[1] = Type;
  H[2] = 1U;                /* src_node = AP local node 1 */
  H[3] = SrcPort;
  H[4] = 0U;                /* confirm_rx */
  H[5] = PayloadLen;
  H[6] = DstNode;
  H[7] = DstPort;
  if ((PayloadLen != 0U) && (Payload != NULL)) {
    CopyMem (Pkt + QRTR_HDR_V1_SIZE, Payload, PayloadLen);
  }
  ZeroMem (Frame, sizeof (Frame));
  *(UINT16 *)(Frame + 0) = (UINT16)GLINK_CMD_TX_DATA;
  *(UINT16 *)(Frame + 2) = mIpcRtrLcid;
  *(UINT32 *)(Frame + 4) = mIntentIid[mIpcRtrRcid];
  *(UINT32 *)(Frame + 8) = Aligned;
  *(UINT32 *)(Frame + 12) = 0U;
  CopyMem (Frame + 16U, Pkt, Aligned);
  return TbGlinkTx (Frame, 16U + Aligned);
}

/* qrtr_ns.service_announce_new(): NEW_SERVER ctrl pkt (20B) */
STATIC
EFI_STATUS
TbQrtrAnnounceLoc (
  IN UINT32  DstNode,
  IN UINT32  DstPort
  )
{
  UINT32 Pkt[5];
  Pkt[0] = QRTR_TYPE_NEW_SERVER;
  Pkt[1] = SERVREG_LOC_SERVICE;
  Pkt[2] = 1U;              /* instance */
  Pkt[3] = 1U;              /* node = AP */
  Pkt[4] = 16387U;          /* port = qcom_pd_mapper (qrtr-lookup) */
  return TbQrtrTx (QRTR_TYPE_DATA, QRTR_PORT_CTRL, DstNode, DstPort, Pkt, sizeof (Pkt));
}

/* QMI SERVREG_REGISTER_LISTENER_REQ(0x20), msg_len = TLV-only (26B) */
STATIC
EFI_STATUS
TbQrtrPdrRegister (
  VOID
  )
{
  UINT8  Qmi[33];
  CONST CHAR8 *Path = "msm/adsp/charger_pd";
  UINT32 PathLen = 19U;     /* qmi_encode_string_elem(): strlen, no NUL */

  if ((mServregNode == 0U) || (mServregPort == 0U)) {
    return EFI_NOT_READY;
  }
  ZeroMem (Qmi, sizeof (Qmi));
  Qmi[0] = QMI_REQ;
  Qmi[1] = 1U;              /* txn_id */
  Qmi[3] = (UINT8)QMI_REGISTER_LISTENER;
  Qmi[5] = 26U;             /* msg_len = 4 + 3 + 19 */
  Qmi[7] = 0x01U;           /* TLV 0x01 enable */
  Qmi[8] = 1U; Qmi[9] = 0U;
  Qmi[10] = 1U;
  Qmi[11] = 0x02U;          /* TLV 0x02 service_path */
  Qmi[12] = (UINT8)PathLen;
  Qmi[13] = 0U;
  CopyMem (Qmi + 14U, Path, PathLen);
  return TbQrtrTx (QRTR_TYPE_DATA, 0x100U, mServregNode, mServregPort, Qmi, sizeof (Qmi));
}

VOID
Tb710fuQrtrPdr (
  VOID
  )
{
  /* Test interface closed in production. */
  return;

  UINT8   Rx[256];
  UINTN   Len;
  UINT32  Iter;
  UINT32  Logged = 0U;
  UINT32  RegSent = 0U;
  CHAR8   Line[160];

  if (!mQrtr) {
    return;
  }
  if (mIpcRtrRcid == 0U) {
    TbEspWriteStatus ("QRTR skipped: no IPCRTR channel\n");
    return;
  }
  TbEspWriteStatus ("=== P2 QRTR-NS + PDR listener ===\n");
  TbQrtrTx (QRTR_TYPE_HELLO, QRTR_PORT_CTRL, 0U, QRTR_PORT_CTRL, NULL, 0U);
  for (Iter = 0; Iter < 12000U; Iter++) {
    UINT16  Cmd;
    UINT32 *H;
    UINT32 *C;
    UINT32  PayloadLen;
    if ((Iter % 2000U) == 0U) {
      TbQrtrTx (QRTR_TYPE_HELLO, QRTR_PORT_CTRL, 0U, QRTR_PORT_CTRL, NULL, 0U);
      if (mServregPort != 0U) {
        TbQrtrPdrRegister ();
        RegSent++;
      }
    }
    Len = 0U;
    if (EFI_ERROR (TbGlinkRx (Rx, &Len, sizeof (Rx), 1U))) {
      continue;
    }
    Cmd = *(UINT16 *)(Rx + 0);
    if ((Cmd != GLINK_CMD_TX_DATA) && (Cmd != GLINK_CMD_TX_DATA_CONT)) {
      continue;
    }
    if (*(UINT16 *)(Rx + 2) != mIpcRtrRcid) {
      continue;            /* only IPCRTR channel frames */
    }
    if (Len < 16U + QRTR_HDR_V1_SIZE) {
      continue;
    }
    H = (UINT32 *)(Rx + 16U);
    if ((H[0] != 1U) || (H[5] > Len - 16U - QRTR_HDR_V1_SIZE)) {
      continue;
    }
    PayloadLen = H[5];
    C = (UINT32 *)(Rx + 16U + QRTR_HDR_V1_SIZE);
    if (Logged < 40U) {
      AsciiSPrint (Line, sizeof (Line),
        "QNS rx type=%u src=%u:%u dst=%u:%u len=%u p0=%08x p1=%08x p2=%08x p3=%08x\n",
        H[1], H[2], H[3], H[6], H[7], PayloadLen,
        C[0], C[1], C[2], C[3]);
      TbEspWriteStatus (Line);
      Logged++;
    }
    if ((H[1] == QRTR_TYPE_HELLO) && (PayloadLen >= 4U)) {
      TbQrtrAnnounceLoc (H[2], H[3]);
    } else if ((H[1] == QRTR_TYPE_NEW_SERVER) && (PayloadLen >= 20U)) {
      if ((C[1] == SERVREG_NOTIF_SERVICE) && (C[2] == SERVREG_INSTANCE)) {
        mServregNode = C[3];
        mServregPort = C[4];
        TbQrtrPdrRegister ();
        RegSent++;
      }
    } else if ((H[1] == QRTR_TYPE_DATA) && (PayloadLen >= 7U)) {
      UINT8 *Q = (UINT8 *)C;
      if ((Q[0] == QMI_RESPONSE) && (Q[3] == QMI_REGISTER_LISTENER)) {
        AsciiSPrint (Line, sizeof (Line),
          "QNS PDR REGISTER RESP result=%u err=%u\\n", Q[7], Q[8]);
        TbEspWriteStatus (Line);
      }
    }
    if (mPmicOpen) {
      break;
    }
  }
  AsciiSPrint (Line, sizeof (Line),
    "QRTR RESULT iter=%u logged=%u reg=%u servreg=%u:%u pmichan=%u\n",
    Iter, Logged, RegSent, mServregNode, mServregPort, mPmicOpen);
  TbEspWriteStatus (Line);
}

VOID
Tb710fuUcsiPd (
  VOID
  )
{
  /* Test interface closed in production. */
  return;

  UINT8   Buf[UCSI_BUF_V1_SIZE];
  UINTN   Len;
  UINT32  Version = 0U;
  UINT32  Cci = 0U;
  CHAR8   Line[160];

  if (!mUcsiPd) {
    return;
  }
  if (!mPmicOpen) {
    TbEspWriteStatus ("P2 UCSI skipped: PMIC GLINK channel not open\n");
    return;
  }
  TbEspWriteStatus ("=== P2 UCSI PD probe ===\n");
  ZeroMem (Buf, sizeof (Buf));
  if (EFI_ERROR (Tb710fuUcsiReadBuf (Buf, sizeof (Buf), &Cci, &Len))) {
    TbEspWriteStatus ("UCSI READ_BUF failed\n");
    return;
  }
  Version = *(UINT32 *)(Buf + 0U);
  AsciiSPrint (Line, sizeof (Line),
    "UCSI VERSION=0x%08x CCI=0x%08x len=%u\n", Version, Cci, (UINT32)Len);
  TbEspWriteStatus (Line);
  if (Version < 0x0100U) {
    TbEspWriteStatus ("UCSI not ready (version=0)\n");
    return;
  }
  /* GET_CONNECTOR_STATUS connector 1 */
  if (EFI_ERROR (TbUcsiCmd (UCSI_CMD_GET_CONSTAT | (1ULL << 16), &Cci))) {
    return;
  }
  ZeroMem (Buf, sizeof (Buf));
  if (EFI_ERROR (Tb710fuUcsiReadBuf (Buf, sizeof (Buf), &Cci, &Len))) {
    return;
  }
  AsciiSPrint (Line, sizeof (Line),
    "UCSI CONSTAT=%08x %08x connected=%u opmode=%u\n",
    *(UINT32 *)(Buf + UCSI_MESSAGE_IN_OFF),
    *(UINT32 *)(Buf + UCSI_MESSAGE_IN_OFF + 4U),
    (UINT32)((*(UINT32 *)(Buf + UCSI_MESSAGE_IN_OFF) >> 19U) & 1U),
    (UINT32)((*(UINT32 *)(Buf + UCSI_MESSAGE_IN_OFF) >> 16U) & 7U));
  TbEspWriteStatus (Line);
  /* GET_PDOS: partner source PDOs, offset 0, up to 4 */
  if (EFI_ERROR (TbUcsiCmd (UCSI_CMD_GET_PDOS | (1ULL << 16) |
                            (1ULL << 23) | (4ULL << 32) | (1ULL << 34),
                            &Cci))) {
    return;
  }
  ZeroMem (Buf, sizeof (Buf));
  if (EFI_ERROR (Tb710fuUcsiReadBuf (Buf, sizeof (Buf), &Cci, &Len))) {
    return;
  }
  AsciiSPrint (Line, sizeof (Line),
    "UCSI SRC PDO1=%08x PDO2=%08x PDO3=%08x PDO4=%08x\n",
    *(UINT32 *)(Buf + UCSI_MESSAGE_IN_OFF),
    *(UINT32 *)(Buf + UCSI_MESSAGE_IN_OFF + 4U),
    *(UINT32 *)(Buf + UCSI_MESSAGE_IN_OFF + 8U),
    *(UINT32 *)(Buf + UCSI_MESSAGE_IN_OFF + 12U));
  TbEspWriteStatus (Line);
  /* SET_PDR: Sink (role=2), connector 1, accept role swaps */
  TbUcsiCmd (UCSI_CMD_SET_PDR | (1ULL << 16) | (2ULL << 23) | BIT25, &Cci);
}

VOID
Tb710fuPilLog (
  IN CONST CHAR8 *Text
  )
{
  TbEspWriteStatus (Text);
}

/* Path 1: reserve the two ADSP carveouts declared in DTB before any UEFI pool
 * or FAT buffer allocation in the charger UI. Without this, UEFI may allocate
 * pool inside these ranges and ADSP segment copies corrupt the heap (§781ci). */
VOID
Tb710fuReserveAdspCarveouts (
  VOID
  )
{
  EFI_PHYSICAL_ADDRESS  DtbBase = 0x9DE80000ULL;  /* q6_adsp_dtb_mem, 512 KiB */
  EFI_PHYSICAL_ADDRESS  AdspBase = 0x9DF00000ULL; /* adspslpi_mem, 0x4680000  */
  EFI_STATUS            S1;
  EFI_STATUS            S2;
  CHAR8                 Line[160];

  if (mPdCached ? mPdEnable : TbEspFileExists (TB_PD_ENABLE_FLAG)) {
    EFI_MEMORY_DESCRIPTOR *Map = NULL;
    UINTN                  MapSize = 0;
    UINTN                  MapKey;
    UINTN                  DescSize;
    UINT32                 DescVer;
    EFI_MEMORY_DESCRIPTOR *Desc;
    UINTN                  Index;
    gBS->GetMemoryMap (&MapSize, Map, &MapKey, &DescSize, &DescVer);
    MapSize += 4096U;
    Map = AllocatePool (MapSize);
    if (Map != NULL) {
      gBS->GetMemoryMap (&MapSize, Map, &MapKey, &DescSize, &DescVer);
      Desc = Map;
      for (Index = 0; Index < MapSize / DescSize; Index++) {
        UINT64 B = Desc->PhysicalStart;
        UINT64 E = B + Desc->NumberOfPages * 4096ULL;
        if ((B <= 0x9DE80000ULL && E > 0x9DE80000ULL) ||
            (B <= 0x9DF00000ULL && E > 0x9DF00000ULL)) {
          AsciiSPrint (Line, sizeof (Line),
            "MEMMAP base=0x%llx end=0x%llx type=%u attr=0x%llx pages=%llu\n",
            B, E, (UINT32)Desc->Type, (UINT64)Desc->Attribute,
            (UINT64)Desc->NumberOfPages);
          TbEspWriteStatus (Line);
        }
        Desc = (EFI_MEMORY_DESCRIPTOR *)((UINT8 *)Desc + DescSize);
      }
      FreePool (Map);
    }
  }
  S1 = gBS->AllocatePages (AllocateAddress, EfiReservedMemoryType, 0x80U, &DtbBase);
  S2 = gBS->AllocatePages (AllocateAddress, EfiReservedMemoryType, 0x4800U, &AdspBase);
  if (mPdCached ? mPdEnable : TbEspFileExists (TB_PD_ENABLE_FLAG)) {
    AsciiSPrint (Line, sizeof (Line),
      "RESERVE dtb=0x9de80000(%llu) adsp=0x9df00000(%llu)\n",
      (UINT64)S1, (UINT64)S2);
    TbEspWriteStatus (Line);
  }
}

/* Delete a zero-byte ESP flag with proper Close so FAT dir entry hits media
 * before ResetSystem. Prevents FORCE_CHARGER / PD_AUTO_EXIT reboot loops. */
STATIC
VOID
TbEspDeleteFlag (
  IN CONST CHAR16 *FileName
  )
{
  EFI_STATUS                       Status;
  EFI_HANDLE                      *Handles = NULL;
  UINTN                            Count = 0U;
  UINTN                            Index;
  EFI_SIMPLE_FILE_SYSTEM_PROTOCOL *Fs;
  EFI_FILE_PROTOCOL               *Root;
  EFI_FILE_PROTOCOL               *File;

  Status = gBS->LocateHandleBuffer (ByProtocol,
                  &gEfiSimpleFileSystemProtocolGuid, NULL, &Count, &Handles);
  if (EFI_ERROR (Status) || (Count == 0U)) {
    return;
  }
  for (Index = 0; Index < Count; Index++) {
    Status = gBS->HandleProtocol (Handles[Index],
                   &gEfiSimpleFileSystemProtocolGuid, (VOID **)&Fs);
    if (EFI_ERROR (Status)) {
      continue;
    }
    Status = Fs->OpenVolume (Fs, &Root);
    if (EFI_ERROR (Status)) {
      continue;
    }
    Status = Root->Open (Root, &File, (CHAR16 *)FileName,
                         EFI_FILE_MODE_READ | EFI_FILE_MODE_WRITE, 0);
    Root->Close (Root);
    if (!EFI_ERROR (Status)) {
      File->Delete (File); /* FatDelete() closes the handle itself */
      break;
    }
  }
  FreePool (Handles);
}

/* PM8550B ADC5 Gen3 raw channel read (mirrors Tb710fuBatteryDxe.c) for
 * charging power calibration from ESP-loaded MENU.EFI (no FD reflash).
 * PcdAdc5Sid=0 (PMK8550 SDAM @0x9000), PcdPmicChargerSid=7 (PM8550B). */
#define TB_ADC5_HS          0x45U
#define TB_ADC5_STATUS1     0x46U
#define TB_ADC5_DATA0       0x5CU
#define TB_ADC5_EOC_CLR     0x4BU
#define TB_ADC5_SID_REG     0x4FU
#define TB_ADC5_CONV_REQ    0xE5U
#define TB_ADC5_IIN_SMB     0x19U
#define TB_ADC5_USB_SNS_V16 0x11U
#define TB_ADC5_SMB_ICHG    0x1BU
#define TB_ADC5_VIN_DIV16    0x12U
#define TB_ADC5_USBC_MUX     0x13U
#define TB_ADC5_IIN_FB       0x17U
#define TB_ADC5_VBAT_CHGR    0x94U
#define TB_ADC5_VBAT_QBG     0x8FU
#define TB_ADC5_VPH_PWR      0x8EU

STATIC
EFI_STATUS
TbChgAdcRead (
  IN  UINT8   Channel,
  OUT UINT16  *Code
  )
{
  UINT8   Config[7];
  UINT8   Value;
  UINTN   Poll;
  UINTN   Index;
  UINT16  Base = 0x9000U;
  UINT8   SdamSid = 0U;
  UINT8   TargetSid = 7U;
  EFI_STATUS Status;

  for (Poll = 0; Poll < 150U; Poll++) {
    if (!EFI_ERROR (Tb710fuPmicRead8 (SdamSid, (UINT16)(Base + TB_ADC5_HS), &Value)) &&
        (Value == 0x01U)) {
      break;
    }
    MicroSecondDelay (100U);
  }
  if (Poll == 150U) {
    return EFI_TIMEOUT;
  }
  for (Index = 0; Index < 7U; Index++) {
    Status = Tb710fuPmicRead8 (SdamSid, (UINT16)(Base + TB_ADC5_SID_REG + Index), &Config[Index]);
    if (EFI_ERROR (Status)) {
      return Status;
    }
  }
  Config[0] = TargetSid & 0x0FU;
  Config[1] = 0x80U;
  Config[2] = 0x01U;
  Config[5] = Channel;
  if ((Config[3] & 0x30U) == 0U) {
    Config[3] |= 0x08U;
  }
  Config[4] |= 0x80U;
  Config[6] &= 0x0FU;
  Tb710fuPmicWrite16 (SdamSid, (UINT16)(Base + TB_ADC5_SID_REG), (UINT16)(Config[0] | (Config[1] << 8U)));
  Tb710fuPmicWrite16 (SdamSid, (UINT16)(Base + TB_ADC5_SID_REG + 2U), (UINT16)(Config[2] | (Config[3] << 8U)));
  Tb710fuPmicWrite16 (SdamSid, (UINT16)(Base + TB_ADC5_SID_REG + 4U), (UINT16)(Config[4] | (Config[5] << 8U)));
  Tb710fuPmicWrite8  (SdamSid, (UINT16)(Base + TB_ADC5_SID_REG + 6U), Config[6]);
  Tb710fuPmicWrite8  (SdamSid, (UINT16)(Base + TB_ADC5_CONV_REQ), 0x01U);
  for (Poll = 0; Poll < 500U; Poll++) {
    if (!EFI_ERROR (Tb710fuPmicRead8 (SdamSid, (UINT16)(Base + TB_ADC5_STATUS1), &Value)) &&
        ((Value & 0x01U) != 0U)) {
      break;
    }
    MicroSecondDelay (1000U);
  }
  if (Poll == 500U) {
    return EFI_TIMEOUT;
  }
  Status = Tb710fuPmicRead16 (SdamSid, (UINT16)(Base + TB_ADC5_DATA0), Code);
  Tb710fuPmicWrite8 (SdamSid, (UINT16)(Base + TB_ADC5_EOC_CLR), 0x01U);
  return Status;
}

VOID
Tb710fuPowerCalLog (
  IN UINT32  NowMs
  )
{
  /* Test interface closed in production. */
  return;

  UINT16  RawIin = 0U;
  UINT16  RawVusb = 0U;
  UINT16  RawIchg = 0U;
  UINT64  UvIin;
  UINT64  UvVusb;
  UINT64  UvIchg;
  UINT64  IinUa;
  UINT64  VusbUv;
  UINT64  IchgUa;
  UINT64  Mw;
  UINT64  MwNoPrescale;
  CHAR8   Line[192];

  EFI_STATUS  InitSt;
  EFI_STATUS  StIin;
  EFI_STATUS  StVusb;

  if (!mPdCached || !mPdEnable) {
    return;
  }
  InitSt = Tb710fuPmicInitialize ();
  if (EFI_ERROR (InitSt)) {
    AsciiSPrint (Line, sizeof (Line), "CAL PMIC INIT FAIL %llu\n", (UINT64)InitSt);
    TbEspWriteStatus (Line);
    return;
  }
  StIin  = TbChgAdcRead (TB_ADC5_IIN_SMB, &RawIin);
  StVusb = TbChgAdcRead (TB_ADC5_USB_SNS_V16, &RawVusb);
  if (EFI_ERROR (StIin) || EFI_ERROR (StVusb)) {
    AsciiSPrint (Line, sizeof (Line), "CAL ADC FAIL iin=%llu vusb=%llu\n",
      (UINT64)StIin, (UINT64)StVusb);
    TbEspWriteStatus (Line);
    return;
  }
  (VOID)TbChgAdcRead (TB_ADC5_SMB_ICHG, &RawIchg);
  UvIin  = ((UINT64)RawIin  * 1875000ULL) / 0x70E4ULL;
  UvVusb = ((UINT64)RawVusb * 1875000ULL) / 0x70E4ULL;
  UvIchg = ((UINT64)RawIchg * 1875000ULL) / 0x70E4ULL;
  IinUa  = (UvIin * 4100ULL) / 1280ULL;
  VusbUv = UvVusb * 16ULL;
  IchgUa = (UvIchg * 4100ULL) / 640ULL;
  Mw = (VusbUv * IinUa) / 1000000000ULL;
  MwNoPrescale = (VusbUv * UvIin) / 1000000000ULL;
  AsciiSPrint (Line, sizeof (Line),
    "CAL ms=%u iin=%u vusb=%u ichg=%u vusb_uv=%llu iin_ua=%llu ichg_ua=%llu mw=%llu mw_raw=%llu\n",
    NowMs, RawIin, RawVusb, RawIchg, (UINT64)VusbUv, (UINT64)IinUa,
    (UINT64)IchgUa, (UINT64)Mw, (UINT64)MwNoPrescale);
  TbEspWriteStatus (Line);
}

BOOLEAN
Tb710fuDiagAutoExit (
  IN UINT32  NowMs
  )
{
  /* Test interface closed in production. */
  return FALSE;

  /* Auto-exit disabled: charger UI must stay up long enough for PD handshake
   * and power ramp observation; manual long power press returns to menu. */
  return FALSE;
  if (!mAutoExit || (NowMs < 12000U)) {
    return FALSE;
  }
  TbEspWriteStatus ("CHARGER: PD_AUTO_EXIT -> cold reboot\n");
  TbEspDeleteFlag (TB_AUTO_EXIT_FLAG);
  TbEspDeleteFlag (TB_FORCE_CHARGER_FLAG);
  gRT->ResetSystem (EfiResetCold, EFI_SUCCESS, 0, NULL);
  return TRUE;
}

/* Calibrated from TB710FU live CAL vs Arch telemetry (§781cz):
 *   ADC5_IIN_SMB(0x19) * 4100/1280 gives true USB input current (~4.83A @ 9V PD).
 *   ADC5_USB_SNS_V16(0x11) is unusable in UEFI (aliases 0x1B, reads ~15V at 9V PD).
 *   USB PD voltage is 9.0V nominal; charger efficiency ~0.88 => 4.83A*9V*0.88=38.3W.
 *   ADC5_SMB_ICHG(0x1B) * 4100/640 gives battery charge current (~6.0A). */
UINT32
Tb710fuChgIinUa (
  VOID
  )
{
  UINT16  Raw = 0U;
  UINT64  Uv;
  if (EFI_ERROR (Tb710fuPmicInitialize ())) {
    return 0U;
  }
  if (EFI_ERROR (TbChgAdcRead (TB_ADC5_IIN_SMB, &Raw)) || (Raw == 0U)) {
    return 0U;
  }
  Uv = ((UINT64)Raw * 1875000ULL) / 0x70E4ULL;
  return (UINT32)((Uv * 4100ULL) / 1280ULL);
}

UINT32
Tb710fuChgIchgUa (
  VOID
  )
{
  UINT16  Raw = 0U;
  UINT64  Uv;
  if (EFI_ERROR (Tb710fuPmicInitialize ())) {
    return 0U;
  }
  if (EFI_ERROR (TbChgAdcRead (TB_ADC5_SMB_ICHG, &Raw)) || (Raw == 0U)) {
    return 0U;
  }
  Uv = ((UINT64)Raw * 1875000ULL) / 0x70E4ULL;
  return (UINT32)((Uv * 4100ULL) / 640ULL);
}

UINT32
Tb710fuChgPowerMw (
  VOID
  )
{
  UINT64  IinUa = Tb710fuChgIinUa ();
  if (IinUa < 100000ULL) {
    return 0U;
  }
  /* 9.0V PD contract, 88% charger efficiency; integer watts rounding in UI. */
  return (UINT32)((IinUa * 9000ULL * 88ULL) / (100ULL * 1000000ULL));
}

/* Dump BatteryDxe GetDiag() (SID7 charger 0x1000..0x10FF raw registers)
 * into pil_status.txt, gated by PD_CHG_DIAG.flag, to locate a register that
 * tracks true USB input power (2W at 80% CV limit vs ~38W bulk PD). */
VOID
Tb710fuChargerDiagDump (
  VOID
  )
{
  /* Test interface closed in production. */
  return;

  EFI_STATUS                Status;
  TB710FU_BATTERY_PROTOCOL *Bat = NULL;
  CHAR8                    *Buf = NULL;
  UINTN                     Size = 4096U;
  UINTN                     Pos = 0U;
  UINTN                     Chunk;

  if (!mPdCached || !mChgDiag) {
    return;
  }
  Status = gBS->LocateProtocol (&gTb710fuBatteryProtocolGuid, NULL, (VOID **)&Bat);
  if (EFI_ERROR (Status) || (Bat == NULL) || (Bat->GetDiag == NULL)) {
    TbEspWriteStatus ("CHGDIAG no battery protocol\n");
    return;
  }
  Buf = AllocatePool (Size + 1U);
  if (Buf == NULL) {
    return;
  }
  Status = Bat->GetDiag (Bat, Buf, &Size);
  if (!EFI_ERROR (Status)) {
    TbEspWriteStatus ("=== CHGDIAG begin ===\n");
    while (Pos < Size) {
      Chunk = Size - Pos;
      if (Chunk > 256U) {
        Chunk = 256U;
      }
      Buf[Pos + Chunk] = '\0';
      /* Replace CR/LF with spaces-minimal: TbEspWriteStatus appends raw text */
      TbEspWriteStatus (Buf + Pos);
      Pos += Chunk;
    }
    TbEspWriteStatus ("=== CHGDIAG end ===\n");
  }
  FreePool (Buf);
}

/* Read-only PM8550B ADC5 channel survey to identify a channel that tracks
 * PD VBUS (9V) vs unplugged; gated by PD_CHG_DIAG.flag. */
VOID
Tb710fuVbusProbe (
  VOID
  )
{
  /* Test interface closed in production. */
  return;

  STATIC CONST UINT8 Chans[] = {
    0x11U, TB_ADC5_VIN_DIV16, TB_ADC5_USBC_MUX,
    TB_ADC5_IIN_FB, TB_ADC5_IIN_SMB, TB_ADC5_SMB_ICHG,
    TB_ADC5_VBAT_CHGR, TB_ADC5_VBAT_QBG, TB_ADC5_VPH_PWR
  };
  STATIC UINT32 Seq = 0U;
  CHAR8 Line[128];
  UINT8  Channel;
  UINT16 Code = 0U;
  UINT32 Uv;
  UINTN  I;

  if (!mPdCached || !mChgDiag || (Seq >= 12U)) {
    return;
  }
  if (EFI_ERROR (Tb710fuPmicInitialize ())) {
    return;
  }
  Seq++;
  AsciiSPrint (Line, sizeof (Line), "VBUSPROBE #%u\n", Seq);
  TbEspWriteStatus (Line);
  for (I = 0; I < ARRAY_SIZE (Chans); I++) {
    Channel = Chans[I];
    if (EFI_ERROR (TbChgAdcRead (Channel, &Code))) {
      AsciiSPrint (Line, sizeof (Line), "VBUS ch=0x%02x FAIL\n", Channel);
    } else {
      Uv = (UINT32)(((UINT64)Code * 1875000ULL) / 0x70E4ULL);
      AsciiSPrint (Line, sizeof (Line),
        "VBUS ch=0x%02x code=0x%04x uv=%u div16_mv=%u\n",
        Channel, Code, Uv, Uv / 16000U);
    }
    TbEspWriteStatus (Line);
  }
}
