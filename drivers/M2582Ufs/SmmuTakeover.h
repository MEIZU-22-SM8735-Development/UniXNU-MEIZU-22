// SPDX-License-Identifier: BSD-2-Clause-Patent
// Plan before any SMMU write. Interface register facts: ARM SMMUv2.
struct UfsSmmuPlan {
  unsigned slot = 0xffffffffU, bank = 0, pages = 0;
  uint32_t smr = 0, s2cr = 0;
  bool reuse = false;
  bool rebindS2cr = false;
  const char *error = nullptr;
};
// ARM IHI 0062D.c sections 1.6 and 3.7: VA64=0 still rejects inputs above
// 32 bits with SCTLR.M=0. With VA64=1 the bypass range is bounded by all
// three hardware widths, not TCR2.PASize (which only limits translation).
static unsigned ufsSmmuAddressBits(unsigned code)
{
  switch (code) {
    case 0: return 32; case 1: return 36; case 2: return 40;
    case 3: return 42; case 4: return 44; case 5: return 48;
    default: return 0;
  }
}
// One attempt with a given context bank (counted from the top). The caller falls back to lower banks when this one is held by another stream.
template <class Read>
static UfsSmmuPlan planUfsSmmuBank(uint16_t stream, uint64_t dma, uint64_t bytes, Read read, unsigned bankFromTop)
{
  UfsSmmuPlan p;
  uint32_t idr0 = read(0x20), idr2 = read(0x28);
  unsigned count = idr0 & 255;
  if (!(idr0 & (1U << 30)) || !(idr2 & (1U << 12))) {
    p.error = "SMMU AArch64 stage 1 unsupported"; return p;
  }
  for (unsigned shift = 0; shift <= 8; shift += 4) {
    unsigned bits = ufsSmmuAddressBits((idr2 >> shift) & 15);
    if (!bits || !bytes || dma >= (1ULL << bits) || bytes > (1ULL << bits) - dma) {
      p.error = "DMA exceeds SMMU address width"; return p;
    }
  }
  uint32_t idr1 = read(0x24);
  unsigned banks = idr1 & 255;
  p.pages = 1U << (((idr1 >> 28) & 7) + 1);
  if ((idr1 >> 31) || !count || p.pages > 128 || banks < 2 || banks > 128) {
    p.error = "unsupported SMMU geometry"; return p;
  }
  if (count > 128) count = 128; // Firmware's reliably accessible groups only.
  if (bankFromTop >= banks - 1) {p.error = "no free context bank"; return p;}
  unsigned topBank = banks - 1 - bankFromTop;
  p.bank = topBank;
  unsigned matches = 0, matchSlot = 0xffffffffU, firstFreeSlot = 0xffffffffU;
  uint32_t matchS2cr = 0;
  bool topBankUsedByOther = false;
  uint32_t smrs[128]{}, s2crs[128]{};
  for (unsigned i = 0; i < count; ++i) {
    smrs[i] = read(0x800 + 4 * i);
    if (!(smrs[i] & 0x80000000U)) {
      firstFreeSlot = i;
      continue;
    }
    s2crs[i] = read(0xc00 + 4 * i);
    uint32_t mask = (smrs[i] >> 16) & 0x7fff;
    bool match = ((smrs[i] ^ stream) & 0xffff & ~mask) == 0;
    if (match) {
      ++matches;
      if (matches > 1 || mask) {
        p.slot = i; p.smr = smrs[i]; p.s2cr = s2crs[i];
        p.error = "conflicting UFS stream mapping"; return p;
      }
      matchSlot = i;
      matchS2cr = s2crs[i];
    } else if (((s2crs[i] >> 16) & 3) == 0 && (s2crs[i] & 255) == topBank) {
      topBankUsedByOther = true;
      p.slot = i; p.smr = smrs[i]; p.s2cr = s2crs[i];
    }
  }
  if (matches == 1) {
    unsigned matchBank = matchS2cr & 255;
    bool matchType0 = ((matchS2cr >> 16) & 3) == 0 && matchBank < banks;
    bool matchBankShared = false;
    if (matchType0) {
      for (unsigned i = 0; i < count; ++i) {
        if (i != matchSlot && (smrs[i] & 0x80000000U) &&
            ((s2crs[i] >> 16) & 3) == 0 && (s2crs[i] & 255) == matchBank) {
          matchBankShared = true;
          break;
        }
      }
    }
    bool matchBankClean = matchType0 && !matchBankShared &&
                          ((read(0x1800 + 4 * matchBank) & ~1U) == 0);
    if (bankFromTop == 0 && matchBankClean) {
      p.reuse = true;
      p.rebindS2cr = false;
      p.slot = matchSlot;
      p.bank = matchBank;
      return p;
    }
    if (topBankUsedByOther) {
      p.error = "reserved context bank already used"; return p;
    }
    uint32_t topSctlr = read((p.pages + topBank) * 4096);
    if ((topSctlr & 1) || ((read(0x1800 + 4 * topBank) & ~1U) != 0)) {
      p.error = "reserved context bank not bypass"; return p;
    }
    p.reuse = true;
    p.rebindS2cr = true;
    p.slot = matchSlot;
    p.bank = topBank;
    return p;
  }
  p.slot = firstFreeSlot;
  if (topBankUsedByOther) {
    p.error = "reserved context bank already used"; return p;
  }
  uint32_t sctlr = read((p.pages + p.bank) * 4096);
  if ((sctlr & 1) || ((read(0x1800 + 4 * p.bank) & ~1U) != 0)) {
    p.error = "reserved context bank not bypass"; return p;
  }
  if (p.slot == 0xffffffffU) p.error = "no free stream-match group";
  return p;
}

// The UFS stream's context bank: the top bank first. A stream mapping left behind by an earlier run (or by another OS that used the SMMU before a
// warm reset) can still point another stream at that bank; rather than refuse to boot, the next banks down are tried, each held to the same checks
// (no other valid stream maps it, translation off). Any other refusal (a conflicting mapping of our own stream, no free group, unsupported geometry)
// is final and is reported as the first attempt saw it.
template <class Read>
static UfsSmmuPlan planUfsSmmu(uint16_t stream, uint64_t dma, uint64_t bytes, Read read)
{
  enum {kBankAttempts = 8};
  UfsSmmuPlan first = planUfsSmmuBank(stream, dma, bytes, read, 0);
  if (!first.error) return first;
  // "conflicting" is retried too: our own stream may already sit on a lower bank from an earlier run that had to fall back.
  auto retryable = [](const char *e) {
    return !__builtin_strcmp(e, "reserved context bank already used") || !__builtin_strcmp(e, "reserved context bank not bypass") ||
           !__builtin_strcmp(e, "conflicting UFS stream mapping");
  };
  if (!retryable(first.error)) return first;
  for (unsigned attempt = 1; attempt < kBankAttempts; ++attempt) {
    UfsSmmuPlan next = planUfsSmmuBank(stream, dma, bytes, read, attempt);
    if (!next.error) return next;
    if (!retryable(next.error)) break;
  }
  return first;
}

// The caller must first quiesce the UFS queue. The planner refuses other
// streams sharing this bank and enabled translation; no live context is
// disabled here. Write callbacks must complete an MMIO barrier before return.
template <class Read, class Write>
static const char *configureUfsSmmu(const UfsSmmuPlan &p, uint16_t stream, Read read, Write write)
{
  if (p.error) return p.error;
  unsigned cb = (p.pages + p.bank) * 4096;
  // Repair the bank to bypass even when it is already ours: the firmware left
  // stage-1 translation on (SCTLR.M=1) and CBAR pointing at a page table we must
  // not follow. Quiesce the UFS queue first so no in-flight translation is live.
  if (!p.reuse || p.rebindS2cr || read(cb) != 0) write(cb, 0);
  if (read(cb) != 0) return "SMMU bypass disable readback";
  // Set VA64 before exposing a newly allocated stream. Repair an exclusive
  // existing 32-bit bypass too; do not silently reuse the faulty state.
  if (read(0x1800 + 4 * p.bank) != 1) write(0x1800 + 4 * p.bank, 1);
  if (!p.reuse || p.rebindS2cr || read(0x1000 + 4 * p.bank) != 0x10000) {
    write(0x1000 + 4 * p.bank, 0x10000);
  }
  if (read(0x1800 + 4 * p.bank) != 1 || read(0x1000 + 4 * p.bank) != 0x10000 || read(cb) != 0)
    return "SMMU VA64 bypass readback";
  if (!p.reuse || p.rebindS2cr) {
    write(0xc00 + 4 * p.slot, p.bank);
    if (read(0xc00 + 4 * p.slot) != p.bank) return "SMMU stream context readback";
  }
  if (!p.reuse) {
    write(0x800 + 4 * p.slot, 0x80000000U | stream);
  }
  if (read(0x800 + 4 * p.slot) != (0x80000000U | stream) ||
      read(0xc00 + 4 * p.slot) != p.bank)
    return "SMMU stream mapping readback";
  return nullptr;
}
