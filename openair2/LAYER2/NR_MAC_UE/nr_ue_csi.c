/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

#include "nr_ue_csi.h"
#include "PHY/nr_phy_common/inc/nr_phy_common_csi_rs.h"
#include "common/utils/LOG/log.h"

bool configure_csi_resource_mapping(fapi_nr_dl_config_csirs_pdu_rel15_t *out,
                                    const NR_CSI_RS_ResourceMapping_t *resourceMapping,
                                    uint32_t bwp_size,
                                    uint32_t bwp_start)
{
  if (bwp_size == 0 || bwp_size > MAX_BWP_SIZE || bwp_start > MAX_BWP_SIZE - bwp_size) {
    LOG_W(NR_MAC, "Invalid CSI-RS BWP %u+%u\n", bwp_start, bwp_size);
    return false;
  }

  const uint32_t configured_start = resourceMapping->freqBand.startingRB;
  const uint32_t configured_rbs = resourceMapping->freqBand.nrofRBs;
  // TS 38.214 section 5.2.2.3.1: adjust the start before limiting the bandwidth.
  const uint32_t start_rb = configured_start < bwp_start ? bwp_start : configured_start;
  const uint32_t bwp_end = bwp_start + bwp_size;
  if (start_rb >= bwp_end) {
    LOG_W(NR_MAC, "CSI-RS starts at RB %u outside BWP %u+%u\n", start_rb, bwp_start, bwp_size);
    return false;
  }
  const uint32_t remaining_rbs = bwp_end - start_rb;
  const uint32_t nr_of_rbs = configured_rbs < remaining_rbs ? configured_rbs : remaining_rbs;
  const uint32_t minimum_rbs = bwp_size < 24 ? bwp_size : 24;
  if (nr_of_rbs < minimum_rbs) {
    LOG_W(NR_MAC, "CSI-RS has %u RBs in BWP %u+%u, but requires at least %u\n", nr_of_rbs, bwp_start, bwp_size, minimum_rbs);
    return false;
  }

  fapi_nr_dl_config_csirs_pdu_rel15_t pdu = *out;
  fapi_nr_dl_config_csirs_pdu_rel15_t *csirs_config_pdu = &pdu;
  csirs_config_pdu->start_rb = start_rb;
  csirs_config_pdu->nr_of_rbs = nr_of_rbs;

  csirs_config_pdu->symb_l0 = resourceMapping->firstOFDMSymbolInTimeDomain;
  csirs_config_pdu->symb_l1 = 0;
  if (resourceMapping->firstOFDMSymbolInTimeDomain2)
    csirs_config_pdu->symb_l1 = *resourceMapping->firstOFDMSymbolInTimeDomain2;
  csirs_config_pdu->cdm_type = resourceMapping->cdm_Type;

  csirs_config_pdu->freq_density = resourceMapping->density.present;
  if ((resourceMapping->density.present == NR_CSI_RS_ResourceMapping__density_PR_dot5)
      && (resourceMapping->density.choice.dot5 == NR_CSI_RS_ResourceMapping__density__dot5_evenPRBs))
    csirs_config_pdu->freq_density--;

  switch (resourceMapping->frequencyDomainAllocation.present) {
    case NR_CSI_RS_ResourceMapping__frequencyDomainAllocation_PR_row1:
      csirs_config_pdu->row = 1;
      csirs_config_pdu->freq_domain = ((resourceMapping->frequencyDomainAllocation.choice.row1.buf[0]) >> 4) & 0x0f;
      break;
    case NR_CSI_RS_ResourceMapping__frequencyDomainAllocation_PR_row2:
      csirs_config_pdu->row = 2;
      csirs_config_pdu->freq_domain = (((resourceMapping->frequencyDomainAllocation.choice.row2.buf[1] >> 4) & 0x0f)
                                       | ((resourceMapping->frequencyDomainAllocation.choice.row2.buf[0] << 4) & 0xff0));
      break;
    case NR_CSI_RS_ResourceMapping__frequencyDomainAllocation_PR_row4:
      csirs_config_pdu->row = 4;
      csirs_config_pdu->freq_domain = ((resourceMapping->frequencyDomainAllocation.choice.row4.buf[0]) >> 5) & 0x07;
      break;
    case NR_CSI_RS_ResourceMapping__frequencyDomainAllocation_PR_other:
      csirs_config_pdu->freq_domain = ((resourceMapping->frequencyDomainAllocation.choice.other.buf[0]) >> 2) & 0x3f;
      // determining the row of table 7.4.1.5.3-1 in 38.211
      switch (resourceMapping->nrofPorts) {
        case NR_CSI_RS_ResourceMapping__nrofPorts_p2:
          csirs_config_pdu->row = 3;
          break;
        case NR_CSI_RS_ResourceMapping__nrofPorts_p4:
          csirs_config_pdu->row = 5;
          break;
        case NR_CSI_RS_ResourceMapping__nrofPorts_p8:
          if (resourceMapping->cdm_Type == NR_CSI_RS_ResourceMapping__cdm_Type_cdm4_FD2_TD2)
            csirs_config_pdu->row = 8;
          else {
            int num_k = 0;
            for (int k = 0; k < 6; k++)
              num_k += (((csirs_config_pdu->freq_domain) >> k) & 0x01);
            if (num_k == 4)
              csirs_config_pdu->row = 6;
            else
              csirs_config_pdu->row = 7;
          }
          break;
        case NR_CSI_RS_ResourceMapping__nrofPorts_p12:
          if (resourceMapping->cdm_Type == NR_CSI_RS_ResourceMapping__cdm_Type_cdm4_FD2_TD2)
            csirs_config_pdu->row = 10;
          else
            csirs_config_pdu->row = 9;
          break;
        case NR_CSI_RS_ResourceMapping__nrofPorts_p16:
          if (resourceMapping->cdm_Type == NR_CSI_RS_ResourceMapping__cdm_Type_cdm4_FD2_TD2)
            csirs_config_pdu->row = 12;
          else
            csirs_config_pdu->row = 11;
          break;
        case NR_CSI_RS_ResourceMapping__nrofPorts_p24:
          if (resourceMapping->cdm_Type == NR_CSI_RS_ResourceMapping__cdm_Type_cdm4_FD2_TD2)
            csirs_config_pdu->row = 14;
          else {
            if (resourceMapping->cdm_Type == NR_CSI_RS_ResourceMapping__cdm_Type_cdm8_FD2_TD4)
              csirs_config_pdu->row = 15;
            else
              csirs_config_pdu->row = 13;
          }
          break;
        case NR_CSI_RS_ResourceMapping__nrofPorts_p32:
          if (resourceMapping->cdm_Type == NR_CSI_RS_ResourceMapping__cdm_Type_cdm4_FD2_TD2)
            csirs_config_pdu->row = 17;
          else {
            if (resourceMapping->cdm_Type == NR_CSI_RS_ResourceMapping__cdm_Type_cdm8_FD2_TD4)
              csirs_config_pdu->row = 18;
            else
              csirs_config_pdu->row = 16;
          }
          break;
        default:
          return false;
      }
      break;
    default:
      return false;
  }
  *out = pdu;
  return true;
}

static bool csi_overlaps_pdsch_rbs(const fapi_nr_dl_config_dlsch_pdu_rel15_t *dlsch,
                                   const fapi_nr_dl_config_csirs_pdu_rel15_t *csi)
{
  // An interleaved VRB range alone cannot establish that the physical PRBs are disjoint.
  if (dlsch->vrb_to_prb_mapping == vrb_to_prb_mapping_interleaved)
    return true;

  // TS 38.214 section 5.1.2.2. Both grant formats use BWP-relative RBs, while CSI-RS uses common RBs.
  int first = csi->start_rb - dlsch->BWPStart;
  int end = first + csi->nr_of_rbs;
  if (dlsch->resource_alloc == 1) {
    first = max(first, (int)dlsch->start_rb);
    end = min(end, dlsch->start_rb + dlsch->number_rbs);
  }
  for (int rb = first; rb < end; rb++) {
    if (csi->freq_density < 2 && (rb + dlsch->BWPStart) % 2 != csi->freq_density)
      continue;
    if (dlsch->resource_alloc == 1 || (dlsch->rb_bitmap[rb / 8] & (1u << (rb % 8))))
      return true;
  }
  return false;
}

bool nr_ue_add_csi_for_rate_matching(fapi_nr_dl_config_dlsch_pdu_rel15_t *dlsch,
                                     const NR_CSI_RS_ResourceMapping_t *mapping,
                                     uint8_t csi_type)
{
  // a resource of another BWP
  const int first_rb = mapping->freqBand.startingRB;
  if (first_rb >= dlsch->BWPStart + dlsch->BWPSize || first_rb + mapping->freqBand.nrofRBs <= dlsch->BWPStart)
    return true;

  fapi_nr_dl_config_csirs_pdu_rel15_t csi = {.subcarrier_spacing = dlsch->SubcarrierSpacing, .csi_type = csi_type};
  if (!configure_csi_resource_mapping(&csi, mapping, dlsch->BWPSize, dlsch->BWPStart))
    return false;
  if (!nr_csi_rs_overlaps_symbols(csi.row, csi.symb_l0, csi.symb_l1, dlsch->start_symbol, dlsch->number_symbols)
      || !csi_overlaps_pdsch_rbs(dlsch, &csi))
    return true;

  // The PHY applies a single CSI-RS rate-matching bitmap across the whole BWP.
  if (csi.nr_of_rbs < dlsch->BWPSize) {
    LOG_W(NR_MAC, "CSI-RS rate matching over only part of the DLSCH BWP is not supported\n");
    return false;
  }
  if (dlsch->numCsiRsForRateMatching >= NFAPI_MAX_NUM_CSI_RATEMATCH) {
    LOG_W(NR_MAC, "Too many CSI-RS resources overlapping PDSCH\n");
    return false;
  }
  dlsch->csiRsForRateMatching[dlsch->numCsiRsForRateMatching++] = csi;
  return true;
}
