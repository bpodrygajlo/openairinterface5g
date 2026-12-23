/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

#include "PHY/defs_gNB.h"
#include "PHY/phy_extern.h"
#include "nfapi_nr_interface_scf.h"
#include "nr_transport_proto.h"
#include "PHY/nr_phy_common/inc/nr_sch_dmrs.h"
#include "PHY/NR_REFSIG/dmrs_nr.h"
#include "PHY/NR_REFSIG/ptrs_nr.h"
#include "PHY/NR_ESTIMATION/nr_ul_estimation.h"
#include "PHY/defs_nr_common.h"
#include "PHY/nr_phy_common/inc/nr_phy_common.h"
#include "nr_channel_compensation.h"
#include "nr_compute_llr.h"
#include "nr_layer_demapping.h"
#include "common/utils/nr/nr_common.h"
#include "platform_types.h"
#include "utils.h"
#include <openair1/PHY/TOOLS/phy_scope_interface.h>
#include "PHY/sse_intrin.h"
#include "T.h"
#include "T_messages_creator.h"
#include <sys/time.h>
#include "openair1/SCHED_NR/sched_nr.h"

#if T_TRACER
static void copy_c16_data_to_slot_memory(c16_t *src, c16_t *dst_slot, int nb_re_pusch, int symbol)
{
  memcpy(&dst_slot[nb_re_pusch * symbol], src, nb_re_pusch * sizeof(c16_t));
}
#endif

void nr_idft(int32_t *z, uint32_t Msc_PUSCH)
{
  const dft_size_idx_t dftsize = get_dft(Msc_PUSCH);

  c16_t idft_input[Msc_PUSCH] __attribute__((aligned(64)));

  c16_t idft_output[Msc_PUSCH] __attribute__((aligned(64)));

  const size_t bytes = (size_t)Msc_PUSCH * sizeof(c16_t);

  memcpy(idft_input, z, bytes);

  idft(dftsize, (int16_t *)idft_input, (int16_t *)idft_output, 1);

  memcpy(z, idft_output, bytes);
}

static void nr_ulsch_extract_rbs(c16_t *const rxF,
                                 c16_t *const chF,
                                 c16_t *rxFext,
                                 c16_t *chFext,
                                 int choffset,
                                 int is_dmrs_symbol,
                                 const nfapi_nr_pusch_pdu_t *pusch_pdu,
                                 NR_DL_FRAME_PARMS *frame_parms,
                                 uint16_t rnti,
                                 bool is_ptrs)
{
  uint8_t delta = 0;
  if (is_dmrs_symbol) {
    uint8_t max_cdm = (pusch_pdu->dmrs_config_type == pusch_dmrs_type1 ? 2 : 3);
    AssertFatal(pusch_pdu->num_dmrs_cdm_grps_no_data <= max_cdm,
                "cdm group no data %d cannot be greater than %d\n",
                pusch_pdu->num_dmrs_cdm_grps_no_data,
                max_cdm);
    int first_port = get_dmrs_port(0, pusch_pdu->dmrs_ports);
    delta = get_delta(first_port, pusch_pdu->dmrs_config_type);
  }
  int start_re = (pusch_pdu->rb_start + pusch_pdu->bwp_start) * NR_NB_SC_PER_RB;
  int nb_re_pusch = NR_NB_SC_PER_RB * pusch_pdu->rb_size;
  c16_t *rxF_ext = &rxFext[0];
  c16_t *ul_ch0 = &chF[choffset];
  c16_t *ul_ch0_ext = &chFext[0];

  if (is_ptrs) {
    const uint k_ptrs = pusch_pdu->pusch_ptrs.ptrs_freq_density;
    const uint k_rb_ref = get_ptrs_k_RB(pusch_pdu->rb_size, k_ptrs, rnti);
    const uint k_re_ref = pusch_pdu->pusch_ptrs.ptrs_ports_list[0].ptrs_re_offset;
    uint k = start_re;
    uint ch_idx = 0;
    for (uint rb = 0; rb < pusch_pdu->rb_size; rb++) {
      // RB doesn't have PTRS.
      if ((rb - k_rb_ref) % k_ptrs) {
        memcpy(rxF_ext, rxF + k, sizeof(c16_t) * NR_NB_SC_PER_RB);
        rxF_ext += NR_NB_SC_PER_RB;
        memcpy(ul_ch0_ext, ul_ch0 + ch_idx, sizeof(c16_t) * NR_NB_SC_PER_RB);
        ul_ch0_ext += NR_NB_SC_PER_RB;
        // RB has PTRS.
      } else {
        // before PTRS RE
        const uint num_pre_ptrs = k_re_ref;
        const size_t pre_sz = sizeof(c16_t) * num_pre_ptrs;
        memcpy(rxF_ext, rxF + k, pre_sz);
        memcpy(ul_ch0_ext, ul_ch0 + ch_idx, pre_sz);
        // after PTRS RE
        const uint num_post_ptrs = NR_NB_SC_PER_RB - k_re_ref - 1;
        const size_t post_sz = sizeof(c16_t) * num_post_ptrs;
        memcpy(rxF_ext + num_pre_ptrs, rxF + k + k_re_ref + 1, post_sz);
        memcpy(ul_ch0_ext + num_pre_ptrs, ul_ch0 + ch_idx + k_re_ref + 1, post_sz);
        rxF_ext += NR_NB_SC_PER_RB - 1;
        ul_ch0_ext += NR_NB_SC_PER_RB - 1;
      }
      ch_idx += NR_NB_SC_PER_RB;
      k += NR_NB_SC_PER_RB;
    }
  } else if (is_dmrs_symbol == 0) {
    memcpy(rxF_ext, &rxF[start_re], nb_re_pusch * sizeof(c16_t));
    memcpy(ul_ch0_ext, ul_ch0, nb_re_pusch * sizeof(c16_t));
  } else if (pusch_pdu->dmrs_config_type == pusch_dmrs_type1) { // 6 REs / PRB
    AssertFatal(delta == 0 || delta == 1, "Illegal delta %d\n",delta);
    c16_t *rxF32 = &rxF[start_re];
    for (int idx = 1 - delta; idx < nb_re_pusch; idx += 2) {
      *rxF_ext++ = rxF32[idx];
      *ul_ch0_ext++ = ul_ch0[idx];
    }
  } else if (pusch_pdu->dmrs_config_type == pusch_dmrs_type2) { // 8 REs / PRB
    AssertFatal(delta==0||delta==2||delta==4,"Illegal delta %d\n",delta);
    c16_t *rxF32 = &rxF[start_re];
    for (int idx = 0; idx < nb_re_pusch; idx++) {
      if (idx % 6 == 2 * delta || idx % 6 == 2 * delta + 1)
        continue;
      *rxF_ext++ = rxF32[idx];
      *ul_ch0_ext++ = ul_ch0[idx];
    }
  }
}

static int get_nb_re_pusch(NR_DL_FRAME_PARMS *frame_parms,
                           const nfapi_nr_pusch_pdu_t *rel15_ul,
                           int symbol,
                           const nr_ptrs_info_t *ptrs_info)
{
  int re_pusch = rel15_ul->rb_size * NR_NB_SC_PER_RB;
  if ((rel15_ul->ul_dmrs_symb_pos >> symbol) & 0x01) {
    if (rel15_ul->dmrs_config_type == 0) {
      // if no data in dmrs cdm group is 1 only even REs have no data
      // if no data in dmrs cdm group is 2 both odd and even REs have no data
      re_pusch -= rel15_ul->rb_size * rel15_ul->num_dmrs_cdm_grps_no_data * 6;
    } else
      re_pusch -= rel15_ul->rb_size * rel15_ul->num_dmrs_cdm_grps_no_data * 4;
  }
  if (IS_BIT_SET(ptrs_info->ptrs_symbols, symbol))
    re_pusch -= ptrs_info->n_ptrs;
  return re_pusch;
}

static void inner_rx(PHY_VARS_gNB *gNB,
                     int slot,
                     NR_DL_FRAME_PARMS *frame_parms,
                     c16_t **ul_ch_estimates,
                     c16_t **rxdataF_comp,
                     int nb_re_pusch,
                     int16_t log2_maxh,
                     const nfapi_nr_pusch_pdu_t *rel15_ul,
                     c16_t **rxF,
                     int16_t **llr,
                     int soffset,
                     int symbol,
                     int output_shift,
                     uint32_t nvar,
                     uint16_t ptrs_symb_pos,
                     c16_t cpe,
                     c16_t *rxFext_slot,
                     c16_t *chFext_slot,
                     const uint8_t mod_orders[rel15_ul->nrOfLayers])
{
  int nb_layer = rel15_ul->nrOfLayers;
  int nb_rx_ant = rel15_ul->param_v4.numSpatialStreamIndices;
  int dmrs_symbol_flag = (rel15_ul->ul_dmrs_symb_pos >> symbol) & 0x01;
  int buffer_length = ceil_mod(rel15_ul->rb_size * NR_NB_SC_PER_RB, 16);
  c16_t rxFext[nb_rx_ant][buffer_length] __attribute__((aligned(64)));
  c16_t chFext[nb_layer][nb_rx_ant][buffer_length] __attribute__((aligned(64)));

  memset(rxFext, 0, sizeof(rxFext));
  memset(chFext, 0, sizeof(chFext));
  int dmrs_symbol;
  if (gNB->chest_time == 0)
    dmrs_symbol = dmrs_symbol_flag ? symbol : get_valid_dmrs_idx_for_channel_est(rel15_ul->ul_dmrs_symb_pos, symbol);
  else { // average of channel estimates stored in first symbol
    int end_symbol = rel15_ul->start_symbol_index + rel15_ul->nr_of_symbols;
    dmrs_symbol = get_next_dmrs_symbol_in_slot(rel15_ul->ul_dmrs_symb_pos, rel15_ul->start_symbol_index, end_symbol);
  }

  for (int aarx = 0; aarx < nb_rx_ant; aarx++) {
    for (int aatx = 0; aatx < nb_layer; aatx++) {
      nr_ulsch_extract_rbs(rxF[aarx] + soffset + symbol * frame_parms->ofdm_symbol_size,
                           ul_ch_estimates[aatx * nb_rx_ant + aarx],
                           rxFext[aarx],
                           chFext[aatx][aarx],
                           get_dmrs_row(rel15_ul->ul_dmrs_symb_pos, dmrs_symbol) * frame_parms->ofdm_symbol_size,
                           dmrs_symbol_flag,
                           rel15_ul,
                           frame_parms,
                           rel15_ul->rnti,
                           IS_BIT_SET(ptrs_symb_pos, symbol));
#if T_TRACER
      // Data Recording application supports only 1 layer and 1 Tx antenna, so only record the first layer and first Tx antenna
      if (aatx == 0 && aarx == 0) {
        int nb_re_pusch = NR_NB_SC_PER_RB * rel15_ul->rb_size;
        // Assume assume Tx and Rx = 1
        if (T_ACTIVE(T_GNB_PHY_UL_FD_PUSCH_IQ)) {
          copy_c16_data_to_slot_memory(rxFext[aarx], rxFext_slot, nb_re_pusch, symbol);
        }
        if (T_ACTIVE(T_GNB_PHY_UL_FD_CHAN_EST_DMRS_INTERPL)) {
          copy_c16_data_to_slot_memory(chFext[aatx][aarx], chFext_slot, nb_re_pusch, symbol);
        }
      }
#endif
    }
  }
  c16_t rho[nb_layer][nb_layer][buffer_length] __attribute__((aligned(64)));
  c16_t rxF_ch_maga[nb_layer][buffer_length] __attribute__((aligned(64)));
  c16_t rxF_ch_magb[nb_layer][buffer_length] __attribute__((aligned(64)));
  c16_t rxF_ch_magc[nb_layer][buffer_length] __attribute__((aligned(64)));

  memset(rho, 0, sizeof(rho));
  for (int i = 0; i < nb_layer; i++)
    memset(&rxdataF_comp[i][symbol * buffer_length], 0, sizeof(int32_t) * buffer_length);

  nr_channel_compensation(buffer_length,
                          buffer_length,
                          nb_rx_ant,
                          nb_layer,
                          rxFext,
                          chFext,
                          rxF_ch_maga,
                          rxF_ch_magb,
                          rxF_ch_magc,
                          rxdataF_comp,
                          (nb_layer > 1) ? rho : NULL,
                          cpe,
                          mod_orders,
                          symbol,
                          output_shift);

  if (nb_layer == 1 && rel15_ul->transform_precoding == transformPrecoder_enabled && rel15_ul->qam_mod_order <= 6) {
    if (rel15_ul->qam_mod_order > 2)
      nr_freq_equalization(frame_parms,
                           &rxdataF_comp[0][symbol * buffer_length],
                           rxF_ch_maga[0],
                           rxF_ch_magb[0],
                           symbol,
                           nb_re_pusch,
                           rel15_ul->qam_mod_order);
    nr_idft((int32_t *)&rxdataF_comp[0][symbol * buffer_length], nb_re_pusch);
  }
  /* PTRS processing and start_meas(ulsch_llr) now happen earlier, per upstream's ptrs refactor */
  if (nb_layer == 2) {
    // the ML receivers take one modulation order: MU-MIMO UEs with different ones are received with MMSE
    if (gNB->pusch_mimo_rx != NR_PUSCH_RX_MMSE && mod_orders[0] == mod_orders[1]) {
      nr_compute_ML_llr(&rxdataF_comp[0][symbol * buffer_length],
                        &rxdataF_comp[1][symbol * buffer_length],
                        rxF_ch_maga[0],
                        rxF_ch_maga[1],
                        llr[0],
                        llr[1],
                        rho[0][1],
                        rho[1][0],
                        nb_re_pusch,
                        mod_orders[0],
                        gNB->pusch_mimo_rx == NR_PUSCH_RX_LBEST);
    } else {
      // Fused Gram-fed 2-layer MMSE + scalar LLR (L=1). Replaces {nr_mmse_2layers + scalar loop}.
      nr_compute_MMSE_llr(rxdataF_comp,
                          buffer_length,
                          buffer_length,
                          nb_rx_ant,
                          nb_layer,
                          rxF_ch_maga,
                          rxF_ch_magb,
                          rxF_ch_magc,
                          chFext,
                          rel15_ul->rb_size,
                          mod_orders,
                          log2_maxh,
                          symbol,
                          nb_re_pusch,
                          nvar,
                          rho[0][0],
                          rho[0][1],
                          rho[1][0],
                          rho[1][1],
                          llr,
                          false);
    }
  }
  if (nb_layer != 2) // 2-layer 256QAM MMSE is now handled inside nr_compute_MMSE_llr above
    for (int aatx = 0; aatx < nb_layer; aatx++)
      nr_compute_llr(&rxdataF_comp[aatx][symbol * buffer_length],
                     rxF_ch_maga[aatx],
                     rxF_ch_magb[aatx],
                     rxF_ch_magc[aatx],
                     llr[aatx],
                     nb_re_pusch,
                     symbol,
                     mod_orders[aatx]);
}

typedef struct {
  // The "Density" (used to find UCI REs within a symbol)
  int d_ack[NR_SYMBOLS_PER_SLOT];
  int d_ack_rvd[NR_SYMBOLS_PER_SLOT];
  int d_csi1[NR_SYMBOLS_PER_SLOT];
  int d_csi2[NR_SYMBOLS_PER_SLOT];
  // The "Starting Gates" (used for thread-safe parallel writes)
  int ack_offset[NR_SYMBOLS_PER_SLOT];
  int csi1_offset[NR_SYMBOLS_PER_SLOT];
  int csi2_offset[NR_SYMBOLS_PER_SLOT];
  int ulsch_offset[NR_SYMBOLS_PER_SLOT];
  // Total UL-SCH data LLRs
  int ulsch_total;
  // Number of resources per symbol
  uint32_t q_ack[NR_SYMBOLS_PER_SLOT];
  uint32_t q_ack_rvd[NR_SYMBOLS_PER_SLOT];
  uint32_t q_csi1[NR_SYMBOLS_PER_SLOT];
  uint32_t q_csi2[NR_SYMBOLS_PER_SLOT];
} nr_uci_mapping_t;

/*
 * Builds, per OFDM symbol, the mapping information the gNB needs to demultiplex
 * UCI (HARQ-ACK, CSI part 1, CSI part 2) from UL-SCH data on PUSCH.
 * It mirrors the UE-side multiplexing procedure of TS 38.212 Section 6.2.7.
 * Mapping rules implemented:
 *  - ACK: starts at the first non-DMRS symbol after the first DMRS symbol(s).
 *         If O_ack <= 2, REs are only *reserved* (they stay counted in the data REs, since
 *         ULSCH/CSI2 can be later punctured by the ACK).
 *  - CSI1: starts at the first non-DMRS symbol of the PUSCH. It cannot use reserved ACK REs.
 *  - CSI2: mapped after CSI1 in the REs left over. It can overlap reserved ACK REs (puncturing).
 *  - Within a symbol, if the remaining REs to place are fewer than the available ones, they
 *    are spread with spacing d = floor(available / remaining); otherwise all available REs
 *    are used (d = 1).
 */
static nr_uci_mapping_t init_nr_uci_pusch_demux(const nfapi_nr_pusch_pdu_t *pusch_pdu,
                                                rate_match_info_uci_t *uci_info,
                                                NR_DL_FRAME_PARMS *frame_parms,
                                                const int16_t *ul_valid_re_per_slot)
{
  nr_uci_mapping_t map = {0};
  int first_non_dmrs_sym = 0;
  int after_dmrs_symb = 0;
  uint32_t bits_per_re = pusch_pdu->nrOfLayers * pusch_pdu->qam_mod_order;
  get_dmrs_uci_symbol_info(pusch_pdu->start_symbol_index,
                           pusch_pdu->nr_of_symbols,
                           pusch_pdu->ul_dmrs_symb_pos,
                           &first_non_dmrs_sym,
                           &after_dmrs_symb);
  // get_dmrs_uci_symbol_info computes values relative to start
  first_non_dmrs_sym += pusch_pdu->start_symbol_index;
  after_dmrs_symb += pusch_pdu->start_symbol_index;
  // Track how many REs we have successfully "assigned" across symbols
  uint32_t re_assigned_ack = 0;
  uint32_t re_actual_ack = 0;
  uint32_t M_ul[14] = {0};
  uint32_t curr_ack_offset = 0;
  map.ulsch_offset[0] = 0;
  if (!(pusch_pdu->pdu_bit_map & PUSCH_PDU_BITMAP_PUSCH_UCI)) {
    for (int s = 0; s < frame_parms->symbols_per_slot; s++) {
      const int bits = ul_valid_re_per_slot[s] * bits_per_re;
      if (s < frame_parms->symbols_per_slot - 1)
        map.ulsch_offset[s + 1] = map.ulsch_offset[s] + bits;
      map.ulsch_total += bits;
    }
    return map;
  }

  int Q_ack = uci_info->E_uci_ACK / bits_per_re; // includes reserved resources if O_ack <= 2
  for (int s = 0; s < frame_parms->symbols_per_slot; s++) {
    // resources available for transmission of data in PUSCH symbol
    M_ul[s] = ul_valid_re_per_slot[s];
    map.d_ack[s] = 0;
    map.d_ack_rvd[s] = 0;
    map.ack_offset[s] = curr_ack_offset;
    // symbols after the first set of consecutive symbol(s) carrying DMRS
    bool is_ack_sym = (s >= after_dmrs_symb) && !IS_BIT_SET(pusch_pdu->ul_dmrs_symb_pos, s);
    // if the symbol is valid for ACK and there are still ACK resources to be placed
    if (is_ack_sym && re_assigned_ack < Q_ack) {
      uint32_t re_remaining = Q_ack - re_assigned_ack; // includes reserved resources if O_ack <= 2
      uint32_t re_remaining_actual = uci_info->Q_dash_ACK - re_actual_ack;
      // if the remaining ACK resources to be placed are less than the ones available in the symbol
      if (re_remaining < ul_valid_re_per_slot[s]) {
        if (uci_info->O_ack <= 2)
          map.q_ack_rvd[s] += re_remaining;
        // For O_ack <= 2 the actual ACK REs are a subset of the reserved ones: if fewer actual REs than
        // reserved REs remain in this symbol, the actual ACK is spread further over the reserved grid.
        // d_scaling = spacing between actual ACK REs, expressed in reserved-RE units
        // (0 means there is no actual ACK left to place in this symbol)
        uint32_t d_scaling = 1;
        if (uci_info->O_ack <= 2 && re_remaining_actual < map.q_ack_rvd[s])
          d_scaling = re_remaining_actual ? map.q_ack_rvd[s] / re_remaining_actual : 0;
        else
          re_remaining_actual = map.q_ack_rvd[s];
        map.d_ack[s] = M_ul[s] / re_remaining * d_scaling;
        if (uci_info->O_ack <= 2)
          map.d_ack_rvd[s] = M_ul[s] / re_remaining;
        else
          M_ul[s] -= re_remaining; // O_ack > 2: ACK REs are removed from available resources
        // actual ACK REs transmitted on this symbol (reserved REs are only a superset when O_ack <= 2)
        uint32_t n_actual = (uci_info->O_ack <= 2) ? re_remaining_actual : re_remaining;
        map.q_ack[s] = n_actual;
        // advance the ACK bit offset by the number of ACK REs that are actually transmitted in this symbol
        curr_ack_offset += bits_per_re * n_actual;
        re_assigned_ack += re_remaining;
        re_actual_ack += n_actual;
      } else { // if the remaining ACK resources to be placed are equal or more than the ones available in the symbol
        // ACK uses every valid RE of the symbol, d = 1, and continues in the next symbol
        if (uci_info->O_ack > 2)
          M_ul[s] = 0;
        else
          map.q_ack_rvd[s] += ul_valid_re_per_slot[s];
        uint32_t d_scaling = 1;
        if (uci_info->O_ack <= 2 && re_remaining_actual < map.q_ack_rvd[s])
          d_scaling = re_remaining_actual ? map.q_ack_rvd[s] / re_remaining_actual : 0;
        else
          re_remaining_actual = map.q_ack_rvd[s];
        map.d_ack[s] = d_scaling;
        if (uci_info->O_ack <= 2)
          map.d_ack_rvd[s] = 1;
        uint32_t n_actual = (uci_info->O_ack <= 2) ? re_remaining_actual : ul_valid_re_per_slot[s];
        map.q_ack[s] = n_actual;
        curr_ack_offset += bits_per_re * n_actual;
        re_assigned_ack += ul_valid_re_per_slot[s];
        re_actual_ack += n_actual;
      }
    } else
      map.d_ack[s] = 0;
  }
  // if there are no CSI resources to be assigned we conclude the procedure
  if (uci_info->Q_dash_CSI1 == 0) {
    // UL-SCH offsets: cumulative data bits per symbol, given the REs left after ACK
    for (int s = 0; s < frame_parms->symbols_per_slot; s++) {
      const int bits = M_ul[s] * bits_per_re;
      if (s < frame_parms->symbols_per_slot - 1)
        map.ulsch_offset[s + 1] = map.ulsch_offset[s] + bits;
      map.ulsch_total += bits;
    }
    return map;
  }

  uint32_t re_assigned_csi1 = 0;
  uint32_t re_assigned_csi2 = 0;
  for (int s = 0; s < frame_parms->symbols_per_slot; s++) {
    // CSI starts from the first non-DMRS symbol
    bool is_csi_sym = (s >= first_non_dmrs_sym) && !IS_BIT_SET(pusch_pdu->ul_dmrs_symb_pos, s);
    // CSI1 cannot be mapped on reserved ACK REs
    uint32_t re_avail_for_csi1 = M_ul[s] - map.q_ack_rvd[s];
    map.csi1_offset[s] = re_assigned_csi1 * bits_per_re;
    map.csi2_offset[s] = re_assigned_csi2 * bits_per_re;
    if (is_csi_sym && re_assigned_csi1 < uci_info->Q_dash_CSI1 && re_avail_for_csi1 > 0) {
      uint32_t re_rem_csi1 = uci_info->Q_dash_CSI1 - re_assigned_csi1;
      // if the remaining CSI1 resources to be placed are less than the ones available in the symbol
      if (re_rem_csi1 < re_avail_for_csi1) {
        map.d_csi1[s] = re_avail_for_csi1 / re_rem_csi1;
        map.q_csi1[s] = re_rem_csi1;
        M_ul[s] -= re_rem_csi1;
        re_assigned_csi1 += re_rem_csi1;
      } else { // if the remaining CSI1 resources to be placed are equal or more than the ones available in the symbol
        map.d_csi1[s] = 1;
        map.q_csi1[s] = re_avail_for_csi1;
        M_ul[s] -= re_avail_for_csi1;
        re_assigned_csi1 += re_avail_for_csi1;
      }
    } else {
      map.d_csi1[s] = 0;
      map.q_csi1[s] = 0;
    }
    // CSI2 uses whatever is left in the symbol after ACK (O_ack > 2) and CSI1. For O_ack <= 2 this
    // still includes the reserved ACK REs, which CSI2 may overlap (and which ACK later punctures).
    uint32_t re_avail_for_csi2 = M_ul[s];
    if (is_csi_sym && re_assigned_csi2 < uci_info->Q_dash_CSI2 && re_avail_for_csi2 > 0) {
      uint32_t re_rem_csi2 = uci_info->Q_dash_CSI2 - re_assigned_csi2;
      // if the remaining CSI2 resources to be placed are less than the ones available in the symbol
      if (re_rem_csi2 < re_avail_for_csi2) {
        map.d_csi2[s] = re_avail_for_csi2 / re_rem_csi2;
        map.q_csi2[s] = re_rem_csi2;
        M_ul[s] -= re_rem_csi2;
        re_assigned_csi2 += re_rem_csi2;
      } else { // if the remaining CSI2 resources to be placed are equal or more than the ones available in the symbol
        map.d_csi2[s] = 1;
        map.q_csi2[s] = re_avail_for_csi2;
        M_ul[s] = 0;
        re_assigned_csi2 += re_avail_for_csi2;
      }
    } else {
      map.d_csi2[s] = 0;
      map.q_csi2[s] = 0;
    }
    // UL-SCH gets the REs left in M_ul[s]; accumulate the offset for the next symbol
    const int bits = M_ul[s] * bits_per_re;
    if (s < frame_parms->symbols_per_slot - 1)
      map.ulsch_offset[s + 1] = map.ulsch_offset[s] + bits;
    map.ulsch_total += bits;
  }
  return map;
}

/// Reception of the PUSCH of a group of UEs on the same RBs. The buffers are in the memory given to
/// nr_rx_pusch_group_init(), except the LLRs.
struct nr_pusch_rx_s {
  PHY_VARS_gNB *gNB;
  int frame;
  int slot;
  /// NULL: all in the calling thread
  tpool_t *tpool;
  void (*done)(void *done_arg);
  void *done_arg;

  int group_size;
  NR_gNB_PUSCH *pusch_vars[NR_MAX_NB_LAYERS];
  const nfapi_nr_pusch_pdu_t *pdus[NR_MAX_NB_LAYERS];
  uint32_t *ret_unav_res[NR_MAX_NB_LAYERS];
  int layer_offset[NR_MAX_NB_LAYERS];
  /// all the layers of the group
  nfapi_nr_pusch_pdu_t joint_pdu;
  // TODO: Remove assumption of contiguous ports after DAS is properly handled in beamforming
  int ant_port_start;
  int num_streams;
  int num_layers;
  uint8_t mod_orders[NR_MAX_NB_LAYERS];
  uint8_t max_qam;
  bool mixed_qam;
  /// estimated noise power per PRB of each RX antenna
  const unsigned int *n0_subband_power;

  parallel_step_t step;
  nr_pusch_chest_t chest;
  /// per layer and RX stream, one row of ofdm_symbol_size per DMRS symbol (get_dmrs_row())
  c16_t *ul_ch_estimates[NR_MAX_NB_LAYERS * NR_MAX_PUSCH_STREAMS];
  /// compensated symbols per layer
  c16_t *rxdataF_comp[NR_MAX_NB_LAYERS];
  int max_ch;
  uint32_t nvar;
  int avg[NR_MAX_NB_LAYERS][NR_MAX_PUSCH_STREAMS];
  int16_t log2_maxh;
  nr_ptrs_info_t ptrs_info;
  c16_t cpe[NR_SYMBOLS_PER_SLOT];
  uint32_t unav_res;
  /// REs left per symbol after DMRS/PTRS extraction
  int16_t ul_valid_re_per_slot[NR_SYMBOLS_PER_SLOT];
  /// offset of the LLRs of each symbol, per UE: the UEs of a group can have different modulation orders
  int llr_offset[NR_MAX_NB_LAYERS][NR_SYMBOLS_PER_SLOT];
  nr_uci_mapping_t map_uci[NR_MAX_NB_LAYERS];
  /// scrambling sequence of each UE, bits in 32-bit words
  uint32_t *scrambling_gold[NR_MAX_NB_LAYERS];

  int16_t *llrs;
  int llr_size;
  int llr_used;

  /// slot grids for the data recording with T
  c16_t *dmrs_trace;
  c16_t *ch_est_trace;
  c16_t *ch_est_interp_trace;
  c16_t *rx_trace;

  nr_pusch_rx_meas_t meas;
};

/* n LLRs from the LLR buffer of the group, 64 bytes aligned */
static int16_t *pusch_llr_slice(nr_pusch_rx_t *rx, int n)
{
  n = ceil_mod(n, 32);
  AssertFatal(rx->llr_used + n <= rx->llr_size,
              "PUSCH LLR buffer too small: %d used, %d more, size %d\n",
              rx->llr_used,
              n,
              rx->llr_size);
  int16_t *p = rx->llrs + rx->llr_used;
  rx->llr_used += n;
  return p;
}

static inline void unscramble_helper(const int16_t *llr_in, const int16_t *seq, int16_t *llr_out, int num_llr)
{
  int i = 0;
  for (; (i + 16) <= num_llr; i += 16) {
    simde__m256i v_llr = simde_mm256_loadu_si256((const simde__m256i *)&llr_in[i]);
    simde__m256i v_s = simde_mm256_loadu_si256((const simde__m256i *)&seq[i]);
    simde_mm256_storeu_si256((simde__m256i *)&llr_out[i], simde_mm256_mullo_epi16(v_llr, v_s));
  }
  // scalar tail (fewer than 16 elements left)
  for (; i < num_llr; i++)
    llr_out[i] = llr_in[i] * seq[i];
}

static void symbol_unscrambling_demux(const nr_pusch_rx_t *rdata, int ue_idx, int s, int size, int16_t llr_in[size])
{
  const nfapi_nr_pusch_pdu_t *rel15_ul = rdata->pdus[ue_idx];
  const nr_uci_mapping_t *map_uci = &rdata->map_uci[ue_idx];
  const int16_t *ul_valid_re_per_slot = rdata->ul_valid_re_per_slot;
  NR_gNB_PUSCH *ue_pusch_vars = rdata->pusch_vars[ue_idx];
  const rate_match_info_uci_t *uci_info = &ue_pusch_vars->uci_info;
  uint32_t bits_per_re = rel15_ul->nrOfLayers * rel15_ul->qam_mod_order;
  // scrambling sequence of this symbol, +1 or -1 per LLR
  const int first_bit = rdata->llr_offset[ue_idx][s] * rel15_ul->nrOfLayers;
  const int first_word = first_bit / 32;
  const int nb_words = (first_bit + ul_valid_re_per_slot[s] * bits_per_re + 31) / 32 - first_word;
  int16_t s_seq_words[nb_words * 32] __attribute__((aligned(32)));
  nr_codeword_unscrambling_expand(rdata->scrambling_gold[ue_idx] + first_word, nb_words, s_seq_words);
  int16_t *s_seq = s_seq_words + first_bit % 32;
  uint32_t a_idx = map_uci->ack_offset[s];
  uint32_t c1_idx = map_uci->csi1_offset[s];
  uint32_t c2_idx = map_uci->csi2_offset[s];
  uint32_t u_idx = map_uci->ulsch_offset[s];

  // Fast path: uncrambling only no UCI multiplexed on this symbol
  bool no_uci = (map_uci->d_ack[s] == 0 && map_uci->d_csi1[s] == 0 && map_uci->d_csi2[s] == 0);
  if (no_uci) {
    const int end = ul_valid_re_per_slot[s] * bits_per_re;
    int16_t *llr = &ue_pusch_vars->ulsch_llrs[u_idx];
    unscramble_helper(llr_in, s_seq, llr, end);
    return;
  }

  // Per-symbol remaining counts: private to this task
  uint32_t rem_ack = map_uci->q_ack[s];
  uint32_t rem_rvd = map_uci->q_ack_rvd[s];
  uint32_t rem_csi1 = map_uci->q_csi1[s];
  uint32_t rem_csi2 = map_uci->q_csi2[s];
  int num_rvd_ack = 0;
  int num_ack = 0;
  int num_csi = 0;
  // unscrambling and UCI demultiplexing
  for (int re = 0; re < ul_valid_re_per_slot[s]; re++) {
    bool is_ack = rem_ack > 0 && map_uci->d_ack[s] > 0 && (re % map_uci->d_ack[s] == 0);
    bool is_cnt_ack = uci_info->O_ack <= 2
                      && rem_rvd > 0
                      && map_uci->d_ack_rvd[s] > 0
                      && rem_csi1 > 0
                      && (re % map_uci->d_ack_rvd[s] == 0);
    bool is_csi1 = rem_csi1 > 0 && map_uci->d_csi1[s] > 0 && ((re - num_ack - num_rvd_ack) % map_uci->d_csi1[s] == 0);
    bool is_csi2 = rem_csi2 > 0 && map_uci->d_csi2[s] > 0 && ((re - num_ack - num_csi) % map_uci->d_csi2[s] == 0);
    int16_t *curr_re_llr = &llr_in[re * bits_per_re];
    int16_t *curr_re_s = &s_seq[re * bits_per_re];

    if (is_cnt_ack) {
      num_rvd_ack++;
      rem_rvd--;
    }
    if (is_ack) {
      rem_ack--;
      if (uci_info->O_ack <= 2) {
        for (int b = 0; b < bits_per_re; b++) {
          int bit_in_mod_symbol = b % rel15_ul->qam_mod_order;
          if (uci_info->O_ack == 1) {
            // Table 5.3.3.1-1 of 38.212: Only the first bit (d0) is c0
            // Subsequent bits d1...dN-1 are placeholders (y, x).
            if (bit_in_mod_symbol == 0)
              ue_pusch_vars->ack_llrs[a_idx++] = curr_re_llr[b] * curr_re_s[b]; // unscrambling for info bits
            else if (bit_in_mod_symbol == 1)
              ue_pusch_vars->ack_llrs[a_idx++] = curr_re_llr[b] * curr_re_s[b - 1]; // y repeats the scrambled c0 (38.211 6.3.1.1)
            else
              ue_pusch_vars->ack_llrs[a_idx++] = curr_re_llr[b]; // not unscrambling for placeholder x
          } else {
            // Table 5.3.3.1-2 of 38.212
            // Subsequent bits d1...dN-1 are placeholders (y, x).
            if (bit_in_mod_symbol == 0 || bit_in_mod_symbol == 1)
              ue_pusch_vars->ack_llrs[a_idx++] = curr_re_llr[b] * curr_re_s[b]; // unscrambling for info bits
            else
              ue_pusch_vars->ack_llrs[a_idx++] = curr_re_llr[b]; // not unscrambling for placeholders x
          }
        }
      } else {
        // Large ACK (>2 bits): Standard extraction and unscrambling
        for (int b = 0; b < bits_per_re; b++)
          ue_pusch_vars->ack_llrs[a_idx++] = curr_re_llr[b] * curr_re_s[b];
        num_ack++;
        continue;
      }
    }
    if (is_csi1 && !is_cnt_ack) {
      for (int b = 0; b < bits_per_re; b++)
        ue_pusch_vars->csi1_llrs[c1_idx++] = curr_re_llr[b] * curr_re_s[b];
      rem_csi1--;
      num_csi++;
      continue;
    }
    if (is_csi2) {
      for (int b = 0; b < bits_per_re; b++)
        ue_pusch_vars->csi2_llrs[c2_idx++] = curr_re_llr[b] * curr_re_s[b];
      rem_csi2--;
      continue;
    }
    unscramble_helper(curr_re_llr, curr_re_s, &ue_pusch_vars->ulsch_llrs[u_idx], bits_per_re);
    u_idx += bits_per_re;
  }
}

static void nr_pusch_symbol_processing(void *arg, int item)
{
  nr_pusch_rx_t *rx = arg;
  PHY_VARS_gNB *gNB = rx->gNB;
  NR_DL_FRAME_PARMS *frame_parms = &gNB->frame_parms;
  const nfapi_nr_pusch_pdu_t *rel15_ul = &rx->joint_pdu;
  const int symbol = rel15_ul->start_symbol_index + item;
  const int nb_re_pusch = rx->ul_valid_re_per_slot[symbol];
  if (nb_re_pusch == 0)
    return;
  const int soffset = (rx->slot % RU_RX_SLOT_DEPTH) * frame_parms->symbols_per_slot * frame_parms->ofdm_symbol_size;
  const int buffer_length = ceil_mod(nb_re_pusch, 16);

  int16_t llrs[rx->num_layers][ceil_mod(buffer_length * rx->max_qam, 64)] __attribute__((aligned(32)));
  int16_t *llrss[rx->num_layers];
  for (int l = 0; l < rx->num_layers; l++)
    llrss[l] = llrs[l];
  const int layers_attenuation = log2_approx(rx->max_ch >> 11);

  inner_rx(gNB,
           rx->slot,
           frame_parms,
           rx->ul_ch_estimates,
           rx->rxdataF_comp,
           nb_re_pusch,
           rx->log2_maxh,
           rel15_ul,
           gNB->common_vars.rxdataF + rx->ant_port_start,
           llrss,
           soffset,
           symbol,
           rx->log2_maxh + layers_attenuation,
           rx->nvar,
           rx->ptrs_info.ptrs_symbols,
           rx->cpe[symbol],
           rx->rx_trace,
           rx->ch_est_interp_trace,
           rx->mod_orders);

  for (int u = 0; u < rx->group_size; u++) {
    // layer de-mapping
    const int ue_layers = rx->pdus[u]->nrOfLayers;
    const int qam = rx->pdus[u]->qam_mod_order;
    const int size = ue_layers * buffer_length * qam;
    int16_t *llr_ptr;
    int16_t llr_buf[size]; // only needed for multi-layer
    const int layer_off = rx->layer_offset[u];

    // demapping: bring elements into order such that unscrambling is a linear operation
    // e.g., from "RE0-l0, RE1-l0, ..., REn-l0, RE0-l1, ..." to "RE0-l0, Re0-l1, RE1-l0, ..."
    // Each REn-ln = q LLRs (q = QAM order {2,4,6,8}, one LLR/bit).
    if (ue_layers == 1) {
      llr_ptr = llrss[layer_off]; // zero-copy
    } else {
      llr_ptr = llr_buf;
      nr_layer_demapping(ue_layers, qam, nb_re_pusch, &llrss[layer_off], llr_ptr);
    }
    symbol_unscrambling_demux(rx, u, symbol, size, llr_ptr);
  }
}

static uint32_t average_u32(const uint32_t *x, uint16_t size)
{
  AssertFatal(size > 0 && x != NULL, "x is NULL or size is 0\n");

  uint64_t sum_x = 0;
  simde__m256i vec_sum = simde_mm256_setzero_si256();

  int i = 0;
  for (; i + 8 <= size; i += 8) {
    simde__m256i vec_data = simde_mm256_loadu_si256((simde__m256i *)&x[i]);
    vec_sum = simde_mm256_add_epi32(vec_sum, vec_data);
  }
  uint32_t *vec_sum32 = (uint32_t *)&vec_sum;
  for (int k = 0; k < 8; k++) {
    sum_x += vec_sum32[k];
  }
  for (; i < size; i++) {
    sum_x += x[i];
  }

  return (uint32_t)(sum_x / size);
}

static rate_match_info_uci_t get_uci_on_pusch_info(const nfapi_nr_pusch_pdu_t *pusch_pdu, const nr_ptrs_info_t *ptrs_info, int G)
{
  rate_match_info_uci_t uci_info = {0};
  if (!(pusch_pdu->pdu_bit_map & PUSCH_PDU_BITMAP_PUSCH_UCI)) {
    uci_info.G_ulsch = G;
    return uci_info;
  }

  AssertFatal(pusch_pdu->pdu_bit_map & PUSCH_PDU_BITMAP_PUSCH_DATA, "Scenario with no ULSCH data not supported yet\n");

  const nfapi_nr_pusch_uci_t *pusch_uci = &pusch_pdu->pusch_uci;
  int s1 = 0;
  int s2 = 0;
  get_s1_s2(&s1,
            &s2,
            pusch_pdu->rb_size,
            pusch_pdu->nr_of_symbols,
            pusch_pdu->start_symbol_index,
            pusch_pdu->ul_dmrs_symb_pos,
            ptrs_info->ptrs_symbols,
            ptrs_info->n_ptrs);

  // if the number of HARQ-ACK information bits to be transmitted on PUSCH is 0, 1 or 2 bits
  // the number of reserved resource elements for potential HARQ-ACK transmission is calculated using oack = 2
  // according to TS 38.212 section 6.2.7, step 1
  int rev_ack = (pusch_uci->harq_ack_bit_length <= 2) ? 2 : pusch_uci->harq_ack_bit_length;
  // As per 6.3.2.1.1 of 38.212
  // If UCI is transmitted on PUSCH without UL-SCH and the UCI includes CSI part 1 without CSI part 2
  // We need to generate a sequence of bits with A = 2 even if number of HARQ bits is < 2
  uci_info.O_ack = pusch_uci->harq_ack_bit_length;
  if (!(pusch_pdu->pdu_bit_map & PUSCH_PDU_BITMAP_PUSCH_DATA)
      && pusch_uci->harq_ack_bit_length < 2
      && pusch_uci->csi_part1_bit_length > 0
      && pusch_uci->csi_part2_bit_length == 0)
    uci_info.O_ack = 2;
  double alpha = get_alpha_scaling_value(pusch_uci->alpha_scaling);
  // Calculate sumKr (total bits in all code blocks)
  int kcb = pusch_pdu->maintenance_parms_v3.ldpcBaseGraph == 1 ? 8448 : 3840;
  int B = lenWithCrc(1, pusch_pdu->pusch_data.tb_size << 3);
  int C = get_C(B, kcb);
  int Bprime = B <= kcb ? B : B + (C * 24);
  int Kprime = Bprime / C;
  int Zout = get_Zout(get_Kb(pusch_pdu->maintenance_parms_v3.ldpcBaseGraph, B), Kprime);
  uint32_t sumKr = get_K(Zout, pusch_pdu->maintenance_parms_v3.ldpcBaseGraph) * C;

  // get the number of coded HARQ-ACK symbols and bits, TS 38.212 section 6.3.2.4.1.1
  double beta = get_beta_offset_harq_ack(pusch_uci->beta_offset_harq_ack);
  uci_info.Q_dash_ACK = get_Qd(uci_info.O_ack, beta, alpha, sumKr, s1, s2, 0);
  int Q_ack_rev = get_Qd(rev_ack, beta, alpha, sumKr, s1, s2, 0);
  uci_info.E_uci_ACK_actual = uci_info.Q_dash_ACK * pusch_pdu->nrOfLayers * pusch_pdu->qam_mod_order;
  uci_info.E_uci_ACK = Q_ack_rev * pusch_pdu->nrOfLayers * pusch_pdu->qam_mod_order;

  // get the number of coded CSI part 1 symbols and bits, TS 38.212 section 6.3.2.4.1.2
  const double beta_csi1 = get_beta_offset_csi(pusch_uci->beta_offset_csi1);
  int sub = uci_info.O_ack > 2 ? uci_info.Q_dash_ACK : Q_ack_rev;
  uci_info.Q_dash_CSI1 = get_Qd(pusch_uci->csi_part1_bit_length, beta_csi1, alpha, sumKr, s1, s1, sub);
  uci_info.E_uci_CSI1 = uci_info.Q_dash_CSI1 * pusch_pdu->nrOfLayers * pusch_pdu->qam_mod_order;

  // get the number of coded CSI part 2 symbols and bits, TS 38.212 section 6.3.2.4.1.3
  const double beta_csi2 = get_beta_offset_csi(pusch_uci->beta_offset_csi2);
  sub = uci_info.Q_dash_CSI1 + (uci_info.O_ack > 2 ? uci_info.Q_dash_ACK : 0);
  uci_info.Q_dash_CSI2 = get_Qd(pusch_uci->csi_part2_bit_length, beta_csi2, alpha, sumKr, s1, s1, sub);
  uci_info.E_uci_CSI2 = uci_info.Q_dash_CSI2 * pusch_pdu->nrOfLayers * pusch_pdu->qam_mod_order;

  uci_info.G_ulsch = G - uci_info.E_uci_CSI1 - uci_info.E_uci_CSI2 - (uci_info.O_ack > 2 ? uci_info.E_uci_ACK : 0);
  return uci_info;
}

int nr_get_pusch_llr_size(const nfapi_nr_pusch_pdu_t *p)
{
  const int bits = p->rb_size * NR_NB_SC_PER_RB * p->nr_of_symbols * p->qam_mod_order * p->nrOfLayers;
  int ack_bits = 0;
  if ((p->pdu_bit_map & PUSCH_PDU_BITMAP_PUSCH_UCI) && p->pusch_uci.harq_ack_bit_length > 0
      && p->pusch_uci.harq_ack_bit_length <= 2) {
    // Short ACK punctures data, so its LLRs need a second copy. Ignoring PTRS bounds the required space from above.
    const nr_ptrs_info_t no_ptrs = {0};
    ack_bits = get_uci_on_pusch_info(p, &no_ptrs, bits).E_uci_ACK_actual;
  }
  return bits + ack_bits + 4 * 32; // alignment of the data, ACK and two CSI slices
}

/// Places the buffers of the group at mem, 64 bytes aligned (NULL: only for the size). Returns the size.
static size_t place_buffers(nr_pusch_rx_t *rx, uint8_t *mem)
{
  const NR_DL_FRAME_PARMS *fp = &rx->gNB->frame_parms;
  const nfapi_nr_pusch_pdu_t *pdu = rx->pdus[0];
  nr_pusch_chest_t *c = &rx->chest;
  size_t used = 0;
#define PLACE(pTR, nUM)                                      \
  do {                                                       \
    pTR = (void *)((uintptr_t)mem + used);                   \
    used += ceil_mod((size_t)(nUM) * sizeof(*(pTR)), 64);    \
  } while (0)
  const int ch_est_size = fp->ofdm_symbol_size * max(c->num_dmrs, 1);
  for (int i = 0; i < rx->num_layers * rx->num_streams; i++)
    PLACE(rx->ul_ch_estimates[i], ch_est_size);
  const int comp_size = ceil_mod(pdu->rb_size * NR_NB_SC_PER_RB, 16) * fp->symbols_per_slot;
  for (int i = 0; i < rx->num_layers; i++)
    PLACE(rx->rxdataF_comp[i], comp_size);
  PLACE(c->pilots, c->num_dmrs * rx->num_layers);
  PLACE(c->results, c->num_dmrs * rx->num_layers * rx->num_streams);
  for (int u = 0; u < rx->group_size; u++) {
    const nfapi_nr_pusch_pdu_t *p = rx->pdus[u];
    const int max_bits = p->rb_size * NR_NB_SC_PER_RB * p->nr_of_symbols * p->qam_mod_order * p->nrOfLayers;
    PLACE(rx->scrambling_gold[u], (max_bits + 31) / 32);
  }
#if T_TRACER
  // data recording application supports only a single layer and RX antenna
  const int trace_size = pdu->rb_size * NR_NB_SC_PER_RB * NR_SYMBOLS_PER_SLOT;
  PLACE(rx->dmrs_trace, trace_size);
  PLACE(rx->ch_est_trace, trace_size);
  PLACE(rx->ch_est_interp_trace, trace_size);
  PLACE(rx->rx_trace, trace_size);
#endif
#undef PLACE
  return used;
}

nr_pusch_rx_t *new_nr_pusch_rx(int num)
{
  return malloc_or_fail(num * sizeof(nr_pusch_rx_t));
}

nr_pusch_rx_t *nr_pusch_rx_at(nr_pusch_rx_t *rx, int idx)
{
  return rx + idx;
}

const nr_pusch_rx_meas_t *nr_pusch_rx_get_meas(const nr_pusch_rx_t *rx)
{
  return &rx->meas;
}

size_t nr_rx_pusch_group_init(nr_pusch_rx_t *rx,
                              PHY_VARS_gNB *gNB,
                              NR_gNB_PUSCH **pusch_vars_group,
                              const nfapi_nr_pusch_pdu_t **rel15_ul_group,
                              uint32_t **ret_unav_res_group,
                              int group_size,
                              int frame,
                              int slot)
{
  memset(rx, 0, sizeof(*rx));
  rx->gNB = gNB;
  rx->frame = frame;
  rx->slot = slot;
  rx->group_size = group_size;
  const nfapi_nr_pusch_pdu_t *ref = rel15_ul_group[0];
  const nfapi_nr_spatial_stream_index_t *p4 = &ref->param_v4;
  rx->num_streams = p4->numSpatialStreamIndices;
  AssertFatal(rx->num_streams <= NR_MAX_PUSCH_STREAMS, "%d RX streams > %d\n", rx->num_streams, NR_MAX_PUSCH_STREAMS);
  rx->ant_port_start = get_first_ant_idx(gNB->enable_analog_das,
                                         gNB->frame_parms.nb_antennas_tx / gNB->common_vars.num_beams_period,
                                         ref->beamforming.prgs_list[0].dig_bf_interface_list[0].beam_idx,
                                         p4->numSpatialStreamIndices > 0 ? p4->spatialStreamIndices[0] : 0);

  // Create a virtual multi layer pdu by accumulating the layers over UEs in the group and storing dmrs ports for joint processing
  nr_pusch_chest_t *c = &rx->chest;
  uint32_t combined_dmrs_ports = 0;
  for (int u = 0; u < group_size; u++) {
    const nfapi_nr_pusch_pdu_t *p = rel15_ul_group[u];
    rx->pusch_vars[u] = pusch_vars_group[u];
    rx->pdus[u] = p;
    rx->ret_unav_res[u] = ret_unav_res_group[u];
    combined_dmrs_ports |= p->dmrs_ports;
    rx->layer_offset[u] = rx->num_layers;
    AssertFatal(rx->num_layers + p->nrOfLayers <= NR_MAX_NB_LAYERS,
                "MU-MIMO group: %d layers > NR_MAX_NB_LAYERS=%d\n",
                rx->num_layers + p->nrOfLayers,
                NR_MAX_NB_LAYERS);
    for (int nl = 0; nl < p->nrOfLayers; nl++) {
      c->port[rx->num_layers] = get_dmrs_port(nl, p->dmrs_ports);
      rx->mod_orders[rx->num_layers++] = p->qam_mod_order;
    }
    rx->max_qam = max(rx->max_qam, p->qam_mod_order);
    rx->mixed_qam |= p->qam_mod_order != ref->qam_mod_order;
  }
  rx->joint_pdu = *ref;
  rx->joint_pdu.nrOfLayers = rx->num_layers;
  rx->joint_pdu.dmrs_ports = combined_dmrs_ports;

  c->gNB = gNB;
  c->pdu = &rx->joint_pdu;
  c->slot = slot;
  c->ant_port_start = rx->ant_port_start;
  c->num_layers = rx->num_layers;
  c->num_streams = rx->num_streams;
  c->ul_ch_estimates = rx->ul_ch_estimates;
  for (int symbol = ref->start_symbol_index; symbol < ref->start_symbol_index + ref->nr_of_symbols; symbol++) {
    if (IS_BIT_SET(ref->ul_dmrs_symb_pos, symbol))
      c->dmrs_symbol[c->num_dmrs++] = symbol;
  }
  return place_buffers(rx, NULL);
}

int nr_rx_pusch_group_num_re(const nr_pusch_rx_t *rx)
{
  return rx->joint_pdu.rb_size * NR_NB_SC_PER_RB * rx->joint_pdu.nr_of_symbols * rx->num_layers;
}

static void pusch_group_pilots_generated(void *arg);
static void pusch_group_antennas_estimated(void *arg);
static void pusch_group_estimated(void *arg);
static void pusch_group_demodulated(void *arg);

void nr_rx_pusch_group_start(nr_pusch_rx_t *rx,
                             tpool_t *tpool,
                             void *mem,
                             int16_t *llrs,
                             int llr_size,
                             const unsigned int *n0_subband_power,
                             void (*done)(void *done_arg),
                             void *done_arg)
{
  rx->tpool = tpool;
  rx->done = done;
  rx->done_arg = done_arg;
  rx->llrs = llrs;
  rx->llr_size = llr_size;
  rx->n0_subband_power = n0_subband_power;
  place_buffers(rx, mem);
  nr_pusch_chest_t *c = &rx->chest;
  c->dmrs_trace = rx->dmrs_trace;
  c->ch_est_trace = rx->ch_est_trace;

  const nfapi_nr_pusch_pdu_t *pdu = &rx->joint_pdu;
  LOG_D(PHY,
        "%4u.%u PUSCH joint RX: %d UEs, %d total layers, rb_start=%u rb_size=%u max qam=%u, ul_dmrs_symb_pos %x\n",
        rx->frame,
        rx->slot,
        rx->group_size,
        rx->num_layers,
        pdu->rb_start,
        pdu->rb_size,
        rx->max_qam,
        pdu->ul_dmrs_symb_pos);

#if T_TRACER
  const size_t trace_bytes = pdu->rb_size * NR_NB_SC_PER_RB * NR_SYMBOLS_PER_SLOT * sizeof(c16_t);
  if (T_ACTIVE(T_GNB_PHY_UL_FD_DMRS))
    memset(rx->dmrs_trace, 0, trace_bytes);
  if (T_ACTIVE(T_GNB_PHY_UL_FD_CHAN_EST_DMRS_POS))
    memset(rx->ch_est_trace, 0, trace_bytes);
  if (T_ACTIVE(T_GNB_PHY_UL_FD_CHAN_EST_DMRS_INTERPL))
    memset(rx->ch_est_interp_trace, 0, trace_bytes);
  if (T_ACTIVE(T_GNB_PHY_UL_FD_PUSCH_IQ))
    memset(rx->rx_trace, 0, trace_bytes);
#endif

  start_single_meas(&rx->meas.total);
  start_single_meas(&rx->meas.channel_estimation);
  const int num_pilots = c->num_dmrs * c->num_layers;
  if (num_pilots == 0) {
    pusch_group_estimated(rx);
    return;
  }
  const int num_tasks = CEILIDIV(num_pilots * pdu->rb_size * NR_NB_SC_PER_RB, nr_gNB_re_per_task(rx->gNB));
  parallel_step_start(&rx->step, tpool, num_pilots, num_tasks, nr_pusch_chest_pilots, pusch_group_pilots_generated, c);
}

static void pusch_group_pilots_generated(void *arg)
{
  nr_pusch_chest_t *c = arg;
  nr_pusch_rx_t *rx = container_of(c, nr_pusch_rx_t, chest);
  start_single_meas(&rx->meas.antenna_processing);
  const int num_items = c->num_dmrs * c->num_layers * c->num_streams;
  int antennas_per_task = rx->gNB->dmrs_num_antennas_per_thread;
  if (antennas_per_task <= 0)
    antennas_per_task = CEILIDIV(nr_gNB_re_per_task(rx->gNB), c->pdu->rb_size * NR_NB_SC_PER_RB);
  const int num_tasks = CEILIDIV(num_items, antennas_per_task);
  parallel_step_start(&rx->step, rx->tpool, num_items, num_tasks, nr_pusch_chest_antenna, pusch_group_antennas_estimated, c);
}

static void pusch_group_antennas_estimated(void *arg)
{
  nr_pusch_chest_t *c = arg;
  nr_pusch_rx_t *rx = container_of(c, nr_pusch_rx_t, chest);
  stop_single_meas(&rx->meas.antenna_processing);
  nr_pusch_chest_end(c, &rx->max_ch, &rx->nvar, &rx->pusch_vars[0]->delay);
  pusch_group_estimated(rx);
}

/// PTRS, received power, scaling, UCI and LLR layout: all that the symbols need
static void pusch_group_estimated(void *arg)
{
  nr_pusch_rx_t *rx = arg;
  PHY_VARS_gNB *gNB = rx->gNB;
  NR_DL_FRAME_PARMS *frame_parms = &gNB->frame_parms;
  // reference: the UEs of the group have the same resources
  const nfapi_nr_pusch_pdu_t *rel15_ul_ref = rx->pdus[0];
  NR_gNB_PUSCH *joint_pv = rx->pusch_vars[0];
  const int slot = rx->slot;
  const int total_layers = rx->num_layers;
  const int num_sp_streams = rx->num_streams;
  const int ant_port_start = rx->ant_port_start;
  const int end_symbol = rel15_ul_ref->start_symbol_index + rel15_ul_ref->nr_of_symbols;

  // PTRS processing.
  const bool is_ptrs = rel15_ul_ref->pdu_bit_map & PUSCH_PDU_BITMAP_PUSCH_PTRS;
  for (uint s = 0; s < NR_SYMBOLS_PER_SLOT; s++)
    rx->cpe[s] = (c16_t){.r = INT16_MAX}; // zero phase error.
  if (is_ptrs) {
    if (rel15_ul_ref->pusch_ptrs.num_ptrs_ports != 1)
      LOG_W(NR_PHY, "Multi-port PTRS not supported, skipping PTRS processing\n");
    else {
      const NR_DL_FRAME_PARMS *fp = frame_parms;
      ptrs_proc_t p = {.k_ptrs = rel15_ul_ref->pusch_ptrs.ptrs_freq_density,
                       .k_re_ref = rel15_ul_ref->pusch_ptrs.ptrs_ports_list[0].ptrs_re_offset,
                       .symbols_per_slot = fp->symbols_per_slot,
                       .start_rb = rel15_ul_ref->bwp_start + rel15_ul_ref->rb_start,
                       .num_rb = rel15_ul_ref->rb_size,
                       .N_RB = fp->N_RB_UL,
                       .start_symb = rel15_ul_ref->start_symbol_index,
                       .num_symb = rel15_ul_ref->nr_of_symbols,
                       .dmrs_symb_pos = rel15_ul_ref->ul_dmrs_symb_pos,
                       .nid = rel15_ul_ref->ul_dmrs_scrambling_id,
                       .nscid = rel15_ul_ref->scid,
                       .ofdm_symbol_size = fp->ofdm_symbol_size,
                       .slot = rx->slot,
                       .rnti = rel15_ul_ref->rnti,
                       .chest_per_dmrs = true};
      const int slot_offset = (p.slot % RU_RX_SLOT_DEPTH) * frame_parms->symbols_per_slot * p.ofdm_symbol_size;
      c16_t *rxdataF = (c16_t *)&gNB->common_vars.rxdataF[rx->ant_port_start][slot_offset];
      rx->ptrs_info.n_ptrs = nr_ptrs_run(&p, rel15_ul_ref->pusch_ptrs.ptrs_time_density, rxdataF, rx->ul_ch_estimates[0], rx->cpe);
      rx->ptrs_info.ptrs_symbols = p.ptrs_symb_pos;
    }
  }

  // averaging time domain channel estimates
  // Change to joint processing
  if (gNB->chest_time == 1) {
    AssertFatal(!is_ptrs, "Time domain averaging of DMRS estimates not allowed with PTRS\n");
    const int nb_dmrs_symb = max(rx->chest.num_dmrs, 1);
    nr_chest_time_domain_avg(frame_parms,
                             (int32_t **)rx->ul_ch_estimates,
                             nb_dmrs_symb,
                             0,
                             (1 << nb_dmrs_symb) - 1, // one row per DMRS symbol
                             rel15_ul_ref->rb_size,
                             total_layers,
                             num_sp_streams);
  }

  // ULSCH signal and noise power measurements
  // This is same for all the UEs in the group
  int start_sc = (rel15_ul_ref->bwp_start + rel15_ul_ref->rb_start) * NR_NB_SC_PER_RB;
  for (int aa_pusch = 0; aa_pusch < num_sp_streams; aa_pusch++) {
    const int aarx = ant_port_start + aa_pusch;
    DevAssert(aarx < sizeofArray(joint_pv->ulsch_power));
    joint_pv->ulsch_power[aa_pusch] = 0;
    joint_pv->ulsch_noise_power[aa_pusch] = 0;
    int64_t symb_energy = 0;

    for (uint8_t symbol = rel15_ul_ref->start_symbol_index; symbol < end_symbol; symbol++) {
      int offset0 = ((slot % RU_RX_SLOT_DEPTH) * frame_parms->symbols_per_slot + symbol) * frame_parms->ofdm_symbol_size;
      int offset = offset0 + start_sc;
      c16_t *ul_ch = &gNB->common_vars.rxdataF[aarx][offset];
      symb_energy += signal_energy_nodc(ul_ch, rel15_ul_ref->rb_size * NR_NB_SC_PER_RB);
    }
    joint_pv->ulsch_power[aa_pusch] += (symb_energy / rel15_ul_ref->nr_of_symbols);

    joint_pv->ulsch_noise_power[aa_pusch] +=
        average_u32(rx->n0_subband_power + aarx * frame_parms->N_RB_UL + rel15_ul_ref->bwp_start + rel15_ul_ref->rb_start, rel15_ul_ref->rb_size);

    LOG_D(NR_PHY,
          "aa %d, bwp_start%d, rb_start %d, rb_size %d: ulsch_power %d, ulsch_noise_power %d\n",
          aarx,
          rel15_ul_ref->bwp_start,
          rel15_ul_ref->rb_start,
          rel15_ul_ref->rb_size,
          joint_pv->ulsch_power[aa_pusch],
          joint_pv->ulsch_noise_power[aa_pusch]);
  }
  stop_single_meas(&rx->meas.channel_estimation);
  start_single_meas(&rx->meas.init);

  // Calculate number of unavailable resources due to PTRS
  // This is assumed to be same for all the UEs (same PTRS configuration for all UEs)
  if (is_ptrs) {
    int ptrsSymbPerSlot =
        get_ptrs_symbols_in_slot(rx->ptrs_info.ptrs_symbols, rel15_ul_ref->start_symbol_index, rel15_ul_ref->nr_of_symbols);
    rx->unav_res = rx->ptrs_info.n_ptrs * ptrsSymbPerSlot;
  }

  // Scrambling initialization
  const int factor = rel15_ul_ref->dmrs_config_type == pusch_dmrs_type1 ? 6 : 4;
  const int nb_re_dmrs = factor * rel15_ul_ref->num_dmrs_cdm_grps_no_data;
  int G[rx->group_size];
  for (int u = 0; u < rx->group_size; u++) {
    const nfapi_nr_pusch_pdu_t *p = rx->pdus[u];
    G[u] = nr_get_G(p->rb_size, p->nr_of_symbols, nb_re_dmrs, rx->chest.num_dmrs, rx->unav_res, p->qam_mod_order, p->nrOfLayers);
    // the symbols are processed in other threads, gold_cache() is per thread
    const uint32_t *gold = nr_codeword_scrambling_gold(G[u], 0, p->data_scrambling_id, p->rnti);
    memcpy(rx->scrambling_gold[u], gold, (G[u] + 31) / 32 * sizeof(*gold));
  }

  int16_t *ul_valid_re_per_slot = rx->ul_valid_re_per_slot;
  int meas_symbol = -1;
  for (int sym = rel15_ul_ref->start_symbol_index; sym < end_symbol; sym++) {
    ul_valid_re_per_slot[sym] = get_nb_re_pusch(frame_parms, &rx->joint_pdu, sym, &rx->ptrs_info);
    if (meas_symbol == -1 && ul_valid_re_per_slot[sym] != 0)
      meas_symbol = sym;
  }

  int nb_re_pusch = meas_symbol >= 0 ? ul_valid_re_per_slot[meas_symbol] : 0;
  AssertFatal(nb_re_pusch > 0 && meas_symbol >= 0,
              "nb_re_pusch %d cannot be 0 or meas_symbol %d cannot be negative here\n",
              nb_re_pusch,
              meas_symbol);

  // extract the first dmrs for the channel level computation
  // extract the data in the OFDM frame, to the start of the array
  int soffset = (slot % RU_RX_SLOT_DEPTH) * frame_parms->symbols_per_slot * frame_parms->ofdm_symbol_size;

  nb_re_pusch = ceil_mod(nb_re_pusch, 16);
  int dmrs_symbol;
  if (gNB->chest_time == 0)
    dmrs_symbol = get_valid_dmrs_idx_for_channel_est(rel15_ul_ref->ul_dmrs_symb_pos, meas_symbol);
  else // average of channel estimates stored in first symbol
    dmrs_symbol = get_next_dmrs_symbol_in_slot(rel15_ul_ref->ul_dmrs_symb_pos, rel15_ul_ref->start_symbol_index, end_symbol);
  // extracted channel estimates of meas_symbol only (at most all the REs of the allocation)
  int size_est = ceil_mod(rel15_ul_ref->rb_size * NR_NB_SC_PER_RB, 16);
  __attribute__((aligned(64))) c16_t ul_ch_estimates_ext[total_layers][num_sp_streams][size_est];
  memset(ul_ch_estimates_ext, 0, sizeof(ul_ch_estimates_ext));
  int buffer_length = rel15_ul_ref->rb_size * NR_NB_SC_PER_RB;
  c16_t temp_rxFext[num_sp_streams][buffer_length] __attribute__((aligned(32)));
  start_single_meas(&rx->meas.extraction);
  for (int aarx = 0; aarx < num_sp_streams; aarx++)
    for (int nl = 0; nl < total_layers; nl++) {
      nr_ulsch_extract_rbs(gNB->common_vars.rxdataF[ant_port_start + aarx] + soffset + meas_symbol * frame_parms->ofdm_symbol_size,
                           rx->ul_ch_estimates[nl * num_sp_streams + aarx],
                           temp_rxFext[aarx],
                           ul_ch_estimates_ext[nl][aarx],
                           get_dmrs_row(rel15_ul_ref->ul_dmrs_symb_pos, dmrs_symbol) * frame_parms->ofdm_symbol_size,
                           (rel15_ul_ref->ul_dmrs_symb_pos >> meas_symbol) & 0x01,
                           &rx->joint_pdu,
                           frame_parms,
                           rel15_ul_ref->rnti,
                           IS_BIT_SET(rx->ptrs_info.ptrs_symbols, meas_symbol));
    }

  stop_single_meas(&rx->meas.extraction);

  //----------------------------------------------------------
  //--------------------- Channel Scaling --------------------
  //----------------------------------------------------------

  for (int i = 0; i < total_layers; i++)
    nr_channel_level(size_est, ul_ch_estimates_ext[i], num_sp_streams, rx->avg[i], nb_re_pusch);

  int avgs = 0;
  for (int nl = 0; nl < total_layers; nl++)
    for (int aarx = 0; aarx < num_sp_streams; aarx++)
      avgs = cmax(avgs, rx->avg[nl][aarx]);

  int log2_maxh;
  // 2-layer: the receivers' metrics are quadratic in rxdataF_comp/ch_mag/rho, so the input level is
  // capped (nr_2layer_log2_maxh) instead of tracking the channel amplitude without bound. MU-MIMO UEs
  // with different modulation orders are received with MMSE (inner_rx).
  if (total_layers == 2 && (gNB->pusch_mimo_rx == NR_PUSCH_RX_MMSE || rx->mixed_qam))
    log2_maxh = nr_2layer_log2_maxh(avgs, rx->max_qam, true) + nr_mmse_llr_maxh_off(rx->max_qam) + log2_approx(num_sp_streams >> 1);
  else if (total_layers == 2)
    // 2-layer ML / L-best: mod-order-dependent LLR-hotness offset (a uniform -2 tuned for 256QAM
    // over-heats the lower orders and loses the ML gain) plus the antenna-gain term. Same table as the UE.
    log2_maxh = nr_2layer_log2_maxh(avgs, rel15_ul_ref->qam_mod_order, false)
                          + nr_ml_llr_maxh_off(rel15_ul_ref->qam_mod_order, gNB->pusch_mimo_rx == NR_PUSCH_RX_LBEST)
                          + log2_approx(num_sp_streams >> 1);
  else
    log2_maxh = (log2_approx(avgs) >> 1) + 1 + log2_approx(num_sp_streams >> 1);

  if (log2_maxh < 1)
    log2_maxh = 1;
  else if (log2_maxh > 14)
    log2_maxh = 14;

  rx->log2_maxh = log2_maxh;

  // LLRs of this slot, as written by symbol_unscrambling_demux()
  for (int u = 0; u < rx->group_size; u++) {
    const nfapi_nr_pusch_pdu_t *p = rx->pdus[u];
    NR_gNB_PUSCH *pv = rx->pusch_vars[u];
    pv->uci_info = get_uci_on_pusch_info(p, &rx->ptrs_info, G[u]);
    rx->map_uci[u] = init_nr_uci_pusch_demux(p, &pv->uci_info, frame_parms, ul_valid_re_per_slot);
    const rate_match_info_uci_t *ui = &pv->uci_info;
    pv->ulsch_llrs = pusch_llr_slice(rx, rx->map_uci[u].ulsch_total);
#ifdef LDPC_CUDA
    pv->llr_dev = gNB->pusch_llr_pool_dev + (pv->ulsch_llrs - gNB->pusch_llr_pool);
#endif
    pv->ack_llrs = pusch_llr_slice(rx, ui->E_uci_ACK_actual);
    pv->csi1_llrs = pusch_llr_slice(rx, ui->E_uci_CSI1);
    pv->csi2_llrs = pusch_llr_slice(rx, ui->E_uci_CSI2);
    int offset = 0;
    for (int sym = rel15_ul_ref->start_symbol_index; sym < end_symbol; sym++) {
      rx->llr_offset[u][sym] = offset;
      offset += ul_valid_re_per_slot[sym] * p->qam_mod_order;
    }
  }
  stop_single_meas(&rx->meas.init);

  start_single_meas(&rx->meas.symbol_processing);
  const int num_symbols = rel15_ul_ref->nr_of_symbols;
  int symbols_per_task = gNB->num_pusch_symbols_per_thread;
  if (symbols_per_task <= 0)
    symbols_per_task = CEILIDIV(nr_gNB_re_per_task(gNB), rel15_ul_ref->rb_size * NR_NB_SC_PER_RB * total_layers);
  const int num_tasks = CEILIDIV(num_symbols, symbols_per_task);
  parallel_step_start(&rx->step, rx->tpool, num_symbols, num_tasks, nr_pusch_symbol_processing, pusch_group_demodulated, rx);
}

static void pusch_group_demodulated(void *arg)
{
  nr_pusch_rx_t *rx = arg;
  PHY_VARS_gNB *gNB = rx->gNB;
  NR_DL_FRAME_PARMS *frame_parms = &gNB->frame_parms;
  // reference: the UEs of the group have the same resources
  const nfapi_nr_pusch_pdu_t *rel15_ul_ref = rx->pdus[0];
  const NR_gNB_PUSCH *joint_pv = rx->pusch_vars[0];
  const int group_size = rx->group_size;
  const int num_sp_streams = rx->num_streams;

#if T_TRACER
  const int frame = rx->frame;
  const int slot = rx->slot;
  const int total_layers = rx->num_layers;
  const int number_dmrs_symbols = rx->chest.num_dmrs;
  int dmrs_port = get_dmrs_port(0, rel15_ul_ref->dmrs_ports);

  log_ul_fd_dmrs(frame,
                 slot,
                 frame_parms,
                 rel15_ul_ref,
                 number_dmrs_symbols,
                 dmrs_port,
                 rx->dmrs_trace,
                 rel15_ul_ref->rb_size * NR_NB_SC_PER_RB * rel15_ul_ref->nr_of_symbols * 4);

  log_ul_fd_chan_est_dmrs_pos(frame,
                              slot,
                              frame_parms,
                              rel15_ul_ref,
                              number_dmrs_symbols,
                              dmrs_port,
                              rx->ch_est_trace,
                              rel15_ul_ref->rb_size * NR_NB_SC_PER_RB * rel15_ul_ref->nr_of_symbols * 4);

  log_ul_fd_pusch_iq(frame,
                     slot,
                     frame_parms,
                     rel15_ul_ref,
                     number_dmrs_symbols,
                     dmrs_port,
                     rx->rx_trace,
                     rel15_ul_ref->rb_size * NR_NB_SC_PER_RB * rel15_ul_ref->nr_of_symbols * num_sp_streams * 4);

  log_ul_fd_chan_est_dmrs_interpl(
      frame,
      slot,
      frame_parms,
      rel15_ul_ref,
      number_dmrs_symbols,
      dmrs_port,
      rx->ch_est_interp_trace,
      rel15_ul_ref->rb_size * NR_NB_SC_PER_RB * rel15_ul_ref->nr_of_symbols * num_sp_streams * total_layers * 4);
#endif

  // Compute per UE channel level and group channel level
  // This is used for computing ulsch power per UE in a group
  uint64_t ue_ch_level[group_size][num_sp_streams];
  uint64_t group_ch_level[num_sp_streams];
  memset(group_ch_level, 0, sizeof(group_ch_level));
  for (int u = 0; u < group_size; u++) {
    for (int aarx = 0; aarx < num_sp_streams; aarx++) {
      uint64_t ch_level = 0;
      for (int nl = 0; nl < rx->pdus[u]->nrOfLayers; nl++)
        ch_level += rx->avg[rx->layer_offset[u] + nl][aarx];
      ue_ch_level[u][aarx] = ch_level;
      group_ch_level[aarx] += ch_level;
    }
  }

  for (int u = 0; u < group_size; u++) {
    NR_gNB_PUSCH *pv = rx->pusch_vars[u];
    // Copy unavailable resources per UE
    *rx->ret_unav_res[u] = rx->unav_res;
    // joint_pv->ulsch_power[aarx] is the total received power of the group per antenna
    // Split power measurements per UE
    pv->ulsch_power_tot = 0;
    pv->ulsch_noise_power_tot = 0;
    for (int aarx = 0; aarx < num_sp_streams; aarx++) {
      pv->ulsch_power[aarx] = group_ch_level[aarx] > 0
                                  ? (uint32_t)((uint64_t)joint_pv->ulsch_power[aarx] * ue_ch_level[u][aarx] / group_ch_level[aarx])
                                  : joint_pv->ulsch_power[aarx] / group_size;
      pv->ulsch_noise_power[aarx] = joint_pv->ulsch_noise_power[aarx];
      pv->ulsch_power_tot += pv->ulsch_power[aarx];
      pv->ulsch_noise_power_tot += pv->ulsch_noise_power[aarx];
    }
  }
  stop_single_meas(&rx->meas.symbol_processing);

  // Copy the data to the scope. This cannot be performed in one call to gNBscopeCopy because the data is not contiguous in the
  // buffer due to reference symbol extraction and padding. The gNBscopeCopy call is broken up into steps: trylock, copy, unlock.
  int total_res = 0;
  for (int symbol = 0; symbol < NR_SYMBOLS_PER_SLOT; symbol++)
    total_res += rx->ul_valid_re_per_slot[symbol];
  metadata mt = {.slot = rx->slot, .frame = rx->frame};
  if (gNBTryLockScopeData(gNB, gNBPuschRxIq, sizeof(c16_t), 1, total_res, &mt)) {
    int buffer_length = ceil_mod(rel15_ul_ref->rb_size * NR_NB_SC_PER_RB, 16);
    size_t offset = 0;
    for (uint8_t symbol = rel15_ul_ref->start_symbol_index;
         symbol < (rel15_ul_ref->start_symbol_index + rel15_ul_ref->nr_of_symbols);
         symbol++) {
      gNBscopeCopyUnsafe(gNB,
                         gNBPuschRxIq,
                         &rx->rxdataF_comp[0][symbol * buffer_length],
                         sizeof(c16_t) * rx->ul_valid_re_per_slot[symbol],
                         offset,
                         symbol - rel15_ul_ref->start_symbol_index);
      offset += sizeof(c16_t) * rx->ul_valid_re_per_slot[symbol];
    }
    gNBunlockScopeData(gNB, gNBPuschRxIq)
  }
  uint32_t total_llrs = rx->map_uci[0].ulsch_total;
  gNBscopeCopyWithMetadata(gNB, gNBPuschLlr, rx->pusch_vars[0]->ulsch_llrs, sizeof(int16_t), 1, total_llrs, 0, &mt);
  stop_single_meas(&rx->meas.total);
  rx->done(rx->done_arg);
}
