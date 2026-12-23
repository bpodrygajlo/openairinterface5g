/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

/*!
 * \brief Implementation of RU procedures
 */

#include "PHY/NR_TRANSPORT/nr_transport_proto.h"
#include "PHY/defs_gNB.h"
#include "common/platform_types.h"
#include "nr/nr_common.h"
#include "sched_nr.h"
#include "PHY/MODULATION/phy_ofdm_mod.h"
#include "PHY/MODULATION/nr_modulation.h"
#include "openair1/PHY/defs_nr_common.h"
#include "openair1/PHY/INIT/nr_phy_init.h"
#include "common/utils/LOG/log.h"
#include "common/utils/system.h"

#include "T.h"

#include "assertions.h"

#include <time.h>

// RU OFDM Modulator gNodeB
// OFDM modulation core routine, generates a first_symbol to first_symbol+num_symbols on a particular slot and TX antenna port
// from txdataF (one slot): natural order if nbins == 0, else the fftshifted layout of nbins subcarriers
void nr_feptx0(RU_t *ru, int tti_tx, int first_symbol, int num_symbols, int aa, const c16_t *txdataF, int nbins)
{
  NR_DL_FRAME_PARMS *fp = ru->nr_frame_parms;

  unsigned int slot_offset,slot_offsetF;
  int slot = tti_tx;

  if (aa == 0 && first_symbol == 0)
    start_meas(&ru->ofdm_mod_stats);
  slot_offset = get_samples_slot_timestamp(fp, slot);
  slot_offsetF = first_symbol * fp->ofdm_symbol_size;

  int abs_first_symbol = slot * fp->symbols_per_slot;

  for (int idx_sym = abs_first_symbol; idx_sym < abs_first_symbol + first_symbol; idx_sym++)
    slot_offset += (idx_sym % (0x7 << fp->numerology_index)) ? fp->nb_prefix_samples : fp->nb_prefix_samples0;

  slot_offset += fp->ofdm_symbol_size * first_symbol;

  LOG_D(PHY,
        "SFN/SF:RU:TX:%d/%d aa %d Generating slot %d (first_symbol %d num_symbols %d) slot_offset %d, slot_offsetF %d\n",
        ru->proc.frame_tx,
        ru->proc.tti_tx,
        aa,
        slot,
        first_symbol,
        num_symbols,
        slot_offset,
        slot_offsetF);
  
  if (fp->Ncp == 1) {
    PHY_ofdm_mod_shifted((const int *)&txdataF[slot_offsetF],
                         (int *)&ru->common.txdata[aa][slot_offset],
                         fp->ofdm_symbol_size,
                         num_symbols,
                         fp->nb_prefix_samples,
                         CYCLIC_PREFIX,
                         nbins);
  } else {
    if (fp->numerology_index != 0) {
      
      if (!(slot%(fp->slots_per_subframe/2))&&(first_symbol==0)) { // case where first symbol in slot has longer prefix
        PHY_ofdm_mod_shifted((const int *)&txdataF[slot_offsetF],
                             (int *)&ru->common.txdata[aa][slot_offset],
                             fp->ofdm_symbol_size,
                             1,
                             fp->nb_prefix_samples0,
                             CYCLIC_PREFIX,
                             nbins);

        PHY_ofdm_mod_shifted((const int *)&txdataF[slot_offsetF + fp->ofdm_symbol_size],
                             (int *)&ru->common.txdata[aa][slot_offset + fp->nb_prefix_samples0 + fp->ofdm_symbol_size],
                             fp->ofdm_symbol_size,
                             num_symbols - 1,
                             fp->nb_prefix_samples,
                             CYCLIC_PREFIX,
                             nbins);
      }
      else { // all symbols in slot have shorter prefix
        PHY_ofdm_mod_shifted((const int *)&txdataF[slot_offsetF],
                             (int *)&ru->common.txdata[aa][slot_offset],
                             fp->ofdm_symbol_size,
                             num_symbols,
                             fp->nb_prefix_samples,
                             CYCLIC_PREFIX,
                             nbins);
      }
    } // numerology_index!=0
    else { //numerology_index == 0
      for (int idx_sym = abs_first_symbol; idx_sym < abs_first_symbol+num_symbols; idx_sym++) {
        if (idx_sym % 0x7) {
          PHY_ofdm_mod_shifted((const int *)&txdataF[slot_offsetF],
                               (int *)&ru->common.txdata[aa][slot_offset],
                               fp->ofdm_symbol_size,
                               1,
                               fp->nb_prefix_samples,
                               CYCLIC_PREFIX,
                               nbins);
          slot_offset += fp->nb_prefix_samples+fp->ofdm_symbol_size;
          slot_offsetF += fp->ofdm_symbol_size;
        }
        else {
          PHY_ofdm_mod_shifted((const int *)&txdataF[slot_offsetF],
                               (int *)&ru->common.txdata[aa][slot_offset],
                               fp->ofdm_symbol_size,
                               1,
                               fp->nb_prefix_samples0,
                               CYCLIC_PREFIX,
                               nbins);
          slot_offset += fp->nb_prefix_samples0+fp->ofdm_symbol_size;
          slot_offsetF += fp->ofdm_symbol_size;
        }
      } // for(idx_symbol..
    } //  numerology 0
  }

  if (aa == 0 && first_symbol == 0)
    stop_meas(&ru->ofdm_mod_stats);
}

/// OFDM modulation of an antenna, or of half of its slot
static void nr_feptx(void *arg, int item)
{
  RU_t *ru = arg;
  const PHY_VARS_gNB *gNB = ru->gNB_list[0];
  const NR_DL_FRAME_PARMS *fp = &gNB->frame_parms;
  const int num_parts = ru->half_slot_parallelization > 0 ? 2 : 1;
  const int num_symbols = fp->symbols_per_slot / num_parts;
  const int aa = item / num_parts;
  const int first_symbol = (item % num_parts) * num_symbols;
  nr_feptx0(ru, ru->feptx.slot, first_symbol, num_symbols, aa, gNB->common_vars.txdataF[aa], fp->N_RB_DL * NR_NB_SC_PER_RB);
}

static void nr_feptx_done(void *arg)
{
  RU_t *ru = arg;
  stop_meas(&ru->ofdm_total_stats);
  ru->feptx.done(ru->feptx.done_arg);
}

void nr_feptx_start(RU_t *ru, int slot, void (*done)(void *done_arg), void *done_arg)
{
  start_meas(&ru->ofdm_total_stats);
  ru->feptx.slot = slot;
  ru->feptx.done = done;
  ru->feptx.done_arg = done_arg;
  const int num_items = ru->gNB_list[0]->common_vars.num_tx_bb * (ru->half_slot_parallelization > 0 ? 2 : 1);
  parallel_step_start(&ru->feptx.step, ru->threadPool, num_items, num_items, nr_feptx, nr_feptx_done, ru);
}

/// Symbols of an antenna
static void nr_feprx_item(void *arg, int item)
{
  const nr_feprx_t *f = arg;
  const RU_t *ru = f->ru;
  const NR_DL_FRAME_PARMS *fp = ru->nr_frame_parms;
  const int nb_rx = nr_get_num_rx_bb(&ru->config);
  const int aid = item % nb_rx;
  const int part = item / nb_rx;
  const int symbols_per_part = fp->symbols_per_slot / f->num_parts;
  const int start_symbol = part * symbols_per_part;
  const int end_symbol = part == f->num_parts - 1 ? fp->symbols_per_slot : start_symbol + symbols_per_part;
  const int rxdataF_offset = (f->slot % RU_RX_SLOT_DEPTH) * fp->symbols_per_slot * fp->ofdm_symbol_size;
  c16_t *rxdataF = (c16_t *)&ru->common.rxdataF[aid][rxdataF_offset];
  for (int l = start_symbol; l < end_symbol; l++) {
    // OFDM Demod + FFT-shift
    nr_symbol_fep_ul_shifted(fp,
                             (const c16_t *)ru->common.rxdata[aid],
                             &rxdataF[l * fp->ofdm_symbol_size],
                             l,
                             f->slot,
                             ru->N_TA_offset);
  }
}

static void nr_feprx_done(void *arg)
{
  nr_feprx_t *f = arg;
  f->done(f->done_arg);
}

void nr_feprx_start(nr_feprx_t *f,
                    RU_t *ru,
                    int slot,
                    void (*done)(void *done_arg),
                    void *done_arg)
{
  f->ru = ru;
  f->slot = slot;
  f->done = done;
  f->done_arg = done_arg;
  f->num_parts = ru->half_slot_parallelization > 0 ? 2 : 1;
  const int num_items = nr_get_num_rx_bb(&ru->config) * f->num_parts;
  parallel_step_push(&f->step, ru->threadPool, num_items, num_items, nr_feprx_item, nr_feprx_done, f);
}
