/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

#include "ordered_chain.h"
#include "assertions.h"
#include "pthread_utils.h"

void ordered_chain_init(ordered_chain_t *chain)
{
  *chain = (ordered_chain_t){0};
  mutexinit(chain->mutex);
}

void ordered_chain_free(ordered_chain_t *chain)
{
  DevAssert(!chain->running && !chain->pending);
  mutexdestroy(chain->mutex);
}

/// Unlinks the item with the next sequence number. Few items are pending: no order in the list.
static ordered_item_t *take_next(ordered_chain_t *chain)
{
  for (ordered_item_t **p = &chain->pending; *p; p = &(*p)->next) {
    ordered_item_t *item = *p;
    if (item->seq == chain->next_seq) {
      *p = item->next;
      return item;
    }
  }
  return NULL;
}

void ordered_chain_ready(ordered_chain_t *chain, ordered_item_t *item)
{
  mutexlock(chain->mutex);
  DevAssert(item->seq >= chain->next_seq);
  item->next = chain->pending;
  chain->pending = item;
  if (chain->running) {
    mutexunlock(chain->mutex);
    return;
  }
  chain->running = true;
  while ((item = take_next(chain)) != NULL) {
    mutexunlock(chain->mutex);
    item->run(item);
    mutexlock(chain->mutex);
    chain->next_seq++;
  }
  chain->running = false;
  mutexunlock(chain->mutex);
}
