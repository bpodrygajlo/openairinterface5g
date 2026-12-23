/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

/*! \file scratch_buf.h
 * \brief Buffer of a job, kept from one job to the next: grown when needed, not allocated for each job
 */

#ifndef SCRATCH_BUF_H
#define SCRATCH_BUF_H

#include <stddef.h>
#include <stdlib.h>
#include "assertions.h"

#define SCRATCH_BUF_ALIGN 64

/// Zero initialized
typedef struct {
  void *buf;
  size_t size;
} scratch_buf_t;

/// At least size bytes, aligned on SCRATCH_BUF_ALIGN. The previous content is lost.
static inline void *scratch_buf_get(scratch_buf_t *s, size_t size)
{
  if (s->size < size) {
    free(s->buf);
    s->size = (size + SCRATCH_BUF_ALIGN - 1) & ~(size_t)(SCRATCH_BUF_ALIGN - 1);
    s->buf = aligned_alloc(SCRATCH_BUF_ALIGN, s->size);
    AssertFatal(s->buf != NULL, "out of memory (%zu bytes)\n", s->size);
  }
  return s->buf;
}

static inline void scratch_buf_free(scratch_buf_t *s)
{
  free(s->buf);
  *s = (scratch_buf_t){0};
}

#endif
