/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __Q6APM_HOSTLESS_H__
#define __Q6APM_HOSTLESS_H__

#include <linux/types.h>
#include "audioreach.h"

struct device;
struct q6apm_hostless;

int q6apm_hostless_claim(struct device *dma_dev, const void *owner);
void q6apm_hostless_release(struct device *dma_dev, const void *owner);
struct q6apm_hostless *q6apm_hostless_create(struct device *dma_dev,
					     const struct audioreach_graph_info *info);
int q6apm_hostless_open_payload(struct q6apm_hostless *session,
				const void *data, size_t size);
int q6apm_hostless_set_payload(struct q6apm_hostless *session, u32 destination,
			       const void *data, size_t size);
int q6apm_hostless_register_cfg(struct q6apm_hostless *session,
				const void *data, size_t size);
int q6apm_hostless_prepare(struct q6apm_hostless *session);
int q6apm_hostless_start(struct q6apm_hostless *session);
int q6apm_hostless_stop(struct q6apm_hostless *session);
bool q6apm_hostless_is_idle(struct q6apm_hostless *session);
int q6apm_hostless_destroy(struct q6apm_hostless *session);

#endif
