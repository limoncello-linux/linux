/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __PHY_QCOM_QMP_COMBO_PIPE_H
#define __PHY_QCOM_QMP_COMBO_PIPE_H

#include <linux/errno.h>

struct notifier_block;

/*
 * The USB3 PIPE clock of a QMP combo PHY only runs while the lanes are in
 * USB3 mode. With a 4-lane DP monitor attached the clock is gone, and the
 * DWC3 wrapper has to take its PIPE clock from UTMI for the controller to
 * keep working. The notifier is called with 1 when the PIPE clock is
 * available and 0 when it is not. Registering replays the current state.
 */
#if IS_REACHABLE(CONFIG_PHY_QCOM_QMP_COMBO)
int qmp_combo_pipe_clk_register(struct notifier_block *nb);
void qmp_combo_pipe_clk_unregister(struct notifier_block *nb);
#else
static inline int qmp_combo_pipe_clk_register(struct notifier_block *nb) { return -ENODEV; }
static inline void qmp_combo_pipe_clk_unregister(struct notifier_block *nb) { }
#endif

#endif
