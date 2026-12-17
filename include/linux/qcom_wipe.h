/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_QCOM_WIPE_H
#define _LINUX_QCOM_WIPE_H

#include <linux/init.h>
#include <linux/types.h>

#ifdef CONFIG_QCOM_RAM_WIPE
void __init qcom_wipe_early(void);
void __init qcom_wipe_poweroff(void);
bool qcom_wipe_from_marker(void);
#ifdef CONFIG_QCOM_RAM_WIPE_ON_POWEROFF
void qcom_wipe_on_poweroff(void);
#else
static inline void qcom_wipe_on_poweroff(void) { }
#endif
#else
static inline void __init qcom_wipe_early(void) { }
static inline void __init qcom_wipe_poweroff(void) { }
static inline bool qcom_wipe_from_marker(void) { return false; }
static inline void qcom_wipe_on_poweroff(void) { }
#endif

#endif /* _LINUX_QCOM_WIPE_H */
