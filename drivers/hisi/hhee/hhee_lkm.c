// SPDX-License-Identifier: GPL-2.0

#include <linux/arm-smccc.h>
#include <linux/errno.h>
#include <linux/hisi/hkip_hhee.h>
#include <linux/init.h>
#include <linux/printk.h>
#include <asm/virt.h>

static unsigned long hhee_lkm_token;
static bool hhee_lkm_ready;

/* HHEE only hands out the token before userspace starts. */
static int __init hhee_lkm_init(void)
{
	struct arm_smccc_res res;

	if (is_hyp_mode_available())
		return 0;
#ifdef CONFIG_HHEE
	if (hhee_check_enable() != HHEE_ENABLE)
		return 0;
#endif

	arm_smccc_hvc(HHEE_HVC_TOKEN, 0, 0, 0, 0, 0, 0, 0, &res);
	if (res.a0)
		return 0;

	hhee_lkm_token = res.a1;
	hhee_lkm_ready = true;
	return 0;
}
core_initcall(hhee_lkm_init);

bool hhee_lkm_active(void)
{
	return hhee_lkm_ready;
}

int hhee_lkm_update(const void *base, unsigned long size)
{
	struct arm_smccc_res res;

	if (!hhee_lkm_ready)
		return 0;

	arm_smccc_hvc(HHEE_LKM_UPDATE, (unsigned long)base, size,
		      hhee_lkm_token, 0, 0, 0, 0, &res);

	if (res.a0) {
		pr_err("hhee: text update failed: base=%px size=%lu ret=%lu\n",
		       base, size, res.a0);
		return -EPERM;
	}
	return 0;
}
