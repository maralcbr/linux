/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _LINUX_BLK_BDEV_POLL_H
#define _LINUX_BLK_BDEV_POLL_H

#include <linux/ktime.h>
#include <linux/types.h>

struct block_device;
struct module;
struct task_struct;

struct blk_crypt_poll_flusher {
	void (*flush)(bool inline_now);
	struct module *owner;
};

void blk_register_crypt_poll_flusher(const struct blk_crypt_poll_flusher *f);
void blk_unregister_crypt_poll_flusher(const struct blk_crypt_poll_flusher *f);
bool blk_in_bdev_poll(void);
void blk_crypt_inline_write_begin(void);
void blk_crypt_inline_write_end(void);
bool blk_crypt_should_inline_write(void);
bool blk_bdev_can_poll_direct(struct block_device *bdev);
void blk_bdev_poll_wait(struct block_device *bdev,
			struct task_struct *const *waiter,
			ktime_t deadline);

#endif
