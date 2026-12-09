// SPDX-License-Identifier: GPL-2.0-only
/* Private hardware experiment. All transfers use ext4's own direct-I/O map. */
#include <linux/apple-sep-fv.h>
#include <linux/bio.h>
#include <linux/blk-crypto.h>
#include <linux/capability.h>
#include <linux/fs.h>
#include <linux/iomap.h>
#include <linux/random.h>
#include <linux/sizes.h>
#include <linux/uio.h>
#include <linux/uuid.h>
#include <linux/vmalloc.h>
#include "ext4.h"

struct ans_lab_io {
	const struct blk_crypto_key *key;
	loff_t start;
	u64 first_dun;
	size_t submitted;
};

static void ans_lab_submit(const struct iomap_iter *iter, struct bio *bio,
			   loff_t pos)
{
	struct ans_lab_io *io = iter->private;
	size_t bytes = bio->bi_iter.bi_size;

	if (iter->iomap.type != IOMAP_MAPPED ||
	    bio->bi_bdev != iter->inode->i_sb->s_bdev ||
	    (bio_op(bio) != REQ_OP_READ && bio_op(bio) != REQ_OP_WRITE) ||
	    pos < io->start || pos + bytes > io->start + SZ_1M ||
	    !IS_ALIGNED(pos | bytes, SZ_4K) || bio_has_crypt_ctx(bio)) {
		bio_io_error(bio);
		return;
	}
	if (io->key) {
		u64 dun[BLK_CRYPTO_DUN_ARRAY_SIZE] = {
			io->first_dun + ((pos - io->start) >> 12),
		};

		bio_crypt_set_ctx(bio, io->key, dun, GFP_NOFS);
	}
	io->submitted += bytes;
	blk_crypto_submit_bio(bio);
}

static const struct iomap_dio_ops ans_lab_ops = {
	.submit_io = ans_lab_submit,
};

/* The harness fully initializes this unnamed file before entering the ioctl.
 * Require ordinary mapped overwrites; extending or converting extents would
 * need the distribution filesystem's end-io callbacks.
 */
static int ans_lab_rw(struct file *file, int dir, loff_t pos, void *buf,
		      const struct blk_crypto_key *key, u64 first_dun)
{
	struct ans_lab_io io = { .key = key, .start = pos, .first_dun = first_dun };
	struct kvec vec = { .iov_base = buf, .iov_len = SZ_1M };
	struct inode *inode = file_inode(file);
	struct kiocb iocb;
	struct iov_iter iter;
	ssize_t ret;

	init_sync_kiocb(&iocb, file);
	iocb.ki_pos = pos;
	iov_iter_kvec(&iter, dir, &vec, 1, SZ_1M);
	if (dir == ITER_SOURCE)
		file_start_write(file);
	inode_lock(inode);
	ret = iomap_dio_rw(&iocb, &iter, &ext4_iomap_ops, &ans_lab_ops,
			   IOMAP_DIO_FORCE_WAIT | IOMAP_DIO_OVERWRITE_ONLY, &io, 0);
	inode_unlock(inode);
	if (dir == ITER_SOURCE)
		file_end_write(file);
	if (ret < 0)
		return ret;
	return ret == SZ_1M && io.submitted == SZ_1M ? 0 : -EIO;
}

static int ans_lab_start_key(struct block_device *bdev, struct blk_crypto_key *key)
{
	struct apple_sep_fv_key ctx = {};
	u8 record[APPLE_SEP_FV_MEDIA_KEY_SIZE] = {};
	uuid_t uuid;
	int err;

	uuid_gen(&uuid);
	err = apple_sep_fv_new_media_key(uuid.b, record);
	if (!err)
		err = apple_sep_fv_unwrap_media_key(record, sizeof(record),
						    APPLE_SEP_FV_MEDIA_KEY_CLASS, &ctx);
	if (!err)
		err = blk_crypto_init_key(key, ctx.opaque, sizeof(ctx.opaque),
					  BLK_CRYPTO_KEY_TYPE_HW_WRAPPED,
					  BLK_ENCRYPTION_MODE_AES_256_XTS, sizeof(u64),
					  SZ_4K, BLK_CRYPTO_CFG_ALLOW_HW);
	memzero_explicit(&ctx, sizeof(ctx));
	memzero_explicit(record, sizeof(record));
	if (err)
		return err;
	return blk_crypto_start_using_key(bdev, key);
}

/* A closed test, with no caller-chosen offsets, data, keys or descriptors.
 * Requiring O_EXCL with O_TMPFILE prevents linking the test inode later.
 */
long ext4_ans_lab_roundtrip(struct file *file)
{
	struct inode *inode = file_inode(file);
	const unsigned int flags = __O_TMPFILE | O_DIRECT;
	struct blk_crypto_key key;
	void *plain, *cipher, *result;
	const u64 dun = 0x100012345ULL;
	int err;

	if (!capable(CAP_SYS_ADMIN) || (file->f_flags & flags) != flags ||
	    !(file->f_mode & FMODE_WRITE) || !(file->f_mode & FMODE_READ) ||
	    !S_ISREG(inode->i_mode) || inode->i_nlink ||
	    (inode_state_read_once(inode) & I_LINKABLE) ||
	    i_size_read(inode) != SZ_4M || IS_ENCRYPTED(inode) ||
	    IS_DAX(inode) || IS_VERITY(inode) || file->f_mapping->nrpages)
		return -EINVAL;

	plain = vzalloc(SZ_1M);
	cipher = vzalloc(SZ_1M);
	result = vzalloc(SZ_1M);
	err = -ENOMEM;
	if (!plain || !cipher || !result)
		goto out;
	err = ans_lab_start_key(inode->i_sb->s_bdev, &key);
	if (err)
		goto out_key;
	get_random_bytes(plain, SZ_1M);

	err = ans_lab_rw(file, ITER_SOURCE, SZ_1M, plain, &key, dun);
	if (!err)
		err = vfs_fsync(file, 0);
	if (!err)
		err = ans_lab_rw(file, ITER_DEST, SZ_1M, cipher, NULL, 0);
	if (!err && !memcmp(plain, cipher, SZ_1M))
		err = -EBADMSG;
	if (!err)
		err = ans_lab_rw(file, ITER_DEST, SZ_1M, result, &key, dun);
	if (!err && memcmp(plain, result, SZ_1M))
		err = -EBADMSG;
	if (!err)
		err = ans_lab_rw(file, ITER_DEST, SZ_1M, result, &key, dun + 1);
	if (!err && !memcmp(plain, result, SZ_1M))
		err = -EBADMSG;
	if (!err)
		err = ans_lab_rw(file, ITER_SOURCE, 3 * SZ_1M, cipher, NULL, 0);
	if (!err)
		err = vfs_fsync(file, 0);
	if (!err)
		err = ans_lab_rw(file, ITER_DEST, 3 * SZ_1M, result, &key, dun);
	if (!err && memcmp(plain, result, SZ_1M))
		err = -EBADMSG;
	blk_crypto_evict_key(inode->i_sb->s_bdev, &key);
out_key:
	memzero_explicit(&key, sizeof(key));
out:
	vfree(result);
	vfree(cipher);
	vfree(plain);
	return err;
}
