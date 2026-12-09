// SPDX-License-Identifier: GPL-2.0-only
/* Private hardware experiment. All transfers use ext4's own direct-I/O map. */
#include <crypto/sha2.h>
#include <linux/apple-sep-fv.h>
#include <linux/bio.h>
#include <linux/file.h>
#include <linux/mount.h>
#include <linux/blk-crypto.h>
#include <linux/capability.h>
#include <linux/fs.h>
#include <linux/iomap.h>
#include <linux/random.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/uio.h>
#include <linux/uuid.h>
#include <linux/uaccess.h>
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

/* The kernel initializes its private file through ordinary ext4 writes.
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
	pr_info("ext4 ANS fixture: %s at %lld DUN %llx completed %zd bytes, submitted %zu\n",
		dir == ITER_SOURCE ? "write" : "read", pos, first_dun, ret, io.submitted);
	if (ret < 0)
		return ret;
	return ret == SZ_1M && io.submitted == SZ_1M ? 0 : -EIO;
}

/* The test ABI contains the class-wrapped test record and its ciphertext.
 * A successful full-data check also returns a salted digest of the bytes
 * copied into the ANS command. No decoded key bytes leave the kernel.
 */
struct ans_lab_record {
	u8 wrapped[APPLE_SEP_FV_MEDIA_KEY_SIZE];
	u8 ciphertext[SZ_1M];
	u8 salt[32];
	u8 commitment[SHA256_DIGEST_SIZE];
};

/* Hash exactly the key bytes included in apple_nvme_setup_tcb(). */
static int ans_lab_commitment(struct ans_lab_record __user *packet,
			      const struct blk_crypto_key *key)
{
	struct sha256_ctx hash;
	u8 digest[SHA256_DIGEST_SIZE], salt[32];
	int err;

	if (key->size != 64)
		return -EINVAL;
	if (copy_from_user(salt, packet->salt, sizeof(salt)))
		return -EFAULT;
	sha256_init(&hash);
	sha256_update(&hash, salt, sizeof(salt));
	sha256_update(&hash, key->bytes, 4);
	sha256_update(&hash, key->bytes + 16, 48);
	sha256_final(&hash, digest);
	err = copy_to_user(packet->commitment, digest, sizeof(digest)) ? -EFAULT : 0;
	memzero_explicit(digest, sizeof(digest));
	memzero_explicit(&hash, sizeof(hash));
	return err;
}

static int ans_lab_start_key(struct block_device *bdev, struct blk_crypto_key *key,
			     u8 record[APPLE_SEP_FV_MEDIA_KEY_SIZE], bool create)
{
	struct apple_sep_fv_key ctx = {};
	uuid_t uuid;
	int err = 0;

	if (create) {
		uuid_gen(&uuid);
		err = apple_sep_fv_new_media_key(uuid.b, record);
	}
	if (!err)
		err = apple_sep_fv_unwrap_media_key(record, APPLE_SEP_FV_MEDIA_KEY_SIZE,
						    APPLE_SEP_FV_MEDIA_KEY_CLASS, &ctx);
	if (!err)
		err = blk_crypto_init_key(key, ctx.opaque, sizeof(ctx.opaque),
					  BLK_CRYPTO_KEY_TYPE_HW_WRAPPED,
					  BLK_ENCRYPTION_MODE_AES_256_XTS, sizeof(u64),
					  SZ_4K, BLK_CRYPTO_CFG_ALLOW_HW);
	memzero_explicit(&ctx, sizeof(ctx));
	if (err)
		return err;
	return blk_crypto_start_using_key(bdev, key);
}

static bool units_differ(const u8 *a, const u8 *b)
{
	size_t off;

	for (off = 0; off < SZ_1M; off += SZ_4K)
		if (!memcmp(a + off, b + off, SZ_4K))
			return false;
	return true;
}

static int ans_lab_check(struct file *file, enum ext4_ans_lab_phase phase,
			 struct ans_lab_record __user *packet)
{
	struct inode *inode = file_inode(file);
	struct blk_crypto_key key;
	u8 record[APPLE_SEP_FV_MEDIA_KEY_SIZE] = {};
	size_t i;
	void *plain, *cipher, *result;
	const u64 dun = 0x100012345ULL;
	loff_t pos = 0;
	ssize_t written;
	int err;

	pr_info("ext4 ANS fixture: private inode mode %o links %u DIO alignment %u\n",
		inode->i_mode, inode->i_nlink, ext4_dio_alignment(inode));
	if (!S_ISREG(inode->i_mode) || inode->i_nlink || (inode_state_read_once(inode) & I_LINKABLE) ||
	    IS_ENCRYPTED(inode) || IS_DAX(inode) || IS_VERITY(inode) ||
	    IS_IMMUTABLE(inode) || IS_APPEND(inode) || !ext4_dio_alignment(inode))
		return -EOPNOTSUPP;

	plain = vzalloc(SZ_1M);
	cipher = vzalloc(SZ_1M);
	result = vzalloc(SZ_1M);
	err = -ENOMEM;
	if (!plain || !cipher || !result)
		goto out;
	/* No user can duplicate, reopen, map or truncate this private file. */
	while (pos < SZ_4M) {
		written = kernel_write(file, plain, SZ_1M, &pos);
		if (written != SZ_1M) {
			err = written < 0 ? written : -EIO;
			goto out;
		}
	}
	err = vfs_fsync(file, 0);
	if (err)
		goto out;
	pr_info("ext4 ANS fixture: initialized and synced, cached pages %lu\n",
		file->f_mapping->nrpages);
	if (file->f_mapping->nrpages) {
		err = -EOPNOTSUPP;
		goto out;
	}
	if (phase == ANS_LAB_REOPEN &&
	    (copy_from_user(record, packet->wrapped, sizeof(record)) ||
	     copy_from_user(cipher, packet->ciphertext, SZ_1M))) {
		err = -EFAULT;
		goto out_key;
	}
	err = ans_lab_start_key(inode->i_sb->s_bdev, &key, record,
				phase != ANS_LAB_REOPEN);
	pr_info("ext4 ANS fixture: start key returned %d\n", err);
	if (err)
		goto out_key;
	if (phase == ANS_LAB_ROUNDTRIP) {
		get_random_bytes(plain, SZ_1M);
	} else {
		/* Public known plaintext. Vary both the unit and byte position. */
		for (i = 0; i < SZ_1M; i++)
			((u8 *)plain)[i] = (i ^ (i >> 8) ^ (i >> 12)) & 0xff;
	}
	if (phase == ANS_LAB_REOPEN) {
		err = ans_lab_rw(file, ITER_SOURCE, 3 * SZ_1M, cipher, NULL, 0);
		if (!err)
			err = vfs_fsync(file, 0);
		if (!err)
			err = ans_lab_rw(file, ITER_DEST, 3 * SZ_1M, result, &key, dun);
		if (!err && memcmp(plain, result, SZ_1M))
			err = -EBADMSG;
		goto evict;
	}

	err = ans_lab_rw(file, ITER_SOURCE, SZ_1M, plain, &key, dun);
	if (!err)
		err = vfs_fsync(file, 0);
	if (!err)
		err = ans_lab_rw(file, ITER_DEST, SZ_1M, cipher, NULL, 0);
	if (!err && !units_differ(plain, cipher))
		err = -EBADMSG;
	if (!err)
		err = ans_lab_rw(file, ITER_DEST, SZ_1M, result, &key, dun);
	if (!err && memcmp(plain, result, SZ_1M))
		err = -EBADMSG;
	if (!err) {
		memcpy(result, plain, SZ_1M);
		err = ans_lab_rw(file, ITER_DEST, SZ_1M, result, &key, dun + 1);
	}
	if (!err && !units_differ(plain, result))
		err = -EBADMSG;
	if (!err) {
		memcpy(result, plain, SZ_1M);
		err = ans_lab_rw(file, ITER_DEST, SZ_1M, result, &key, dun ^ BIT_ULL(32));
	}
	if (!err && !units_differ(plain, result))
		err = -EBADMSG;
	if (!err)
		err = ans_lab_rw(file, ITER_SOURCE, 3 * SZ_1M, cipher, NULL, 0);
	if (!err)
		err = vfs_fsync(file, 0);
	if (!err)
		err = ans_lab_rw(file, ITER_DEST, 3 * SZ_1M, result, &key, dun);
	if (!err && memcmp(plain, result, SZ_1M))
		err = -EBADMSG;
	if (!err && phase == ANS_LAB_CREATE &&
	    (copy_to_user(packet->wrapped, record, sizeof(record)) ||
	     copy_to_user(packet->ciphertext, cipher, SZ_1M)))
		err = -EFAULT;
evict:
	if (!err && phase != ANS_LAB_ROUNDTRIP)
		err = ans_lab_commitment(packet, &key);
	blk_crypto_evict_key(inode->i_sb->s_bdev, &key);
out_key:
	memzero_explicit(record, sizeof(record));
	memzero_explicit(&key, sizeof(key));
out:
	kvfree_sensitive(result, SZ_1M);
	kvfree_sensitive(cipher, SZ_1M);
	kvfree_sensitive(plain, SZ_1M);
	return err;
}

/* A directory selects the mount. Only an unlinked kernel-owned file ever
 * sees the test key or test data; its descriptor never enters a file table.
 */
long ext4_ans_lab_roundtrip(struct file *parent, enum ext4_ans_lab_phase phase,
			    void __user *arg)
{
	struct file *file;
	int err;

	if (!capable(CAP_SYS_ADMIN))
		return -EPERM;
	if (!S_ISDIR(file_inode(parent)->i_mode))
		return -ENOTDIR;
	err = mnt_want_write(parent->f_path.mnt);
	if (err)
		return err;
	file = kernel_tmpfile_open(file_mnt_idmap(parent), &parent->f_path, S_IFREG | 0600,
				   O_TMPFILE | O_EXCL | O_RDWR | O_DIRECT,
				   current_cred());
	mnt_drop_write(parent->f_path.mnt);
	if (IS_ERR(file)) {
		pr_info("ext4 ANS fixture: tmpfile returned %ld\n", PTR_ERR(file));
		return PTR_ERR(file);
	}
	err = ans_lab_check(file, phase, arg);
	pr_info("ext4 ANS fixture: completed with %d\n", err);
	fput(file);
	return err;
}
