/* SPDX-License-Identifier: GPL-2.0 OR MIT */
/* Copyright (c) 2026 Dmytro Ivanysh */
/*
 * fpgagpu: the FPGA GPU's DRM driver. Internal declarations.
 */
#ifndef FPGAGPU_H
#define FPGAGPU_H

#include <linux/ktime.h>
#include <linux/mutex.h>
#include <linux/types.h>
#include <linux/wait.h>
#include <linux/in.h>
#include <drm/drm_connector.h>
#include <drm/drm_crtc.h>
#include <drm/drm_device.h>
#include <drm/drm_encoder.h>
#include <drm/drm_gem.h>
#include <drm/drm_mm.h>
#include <drm/drm_plane.h>
#include <linux/bitmap.h>
#include <linux/list.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>

/* protocol (host/fb/fbproto.py, src/rtl/proto/fb_pkg.sv) */
#define FG_MAGIC		0x4246
#define FG_VERSION		1
#define FG_HDR_BYTES		8
#define FG_DGRAM_MAX		1472		/* header + body: one UDP payload in a 1500-byte frame */

enum {
	FG_T_HELLO = 0x01, FG_T_STATUS_REQ = 0x02,
	FG_T_FENCE = 0x40, FG_T_FLUSH = 0x41,
	FG_T_BATCH = 0x60,
};
enum { FG_R_ACK = 0x81, FG_R_STATUS = 0x82, FG_R_EVENT = 0x83, FG_R_READ_DATA = 0x84, FG_R_PHY_REG = 0x85, FG_R_REG = 0x86 };
enum { FG_EV_FENCE = 0x01, FG_EV_PRESENT = 0x02, FG_EV_MODE = 0x03, FG_EV_MEMTEST = 0x04, FG_EV_ERROR = 0x10 };
enum { FG_ACKF_NAK = 1, FG_ACKF_FULL = 2 };

/* STATUS words the driver reads itself */
#define FG_ST_LAYOUT		0
#define FG_ST_BUILD		1
#define FG_ST_UPTIME		2		/* board A, ms */
#define FG_ST_FLAGS		3
#define FG_ST_EXP_SEQ		19		/* the sequence number board A expects next */
#define FG_ST_B_FLAGS		37
#define FG_ST_B_FRAMES		38		/* board B's vsyncs since its reset */
#define FG_ST_LINK_FLAGS	42
#define FG_ST_B_STATUS_PKTS	45		/* board B's STATUS packets board A has had since its own reset */
#define FG_ST_HEAP_LO		71		/* a one-chip design's heap, bytes: its first address */
#define FG_ST_HEAP_HI		72		/* and the address after its last */
/* FG_ST_FLAGS bit 29: one chip holds both boards' sides ("board A" is then its geometry side, "board B" its pixel
 * side), in one memory with one heap for both */
#define FG_ONE_CHIP(f)		(((f) >> 29) & 1u)
#define FG_LINK_B_ALIVE(f)	((f) & 1u)
#define FG_LINK_TRAINED(f)	(((f) >> 2) & 1u)

#define FG_STATUS_WORDS		256
#define FG_WINDOW		64		/* sequenced datagrams in flight, as fbproto */
#define FG_EVENTS		64		/* recent events kept for waiters */

struct fg_pkt {
	u32 seq;
	u16 len;
	bool resent;				/* sent more than once: no round-trip sample from it (Karn) */
	ktime_t sent;
	u8 data[FG_DGRAM_MAX];
};

struct fg_event {
	u32 seq;
	u8 idx, code;
	bool valid;
	u32 a0, a1, a2;
};

/* one READ in progress (fpgagpu_submit.c): READ_DATA chunks of every request it sent land in buf */
#define FG_RD_CHUNK		1440		/* READ_DATA chunk size the board uses */
#define FG_RD_TAGS		64
#define FG_FENCE_TAG		0		/* the tag of a read that stands for a FENCE; a READ's are never 0 */
struct fg_read {
	u8 *buf;
	u32 total;				/* bytes */
	bool rel;				/* chunk offsets count from the request's start (READ_BUFFER), else from
						 * the rectangle's pixel 0 (READ_IMAGE), base = first pixel x bpp */
	u32 base;
	unsigned long *got;			/* a bit per chunk */
	u32 nchunks, remaining;
	ktime_t last_data;
	unsigned int ntags;
	struct { u32 tag, start; } tags[FG_RD_TAGS];
};

struct fg_net {
	struct device *dev;
	struct socket *sock;
	struct sockaddr_in dst;
	struct task_struct *rx_task, *mt_task;
	u8 *rxbuf;				/* the receive thread's datagram buffer */
	struct mutex lock;			/* everything below; senders, the receive and the maintenance thread */
	wait_queue_head_t wq;

	/* replies */
	u32 status[FG_STATUS_WORDS];
	u32 status_n;
	u64 status_count;
	ktime_t status_at;
	u64 ack_count;
	u32 ack_exp, credit;
	struct fg_event events[FG_EVENTS];
	unsigned int ev_next;
	u32 fence_done;				/* the newest fence's seq that board B answered */
	bool fence_valid;
	struct fg_read *rd;			/* the READ in progress, or NULL */

	/* the send window (Go-Back-N, as fbproto.Board._send_seq / _maint_loop) */
	u32 next_seq;
	struct fg_pkt *win;			/* FG_WINDOW slots, a ring in sequence order */
	unsigned int win_head, win_n;
	u32 inflight;				/* the credit the unacknowledged datagrams take */
	ktime_t last_progress, last_resend;
	int resend_req;				/* 1: NAK / heartbeat, 2: FULL */
	bool hb_suspect;
	ktime_t hb_at;

	/* round trip (RFC 6298 style), from datagrams acknowledged without a resend */
	s64 srtt_ns, rttvar_ns;

	/* a board that restarted, as its STATUS shows it: board A's uptime short of what it was plus the time since, or
	 * the sequence number it expects far behind ours; board B's frame count gone back. While `lost` is set senders
	 * and waiters give up (-EIO) and every fence counts as passed, until fg_net_recover() */
	u32 up_ms;				/* board A's uptime at the last STATUS, and when that was */
	ktime_t up_at;
	bool up_valid;
	u32 b_frames;				/* board B's frame count at the last STATUS that had one */
	bool b_frames_valid;
	unsigned int lost;			/* FG_LOST_* */
	unsigned int restarts;			/* restarts seen */
	void (*on_lost)(struct fg_net *n);	/* called (no lock held) when one is seen */
	u32 seq_base;				/* added to the wire's sequence numbers, which start at 1 again with every
						 * session: the fences and events the driver sees go on from the last */

	/* counters */
	u64 n_sent, n_resent, n_resends, n_rx, n_rx_bad, n_nak, n_full;
};

enum { FG_LOST_A = 1, FG_LOST_B = 2 };

int fg_net_init(struct fg_net *n, struct device *dev, const char *ip, u16 port);
void fg_net_fini(struct fg_net *n);
int fg_net_hello(struct fg_net *n, unsigned int timeout_ms);
unsigned int fg_net_lost(struct fg_net *n, unsigned int *restarts);
void fg_net_set_lost(struct fg_net *n, unsigned int lost);
void fg_net_wait_ok(struct fg_net *n, unsigned int timeout_ms);
int fg_net_recover(struct fg_net *n, unsigned int lost, unsigned int restarts, unsigned int timeout_ms);
int fg_net_status(struct fg_net *n, u32 *words, u32 room, u32 *got, u64 *serial, unsigned int timeout_ms);
int fg_net_send_seq(struct fg_net *n, u8 type, const void *body, u32 len, u32 *seq, unsigned int timeout_ms);
int fg_net_send_unseq(struct fg_net *n, u8 type, const void *body, u32 len);
int fg_net_wait_event(struct fg_net *n, u32 seq, u8 idx, struct fg_event *ev, unsigned int timeout_ms);
int fg_net_wait_event_uninterruptible(struct fg_net *n, u32 seq, u8 idx, struct fg_event *ev, unsigned int timeout_ms);
int fg_net_wait_fence(struct fg_net *n, u32 seq, long timeout_jiffies);
bool fg_net_fence_passed(struct fg_net *n, u32 seq);
u32 fg_net_rtt_us(struct fg_net *n);
s64 fg_net_srtt_ns(struct fg_net *n);
void fg_net_read_attach(struct fg_net *n, struct fg_read *rd);

/* the atomic helpers' state type, by the kernel built against (Kbuild sets FG_HAVE_ATOMIC_COMMIT) */
#ifdef FG_HAVE_ATOMIC_COMMIT
typedef struct drm_atomic_commit fg_atomic_t;
#else
typedef struct drm_atomic_state fg_atomic_t;
#endif

/* the display (fpgagpu_kms.c): board B's HDMI output */
struct fg_kms {
	struct drm_plane plane;
	struct drm_plane cursor;		/* board B's hardware cursor */
	struct drm_crtc crtc;
	struct drm_encoder encoder;
	struct drm_connector connector;
	u8 *upbuf;				/* one WRITE_IMAGE body */
	u16 shown;				/* the image board B was last told to show: the scanout image, a BO's, 0 */
	bool img_valid;				/* the scanout image's descriptor is on board B */
	bool need_present;			/* after a modeset: send the whole image and PRESENT it */
	u32 img_fourcc, img_w, img_h;
	u32 frame_id;
	int mode_id;
	bool mode_set;				/* mode_id was sent to board B (SET_MODE) */
	bool cur_shown;				/* board B shows the hardware cursor */
	s16 cur_x, cur_y;			/* its top-left corner on the screen */
	struct delayed_work cur_work;		/* the last position once more, a while after the last move */
	bool cur_work_ready;
};

/* the boards' memory and handle tables (fpgagpu_mem.c) */
#define FG_HANDLES		1024		/* entries in board A's / B's buffer table and B's image table */
struct fg_mem {
	struct mutex lock;
	bool one_chip;				/* one memory: heap_b serves both sides, heap_a is not used */
	u32 scanout;				/* the address of the display's scanout image, below heap_b */
	struct drm_mm heap_a, heap_b;		/* byte addresses in each board's DDR */
	DECLARE_BITMAP(a_buf, FG_HANDLES);	/* table entries in use */
	DECLARE_BITMAP(b_buf, FG_HANDLES);
	DECLARE_BITMAP(b_img, FG_HANDLES);
};

/* a buffer object in board memory (fpgagpu_gem.c) */
struct fg_bo {
	struct drm_gem_object base;
	u32 kind;				/* enum drm_fpgagpu_bo_kind */
	u16 board_handle;
	u8 format;				/* images: the storage format */
	u16 width, height, pitch;		/* images: level 0 */
	u8 levels, layers;			/* images */
	bool created;				/* CREATE_* was sent: DESTROY it when freed */
	bool shown;				/* a PRESENT showed it: the display may read it a while after the next one */
	u64 size;				/* the bytes the board object covers */
	struct drm_mm_node node;		/* its range in the board heap (none for an alias) */
	struct fg_bo *alias_of;			/* an image described over this other image's memory (held) */
	u32 last_fence;				/* the newest SUBMIT fence that named it */
	bool fenced;
	struct list_head free_link;		/* on fpgagpu_device.bo_free while DESTROY is pending */
	struct list_head bo_link;		/* on fpgagpu_device.bo_list while its descriptor is on the board */
	u8 create_type, create_len;		/* its CREATE_*, sent again when its board restarted */
	u8 create_body[20];
};

/* what the driver keeps per open file */
struct fg_file {
	u32 reset_gen;				/* fpgagpu_device.reset_gen when it last took the boards for a pass */
};

struct fpgagpu_device {
	struct drm_device drm;
	struct fg_net net;
	struct fg_kms kms;
	struct fg_mem mem;
	struct mutex submit_lock;		/* one command stream at a time: SUBMIT, READ, the display's uploads */
	struct drm_file *frame_owner;		/* under submit_lock: the file whose SUBMITs left a frame open on the
						 * boards (a FRAME_BEGIN not yet followed by its FLUSH) */
	struct mutex pass_lock;			/* the three below */
	struct drm_file *pass_owner;		/* the file holding the boards' render state for a pass (PASS), or NULL */
	struct drm_file *last_owner;		/* the file that held it last */
	u32 reset_gen;				/* counts the boards' restarts recovered from: a file behind it lost what
						 * it had in board memory */
	wait_queue_head_t pass_wq;
	u32 fence_id;				/* the id in the next FENCE body */
	u32 fence_last;				/* under submit_lock: the newest fence sent, */
	bool fence_sent;			/* whether there is one, */
	bool fence_behind;			/* whether commands went out after it, */
	bool a_open;				/* and whether some of them are work for board A with no FLUSH behind it */
	u32 read_tag;				/* the tag of the last READ request */
	spinlock_t free_lock;
	struct list_head bo_free;		/* BOs whose memory goes back once DESTROY is sent */
	struct work_struct free_work;
	struct delayed_work attach_work;	/* while board A does not answer: HELLO again every few seconds */
	unsigned int attach_tries;
	bool attached;				/* board A answered: the display and the DRM device are set up */
	struct mutex bo_lock;			/* bo_list; taken inside submit_lock */
	struct list_head bo_list;		/* every BO whose descriptor is on a board, oldest first */
	struct delayed_work watch_work;		/* asks for STATUS every second and recovers from a board's restart */
};

int fg_kms_init(struct fpgagpu_device *fdev);
void fg_kms_fini(struct fpgagpu_device *fdev);
void fg_kms_board_lost(struct fpgagpu_device *fdev);
void fg_bo_recreate(struct fpgagpu_device *fdev, unsigned int lost, unsigned int *done, unsigned int *failed);
int fpgagpu_open(struct drm_device *drm, struct drm_file *file);

void fg_mem_init(struct fpgagpu_device *fdev);
int fg_mem_heaps(struct fpgagpu_device *fdev, const u32 *st, u32 n);
int fg_mem_alloc(struct fpgagpu_device *fdev, struct fg_bo *bo, u64 size);
void fg_mem_free_handle(struct fpgagpu_device *fdev, struct fg_bo *bo);
void fg_mem_free(struct fpgagpu_device *fdev, struct fg_bo *bo);
u64 fg_image_bytes(u8 format, u16 width, u16 height, u16 pitch, u8 levels, u8 layers, bool vol, u8 samples_log2);
int fg_format_bpp(u8 format);

extern struct workqueue_struct *fg_wq;	/* the module's own: flushed before the module goes */
extern const struct drm_gem_object_funcs fg_bo_funcs;
static inline struct fg_bo *to_fg_bo(struct drm_gem_object *obj)
{
	return obj->funcs == &fg_bo_funcs ? container_of(obj, struct fg_bo, base) : NULL;
}
void fg_bo_free_work(struct work_struct *work);
int fg_send_fence(struct fpgagpu_device *fdev, u32 *fence);
int fpgagpu_ioctl_bo_create(struct drm_device *drm, void *data, struct drm_file *file);
int fpgagpu_ioctl_submit(struct drm_device *drm, void *data, struct drm_file *file);
int fpgagpu_ioctl_wait(struct drm_device *drm, void *data, struct drm_file *file);
int fpgagpu_ioctl_read(struct drm_device *drm, void *data, struct drm_file *file);
int fpgagpu_ioctl_bo_info(struct drm_device *drm, void *data, struct drm_file *file);
int fpgagpu_ioctl_pass(struct drm_device *drm, void *data, struct drm_file *file);
void fpgagpu_postclose(struct drm_device *drm, struct drm_file *file);

static inline struct fpgagpu_device *to_fpgagpu(struct drm_device *drm)
{
	return container_of(drm, struct fpgagpu_device, drm);
}

#endif /* FPGAGPU_H */
