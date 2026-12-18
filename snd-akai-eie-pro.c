// SPDX-License-Identifier: GPL-2.0-only
/*
 * ALSA driver for the AKAI Professional EIE Pro (USB 09e8:0010):
 * 4 x 24-bit playback, 4 x 24-bit capture and one DIN MIDI port.
 *
 * The PCM transport is derived from mmm444/eie-pro-linux by Michal Rydlo,
 * by way of a later copy enhanced by Jakob. The control sequence, capture
 * layout and MIDI framing follow the protocol layer of the macOS driver
 * project akai-eie-pro-mac, which was validated against the hardware.
 *
 * Unofficial: not affiliated with or endorsed by AKAI Professional or
 * inMusic. Device behaviour described here was measured on firmware 1.04.
 *
 * USB layout (configuration 1, both interfaces vendor class, alt 1 active):
 *   IF0: 0x02 ISO OUT  playback, 12-byte frames (4 x S24_3LE), every uframe
 *        0x83 BULK IN  MIDI in, <= 9-byte transfers, first 4 bytes payload
 *        0x04 BULK OUT MIDI out, 9-byte packets: payload, 0xFD pad, 0xE0
 *   IF1: 0x81 ISO IN   device clock report, byte 0 = frames per 1 ms
 *        0x86 BULK IN  capture, 64 bytes per frame, bit-serial samples
 *
 * One "engine" owns the ISO playback stream (silence when no PCM is running)
 * and the clock reports. It runs whenever a PCM stream or a MIDI port is
 * open, because the device needs live ISO traffic for MIDI as well.
 *
 * MIDI data toggles: the device does not reset its bulk data toggles on
 * SET_INTERFACE, while the host does. After a session that left an odd
 * number of MIDI IN packets, the host then discards the first MIDI IN
 * packet as a duplicate (the first 1-4 MIDI bytes are lost). With libusb on
 * Linux this failed 6 of 6 fresh starts without, and passed 6 of 6 with, a
 * USB port reset before claiming. The driver therefore resets the port once
 * when it binds, and afterwards never cancels or re-selects the bulk MIDI
 * pipes until disconnect, so host and device stay in step.
 */

#include <linux/delay.h>
#include <linux/hrtimer.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/usb.h>
#include <linux/usb/quirks.h>
#include <linux/version.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include <sound/core.h>
#include <sound/info.h>
#include <sound/initval.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/rawmidi.h>

MODULE_DESCRIPTION("AKAI Professional EIE Pro USB audio/MIDI driver");
MODULE_AUTHOR("Michal Rydlo <michal.rydlo@gmail.com> (original PCM transport), Jakob (enhancements)");
MODULE_LICENSE("GPL");
MODULE_VERSION("0.1.0");

#define EIE_VENDOR_ID		0x09e8
#define EIE_PRODUCT_ID		0x0010

#define EP_PLAY			0x02
#define EP_MIDI_IN		0x83
#define EP_MIDI_OUT		0x04
#define EP_SYNC			0x81
#define EP_CAP			0x86

#define PLAY_BYTES_PER_FRAME	12
#define CAP_BYTES_PER_FRAME	64
#define CHANNELS		4

#define PLAY_URBS		4	/* allocated; play_queue of them are used */
#define PLAY_PACKETS		40	/* 40 microframes = 5 ms per URB */
#define SYNC_URBS		8
#define SYNC_PACKETS		1	/* one 1-ms clock report per URB: smooth feedback */
#define CAP_URBS		4
#define CAP_URB_BYTES		8192
#define MIDI_IN_URBS		8
#define MIDI_PACKET_BYTES	9
#define MIDI_PAYLOAD_BYTES	4
#define MIDI_PAD		0xfd
#define MIDI_CONTROL		0xe0
#define MIDI_IN_MAX_ERRORS	64
#define START_ATTEMPTS		3
#define STOP_GAP_MS		150	/* minimum time between stop and start */
#define START_CLOCK_REPORTS	4	/* non-empty clock reports for "started" */
#define STALL_EMPTY_REPORTS	200	/* empty 1-ms clock packets in a row */

static int index[SNDRV_CARDS] = SNDRV_DEFAULT_IDX;
static char *id[SNDRV_CARDS] = SNDRV_DEFAULT_STR;
static bool enable[SNDRV_CARDS] = SNDRV_DEFAULT_ENABLE_PNP;
static int feedback_mode = 2;
static bool always_on;
static int sim_drift_ppm;
static bool sim_stall;
static unsigned int midi_out_bytes = 3;
static unsigned int play_queue = PLAY_URBS;
static int reselect_alt = 1;
static bool reset_on_probe = true;
static unsigned int idle_stop_ms = 1000;
static bool resume_quirks = true;
static bool raw_setintf = true;

module_param_array(index, int, NULL, 0444);
MODULE_PARM_DESC(index, "Index value for the EIE Pro card.");
module_param_array(id, charp, NULL, 0444);
MODULE_PARM_DESC(id, "ID string for the EIE Pro card (default EIEPro).");
module_param_array(enable, bool, NULL, 0444);
MODULE_PARM_DESC(enable, "Enable the EIE Pro card.");
module_param(feedback_mode, int, 0644);
MODULE_PARM_DESC(feedback_mode,
	"Playback rate matching: 0 nominal, 1 accept clock reports within +-1 frame per 5 ms (reference driver), 2 PI balance loop on the summed clock reports (default)");
module_param(always_on, bool, 0444);
module_param(sim_stall, bool, 0644);
MODULE_PARM_DESC(sim_stall, "Test only: treat clock reports as empty until the stall recovery has run once.");
module_param(sim_drift_ppm, int, 0644);
MODULE_PARM_DESC(sim_drift_ppm,
	"Test only: add this many ppm to the playback frame count, as a host whose USB clock is that far off would (+-2000; default 0)");
MODULE_PARM_DESC(always_on, "Keep the USB streams running from probe to disconnect.");
module_param(midi_out_bytes, uint, 0644);
MODULE_PARM_DESC(midi_out_bytes, "MIDI bytes per 1-ms OUT packet, 1..4 (default 3, the DIN line rate).");
module_param(play_queue, uint, 0644);
MODULE_PARM_DESC(play_queue, "Playback URBs of 5 ms kept queued, 2..4 (default 4); each one adds 5 ms of output latency. Read at stream start.");
module_param(idle_stop_ms, uint, 0644);
MODULE_PARM_DESC(idle_stop_ms, "Keep the USB streams running this long after the last close (default 1000).");
module_param(reset_on_probe, bool, 0444);
MODULE_PARM_DESC(reset_on_probe,
	"USB port reset when binding, so the device's MIDI data toggles start in step with the host (default on).");
module_param(reselect_alt, int, 0644);
MODULE_PARM_DESC(reselect_alt,
	"Re-select alternate setting 1 before each rate configuration: 0 none, 1 interface 1 only (default; the clock reports need it), 2 both interfaces (resets the MIDI pipes, as the reference driver did).");
module_param(resume_quirks, bool, 0444);
MODULE_PARM_DESC(resume_quirks,
	"Re-enumerate the device after system sleep instead of resuming it, so the USB core never sends it GET_STATUS, which hangs the firmware (default on).");
module_param(raw_setintf, bool, 0644);
MODULE_PARM_DESC(raw_setintf,
	"Send SET_INTERFACE for interface 1 as a plain control request, so the host keeps its data toggles for the capture endpoint (default on; off loses the first capture packet on about half of all starts).");

static DEFINE_MUTEX(devices_mutex);
static unsigned int devices_used;
static struct usb_driver eie_driver;

struct eie;

struct eie_play_urb {
	struct eie *eie;
	struct urb *urb;
	unsigned int frames;
	bool audible;		/* carries frames from the ALSA buffer */
};

struct eie_stats {
	atomic64_t play_urbs;
	atomic64_t play_errors;
	atomic64_t play_frames_sent;
	atomic64_t sync_urbs;
	atomic64_t sync_reports;
	atomic64_t sync_frames;
	atomic64_t sync_rejected;
	atomic64_t sync_pkt_errors;
	atomic64_t sync_pkt_empty;
	atomic64_t sync_urb_errors;
	atomic64_t cap_urbs;
	atomic64_t cap_bytes;
	atomic64_t cap_frames_delivered;
	atomic64_t cap_errors;
	atomic64_t midi_rx_bytes;
	atomic64_t midi_rx_discarded;
	atomic64_t midi_rx_errors;
	atomic64_t midi_tx_packets;
	atomic64_t midi_tx_bytes;
	atomic64_t midi_tx_errors;
	atomic64_t midi_tx_fd_dropped;
	atomic64_t xruns;
	atomic64_t start_retries;
	atomic64_t rate_not_stored;
	atomic64_t stalls;
	atomic64_t play_pkt_errors;
	atomic64_t play_gap_max_us;	/* between playback completions, 5 ms nominal */
	atomic64_t play_gaps_10ms;	/* gaps over 10/15/20 ms: a queue of */
	atomic64_t play_gaps_15ms;	/* 2/3/4 URBs is then at risk */
	atomic64_t play_gaps_20ms;
	atomic64_t sync_gap_max_us;	/* between clock completions, 1 ms nominal */
	atomic64_t fb_plus;
	atomic64_t fb_minus;
	atomic_t last_sync_value;
	atomic_t last_sync_status;
	atomic_t last_sync_urb_status;
	atomic_t last_play_pkt_status;
};

struct eie {
	struct usb_device *udev;
	struct usb_interface *intf0;
	struct usb_interface *intf1;
	struct snd_card *card;
	struct snd_pcm *pcm;
	struct snd_rawmidi *rmidi;
	unsigned int card_index;
	bool disconnected;
	bool intf1_claimed;

	unsigned int play_maxp;
	unsigned int sync_maxp;
	unsigned int sync_interval;

	/* Engine state, protected by engine_mutex (process context only). */
	struct mutex engine_mutex;
	unsigned int engine_users;
	bool engine_running;
	bool cap_urbs_running;
	bool midi_in_started;
	unsigned int rate;		/* configured device rate, 0 = none */
	unsigned int play_nurbs;	/* playback URBs in use */
	unsigned int play_hw_rate;	/* rate fixed by hw_params, 0 = none */
	unsigned int cap_hw_rate;
	bool play_has_ref;
	bool cap_has_ref;

	/* Read in completion handlers without a lock. */
	bool streams_running;
	bool cap_delivering;
	wait_queue_head_t flow_wait;
	atomic_t play_completions;
	atomic_t sync_completions;
	atomic_t sync_good;		/* valid clock reports since start */
	atomic_t sync_empty_run;	/* empty clock packets in a row */
	/* Timing of the current run, for the stall report. */
	u64 started_ns;			/* when the start completed */
	u64 play_last_ns;
	u64 sync_last_ns;
	u64 last_report_ns;		/* last valid clock report */
	u32 run_play_gap_max_us;
	u32 run_sync_gap_max_us;
	s64 qerr_at_report;		/* queue error, frames, after the last report */
	s64 run_qerr_min;
	s64 run_qerr_max;
	struct work_struct stall_work;
	struct delayed_work idle_stop;
	unsigned long stopped_at;	/* jiffies of the last streams stop */

	/* PCM stream state, protected by lock. */
	spinlock_t lock;
	struct eie_play_urb play[PLAY_URBS];
	struct snd_pcm_substream *play_ss;
	bool play_running;
	unsigned int play_pos;
	unsigned int play_period_acc;
	unsigned int play_inflight;
	unsigned int play_frac;		/* rate * 5 ms remainder, in 1/1000 */
	atomic_t sync_pending;		/* clock-reported frames since last fill */
	atomic_t sync_pending_reports;	/* number of reports in sync_pending */
	u64 balance_sent;		/* feedback_mode 2 */
	u64 balance_synced;
	s64 balance_target;
	s64 balance_warmup_sum;
	s64 balance_err_q16;		/* low-passed queue error, Q16 frames */
	s64 balance_acc_q16;		/* fractional frame carry, Q16 */
	s64 balance_int_sum;		/* sum of filtered errors, Q16 frames */
	unsigned int balance_warmup;
	s64 sim_acc;			/* sim_drift_ppm carry, frames * 1e6 */
	u64 seed_frames;		/* clock-reported frames in warmup window */
	u64 seed_reports;		/* clock reports in warmup window */
	int seed_ppm;			/* device clock vs USB clock at start */

	struct urb *sync[SYNC_URBS];

	struct urb *cap[CAP_URBS];
	struct snd_pcm_substream *cap_ss;
	bool cap_running;
	unsigned int cap_pos;
	unsigned int cap_period_acc;
	u8 cap_partial[CAP_BYTES_PER_FRAME];
	unsigned int cap_partial_len;

	/* MIDI, protected by midi_lock. */
	spinlock_t midi_lock;
	struct urb *midi_in[MIDI_IN_URBS];
	struct snd_rawmidi_substream *midi_in_ss;
	bool midi_in_triggered;
	unsigned long midi_in_ready;	/* jiffies; earlier input is discarded */
	atomic_t midi_in_errors_in_row;
	struct urb *midi_out;
	struct snd_rawmidi_substream *midi_out_ss;
	bool midi_out_triggered;
	bool midi_out_busy;
	bool midi_out_hold;	/* held across a stream restart */
	unsigned int midi_out_len;
	ktime_t midi_out_last;		/* submit time of the last packet */
	struct hrtimer midi_timer;
	wait_queue_head_t midi_out_wait;

	struct eie_stats stats;
};

static const struct snd_pcm_hardware eie_play_hw = {
	.info = SNDRV_PCM_INFO_MMAP | SNDRV_PCM_INFO_MMAP_VALID |
		SNDRV_PCM_INFO_INTERLEAVED | SNDRV_PCM_INFO_BLOCK_TRANSFER |
		SNDRV_PCM_INFO_BATCH | SNDRV_PCM_INFO_PAUSE,
	.formats = SNDRV_PCM_FMTBIT_S24_3LE,
	.rates = SNDRV_PCM_RATE_44100 | SNDRV_PCM_RATE_48000 |
		 SNDRV_PCM_RATE_88200 | SNDRV_PCM_RATE_96000,
	.rate_min = 44100,
	.rate_max = 96000,
	.channels_min = CHANNELS,
	.channels_max = CHANNELS,
	.buffer_bytes_max = 1024 * 1024,
	.period_bytes_min = 32 * PLAY_BYTES_PER_FRAME,
	.period_bytes_max = 512 * 1024,
	.periods_min = 2,
	.periods_max = 1024,
};

static const struct snd_pcm_hardware eie_cap_hw = {
	.info = SNDRV_PCM_INFO_MMAP | SNDRV_PCM_INFO_MMAP_VALID |
		SNDRV_PCM_INFO_INTERLEAVED | SNDRV_PCM_INFO_BLOCK_TRANSFER |
		SNDRV_PCM_INFO_BATCH | SNDRV_PCM_INFO_PAUSE,
	.formats = SNDRV_PCM_FMTBIT_S32_LE | SNDRV_PCM_FMTBIT_S24_3LE,
	.rates = SNDRV_PCM_RATE_44100 | SNDRV_PCM_RATE_48000 |
		 SNDRV_PCM_RATE_88200 | SNDRV_PCM_RATE_96000,
	.rate_min = 44100,
	.rate_max = 96000,
	.channels_min = CHANNELS,
	.channels_max = CHANNELS,
	.buffer_bytes_max = 2 * 1024 * 1024,
	.period_bytes_min = 32 * 16,
	.period_bytes_max = 1024 * 1024,
	.periods_min = 2,
	.periods_max = 1024,
};

static bool eie_urb_killed(int status)
{
	return status == -ENOENT || status == -ECONNRESET ||
	       status == -ESHUTDOWN || status == -ENODEV;
}

/* ------------------------------------------------------------------ */
/* Device configuration                                                */

struct eie_ctrl {
	u8 type;
	u8 request;
	u16 value;
	u16 index;
	u16 length;
	bool rate_payload;
};

/* Same order and content as the macOS project's rate configuration. */
static const struct eie_ctrl eie_reset_seq[] = {
	{ 0xc0, 86, 0x0000, 0, 3, false },
	{ 0xc0, 86, 0x0000, 0, 5, false },
	{ 0xc0, 73, 0x0000, 0, 1, false },
	{ 0xa2, 129, 0x0100, 0, 3, false },
	{ 0x22, 1, 0x0100, 134, 3, true },
	{ 0x22, 1, 0x0100, 2, 3, true },
	{ 0x22, 1, 0x0100, 134, 3, true },
	{ 0xa2, 129, 0x0100, 134, 3, false },
	{ 0xc0, 73, 0x0000, 0, 1, false },	/* input configuration readback */
	{ 0x40, 73, 0x0030, 0, 0, false },	/* value = readback | 0x30 */
};

/*
 * Control requests the firmware (1.04) is known to handle. Everything else
 * is refused here, because on this device an unknown request is not just
 * stalled:
 *  - after a standard GET_STATUS the device stops answering until it is
 *    switched off and on, and a bus reset does not help (measured);
 *    according to firmware analysis SET_FEATURE and GET_INTERFACE end the
 *    same way (not tried);
 *  - vendor request 0x55 OUT is how AKAI's updater rewrites the firmware,
 *    and according to firmware analysis an unknown vendor request resets
 *    the device (not tried).
 * This guards only this driver's own requests: the USB core and usbfs
 * users can still send them (see "System sleep" below).
 */
static bool eie_ctrl_allowed(u8 type, u8 request, u16 value, u16 index)
{
	switch (type & USB_TYPE_MASK) {
	case USB_TYPE_VENDOR:
		if ((type & USB_RECIP_MASK) != USB_RECIP_DEVICE)
			return false;
		if (request == 0x41 || request == 0x44 || request == 0x49)
			return true;
		/* 0x56: version readback, IN only; the read is harmless. */
		return request == 0x56 && (type & USB_DIR_IN);
	case USB_TYPE_CLASS:
		/* UAC2 sampling-frequency SET_CUR / GET_CUR. */
		return request == 0x01 || request == 0x81;
	case USB_TYPE_STANDARD:
		return type == (USB_DIR_OUT | USB_RECIP_INTERFACE) &&
		       request == USB_REQ_SET_INTERFACE && value <= 1 &&
		       index <= 1;
	default:
		return false;
	}
}

static int eie_ctrl_msg(struct eie *eie, u8 type, u8 request, u16 value,
			u16 index, void *data, u16 size)
{
	struct usb_device *udev = eie->udev;

	if (!eie_ctrl_allowed(type, request, value, index)) {
		dev_err(&eie->intf0->dev,
			"refused control request %02x %02x %04x %04x: not known to be handled by the device\n",
			type, request, value, index);
		return -EPERM;
	}
	return usb_control_msg(udev,
			       (type & USB_DIR_IN) ? usb_rcvctrlpipe(udev, 0)
						   : usb_sndctrlpipe(udev, 0),
			       request, type, value, index, size ? data : NULL,
			       size, 1000);
}

/*
 * SET_INTERFACE for interface 1. usb_set_interface() also resets the
 * host's data toggles for the interface's endpoints; the firmware resets
 * its own only on a bus reset. After an odd number of capture packets
 * since the last bus reset the two disagree, and the host drops the first
 * 512-byte packet (8 frames) of the next start as a repeat. Measured with
 * tools/eie-toggle-probe: 15 losses in 40 starts with the host call, each
 * one predicted by the device's packet parity, and none in 40 starts with
 * the plain request; clock reports were complete either way. raw_setintf
 * (the default) sends the request alone. Probe still uses the host call:
 * right after the port reset both sides are at DATA0.
 */
static int eie_select_alt1(struct eie *eie, int ifnum)
{
	if (ifnum == 1 && READ_ONCE(raw_setintf))
		return eie_ctrl_msg(eie, USB_DIR_OUT | USB_RECIP_INTERFACE,
				    USB_REQ_SET_INTERFACE, 1, 1, NULL, 0);
	return usb_set_interface(eie->udev, ifnum, 1);
}

static bool eie_rate_supported(unsigned int rate)
{
	return rate == 44100 || rate == 48000 || rate == 88200 || rate == 96000;
}

static int eie_configure_rate(struct eie *eie, unsigned int rate)
{
	struct device *dev = &eie->intf0->dev;
	u8 input_config = 0;
	bool have_input_config = false;
	u8 *buf;
	int i, ret = 0;

	if (!eie_rate_supported(rate))
		return -EINVAL;

	buf = kzalloc(8, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	/*
	 * Without SET_INTERFACE on interface 1 before this sequence, the
	 * clock endpoint 0x81 returns empty packets after the first few ms
	 * of every start except the first. Interface 0 carries the MIDI pipes
	 * and is left alone by default (see "MIDI data toggles").
	 */
	if (reselect_alt >= 2) {
		ret = eie_select_alt1(eie, 0);
		if (ret)
			goto out;
	}
	if (reselect_alt >= 1) {
		ret = eie_select_alt1(eie, 1);
		if (ret)
			goto out;
	}

	for (i = 0; i < ARRAY_SIZE(eie_reset_seq); i++) {
		const struct eie_ctrl *c = &eie_reset_seq[i];
		u16 value = c->value;
		bool in = c->type & USB_DIR_IN;

		/* The official driver lets the device settle here. */
		if (i == 8)
			msleep(50);
		if (i == 9) {
			if (!have_input_config) {
				ret = -EIO;
				goto out;
			}
			value = input_config | 0x30;
		}
		memset(buf, 0, 8);
		if (c->rate_payload) {
			buf[0] = rate & 0xff;
			buf[1] = (rate >> 8) & 0xff;
			buf[2] = (rate >> 16) & 0xff;
		}
		ret = eie_ctrl_msg(eie, c->type, c->request, value, c->index,
				   buf, c->length);
		if (ret < 0)
			goto out;
		if (!in && ret != c->length) {
			ret = -EIO;
			goto out;
		}
		/*
		 * The firmware sometimes stores a wrong rate from SET_CUR:
		 * 0x27ff80 in 3-5 of 100 starts, only the first byte right.
		 * The device then runs at 44.1 kHz while the host plays
		 * 48 kHz. GET_CUR shows the stored value; start again.
		 */
		if (i == 7) {
			u32 stored = ret == 3 ? buf[0] | buf[1] << 8 | buf[2] << 16 : 0;

			if (stored != rate) {
				atomic64_inc(&eie->stats.rate_not_stored);
				dev_warn(dev, "device stored rate %u instead of %u; configuring again\n",
					 stored, rate);
				ret = -EAGAIN;
				goto out;
			}
		}
		if (i == 8 && ret == 1) {
			input_config = buf[0];
			have_input_config = true;
		}
	}
	ret = 0;
	eie->rate = rate;
	dev_info(dev, "configured for %u Hz (input config 0x%02x)\n",
		 rate, input_config);
out:
	if (ret < 0) {
		if (ret != -EAGAIN)
			dev_err(dev, "rate configuration step %d failed: %d\n", i, ret);
		eie->rate = 0;
	}
	kfree(buf);
	return ret;
}

/* ------------------------------------------------------------------ */
/* Playback and clock                                                  */

/* Integral gain divisor: P time constant 200 URBs times integral time 800. */
#define EIE_INT_DIV (200 * 800)

/*
 * Start the integral term at the device clock's measured offset instead of
 * zero. The clock reports count device frames per USB millisecond, so their
 * sum over the warm-up window (~320 reports) against the nominal count gives
 * the offset on any host to within about +-65 ppm; the loop then only has to
 * learn that residue, which keeps the start-up error well inside the
 * firmware's +-8-frame ring window. sim_drift_ppm is subtracted because a
 * real host clock offset would have shown in the reports. Called with
 * eie->lock held.
 */
static void eie_seed_integral(struct eie *eie)
{
	s64 expected, ppm, per_urb_q16;

	if (!eie->seed_reports || !eie->rate)
		return;
	expected = (s64)eie->seed_reports * eie->rate;		/* frames * 1000 */
	ppm = ((s64)eie->seed_frames * 1000 - expected) * 1000000 / expected;
	ppm -= clamp(READ_ONCE(sim_drift_ppm), -2000, 2000);
	ppm = clamp_t(s64, ppm, -2000, 2000);
	eie->seed_ppm = ppm;
	/* frames per URB, Q16: ppm * (rate * 5 / 1000) * 65536 / 1e6 */
	per_urb_q16 = ppm * eie->rate * 5 / 1000 * 65536 / 1000000;
	eie->balance_int_sum = per_urb_q16 * EIE_INT_DIV;
}

/* Frames for the next 5-ms URB; called with eie->lock held. */
static unsigned int eie_next_play_frames(struct eie *eie)
{
	unsigned int nominal, frames, reported, nreports;

	eie->play_frac += eie->rate * 5;
	nominal = eie->play_frac / 1000;
	eie->play_frac %= 1000;
	frames = nominal;

	reported = atomic_xchg(&eie->sync_pending, 0);
	nreports = atomic_xchg(&eie->sync_pending_reports, 0);

	switch (READ_ONCE(feedback_mode)) {
	case 1:
		if (reported && reported + 1 >= nominal && reported <= nominal + 1)
			frames = reported;
		break;
	case 2: {
		/*
		 * The device's audio clock differs from the USB frame clock by
		 * tens of ppm (47998 frames/s measured at 48 kHz), and sending
		 * the nominal count makes the device drop a few samples every
		 * few seconds. Keep the frames queued in the device (sent minus
		 * clock-reported) at their start-up level with a PI loop: the
		 * error is low-passed (~160 ms) to remove the 1-ms report
		 * granularity, and the correction is applied in fractions of a
		 * frame, so no URB differs from nominal by more than one.
		 *
		 * The integral term is required, not a refinement: firmware
		 * 1.04 keeps only a 32-frame ring (64 at 88.2/96 kHz) and
		 * re-centres it, dropping or repeating >= 8 (16) frames, when
		 * its fill level is off by 8 (16) frames at a 2.048-s check.
		 * A proportional loop alone settles 200 frames per frame/URB
		 * of drift away from the target, i.e. ~0.05 frame per ppm at
		 * 48 kHz, which reaches that limit at ~150 ppm.
		 */
		s64 queued, err, adj, whole;

		eie->balance_synced += reported;
		queued = (s64)(eie->balance_sent - eie->balance_synced);
		if (eie->balance_warmup < 64 + 32) {
			/* ~160 ms to settle, then average ~320 ms. */
			if (++eie->balance_warmup > 32)
				eie->balance_warmup_sum += queued;
			if (eie->balance_warmup > 32) {
				eie->seed_frames += reported;
				eie->seed_reports += nreports;
			}
			if (eie->balance_warmup == 64 + 32)
				eie->balance_target = eie->balance_warmup_sum / 64;
			if (eie->balance_warmup == 64 + 32)
				eie_seed_integral(eie);
			break;
		}
		err = queued - eie->balance_target;
		/* Only at reports: without them the error only grows. */
		if (reported) {
			eie->qerr_at_report = err;
			eie->run_qerr_min = min(eie->run_qerr_min, err);
			eie->run_qerr_max = max(eie->run_qerr_max, err);
		}
		eie->balance_err_q16 += ((err << 16) - eie->balance_err_q16) / 32;
		/*
		 * P: 1 frame/URB per 200 frames of error (~1 s time constant).
		 * I: integral time ~4 s (800 URBs); limited to 0.5 frame/URB,
		 * about 2000 ppm at 48 kHz, far beyond USB's +-500 ppm.
		 */
		eie->balance_int_sum -= eie->balance_err_q16;
		eie->balance_int_sum = clamp_t(s64, eie->balance_int_sum,
					       -(s64)EIE_INT_DIV << 15,
					       (s64)EIE_INT_DIV << 15);
		adj = -eie->balance_err_q16 / 200 +
		      eie->balance_int_sum / EIE_INT_DIV;
		adj = clamp_t(s64, adj, -(1 << 16), 1 << 16);
		eie->balance_acc_q16 += adj;
		whole = eie->balance_acc_q16 / (1 << 16);
		eie->balance_acc_q16 -= whole * (1 << 16);
		frames = nominal + whole;
		break;
	}
	default:
		break;
	}
	if (feedback_mode == 2) {
		int ppm = clamp(READ_ONCE(sim_drift_ppm), -2000, 2000);
		s64 whole;

		eie->sim_acc += (s64)eie->rate * 5 / 1000 * ppm;
		whole = eie->sim_acc / 1000000;
		eie->sim_acc -= whole * 1000000;
		frames += whole;
	}
	if (frames > nominal)
		atomic64_inc(&eie->stats.fb_plus);
	else if (frames < nominal)
		atomic64_inc(&eie->stats.fb_minus);
	eie->balance_sent += frames;
	return frames;
}

/*
 * Fills one playback URB; called with eie->lock held. Returns true when a
 * period boundary was crossed.
 */
static bool eie_fill_play_urb(struct eie *eie, struct eie_play_urb *pu)
{
	struct urb *urb = pu->urb;
	unsigned int frames = eie_next_play_frames(eie);
	unsigned int bytes = frames * PLAY_BYTES_PER_FRAME;
	unsigned int filled = 0;
	bool elapsed = false;
	int i;

	if (bytes > urb->transfer_buffer_length) {
		frames = urb->transfer_buffer_length / PLAY_BYTES_PER_FRAME;
		bytes = frames * PLAY_BYTES_PER_FRAME;
	}

	if (eie->play_running && eie->play_ss) {
		struct snd_pcm_runtime *rt = eie->play_ss->runtime;
		unsigned int first = min_t(unsigned int, frames,
					   rt->buffer_size - eie->play_pos);
		u8 *src = rt->dma_area + eie->play_pos * PLAY_BYTES_PER_FRAME;

		memcpy(urb->transfer_buffer, src, first * PLAY_BYTES_PER_FRAME);
		if (first < frames)
			memcpy(urb->transfer_buffer + first * PLAY_BYTES_PER_FRAME,
			       rt->dma_area,
			       (frames - first) * PLAY_BYTES_PER_FRAME);
		eie->play_pos = (eie->play_pos + frames) % rt->buffer_size;
		eie->play_inflight += frames;
		eie->play_period_acc += frames;
		if (eie->play_period_acc >= rt->period_size) {
			eie->play_period_acc %= rt->period_size;
			elapsed = true;
		}
		pu->audible = true;
	} else {
		memset(urb->transfer_buffer, 0, bytes);
		pu->audible = false;
	}
	pu->frames = frames;

	for (i = 0; i < PLAY_PACKETS; i++) {
		unsigned int len = frames * (i + 1) / PLAY_PACKETS - filled;

		urb->iso_frame_desc[i].offset = filled * PLAY_BYTES_PER_FRAME;
		urb->iso_frame_desc[i].length = len * PLAY_BYTES_PER_FRAME;
		filled += len;
	}
	urb->number_of_packets = PLAY_PACKETS;
	urb->transfer_buffer_length = PLAY_PACKETS * eie->play_maxp;
	atomic64_add(frames, &eie->stats.play_frames_sent);
	return elapsed;
}

static void eie_atomic64_max(atomic64_t *v, s64 x)
{
	s64 old = atomic64_read(v);

	while (x > old) {
		s64 prev = atomic64_cmpxchg(v, old, x);

		if (prev == old)
			break;
		old = prev;
	}
}

/*
 * Time since the previous completion of the same kind, counted only once
 * the start has completed. Completions for one endpoint come one at a time.
 */
static u32 eie_completion_gap(struct eie *eie, u64 *last)
{
	u64 now = ktime_get_ns(), prev = *last;

	*last = now;
	if (!prev || !READ_ONCE(eie->started_ns))
		return 0;
	return min_t(u64, (now - prev) / 1000, U32_MAX);
}

static void eie_play_complete(struct urb *urb)
{
	struct eie_play_urb *pu = urb->context;
	struct eie *eie = pu->eie;
	struct snd_pcm_substream *elapsed_ss = NULL;
	struct snd_pcm_substream *xrun_ss = NULL;
	unsigned long flags;
	int err;

	if (eie_urb_killed(urb->status) || !READ_ONCE(eie->streams_running))
		return;
	if (urb->status)
		atomic64_inc(&eie->stats.play_errors);
	atomic64_inc(&eie->stats.play_urbs);
	{
		u32 gap = eie_completion_gap(eie, &eie->play_last_ns);
		int i;

		if (gap > eie->run_play_gap_max_us)
			eie->run_play_gap_max_us = gap;
		eie_atomic64_max(&eie->stats.play_gap_max_us, gap);
		if (gap > 10000)
			atomic64_inc(&eie->stats.play_gaps_10ms);
		if (gap > 15000)
			atomic64_inc(&eie->stats.play_gaps_15ms);
		if (gap > 20000)
			atomic64_inc(&eie->stats.play_gaps_20ms);
		for (i = 0; i < urb->number_of_packets; i++) {
			if (urb->iso_frame_desc[i].status) {
				atomic64_inc(&eie->stats.play_pkt_errors);
				atomic_set(&eie->stats.last_play_pkt_status,
					   urb->iso_frame_desc[i].status);
			}
		}
	}
	if (atomic_inc_return(&eie->play_completions) <= 2)
		wake_up(&eie->flow_wait);

	spin_lock_irqsave(&eie->lock, flags);
	if (pu->audible)
		eie->play_inflight -= min(eie->play_inflight, pu->frames);
	if (eie_fill_play_urb(eie, pu))
		elapsed_ss = eie->play_ss;
	spin_unlock_irqrestore(&eie->lock, flags);

	err = usb_submit_urb(urb, GFP_ATOMIC);
	if (err) {
		/* -ENODEV: unplugged; disconnect handles it. */
		if (err != -ENODEV)
			dev_err_ratelimited(&eie->intf0->dev,
					    "cannot resubmit playback URB: %d\n", err);
		spin_lock_irqsave(&eie->lock, flags);
		if (eie->play_running)
			xrun_ss = eie->play_ss;
		spin_unlock_irqrestore(&eie->lock, flags);
	}
	if (elapsed_ss)
		snd_pcm_period_elapsed(elapsed_ss);
	if (xrun_ss) {
		atomic64_inc(&eie->stats.xruns);
		snd_pcm_stop_xrun(xrun_ss);
	}
}

static void eie_sync_complete(struct urb *urb)
{
	struct eie *eie = urb->context;
	unsigned int bound = (eie->rate * 50 + 47999) / 48000;
	int i, err;

	if (eie_urb_killed(urb->status) || !READ_ONCE(eie->streams_running))
		return;
	atomic64_inc(&eie->stats.sync_urbs);
	if (urb->status) {
		atomic64_inc(&eie->stats.sync_urb_errors);
		atomic_set(&eie->stats.last_sync_urb_status, urb->status);
	}
	if (atomic_inc_return(&eie->sync_completions) <= 2)
		wake_up(&eie->flow_wait);
	{
		u32 gap = eie_completion_gap(eie, &eie->sync_last_ns);

		if (gap > eie->run_sync_gap_max_us)
			eie->run_sync_gap_max_us = gap;
		eie_atomic64_max(&eie->stats.sync_gap_max_us, gap);
	}

	for (i = 0; i < urb->number_of_packets; i++) {
		struct usb_iso_packet_descriptor *d = &urb->iso_frame_desc[i];
		u8 v;

		if (d->status) {
			atomic64_inc(&eie->stats.sync_pkt_errors);
			atomic_set(&eie->stats.last_sync_status, d->status);
			continue;
		}
		if (!d->actual_length || READ_ONCE(sim_stall)) {
			atomic64_inc(&eie->stats.sync_pkt_empty);
			/*
			 * Once running, the device sends a report every
			 * millisecond. A run of empty ones means it has
			 * stopped: capture and MIDI stop with it.
			 */
			if (atomic_inc_return(&eie->sync_empty_run) ==
			    STALL_EMPTY_REPORTS && READ_ONCE(eie->engine_running))
				schedule_work(&eie->stall_work);
			continue;
		}
		atomic_set(&eie->sync_empty_run, 0);
		WRITE_ONCE(eie->last_report_ns, ktime_get_ns());
		v = ((u8 *)urb->transfer_buffer)[d->offset];
		atomic_set(&eie->stats.last_sync_value, v);
		if (v > 0 && v < bound) {
			atomic_add(v, &eie->sync_pending);
			atomic_inc(&eie->sync_pending_reports);
			if (atomic_inc_return(&eie->sync_good) == START_CLOCK_REPORTS)
				wake_up(&eie->flow_wait);
			atomic64_inc(&eie->stats.sync_reports);
			atomic64_add(v, &eie->stats.sync_frames);
		} else {
			atomic64_inc(&eie->stats.sync_rejected);
		}
	}

	err = usb_submit_urb(urb, GFP_ATOMIC);
	if (err && err != -ENODEV)
		dev_err_ratelimited(&eie->intf0->dev,
				    "cannot resubmit clock URB: %d\n", err);
}

/* ------------------------------------------------------------------ */
/* Capture                                                             */

static void eie_decode_frame(const u8 *f, s32 out[CHANNELS])
{
	u32 c1 = 0, c2 = 0, c3 = 0, c4 = 0;
	int j;

	/*
	 * Each channel is sent MSB first, one bit per byte: bytes 0..23 carry
	 * channel 1 (bit 0) and channel 3 (bit 1), bytes 32..55 channels 2
	 * and 4. The remaining bytes are not audio.
	 */
	for (j = 0; j < 24; j++) {
		c1 = (c1 << 1) | (f[j] & 1);
		c3 = (c3 << 1) | ((f[j] >> 1) & 1);
		c2 = (c2 << 1) | (f[32 + j] & 1);
		c4 = (c4 << 1) | ((f[32 + j] >> 1) & 1);
	}
	out[0] = sign_extend32(c1, 23);
	out[1] = sign_extend32(c2, 23);
	out[2] = sign_extend32(c3, 23);
	out[3] = sign_extend32(c4, 23);
}

/* Called with eie->lock held and cap_running. Returns true at a period. */
static bool eie_capture_frame(struct eie *eie, const u8 *f)
{
	struct snd_pcm_runtime *rt = eie->cap_ss->runtime;
	unsigned int fb = frames_to_bytes(rt, 1);
	u8 *dst = rt->dma_area + eie->cap_pos * fb;
	s32 s[CHANNELS];
	int c;

	eie_decode_frame(f, s);
	if (rt->format == SNDRV_PCM_FORMAT_S32_LE) {
		__le32 *d32 = (__le32 *)dst;

		for (c = 0; c < CHANNELS; c++)
			d32[c] = cpu_to_le32((u32)s[c] << 8);
	} else {
		for (c = 0; c < CHANNELS; c++) {
			dst[c * 3 + 0] = s[c] & 0xff;
			dst[c * 3 + 1] = (s[c] >> 8) & 0xff;
			dst[c * 3 + 2] = (s[c] >> 16) & 0xff;
		}
	}
	eie->cap_pos = (eie->cap_pos + 1) % rt->buffer_size;
	if (++eie->cap_period_acc >= rt->period_size) {
		eie->cap_period_acc = 0;
		return true;
	}
	return false;
}

static void eie_cap_complete(struct urb *urb)
{
	struct eie *eie = urb->context;
	struct snd_pcm_substream *elapsed_ss = NULL;
	const u8 *p = urb->transfer_buffer;
	unsigned int len = urb->actual_length;
	unsigned long flags;
	unsigned int delivered = 0;
	int err;

	if (eie_urb_killed(urb->status) || !READ_ONCE(eie->streams_running))
		return;
	atomic64_inc(&eie->stats.cap_urbs);
	if (urb->status) {
		atomic64_inc(&eie->stats.cap_errors);
		len = 0;
	}
	atomic64_add(len, &eie->stats.cap_bytes);

	spin_lock_irqsave(&eie->lock, flags);
	while (len) {
		const u8 *frame;

		if (eie->cap_partial_len || len < CAP_BYTES_PER_FRAME) {
			unsigned int n = min(len, CAP_BYTES_PER_FRAME -
					     eie->cap_partial_len);

			memcpy(eie->cap_partial + eie->cap_partial_len, p, n);
			eie->cap_partial_len += n;
			p += n;
			len -= n;
			if (eie->cap_partial_len < CAP_BYTES_PER_FRAME)
				break;
			eie->cap_partial_len = 0;
			frame = eie->cap_partial;
		} else {
			frame = p;
			p += CAP_BYTES_PER_FRAME;
			len -= CAP_BYTES_PER_FRAME;
		}
		if (eie->cap_running && eie->cap_ss) {
			delivered++;
			if (eie_capture_frame(eie, frame))
				elapsed_ss = eie->cap_ss;
		}
	}
	spin_unlock_irqrestore(&eie->lock, flags);
	atomic64_add(delivered, &eie->stats.cap_frames_delivered);

	err = usb_submit_urb(urb, GFP_ATOMIC);
	if (err && err != -ENODEV)
		dev_err_ratelimited(&eie->intf0->dev,
				    "cannot resubmit capture URB: %d\n", err);
	if (elapsed_ss)
		snd_pcm_period_elapsed(elapsed_ss);
}

/* ------------------------------------------------------------------ */
/* Engine                                                              */

static void eie_midi_in_start(struct eie *eie);

static void eie_streams_stop(struct eie *eie)
{
	int i;

	WRITE_ONCE(eie->streams_running, false);
	for (i = 0; i < PLAY_URBS; i++)
		usb_kill_urb(eie->play[i].urb);
	for (i = 0; i < SYNC_URBS; i++)
		usb_kill_urb(eie->sync[i]);
	for (i = 0; i < CAP_URBS; i++)
		usb_kill_urb(eie->cap[i]);
	eie->cap_urbs_running = false;
	eie->engine_running = false;
	eie->stopped_at = jiffies;
}

static int eie_streams_start_once(struct eie *eie, unsigned int rate)
{
	struct device *dev = &eie->intf0->dev;
	unsigned long flags;
	int i, err;
	long left;

	if (eie->disconnected)
		return -ENODEV;
	/* A start right after a stop leaves the device without a clock. */
	if (eie->stopped_at &&
	    time_before(jiffies, eie->stopped_at + msecs_to_jiffies(STOP_GAP_MS)))
		msleep(jiffies_to_msecs(eie->stopped_at +
					msecs_to_jiffies(STOP_GAP_MS) - jiffies));
	err = eie_configure_rate(eie, rate);
	if (err)
		return err;

	spin_lock_irqsave(&eie->lock, flags);
	eie->play_frac = 0;
	eie->play_inflight = 0;
	eie->balance_sent = 0;
	eie->balance_synced = 0;
	eie->balance_target = 0;
	eie->balance_warmup = 0;
	eie->balance_warmup_sum = 0;
	eie->balance_err_q16 = 0;
	eie->balance_acc_q16 = 0;
	eie->balance_int_sum = 0;
	eie->sim_acc = 0;
	eie->seed_frames = 0;
	eie->seed_reports = 0;
	eie->seed_ppm = 0;
	eie->cap_partial_len = 0;
	atomic_set(&eie->sync_pending, 0);
	atomic_set(&eie->sync_pending_reports, 0);
	atomic_set(&eie->play_completions, 0);
	atomic_set(&eie->sync_completions, 0);
	atomic_set(&eie->sync_good, 0);
	atomic_set(&eie->sync_empty_run, 0);
	eie->started_ns = 0;
	eie->play_last_ns = 0;
	eie->sync_last_ns = 0;
	eie->last_report_ns = 0;
	eie->run_play_gap_max_us = 0;
	eie->run_sync_gap_max_us = 0;
	eie->qerr_at_report = 0;
	eie->run_qerr_min = 0;
	eie->run_qerr_max = 0;
	eie->play_nurbs = clamp(READ_ONCE(play_queue), 2U, (unsigned int)PLAY_URBS);
	for (i = 0; i < eie->play_nurbs; i++)
		eie_fill_play_urb(eie, &eie->play[i]);
	spin_unlock_irqrestore(&eie->lock, flags);

	WRITE_ONCE(eie->streams_running, true);
	for (i = 0; i < SYNC_URBS; i++) {
		err = usb_submit_urb(eie->sync[i], GFP_KERNEL);
		if (err)
			goto fail;
	}
	for (i = 0; i < eie->play_nurbs; i++) {
		err = usb_submit_urb(eie->play[i].urb, GFP_KERNEL);
		if (err)
			goto fail;
	}

	/*
	 * Started means real clock reports, not just completions: after a
	 * quick stop/start the device can return only empty clock packets,
	 * and then it also holds back MIDI input. A later attempt recovers.
	 */
	left = wait_event_timeout(eie->flow_wait,
				  eie->disconnected ||
				  (atomic_read(&eie->play_completions) >= 2 &&
				   atomic_read(&eie->sync_good) >= START_CLOCK_REPORTS),
				  msecs_to_jiffies(300));
	if (eie->disconnected) {
		err = -ENODEV;
		goto fail;
	}
	if (!left) {
		dev_warn(dev, "no device clock after start (playback %d, clock %d completions, %d reports)\n",
			 atomic_read(&eie->play_completions),
			 atomic_read(&eie->sync_completions),
			 atomic_read(&eie->sync_good));
		err = -EAGAIN;
		goto fail;
	}

	WRITE_ONCE(eie->started_ns, ktime_get_ns());
	eie->engine_running = true;
	/*
	 * MIDI the device held while the streams were stopped arrives during
	 * the start-up wait above and is not delivered. The port opens only
	 * after this returns, so no reply to the caller's own output is lost.
	 */
	WRITE_ONCE(eie->midi_in_ready, jiffies);
	eie_midi_in_start(eie);
	dev_dbg(dev, "USB streams running at %u Hz\n", rate);
	return 0;

fail:
	if (err != -EAGAIN)
		dev_err(dev, "cannot start USB streams: %d\n", err);
	eie_streams_stop(eie);
	return err;
}

static int eie_streams_start(struct eie *eie, unsigned int rate)
{
	int attempt, err = -EIO;

	for (attempt = 0; attempt < START_ATTEMPTS; attempt++) {
		if (attempt) {
			atomic64_inc(&eie->stats.start_retries);
			msleep(200 * attempt);
		}
		err = eie_streams_start_once(eie, rate);
		if (err != -EAGAIN)
			break;
	}
	if (err)
		dev_err(&eie->intf0->dev, "cannot start USB streams: %d\n", err);
	return err;
}

/* All engine helpers below are called with engine_mutex held. */

static int eie_engine_get(struct eie *eie)
{
	int err;

	if (eie->disconnected)
		return -ENODEV;
	/* A pending idle stop is moot; if it already runs it waits for us. */
	cancel_delayed_work(&eie->idle_stop);
	if (!eie->engine_running) {
		err = eie_streams_start(eie, eie->rate ? eie->rate : 48000);
		if (err)
			return err;
	}
	eie->engine_users++;
	return 0;
}

static void eie_engine_put(struct eie *eie)
{
	if (WARN_ON(!eie->engine_users))
		return;
	/*
	 * Stopping is deferred: an immediate restart is what leaves the
	 * device without a clock, and clients often close and reopen.
	 */
	if (--eie->engine_users == 0 && eie->engine_running && !always_on &&
	    !eie->disconnected)
		schedule_delayed_work(&eie->idle_stop,
				      msecs_to_jiffies(READ_ONCE(idle_stop_ms)));
}

static void eie_idle_stop_work(struct work_struct *work)
{
	struct eie *eie = container_of(to_delayed_work(work), struct eie,
				       idle_stop);

	mutex_lock(&eie->engine_mutex);
	if (!eie->engine_users && eie->engine_running && !eie->disconnected)
		eie_streams_stop(eie);
	mutex_unlock(&eie->engine_mutex);
}

#define MIDI_DRAIN_MS	10

/*
 * engine_mutex held. The firmware handles MIDI only while the streams run,
 * and a stream start empties its MIDI transmit queue: bytes still queued
 * there when the streams stopped were lost (4-5 bytes at every rate change
 * while MIDI was flowing, measured). Before a planned stop, hold new
 * output and let the device send what it has, with the streams still
 * running so that looped-back input comes in as well.
 */
static void eie_midi_out_hold(struct eie *eie)
{
	unsigned long flags;
	bool open;

	spin_lock_irqsave(&eie->midi_lock, flags);
	open = eie->midi_out_ss;
	eie->midi_out_hold = true;
	spin_unlock_irqrestore(&eie->midi_lock, flags);
	if (!open)
		return;
	wait_event_timeout(eie->midi_out_wait, !READ_ONCE(eie->midi_out_busy),
			   msecs_to_jiffies(100));
	msleep(MIDI_DRAIN_MS);
}

static void eie_midi_out_release(struct eie *eie)
{
	unsigned long flags;

	spin_lock_irqsave(&eie->midi_lock, flags);
	eie->midi_out_hold = false;
	spin_unlock_irqrestore(&eie->midi_lock, flags);
	if (READ_ONCE(eie->midi_out_triggered))
		hrtimer_start(&eie->midi_timer, 0, HRTIMER_MODE_REL_SOFT);
}

static int eie_engine_restart(struct eie *eie, unsigned int rate)
{
	bool want_cap = eie->cap_urbs_running;
	int err;

	if (eie->engine_running) {
		eie_midi_out_hold(eie);
		eie_streams_stop(eie);
	}
	err = eie_streams_start(eie, rate);
	eie_midi_out_release(eie);
	if (err)
		return err;
	if (want_cap) {
		int i;

		for (i = 0; i < CAP_URBS; i++) {
			err = usb_submit_urb(eie->cap[i], GFP_KERNEL);
			if (err)
				return err;
		}
		eie->cap_urbs_running = true;
	}
	return 0;
}

static int eie_engine_set_rate(struct eie *eie, unsigned int rate)
{
	if (eie->engine_running && eie->rate == rate)
		return 0;
	return eie_engine_restart(eie, rate);
}

/*
 * Once, under load, the device stopped sending clock reports 0.9 s after
 * a start and stayed silent: no capture, no MIDI, until the next start,
 * which worked (measured). Restart the streams, then tell running PCMs
 * about the gap so that applications resynchronise.
 */
static void eie_stall_work(struct work_struct *work)
{
	struct eie *eie = container_of(work, struct eie, stall_work);
	struct snd_pcm_substream *ss[2];
	unsigned long flags;
	s64 qerr, qmin, qmax;
	u64 started, last;
	int i, err;

	mutex_lock(&eie->engine_mutex);
	if (eie->disconnected || !eie->engine_running ||
	    atomic_read(&eie->sync_empty_run) < STALL_EMPTY_REPORTS) {
		mutex_unlock(&eie->engine_mutex);
		return;
	}
	atomic64_inc(&eie->stats.stalls);
	WRITE_ONCE(sim_stall, false);
	spin_lock_irqsave(&eie->lock, flags);
	qerr = eie->qerr_at_report;
	qmin = eie->run_qerr_min;
	qmax = eie->run_qerr_max;
	spin_unlock_irqrestore(&eie->lock, flags);
	started = READ_ONCE(eie->started_ns);
	last = READ_ONCE(eie->last_report_ns);
	dev_warn(&eie->intf0->dev,
		 "device stopped sending its clock %lld ms after start (last report at %lld ms); queue error %lld frames at that report, %lld..%lld since start; longest completion gap %u us playback, %u us clock; restarting the USB streams\n",
		 started ? (s64)(ktime_get_ns() - started) / 1000000 : -1LL,
		 started && last > started ? (s64)(last - started) / 1000000 : -1LL,
		 qerr, qmin, qmax, eie->run_play_gap_max_us,
		 eie->run_sync_gap_max_us);
	err = eie_engine_restart(eie, eie->rate);
	mutex_unlock(&eie->engine_mutex);
	if (err)
		dev_err(&eie->intf0->dev, "restart after stall failed: %d\n", err);

	spin_lock_irqsave(&eie->lock, flags);
	ss[0] = eie->play_running ? eie->play_ss : NULL;
	ss[1] = eie->cap_running ? eie->cap_ss : NULL;
	spin_unlock_irqrestore(&eie->lock, flags);
	for (i = 0; i < 2; i++) {
		if (ss[i]) {
			atomic64_inc(&eie->stats.xruns);
			snd_pcm_stop_xrun(ss[i]);
		}
	}
}

static int eie_engine_enable_capture(struct eie *eie)
{
	int i, err;

	if (eie->cap_urbs_running)
		return 0;
	if (!eie->engine_running)
		return -EIO;
	for (i = 0; i < CAP_URBS; i++) {
		err = usb_submit_urb(eie->cap[i], GFP_KERNEL);
		if (err) {
			while (--i >= 0)
				usb_kill_urb(eie->cap[i]);
			return err;
		}
	}
	eie->cap_urbs_running = true;
	return 0;
}

/* ------------------------------------------------------------------ */
/* PCM                                                                 */

static int eie_pcm_open(struct snd_pcm_substream *ss)
{
	struct eie *eie = snd_pcm_substream_chip(ss);
	struct snd_pcm_runtime *rt = ss->runtime;
	bool play = ss->stream == SNDRV_PCM_STREAM_PLAYBACK;
	unsigned int other_rate;
	unsigned long flags;
	int err;

	if (eie->disconnected)
		return -ENODEV;
	rt->hw = play ? eie_play_hw : eie_cap_hw;

	/* Both directions share the device clock. */
	mutex_lock(&eie->engine_mutex);
	other_rate = play ? eie->cap_hw_rate : eie->play_hw_rate;
	mutex_unlock(&eie->engine_mutex);
	if (other_rate) {
		err = snd_pcm_hw_constraint_minmax(rt, SNDRV_PCM_HW_PARAM_RATE,
						   other_rate, other_rate);
		if (err < 0)
			return err;
	}
	/* At least two URBs' worth of audio per buffer. */
	err = snd_pcm_hw_constraint_minmax(rt, SNDRV_PCM_HW_PARAM_BUFFER_TIME,
					   10000, UINT_MAX);
	if (err < 0)
		return err;

	spin_lock_irqsave(&eie->lock, flags);
	if (play)
		eie->play_ss = ss;
	else
		eie->cap_ss = ss;
	spin_unlock_irqrestore(&eie->lock, flags);
	return 0;
}

static int eie_pcm_close(struct snd_pcm_substream *ss)
{
	struct eie *eie = snd_pcm_substream_chip(ss);
	unsigned long flags;

	spin_lock_irqsave(&eie->lock, flags);
	if (ss->stream == SNDRV_PCM_STREAM_PLAYBACK) {
		eie->play_running = false;
		eie->play_ss = NULL;
	} else {
		eie->cap_running = false;
		eie->cap_ss = NULL;
	}
	spin_unlock_irqrestore(&eie->lock, flags);
	return 0;
}

static int eie_pcm_hw_params(struct snd_pcm_substream *ss,
			     struct snd_pcm_hw_params *hw)
{
	struct eie *eie = snd_pcm_substream_chip(ss);
	bool play = ss->stream == SNDRV_PCM_STREAM_PLAYBACK;
	unsigned int rate = params_rate(hw);
	bool *has_ref = play ? &eie->play_has_ref : &eie->cap_has_ref;
	unsigned int *hw_rate = play ? &eie->play_hw_rate : &eie->cap_hw_rate;
	unsigned int other_rate;
	int err;

	mutex_lock(&eie->engine_mutex);
	other_rate = play ? eie->cap_hw_rate : eie->play_hw_rate;
	if (other_rate && other_rate != rate) {
		err = -EBUSY;
		goto out;
	}
	if (!*has_ref) {
		err = eie_engine_get(eie);
		if (err)
			goto out;
		*has_ref = true;
	}
	err = eie_engine_set_rate(eie, rate);
	if (!err && !play)
		err = eie_engine_enable_capture(eie);
	if (err) {
		*has_ref = false;
		eie_engine_put(eie);
		goto out;
	}
	*hw_rate = rate;
out:
	mutex_unlock(&eie->engine_mutex);
	return err;
}

static int eie_pcm_hw_free(struct snd_pcm_substream *ss)
{
	struct eie *eie = snd_pcm_substream_chip(ss);
	bool play = ss->stream == SNDRV_PCM_STREAM_PLAYBACK;

	mutex_lock(&eie->engine_mutex);
	if (play) {
		eie->play_hw_rate = 0;
		if (eie->play_has_ref) {
			eie->play_has_ref = false;
			eie_engine_put(eie);
		}
	} else {
		eie->cap_hw_rate = 0;
		if (eie->cap_has_ref) {
			eie->cap_has_ref = false;
			eie_engine_put(eie);
		}
	}
	mutex_unlock(&eie->engine_mutex);
	return 0;
}

static int eie_pcm_prepare(struct snd_pcm_substream *ss)
{
	struct eie *eie = snd_pcm_substream_chip(ss);
	unsigned long flags;

	if (eie->disconnected)
		return -ENODEV;
	if (!READ_ONCE(eie->streams_running))
		return -EIO;

	spin_lock_irqsave(&eie->lock, flags);
	if (ss->stream == SNDRV_PCM_STREAM_PLAYBACK) {
		eie->play_pos = 0;
		eie->play_period_acc = 0;
	} else {
		eie->cap_pos = 0;
		eie->cap_period_acc = 0;
	}
	spin_unlock_irqrestore(&eie->lock, flags);
	return 0;
}

static int eie_pcm_trigger(struct snd_pcm_substream *ss, int cmd)
{
	struct eie *eie = snd_pcm_substream_chip(ss);
	bool play = ss->stream == SNDRV_PCM_STREAM_PLAYBACK;
	bool run;

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
		run = true;
		break;
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
	case SNDRV_PCM_TRIGGER_SUSPEND:
		run = false;
		break;
	default:
		return -EINVAL;
	}

	spin_lock(&eie->lock);
	if (play)
		eie->play_running = run;
	else
		eie->cap_running = run;
	spin_unlock(&eie->lock);
	return 0;
}

static snd_pcm_uframes_t eie_pcm_pointer(struct snd_pcm_substream *ss)
{
	struct eie *eie = snd_pcm_substream_chip(ss);
	snd_pcm_uframes_t pos;
	unsigned long flags;

	spin_lock_irqsave(&eie->lock, flags);
	if (ss->stream == SNDRV_PCM_STREAM_PLAYBACK) {
		pos = eie->play_pos;
		ss->runtime->delay = eie->play_inflight;
	} else {
		pos = eie->cap_pos;
	}
	spin_unlock_irqrestore(&eie->lock, flags);
	return pos;
}

static const struct snd_pcm_ops eie_pcm_ops = {
	.open = eie_pcm_open,
	.close = eie_pcm_close,
	.hw_params = eie_pcm_hw_params,
	.hw_free = eie_pcm_hw_free,
	.prepare = eie_pcm_prepare,
	.trigger = eie_pcm_trigger,
	.pointer = eie_pcm_pointer,
};

/* ------------------------------------------------------------------ */
/* MIDI                                                                */

static void eie_midi_in_complete(struct urb *urb)
{
	struct eie *eie = urb->context;
	const u8 *p = urb->transfer_buffer;
	u8 bytes[MIDI_PAYLOAD_BYTES];
	unsigned int i, n = 0;
	unsigned long flags;
	int err;

	if (eie_urb_killed(urb->status) || READ_ONCE(eie->disconnected))
		return;
	if (urb->status) {
		atomic64_inc(&eie->stats.midi_rx_errors);
		dev_warn_ratelimited(&eie->intf0->dev,
				     "MIDI IN error %d\n", urb->status);
		if (atomic_inc_return(&eie->midi_in_errors_in_row) >
		    MIDI_IN_MAX_ERRORS) {
			dev_err(&eie->intf0->dev,
				"MIDI IN stopped after repeated errors\n");
			return;
		}
		goto resubmit;
	}
	atomic_set(&eie->midi_in_errors_in_row, 0);

	/* Only the first four bytes carry MIDI; 0xFD is padding. */
	for (i = 0; i < min_t(unsigned int, urb->actual_length,
			      MIDI_PAYLOAD_BYTES); i++)
		if (p[i] != MIDI_PAD)
			bytes[n++] = p[i];

	if (n) {
		bool delivered = false;

		spin_lock_irqsave(&eie->midi_lock, flags);
		/*
		 * Delivered whenever the port is open, so nothing that arrives
		 * between open() and the first read is lost; rawmidi buffers it.
		 * Input that arrived while the port was closed is dropped.
		 */
		if (eie->midi_in_ss &&
		    time_after_eq(jiffies, READ_ONCE(eie->midi_in_ready))) {
			snd_rawmidi_receive(eie->midi_in_ss, bytes, n);
			delivered = true;
		}
		spin_unlock_irqrestore(&eie->midi_lock, flags);
		atomic64_add(n, delivered ? &eie->stats.midi_rx_bytes
					  : &eie->stats.midi_rx_discarded);
	}

resubmit:
	err = usb_submit_urb(urb, GFP_ATOMIC);
	if (err && err != -ENODEV)
		dev_err_ratelimited(&eie->intf0->dev,
				    "cannot resubmit MIDI IN: %d\n", err);
}

/* engine_mutex held; the IN pipe is started once and never cancelled. */
static void eie_midi_in_start(struct eie *eie)
{
	int i, err;

	if (eie->midi_in_started)
		return;
	for (i = 0; i < MIDI_IN_URBS; i++) {
		err = usb_submit_urb(eie->midi_in[i], GFP_KERNEL);
		if (err) {
			dev_err(&eie->intf0->dev, "cannot submit MIDI IN: %d\n", err);
			break;
		}
	}
	eie->midi_in_started = true;
}

static void eie_midi_arm_timer(struct eie *eie)
{
	hrtimer_start(&eie->midi_timer, ms_to_ktime(1), HRTIMER_MODE_REL_SOFT);
}

/* One packet per millisecond: three bytes per ms is the DIN line rate. */
static enum hrtimer_restart eie_midi_timer_fn(struct hrtimer *t)
{
	struct eie *eie = container_of(t, struct eie, midi_timer);
	u8 *buf = eie->midi_out->transfer_buffer;
	unsigned int limit = clamp(READ_ONCE(midi_out_bytes), 1u, 4u);
	u8 tmp[MIDI_PAYLOAD_BYTES];
	unsigned long flags;
	ktime_t since;
	int n, k, err;

	spin_lock_irqsave(&eie->midi_lock, flags);
	if (eie->disconnected || !eie->midi_out_ss) {
		spin_unlock_irqrestore(&eie->midi_lock, flags);
		return HRTIMER_NORESTART;
	}
	if (eie->midi_out_busy) {
		spin_unlock_irqrestore(&eie->midi_lock, flags);
		eie_midi_arm_timer(eie);
		return HRTIMER_NORESTART;
	}
	if (eie->midi_out_hold || !eie->midi_out_triggered) {
		spin_unlock_irqrestore(&eie->midi_lock, flags);
		return HRTIMER_NORESTART;
	}
	since = ktime_sub(ktime_get(), eie->midi_out_last);
	if (ktime_before(since, ms_to_ktime(1))) {
		/* Woken early by trigger: keep at most one packet per ms. */
		spin_unlock_irqrestore(&eie->midi_lock, flags);
		hrtimer_start(&eie->midi_timer,
			      ktime_sub(ms_to_ktime(1), since),
			      HRTIMER_MODE_REL_SOFT);
		return HRTIMER_NORESTART;
	}
	n = snd_rawmidi_transmit_peek(eie->midi_out_ss, tmp, limit);
	if (n <= 0) {
		/* Drained: the next write calls trigger, which re-arms us. */
		spin_unlock_irqrestore(&eie->midi_lock, flags);
		return HRTIMER_NORESTART;
	}
	/* 0xFD is the device's padding byte and cannot be transmitted. */
	for (k = 0; k < n && tmp[k] != MIDI_PAD; k++)
		;
	if (k == 0) {
		snd_rawmidi_transmit_ack(eie->midi_out_ss, 1);
		atomic64_inc(&eie->stats.midi_tx_fd_dropped);
		spin_unlock_irqrestore(&eie->midi_lock, flags);
		eie_midi_arm_timer(eie);
		return HRTIMER_NORESTART;
	}
	memset(buf, MIDI_PAD, MIDI_PACKET_BYTES);
	memcpy(buf, tmp, k);
	buf[MIDI_PACKET_BYTES - 1] = MIDI_CONTROL;
	eie->midi_out_len = k;
	eie->midi_out_busy = true;
	eie->midi_out_last = ktime_get();
	spin_unlock_irqrestore(&eie->midi_lock, flags);

	err = usb_submit_urb(eie->midi_out, GFP_ATOMIC);
	if (err) {
		/* Never retried: a duplicated byte could change the receiver. */
		spin_lock_irqsave(&eie->midi_lock, flags);
		if (eie->midi_out_ss)
			snd_rawmidi_transmit_ack(eie->midi_out_ss, k);
		eie->midi_out_busy = false;
		spin_unlock_irqrestore(&eie->midi_lock, flags);
		atomic64_inc(&eie->stats.midi_tx_errors);
		wake_up(&eie->midi_out_wait);
		dev_err_ratelimited(&eie->intf0->dev,
				    "cannot submit MIDI OUT: %d\n", err);
	}
	eie_midi_arm_timer(eie);
	return HRTIMER_NORESTART;
}

static void eie_midi_out_complete(struct urb *urb)
{
	struct eie *eie = urb->context;
	unsigned long flags;
	bool ok = !urb->status && urb->actual_length == MIDI_PACKET_BYTES;

	spin_lock_irqsave(&eie->midi_lock, flags);
	/* Acknowledged either way; an uncertain packet is not sent twice. */
	if (eie->midi_out_ss)
		snd_rawmidi_transmit_ack(eie->midi_out_ss, eie->midi_out_len);
	eie->midi_out_busy = false;
	spin_unlock_irqrestore(&eie->midi_lock, flags);

	if (ok) {
		atomic64_inc(&eie->stats.midi_tx_packets);
		atomic64_add(eie->midi_out_len, &eie->stats.midi_tx_bytes);
	} else {
		atomic64_inc(&eie->stats.midi_tx_errors);
		if (!eie_urb_killed(urb->status))
			dev_warn_ratelimited(&eie->intf0->dev,
					     "MIDI OUT failed: status %d, %d of %d bytes\n",
					     urb->status, urb->actual_length,
					     MIDI_PACKET_BYTES);
	}
	wake_up(&eie->midi_out_wait);
}

static int eie_midi_open(struct snd_rawmidi_substream *ss)
{
	struct eie *eie = ss->rmidi->private_data;
	unsigned long flags;
	int err;

	mutex_lock(&eie->engine_mutex);
	err = eie_engine_get(eie);
	mutex_unlock(&eie->engine_mutex);
	if (err)
		return err;

	spin_lock_irqsave(&eie->midi_lock, flags);
	if (ss->stream == SNDRV_RAWMIDI_STREAM_OUTPUT) {
		eie->midi_out_ss = ss;
		eie->midi_out_triggered = false;
	} else {
		eie->midi_in_ss = ss;
		eie->midi_in_triggered = false;
	}
	spin_unlock_irqrestore(&eie->midi_lock, flags);
	return 0;
}

static int eie_midi_close(struct snd_rawmidi_substream *ss)
{
	struct eie *eie = ss->rmidi->private_data;
	unsigned long flags;

	if (ss->stream == SNDRV_RAWMIDI_STREAM_OUTPUT) {
		spin_lock_irqsave(&eie->midi_lock, flags);
		eie->midi_out_triggered = false;
		spin_unlock_irqrestore(&eie->midi_lock, flags);
		hrtimer_cancel(&eie->midi_timer);
		/* Let a packet on the wire finish rather than cut the pipe. */
		if (!wait_event_timeout(eie->midi_out_wait,
					!READ_ONCE(eie->midi_out_busy),
					msecs_to_jiffies(1500))) {
			dev_warn(&eie->intf0->dev, "MIDI OUT did not complete; cancelling\n");
			usb_kill_urb(eie->midi_out);
		}
		spin_lock_irqsave(&eie->midi_lock, flags);
		eie->midi_out_ss = NULL;
		spin_unlock_irqrestore(&eie->midi_lock, flags);
	} else {
		/* Taking the lock also waits for a delivery in progress. */
		spin_lock_irqsave(&eie->midi_lock, flags);
		eie->midi_in_triggered = false;
		eie->midi_in_ss = NULL;
		spin_unlock_irqrestore(&eie->midi_lock, flags);
	}

	mutex_lock(&eie->engine_mutex);
	eie_engine_put(eie);
	mutex_unlock(&eie->engine_mutex);
	return 0;
}

static void eie_midi_out_trigger(struct snd_rawmidi_substream *ss, int up)
{
	struct eie *eie = ss->rmidi->private_data;

	/* No midi_lock here: the caller may hold the rawmidi stream lock. */
	WRITE_ONCE(eie->midi_out_triggered, !!up);
	/*
	 * Re-arm even while the callback runs: it may already have found the
	 * buffer empty. A queued timer keeps the one-packet-per-ms pacing.
	 */
	if (up && !READ_ONCE(eie->disconnected) &&
	    !hrtimer_is_queued(&eie->midi_timer))
		hrtimer_start(&eie->midi_timer, 0, HRTIMER_MODE_REL_SOFT);
}

static void eie_midi_in_trigger(struct snd_rawmidi_substream *ss, int up)
{
	struct eie *eie = ss->rmidi->private_data;

	WRITE_ONCE(eie->midi_in_triggered, !!up);
}

static const struct snd_rawmidi_ops eie_midi_out_ops = {
	.open = eie_midi_open,
	.close = eie_midi_close,
	.trigger = eie_midi_out_trigger,
};

static const struct snd_rawmidi_ops eie_midi_in_ops = {
	.open = eie_midi_open,
	.close = eie_midi_close,
	.trigger = eie_midi_in_trigger,
};

/* ------------------------------------------------------------------ */
/* Diagnostics: /proc/asound/<card>/eie_stats                          */

static void eie_proc_read(struct snd_info_entry *entry,
			  struct snd_info_buffer *buf)
{
	struct eie *eie = entry->private_data;
	struct eie_stats *s = &eie->stats;

#define S(name) snd_iprintf(buf, "%-22s %lld\n", #name, \
			    (long long)atomic64_read(&s->name))
	snd_iprintf(buf, "%-22s %u\n", "rate", eie->rate);
	snd_iprintf(buf, "%-22s %u\n", "engine_users", eie->engine_users);
	snd_iprintf(buf, "%-22s %d\n", "engine_running", eie->engine_running);
	snd_iprintf(buf, "%-22s %d\n", "capture_urbs_running", eie->cap_urbs_running);
	snd_iprintf(buf, "%-22s %d\n", "feedback_mode", feedback_mode);
	snd_iprintf(buf, "%-22s %u\n", "play_queue", eie->play_nurbs);
	snd_iprintf(buf, "%-22s %u\n", "balance_warmup", eie->balance_warmup);
	snd_iprintf(buf, "%-22s %lld\n", "balance_target", (long long)eie->balance_target);
	snd_iprintf(buf, "%-22s %llu\n", "balance_sent", (unsigned long long)eie->balance_sent);
	snd_iprintf(buf, "%-22s %llu\n", "balance_synced", (unsigned long long)eie->balance_synced);
	/* Integral term as the device clock's offset from the USB clock. */
	snd_iprintf(buf, "%-22s %d\n", "device_clock_ppm_start", eie->seed_ppm);
	snd_iprintf(buf, "%-22s %lld\n", "device_clock_ppm",
		    eie->rate ? (long long)(eie->balance_int_sum / EIE_INT_DIV * 1000000 /
					   ((s64)eie->rate * 5 / 1000 * 65536)) : 0LL);
	snd_iprintf(buf, "%-22s %lld\n", "device_queue_error",
		    (long long)(eie->balance_err_q16 / (1 << 16)));
	snd_iprintf(buf, "%-22s %d\n", "last_sync_value",
		    atomic_read(&s->last_sync_value));
	S(play_urbs);
	S(play_errors);
	S(play_frames_sent);
	S(sync_urbs);
	S(sync_reports);
	S(sync_frames);
	S(sync_rejected);
	S(sync_pkt_errors);
	S(sync_pkt_empty);
	S(sync_urb_errors);
	snd_iprintf(buf, "%-22s %d\n", "last_sync_status",
		    atomic_read(&s->last_sync_status));
	snd_iprintf(buf, "%-22s %d\n", "last_sync_urb_status",
		    atomic_read(&s->last_sync_urb_status));
	S(cap_urbs);
	S(cap_bytes);
	S(cap_frames_delivered);
	S(cap_errors);
	S(xruns);
	S(start_retries);
	S(rate_not_stored);
	S(stalls);
	S(play_pkt_errors);
	snd_iprintf(buf, "%-22s %d\n", "last_play_pkt_status",
		    atomic_read(&s->last_play_pkt_status));
	S(play_gap_max_us);
	S(play_gaps_10ms);
	S(play_gaps_15ms);
	S(play_gaps_20ms);
	S(sync_gap_max_us);
	S(fb_plus);
	S(fb_minus);
	S(midi_rx_bytes);
	S(midi_rx_discarded);
	S(midi_rx_errors);
	S(midi_tx_packets);
	S(midi_tx_bytes);
	S(midi_tx_errors);
	S(midi_tx_fd_dropped);
#undef S
}

/* ------------------------------------------------------------------ */
/* Probe and disconnect                                                */

static struct usb_endpoint_descriptor *
eie_find_ep(struct usb_interface *intf, u8 addr, int xfer_type)
{
	struct usb_host_interface *alt = intf->cur_altsetting;
	int i;

	for (i = 0; i < alt->desc.bNumEndpoints; i++) {
		struct usb_endpoint_descriptor *d = &alt->endpoint[i].desc;

		if (d->bEndpointAddress == addr && usb_endpoint_type(d) == xfer_type)
			return d;
	}
	return NULL;
}

static struct urb *eie_alloc_urb(int packets, unsigned int bytes)
{
	struct urb *urb = usb_alloc_urb(packets, GFP_KERNEL);

	if (!urb)
		return NULL;
	urb->transfer_buffer = kzalloc(bytes, GFP_KERNEL);
	if (!urb->transfer_buffer) {
		usb_free_urb(urb);
		return NULL;
	}
	urb->transfer_buffer_length = bytes;
	return urb;
}

static void eie_free_urb(struct urb **urbp)
{
	struct urb *urb = *urbp;

	if (!urb)
		return;
	usb_kill_urb(urb);
	kfree(urb->transfer_buffer);
	urb->transfer_buffer = NULL;
	usb_free_urb(urb);
	*urbp = NULL;
}

static void eie_free_urbs(struct eie *eie)
{
	int i;

	for (i = 0; i < PLAY_URBS; i++)
		eie_free_urb(&eie->play[i].urb);
	for (i = 0; i < SYNC_URBS; i++)
		eie_free_urb(&eie->sync[i]);
	for (i = 0; i < CAP_URBS; i++)
		eie_free_urb(&eie->cap[i]);
	for (i = 0; i < MIDI_IN_URBS; i++)
		eie_free_urb(&eie->midi_in[i]);
	eie_free_urb(&eie->midi_out);
}

static int eie_alloc_urbs(struct eie *eie)
{
	struct usb_device *udev = eie->udev;
	struct usb_endpoint_descriptor *play, *sync, *cap, *min, *mout;
	int i;

	play = eie_find_ep(eie->intf0, EP_PLAY, USB_ENDPOINT_XFER_ISOC);
	min = eie_find_ep(eie->intf0, EP_MIDI_IN, USB_ENDPOINT_XFER_BULK);
	mout = eie_find_ep(eie->intf0, EP_MIDI_OUT, USB_ENDPOINT_XFER_BULK);
	sync = eie_find_ep(eie->intf1, EP_SYNC, USB_ENDPOINT_XFER_ISOC);
	cap = eie_find_ep(eie->intf1, EP_CAP, USB_ENDPOINT_XFER_BULK);
	if (!play || !min || !mout || !sync || !cap) {
		dev_err(&eie->intf0->dev, "expected endpoints not found\n");
		return -ENODEV;
	}
	eie->play_maxp = usb_endpoint_maxp(play);
	eie->sync_maxp = usb_endpoint_maxp(sync);
	/* 96 kHz plus one feedback frame needs 13 frames per microframe. */
	if (eie->play_maxp < 13 * PLAY_BYTES_PER_FRAME || !eie->sync_maxp ||
	    play->bInterval != 1 || !sync->bInterval || sync->bInterval > 16) {
		dev_err(&eie->intf0->dev, "unexpected endpoint layout\n");
		return -ENODEV;
	}
	eie->sync_interval = 1 << (sync->bInterval - 1);

	for (i = 0; i < PLAY_URBS; i++) {
		struct urb *urb = eie_alloc_urb(PLAY_PACKETS,
						PLAY_PACKETS * eie->play_maxp);

		if (!urb)
			return -ENOMEM;
		urb->dev = udev;
		urb->pipe = usb_sndisocpipe(udev, EP_PLAY);
		urb->transfer_flags = URB_ISO_ASAP;
		urb->number_of_packets = PLAY_PACKETS;
		urb->interval = 1;
		urb->complete = eie_play_complete;
		urb->context = &eie->play[i];
		eie->play[i].urb = urb;
		eie->play[i].eie = eie;
	}
	for (i = 0; i < SYNC_URBS; i++) {
		struct urb *urb = eie_alloc_urb(SYNC_PACKETS,
						SYNC_PACKETS * eie->sync_maxp);
		int p;

		if (!urb)
			return -ENOMEM;
		urb->dev = udev;
		urb->pipe = usb_rcvisocpipe(udev, EP_SYNC);
		urb->transfer_flags = URB_ISO_ASAP;
		urb->number_of_packets = SYNC_PACKETS;
		urb->interval = eie->sync_interval;
		urb->complete = eie_sync_complete;
		urb->context = eie;
		for (p = 0; p < SYNC_PACKETS; p++) {
			urb->iso_frame_desc[p].offset = p * eie->sync_maxp;
			urb->iso_frame_desc[p].length = eie->sync_maxp;
		}
		eie->sync[i] = urb;
	}
	for (i = 0; i < CAP_URBS; i++) {
		struct urb *urb = eie_alloc_urb(0, CAP_URB_BYTES);

		if (!urb)
			return -ENOMEM;
		usb_fill_bulk_urb(urb, udev, usb_rcvbulkpipe(udev, EP_CAP),
				  urb->transfer_buffer, CAP_URB_BYTES,
				  eie_cap_complete, eie);
		eie->cap[i] = urb;
	}
	for (i = 0; i < MIDI_IN_URBS; i++) {
		struct urb *urb = eie_alloc_urb(0, MIDI_PACKET_BYTES);

		if (!urb)
			return -ENOMEM;
		usb_fill_bulk_urb(urb, udev, usb_rcvbulkpipe(udev, EP_MIDI_IN),
				  urb->transfer_buffer, MIDI_PACKET_BYTES,
				  eie_midi_in_complete, eie);
		eie->midi_in[i] = urb;
	}
	eie->midi_out = eie_alloc_urb(0, MIDI_PACKET_BYTES);
	if (!eie->midi_out)
		return -ENOMEM;
	usb_fill_bulk_urb(eie->midi_out, udev, usb_sndbulkpipe(udev, EP_MIDI_OUT),
			  eie->midi_out->transfer_buffer, MIDI_PACKET_BYTES,
			  eie_midi_out_complete, eie);
	return 0;
}

static void eie_card_free(struct snd_card *card)
{
	struct eie *eie = card->private_data;

	cancel_delayed_work_sync(&eie->idle_stop);
	cancel_work_sync(&eie->stall_work);
	hrtimer_cancel(&eie->midi_timer);
	eie_free_urbs(eie);
	usb_put_dev(eie->udev);
}

static int eie_probe(struct usb_interface *intf, const struct usb_device_id *usb_id)
{
	struct usb_device *udev = interface_to_usbdev(intf);
	struct snd_card *card;
	struct eie *eie;
	unsigned int idx;
	int err;

	if (intf->cur_altsetting->desc.bInterfaceNumber != 0)
		return -ENODEV;

	/*
	 * See "MIDI data toggles" above. The device lock is held during
	 * probe; our pre_reset/post_reset hooks keep this interface bound.
	 */
	if (reset_on_probe) {
		err = usb_reset_device(udev);
		if (err) {
			dev_err(&intf->dev, "USB port reset failed: %d\n", err);
			return err;
		}
	}

	/* See "System sleep" below. Cleared too, for a reload without it. */
	if (resume_quirks) {
		udev->quirks |= USB_QUIRK_RESET_RESUME | USB_QUIRK_RESET;
		dev_info(&intf->dev, "will be re-enumerated after system sleep\n");
	} else {
		udev->quirks &= ~(USB_QUIRK_RESET_RESUME | USB_QUIRK_RESET);
	}

	mutex_lock(&devices_mutex);
	for (idx = 0; idx < SNDRV_CARDS; idx++)
		if (enable[idx] && !(devices_used & (1 << idx)))
			break;
	if (idx >= SNDRV_CARDS) {
		err = -ENODEV;
		goto out_unlock;
	}

	err = snd_card_new(&intf->dev, index[idx], id[idx], THIS_MODULE,
			   sizeof(*eie), &card);
	if (err < 0)
		goto out_unlock;

	eie = card->private_data;
	eie->udev = usb_get_dev(udev);
	eie->card = card;
	eie->card_index = idx;
	eie->intf0 = intf;
	mutex_init(&eie->engine_mutex);
	spin_lock_init(&eie->lock);
	spin_lock_init(&eie->midi_lock);
	init_waitqueue_head(&eie->flow_wait);
	init_waitqueue_head(&eie->midi_out_wait);
	INIT_DELAYED_WORK(&eie->idle_stop, eie_idle_stop_work);
	INIT_WORK(&eie->stall_work, eie_stall_work);
#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 13, 0)
	hrtimer_setup(&eie->midi_timer, eie_midi_timer_fn, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL_SOFT);
#else
	hrtimer_init(&eie->midi_timer, CLOCK_MONOTONIC, HRTIMER_MODE_REL_SOFT);
	eie->midi_timer.function = eie_midi_timer_fn;
#endif
	card->private_free = eie_card_free;

	eie->intf1 = usb_ifnum_to_if(udev, 1);
	if (!eie->intf1) {
		err = -ENODEV;
		goto out_free;
	}
	err = usb_driver_claim_interface(&eie_driver, eie->intf1, eie);
	if (err) {
		dev_err(&intf->dev, "interface 1 is busy: %d\n", err);
		goto out_free;
	}
	eie->intf1_claimed = true;

	/* Selected once; see the comment at the top of this file. */
	err = usb_set_interface(udev, 0, 1);
	if (!err)
		err = usb_set_interface(udev, 1, 1);
	if (err) {
		dev_err(&intf->dev, "cannot select alternate setting 1: %d\n", err);
		goto out_free;
	}

	err = eie_alloc_urbs(eie);
	if (err)
		goto out_free;

	strscpy(card->driver, "EIE-Pro", sizeof(card->driver));
	strscpy(card->shortname, "AKAI EIE Pro", sizeof(card->shortname));
	snprintf(card->longname, sizeof(card->longname),
		 "AKAI Professional EIE Pro at usb-%s-%s",
		 udev->bus->bus_name, udev->devpath);
	if (!id[idx])
		snd_card_set_id(card, "EIEPro");

	err = snd_pcm_new(card, "EIE Pro", 0, 1, 1, &eie->pcm);
	if (err < 0)
		goto out_free;
	eie->pcm->private_data = eie;
	strscpy(eie->pcm->name, "EIE Pro", sizeof(eie->pcm->name));
	snd_pcm_set_ops(eie->pcm, SNDRV_PCM_STREAM_PLAYBACK, &eie_pcm_ops);
	snd_pcm_set_ops(eie->pcm, SNDRV_PCM_STREAM_CAPTURE, &eie_pcm_ops);
	snd_pcm_set_managed_buffer_all(eie->pcm, SNDRV_DMA_TYPE_VMALLOC,
				       NULL, 0, 0);

	err = snd_rawmidi_new(card, "EIE Pro MIDI", 0, 1, 1, &eie->rmidi);
	if (err < 0)
		goto out_free;
	strscpy(eie->rmidi->name, "EIE Pro MIDI", sizeof(eie->rmidi->name));
	eie->rmidi->private_data = eie;
	eie->rmidi->info_flags = SNDRV_RAWMIDI_INFO_OUTPUT |
				 SNDRV_RAWMIDI_INFO_INPUT |
				 SNDRV_RAWMIDI_INFO_DUPLEX;
	snd_rawmidi_set_ops(eie->rmidi, SNDRV_RAWMIDI_STREAM_OUTPUT,
			    &eie_midi_out_ops);
	snd_rawmidi_set_ops(eie->rmidi, SNDRV_RAWMIDI_STREAM_INPUT,
			    &eie_midi_in_ops);

	snd_card_ro_proc_new(card, "eie_stats", eie, eie_proc_read);

	err = snd_card_register(card);
	if (err < 0)
		goto out_free;

	usb_set_intfdata(intf, eie);
	devices_used |= 1 << idx;

	if (always_on) {
		mutex_lock(&eie->engine_mutex);
		if (eie_engine_get(eie))
			dev_warn(&intf->dev, "always_on: streams did not start\n");
		mutex_unlock(&eie->engine_mutex);
	}
	mutex_unlock(&devices_mutex);
	dev_info(&intf->dev, "AKAI EIE Pro ready as ALSA card %d (%s)\n",
		 card->number, card->id);
	return 0;

out_free:
	if (eie->intf1_claimed) {
		eie->intf1_claimed = false;
		usb_set_intfdata(eie->intf1, NULL);
		usb_driver_release_interface(&eie_driver, eie->intf1);
	}
	snd_card_free(card);
out_unlock:
	mutex_unlock(&devices_mutex);
	return err;
}

static void eie_disconnect(struct usb_interface *intf)
{
	struct eie *eie = usb_get_intfdata(intf);
	unsigned long flags;
	int i;

	if (!eie)
		return;

	mutex_lock(&devices_mutex);
	usb_set_intfdata(intf, NULL);
	if (eie->disconnected) {
		/* Second call, for the other interface. */
		mutex_unlock(&devices_mutex);
		return;
	}
	WRITE_ONCE(eie->disconnected, true);
	wake_up(&eie->flow_wait);

	snd_card_disconnect(eie->card);

	cancel_delayed_work_sync(&eie->idle_stop);
	cancel_work_sync(&eie->stall_work);
	mutex_lock(&eie->engine_mutex);
	eie_streams_stop(eie);
	mutex_unlock(&eie->engine_mutex);

	spin_lock_irqsave(&eie->midi_lock, flags);
	eie->midi_out_triggered = false;
	spin_unlock_irqrestore(&eie->midi_lock, flags);
	hrtimer_cancel(&eie->midi_timer);
	usb_kill_urb(eie->midi_out);
	for (i = 0; i < MIDI_IN_URBS; i++)
		usb_kill_urb(eie->midi_in[i]);
	wake_up(&eie->midi_out_wait);

	if (eie->intf1_claimed) {
		eie->intf1_claimed = false;
		if (intf != eie->intf1) {
			usb_set_intfdata(eie->intf1, NULL);
			usb_driver_release_interface(&eie_driver, eie->intf1);
		}
	}
	devices_used &= ~(1 << eie->card_index);
	mutex_unlock(&devices_mutex);

	snd_card_free_when_closed(eie->card);
}

/*
 * System sleep. When the device resumes, the USB core asks it for its
 * status (GET_STATUS) unless the device is marked both "reset on resume"
 * and "cannot be reset". This firmware never answers GET_STATUS, and
 * the device then stays unresponsive until it is switched off and on
 * (measured: resume and re-enumeration both failed). With resume_quirks
 * (the default) the
 * device is marked so, the resume fails before any request is sent, and
 * the core disconnects and re-enumerates the device; the card goes away
 * and comes back, and probe resets the port as usual. Without the
 * callbacks below, the core would also unbind the driver at suspend.
 *
 * The callbacks stop the streams before sleep and restart them after a
 * resume that the core did let through (resume_quirks=0).
 */
static void eie_halt_usb(struct eie *eie)
{
	int i;

	if (eie->engine_running)
		eie_streams_stop(eie);
	hrtimer_cancel(&eie->midi_timer);
	usb_kill_urb(eie->midi_out);
	for (i = 0; i < MIDI_IN_URBS; i++)
		usb_kill_urb(eie->midi_in[i]);
	eie->midi_in_started = false;
}

static int eie_suspend(struct usb_interface *intf, pm_message_t message)
{
	struct eie *eie = usb_get_intfdata(intf);

	if (!eie || eie->disconnected || intf != eie->intf0)
		return 0;
	snd_power_change_state(eie->card, SNDRV_CTL_POWER_D3hot);
	cancel_delayed_work_sync(&eie->idle_stop);
	cancel_work_sync(&eie->stall_work);
	mutex_lock(&eie->engine_mutex);
	eie_halt_usb(eie);
	mutex_unlock(&eie->engine_mutex);
	dev_info(&intf->dev, "suspended\n");
	return 0;
}

static int eie_resume(struct usb_interface *intf)
{
	struct eie *eie = usb_get_intfdata(intf);
	int err;

	if (!eie || eie->disconnected || intf != eie->intf0)
		return 0;
	mutex_lock(&eie->engine_mutex);
	atomic_set(&eie->midi_in_errors_in_row, 0);
	if (eie->engine_users) {
		err = eie_streams_start(eie, eie->rate ? eie->rate : 48000);
		dev_info(&intf->dev, "restarted after resume: %d\n", err);
	}
	mutex_unlock(&eie->engine_mutex);
	if (READ_ONCE(eie->midi_out_triggered))
		hrtimer_start(&eie->midi_timer, 0, HRTIMER_MODE_REL_SOFT);
	snd_power_change_state(eie->card, SNDRV_CTL_POWER_D0);
	dev_info(&intf->dev, "resumed\n");
	return 0;
}

/*
 * Without these hooks a reset would unbind the driver. A port reset also
 * resets the device's data toggles, so the MIDI pipes may be restarted
 * afterwards; streams that had users are restarted too.
 */
static int eie_pre_reset(struct usb_interface *intf)
{
	struct eie *eie = usb_get_intfdata(intf);

	/*
	 * Called once per bound interface, and interface 1 is bound to us
	 * as well: act for interface 0 only, or the second call would wait
	 * for the engine_mutex the first one keeps until post_reset.
	 */
	if (!eie || eie->disconnected || intf != eie->intf0)
		return 0;
	cancel_delayed_work_sync(&eie->idle_stop);
	cancel_work_sync(&eie->stall_work);
	mutex_lock(&eie->engine_mutex);
	eie_halt_usb(eie);
	/* engine_mutex stays held until post_reset. */
	return 0;
}

static int eie_post_reset(struct usb_interface *intf)
{
	struct eie *eie = usb_get_intfdata(intf);
	int err;

	if (!eie || eie->disconnected || intf != eie->intf0)
		return 0;
	atomic_set(&eie->midi_in_errors_in_row, 0);
	if (eie->engine_users) {
		err = eie_streams_start(eie, eie->rate ? eie->rate : 48000);
		dev_info(&intf->dev, "restarted after USB reset: %d\n", err);
	}
	mutex_unlock(&eie->engine_mutex);
	if (READ_ONCE(eie->midi_out_triggered))
		hrtimer_start(&eie->midi_timer, 0, HRTIMER_MODE_REL_SOFT);
	return 0;
}

static const struct usb_device_id eie_ids[] = {
	{ USB_DEVICE_INTERFACE_NUMBER(EIE_VENDOR_ID, EIE_PRODUCT_ID, 0) },
	{ }
};
MODULE_DEVICE_TABLE(usb, eie_ids);

static struct usb_driver eie_driver = {
	.name = "snd-akai-eie-pro",
	.id_table = eie_ids,
	.probe = eie_probe,
	.disconnect = eie_disconnect,
	.suspend = eie_suspend,
	.resume = eie_resume,
	.reset_resume = eie_resume,
	.pre_reset = eie_pre_reset,
	.post_reset = eie_post_reset,
};

module_usb_driver(eie_driver);
