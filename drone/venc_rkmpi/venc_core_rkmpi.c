/* venc_core_rkmpi.c -- venc_core.h on Rockchip RV1103/RV1106 (rockit MPI +
 * rkaiq), for the Luckfox Pico with the SC3336 camera. The counterpart of
 * drone/venc/venc_core.c; which one is built is CMake's MABUR_VENC.
 *
 * Pipeline: sensor -> ISP (rkaiq runs AE/AWB) -> VI channel 0 -> VENC channel
 * 0 (H.265 CBR) -> encoder thread -> the /mabur_f frame ring. The verbs hold
 * g_lock and check g_chn_up under it, so none reaches a channel a restart has
 * destroyed.
 *
 * A proof of concept: docs/luckfox-rv1103.md lists what is not ported. */
#include "venc_core.h"

#include "first_vcl.h"
#include "idr_rate_limit.h"
#include "timing.h"
#include "venc_frame_ring.h"

#include "rk_mpi_mb.h"
#include "rk_mpi_sys.h"
#include "rk_mpi_venc.h"
#include "rk_mpi_vi.h"

#include "rk_aiq_user_api2_ae.h"
#include "rk_aiq_user_api2_imgproc.h"
#include "rk_aiq_user_api2_sysctl.h"

#include <pthread.h>
#include <stdio.h>
#include <string.h>

#define CHN 0
/* The stock SC3336 driver's only linear mode is 2304x1296 at 30 fps. */
#define SENSOR_FPS 30
#define SENSOR_W 2304
#define SENSOR_H 1296
#define GET_STREAM_TIMEOUT_MS 200
#define NO_FRAME_FAULT_US 5000000u

static pthread_mutex_t g_lock = PTHREAD_MUTEX_INITIALIZER;
static VencCallbacks g_cb;
static int g_session;       /* RK_MPI_SYS_Init .. Exit */
static int g_vi_up, g_chn_up, g_bound;
static rk_aiq_sys_ctx_t *g_aiq;
static venc_frame_ring_t *g_ring;
static pthread_t g_thread;
static int g_thread_up;
static int g_stop;
static uint32_t g_frames;
static int g_kbps = -1;

static const MPP_CHN_S kVi = {RK_ID_VI, 0, CHN};
static const MPP_CHN_S kVenc = {RK_ID_VENC, 0, CHN};

static int rk_fail(const char *what, int rc)
{
	fprintf(stderr, "ERROR: venc: %s failed (0x%x)\n", what, (unsigned)rc);
	return -1;
}

/* ── ISP ──────────────────────────────────────────────────────────────── */

static int isp_start(const VencCfg *cfg)
{
	rk_aiq_static_info_t info;
	Uapi_ExpSwAttrV2_t ae;
	int rc;

	memset(&info, 0, sizeof(info));
	rc = rk_aiq_uapi2_sysctl_enumStaticMetasByPhyId(0, &info);
	if (rc != 0)
		return rk_fail("camera not found: enumStaticMetasByPhyId", rc);
	printf("> venc: camera %s, IQ files in %s\n",
		info.sensor_info.sensor_name, cfg->sensor_bin);
	rk_aiq_uapi2_sysctl_preInit_devBufCnt(info.sensor_info.sensor_name,
		"rkraw_rx", 2);
	g_aiq = rk_aiq_uapi2_sysctl_init(info.sensor_info.sensor_name,
		cfg->sensor_bin, NULL, NULL);
	if (!g_aiq)
		return rk_fail("rkaiq init", 0);
	rc = rk_aiq_uapi2_sysctl_prepare(g_aiq, 0, 0, RK_AIQ_WORKING_MODE_NORMAL);
	if (rc != 0)
		return rk_fail("rkaiq prepare", rc);
	rc = rk_aiq_uapi2_sysctl_start(g_aiq);
	if (rc != 0)
		return rk_fail("rkaiq start", rc);

	/* Fixed rate: by default auto exposure slows the sensor in the dark. */
	rc = rk_aiq_user_api2_ae_getExpSwAttr(g_aiq, &ae);
	if (rc == 0) {
		ae.stAuto.stFrmRate.isFpsFix = true;
		ae.stAuto.stFrmRate.FpsValue = SENSOR_FPS;
		rc = rk_aiq_user_api2_ae_setExpSwAttr(g_aiq, ae);
	}
	if (rc != 0)
		fprintf(stderr, "WARN: venc: fixed sensor rate not set (%d)\n", rc);
	if ((cfg->mirror || cfg->flip) &&
	    rk_aiq_uapi2_setMirrorFlip(g_aiq, cfg->mirror, cfg->flip, 0) != 0)
		fprintf(stderr, "WARN: venc: mirror/flip not applied\n");
	return 0;
}

/* ── Capture and encoder channels ─────────────────────────────────────── */

static int vi_start(const VencCfg *cfg)
{
	VI_DEV_ATTR_S dev;
	VI_DEV_BIND_PIPE_S pipe;
	VI_CHN_ATTR_S chn;
	int rc;

	memset(&dev, 0, sizeof(dev));
	memset(&pipe, 0, sizeof(pipe));
	memset(&chn, 0, sizeof(chn));
	if (RK_MPI_VI_GetDevAttr(0, &dev) == RK_ERR_VI_NOT_CONFIG) {
		rc = RK_MPI_VI_SetDevAttr(0, &dev);
		if (rc != RK_SUCCESS)
			return rk_fail("VI_SetDevAttr", rc);
	}
	if (RK_MPI_VI_GetDevIsEnable(0) != RK_SUCCESS) {
		rc = RK_MPI_VI_EnableDev(0);
		if (rc != RK_SUCCESS)
			return rk_fail("VI_EnableDev", rc);
		pipe.u32Num = 1;
		pipe.PipeId[0] = 0;
		rc = RK_MPI_VI_SetDevBindPipe(0, &pipe);
		if (rc != RK_SUCCESS)
			return rk_fail("VI_SetDevBindPipe", rc);
	}

	chn.stIspOpt.u32BufCount = 2;
	chn.stIspOpt.enMemoryType = VI_V4L2_MEMORY_TYPE_DMABUF;
	chn.stIspOpt.stMaxSize.u32Width = SENSOR_W;
	chn.stIspOpt.stMaxSize.u32Height = SENSOR_H;
	chn.stSize.u32Width = cfg->width;
	chn.stSize.u32Height = cfg->height;
	chn.enPixelFormat = RK_FMT_YUV420SP;
	chn.enCompressMode = COMPRESS_MODE_NONE;
	rc = RK_MPI_VI_SetChnAttr(0, CHN, &chn);
	if (rc != RK_SUCCESS)
		return rk_fail("VI_SetChnAttr", rc);
	rc = RK_MPI_VI_EnableChn(0, CHN);
	if (rc != RK_SUCCESS)
		return rk_fail("VI_EnableChn", rc);
	g_vi_up = 1;
	return 0;
}

static int venc_start(const VencCfg *cfg)
{
	VENC_CHN_ATTR_S attr;
	VENC_RECV_PIC_PARAM_S recv;
	uint32_t gop = venc_cfg_gop_frames(cfg->gop_s, cfg->fps);
	int rc;

	memset(&attr, 0, sizeof(attr));
	attr.stVencAttr.enType = RK_VIDEO_ID_HEVC;
	attr.stVencAttr.enPixelFormat = RK_FMT_YUV420SP;
	attr.stVencAttr.u32Profile = H265E_PROFILE_MAIN;
	attr.stVencAttr.u32MaxPicWidth = cfg->width;
	attr.stVencAttr.u32MaxPicHeight = cfg->height;
	attr.stVencAttr.u32PicWidth = cfg->width;
	attr.stVencAttr.u32PicHeight = cfg->height;
	attr.stVencAttr.u32VirWidth = (cfg->width + 15u) & ~15u;
	attr.stVencAttr.u32VirHeight = cfg->height;
	/* The stock camera app's sizing on this 64 MB board. */
	attr.stVencAttr.u32StreamBufCnt = 4;
	attr.stVencAttr.u32BufSize = cfg->width * cfg->height / 2u;
	attr.stVencAttr.enMirror = MIRROR_NONE;

	/* Two temporal layers put a non-referenced frame after every base
	 * frame: the 1:1 split of venc.ref_base = ref_enhance = 1. The GOP is
	 * kept a whole number of those pairs. */
	if (cfg->ref_base != 0) {
		attr.stGopAttr.enGopMode = VENC_GOPMODE_TSVC2;
		gop = gop < 2 ? 2 : gop & ~1u;
	} else {
		attr.stGopAttr.enGopMode = VENC_GOPMODE_NORMALP;
	}
	attr.stRcAttr.enRcMode = VENC_RC_MODE_H265CBR;
	attr.stRcAttr.stH265Cbr.u32BitRate = VENC_BOOT_BITRATE_KBPS;
	attr.stRcAttr.stH265Cbr.u32Gop = gop;
	attr.stRcAttr.stH265Cbr.u32StatTime = 1;
	attr.stRcAttr.stH265Cbr.u32SrcFrameRateNum = SENSOR_FPS;
	attr.stRcAttr.stH265Cbr.u32SrcFrameRateDen = 1;
	attr.stRcAttr.stH265Cbr.fr32DstFrameRateNum = cfg->fps;
	attr.stRcAttr.stH265Cbr.fr32DstFrameRateDen = 1;

	rc = RK_MPI_VENC_CreateChn(CHN, &attr);
	if (rc != RK_SUCCESS)
		return rk_fail("VENC_CreateChn", rc);
	g_chn_up = 1;
	memset(&recv, 0, sizeof(recv));
	recv.s32RecvPicNum = -1;
	rc = RK_MPI_VENC_StartRecvFrame(CHN, &recv);
	if (rc != RK_SUCCESS)
		return rk_fail("VENC_StartRecvFrame", rc);
	return 0;
}

/* ── Encoder thread ───────────────────────────────────────────────────── */

static void publish(const VENC_STREAM_S *s, const uint8_t *au, uint32_t len)
{
	VencFrameMeta meta;
	const long vcl = first_vcl_offset(au, len);
	const int type = vcl < 0 ? -1 : (au[vcl] >> 1) & 0x3F;
	const uint64_t pts = s->pstPack[0].u64PTS;
	const uint64_t age = wb_monotonic_us() - pts;

	/* The NAL types decide which frames the link may drop, and only the
	 * hardware can show what the encoder really emits: say it once. */
	if (g_frames < 6) {
		printf("> venc: frame %u: nal type %d, %u bytes, %u packs\n",
			(unsigned)g_frames, type, (unsigned)len,
			(unsigned)s->u32PackCount);
		fflush(stdout);
	}
	__atomic_fetch_add(&g_frames, 1, __ATOMIC_RELAXED);

	memset(&meta, 0, sizeof(meta));
	meta.pts = (uint32_t)pts;
	meta.codec = VENC_FRAME_CODEC_H265;
	/* VI stamps frames with CLOCK_MONOTONIC. 0 = unknown. */
	meta.enc_us = age < 1000000u ? (uint16_t)(age > 65535 ? 65535 : age) : 0;
	if (type == 19 || type == 20)
		meta.flags = VENC_FRAME_FLAG_IDR;
	else if (type == 0) /* TRAIL_N, the only type the link treats as droppable */
		meta.flags = VENC_FRAME_FLAG_ENHANCE;

	if (venc_frame_ring_write(g_ring, &meta, au, len) != 0 &&
	    !(meta.flags & VENC_FRAME_FLAG_ENHANCE) && g_cb.on_chain_break)
		g_cb.on_chain_break(g_cb.user);
}

static void *encoder_thread(void *arg)
{
	VENC_PACK_S packs[8];
	VENC_STREAM_S s;
	uint64_t last = wb_monotonic_us();

	(void)arg;
	while (!__atomic_load_n(&g_stop, __ATOMIC_ACQUIRE)) {
		memset(&s, 0, sizeof(s));
		memset(packs, 0, sizeof(packs));
		s.pstPack = packs;
		if (RK_MPI_VENC_GetStream(CHN, &s, GET_STREAM_TIMEOUT_MS) != RK_SUCCESS) {
			if (wb_monotonic_us() - last > NO_FRAME_FAULT_US) {
				if (g_cb.on_fault)
					g_cb.on_fault(g_cb.user, "no frame for 5 s");
				return NULL;
			}
			continue;
		}
		last = wb_monotonic_us();
		/* Unsplit, one pack is one whole access unit. */
		const uint8_t *au = RK_MPI_MB_Handle2VirAddr(packs[0].pMbBlk);
		if (au && packs[0].u32Len)
			publish(&s, au, packs[0].u32Len);
		RK_MPI_VENC_ReleaseStream(CHN, &s);
	}
	return NULL;
}

/* ── Lifecycle (g_lock held) ──────────────────────────────────────────── */

static void pipeline_stop(void)
{
	__atomic_store_n(&g_stop, 1, __ATOMIC_RELEASE);
	if (g_thread_up)
		pthread_join(g_thread, NULL);
	g_thread_up = 0;
	if (g_bound)
		RK_MPI_SYS_UnBind(&kVi, &kVenc);
	g_bound = 0;
	if (g_chn_up) {
		RK_MPI_VENC_StopRecvFrame(CHN);
		RK_MPI_VENC_DestroyChn(CHN);
	}
	g_chn_up = 0;
	if (g_vi_up) {
		RK_MPI_VI_DisableChn(0, CHN);
		RK_MPI_VI_DisableDev(0);
	}
	g_vi_up = 0;
	if (g_aiq) {
		rk_aiq_uapi2_sysctl_stop(g_aiq, false);
		rk_aiq_uapi2_sysctl_deinit(g_aiq);
	}
	g_aiq = NULL;
	if (g_ring)
		venc_frame_ring_destroy(g_ring);
	g_ring = NULL;
	g_kbps = -1;
}

static int cfg_ok(const VencCfg *cfg)
{
	if (cfg->fps > SENSOR_FPS) {
		fprintf(stderr, "ERROR: venc.fps %u: this camera gives %d at most\n",
			(unsigned)cfg->fps, SENSOR_FPS);
		return 0;
	}
	if (cfg->width > SENSOR_W || cfg->height > SENSOR_H) {
		fprintf(stderr, "ERROR: venc.size: this camera gives %dx%d at most\n",
			SENSOR_W, SENSOR_H);
		return 0;
	}
	if (cfg->slices > 1) {
		fprintf(stderr, "ERROR: venc.slices must be 1 on this board\n");
		return 0;
	}
	if (cfg->ref_base != 0 && (cfg->ref_base != 1 || cfg->ref_enhance != 1)) {
		fprintf(stderr, "ERROR: venc.ref_base/ref_enhance must be 1/1, or "
			"ref_base 0, on this board\n");
		return 0;
	}
	return 1;
}

static int pipeline_start(const VencCfg *cfg)
{
	int rc;

	if (!cfg_ok(cfg))
		return -1;
	printf("> venc: not ported to this board, ignored: qp_delta, max_ipprop, "
		"min_iqp, superframe_p_pct, intra_refresh_*, roi, ae_fps, awb_fps\n");
	g_ring = venc_frame_ring_create(VENC_RING_NAME, 4, 384 * 1024);
	if (!g_ring) {
		rk_fail("frame ring", 0);
		goto fail;
	}
	if (isp_start(cfg) != 0 || vi_start(cfg) != 0 || venc_start(cfg) != 0)
		goto fail;
	rc = RK_MPI_SYS_Bind(&kVi, &kVenc);
	if (rc != RK_SUCCESS) {
		rk_fail("SYS_Bind", rc);
		goto fail;
	}
	g_bound = 1;
	__atomic_store_n(&g_stop, 0, __ATOMIC_RELEASE);
	if (pthread_create(&g_thread, NULL, encoder_thread, NULL) != 0) {
		rk_fail("encoder thread", 0);
		goto fail;
	}
	g_thread_up = 1;
	pthread_setname_np(g_thread, "venc-enc");
	printf("> venc: started (%ux%u@%u, rkmpi)\n", (unsigned)cfg->width,
		(unsigned)cfg->height, (unsigned)cfg->fps);
	fflush(stdout);
	return 0;
fail:
	pipeline_stop();
	return -1;
}

static void session_close(void)
{
	pipeline_stop();
	if (g_session)
		RK_MPI_SYS_Exit();
	g_session = 0;
	memset(&g_cb, 0, sizeof(g_cb));
}

int venc_core_start(const VencCfg *cfg, const VencCallbacks *cb)
{
	int rc = -1;

	if (!cfg)
		return -1;
	pthread_mutex_lock(&g_lock);
	if (!g_session) {
		if (cb)
			g_cb = *cb;
		rc = RK_MPI_SYS_Init();
		if (rc != RK_SUCCESS) {
			rc = rk_fail("SYS_Init", rc);
		} else {
			g_session = 1;
			rc = pipeline_start(cfg);
		}
		if (rc != 0)
			session_close();
	}
	pthread_mutex_unlock(&g_lock);
	return rc;
}

void venc_core_stop(void)
{
	pthread_mutex_lock(&g_lock);
	session_close();
	pthread_mutex_unlock(&g_lock);
}

int venc_core_restart(const VencCfg *cfg)
{
	int rc = -1;

	pthread_mutex_lock(&g_lock);
	if (cfg && g_session) {
		pipeline_stop();
		rc = pipeline_start(cfg);
	}
	pthread_mutex_unlock(&g_lock);
	return rc;
}

int venc_core_preload(void)
{
	return 0; /* the media libraries are linked, not dlopened */
}

/* ── Verbs ────────────────────────────────────────────────────────────── */

/* Writes a new bitrate and/or output rate; 0 keeps the current one. */
static int set_rate(uint32_t kbps, uint32_t fps)
{
	VENC_CHN_ATTR_S attr;
	int rc = -1;

	pthread_mutex_lock(&g_lock);
	if (g_chn_up && RK_MPI_VENC_GetChnAttr(CHN, &attr) == RK_SUCCESS) {
		if (kbps)
			attr.stRcAttr.stH265Cbr.u32BitRate =
				kbps < VENC_BITRATE_MIN_KBPS ? VENC_BITRATE_MIN_KBPS :
				kbps > VENC_BITRATE_MAX_KBPS ? VENC_BITRATE_MAX_KBPS : kbps;
		if (fps)
			attr.stRcAttr.stH265Cbr.fr32DstFrameRateNum =
				fps > SENSOR_FPS ? SENSOR_FPS : fps;
		rc = RK_MPI_VENC_SetChnAttr(CHN, &attr) == RK_SUCCESS ? 0 : -1;
		if (rc == 0 && kbps)
			__atomic_store_n(&g_kbps, (int)kbps, __ATOMIC_RELAXED);
	}
	pthread_mutex_unlock(&g_lock);
	return rc;
}

int venc_set_bitrate_kbps(int kbps)
{
	return kbps > 0 ? set_rate((uint32_t)kbps, 0) : -1;
}

int venc_set_fps(int fps)
{
	return fps > 0 ? set_rate(0, (uint32_t)fps) : -1;
}

int venc_request_idr(void)
{
	int rc = -1;

	pthread_mutex_lock(&g_lock);
	if (g_chn_up)
		rc = !idr_rate_limit_allow(CHN) ||
			RK_MPI_VENC_RequestIDR(CHN, RK_FALSE) == RK_SUCCESS ? 0 : -1;
	pthread_mutex_unlock(&g_lock);
	return rc;
}

/* RcAgent re-sends a refused ROI every tick, so "ignored" must read as done. */
int venc_set_roi_qp(int qp) { (void)qp; return 0; }
int venc_set_sensor_offset(int mfps) { (void)mfps; return 0; }

int venc_set_qp_delta(int v) { (void)v; return -1; }
int venc_set_max_ipprop(int v) { (void)v; return -1; }
int venc_set_superframe_p_pct(int v) { (void)v; return -1; }
int venc_set_min_iqp(int v) { (void)v; return -1; }
int venc_set_max_iqp(int v) { (void)v; return -1; }

/* ── Signals ──────────────────────────────────────────────────────────── */

void venc_get_stats(VencStats *out)
{
	venc_frame_ring_fill_t fill;

	if (!out)
		return;
	memset(out, 0, sizeof(*out));
	out->cur_bitrate_kbps = __atomic_load_n(&g_kbps, __ATOMIC_RELAXED);
	out->frames_encoded = __atomic_load_n(&g_frames, __ATOMIC_RELAXED);
	/* A restart holds the lock for as long as the camera takes to come
	 * back, and the caller is the agent thread: skip rather than wait. */
	if (pthread_mutex_trylock(&g_lock) != 0)
		return;
	if (venc_frame_ring_get_fill(g_ring, &fill) == 0) {
		out->full_drops = fill.full_drops;
		out->ring_fill_pct = fill.fill_pct;
	}
	pthread_mutex_unlock(&g_lock);
}

uint64_t venc_cur_pts_us(void)
{
	return wb_monotonic_us(); /* the clock VI stamps frames with */
}

int venc_snapshot_jpeg(uint8_t **out, size_t *out_len, int quality)
{
	(void)quality;
	if (out)
		*out = NULL;
	if (out_len)
		*out_len = 0;
	return -1;
}

/* No second encoder channel, so no onboard recorder. */
void venc_record_configure(const VencRecordConfig *cfg, VencRecordSink sink, void *user)
{
	(void)sink;
	(void)user;
	if (cfg && cfg->enabled)
		fprintf(stderr, "WARN: venc: [record] is not ported to this board\n");
}
int venc_record_start(void) { return -1; }
void venc_record_stop(void) {}
void venc_record_request_idr(void) {}
