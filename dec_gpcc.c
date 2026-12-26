/*
 *			GPAC - Multimedia Framework C SDK
 *
 *  This file is part of GPAC / G-PCC point cloud decoder filter
 *
 *  Point clouds of MPEG G-PCC (ISO/IEC 23090-9). What leaves is a file, in PLY,
 *  that a viewer of 3D models draws: mesh3d, as a picture or as a scene. A
 *  sequence gives its first cloud.
 *
 *  This file is part of the Bevara filters, LGPL-2.1-or-later.
 */

#include <gpac/filters.h>
#include <gpac/constants.h>
#include <string.h>

#include "gpcc_decode.h"

#ifdef __EMSCRIPTEN__
#include <emscripten/emscripten.h>
#else
#define EMSCRIPTEN_KEEPALIVE
#endif

typedef struct
{
	GF_FilterPid *ipid, *opid;
	Bool done;
} GF_GPCCDecCtx;

static GF_Err gpccdec_configure_pid(GF_Filter *filter, GF_FilterPid *pid, Bool is_remove)
{
	GF_GPCCDecCtx *ctx = (GF_GPCCDecCtx *)gf_filter_get_udta(filter);
	if (is_remove)
	{
		if (ctx->opid)
		{
			gf_filter_pid_remove(ctx->opid);
			ctx->opid = NULL;
		}
		ctx->ipid = NULL;
		return GF_OK;
	}
	if (!gf_filter_pid_check_caps(pid))
		return GF_NOT_SUPPORTED;
	ctx->ipid = pid;
	/* the whole file in one packet */
	gf_filter_pid_set_framing_mode(pid, GF_TRUE);
	return GF_OK;
}

static Bool gpccdec_process_event(GF_Filter *filter, const GF_FilterEvent *evt)
{
	/* what draws the PLY file seeks in it, not in this one */
	return GF_FALSE;
}

static GF_Err gpccdec_process(GF_Filter *filter)
{
	GF_GPCCDecCtx *ctx = (GF_GPCCDecCtx *)gf_filter_get_udta(filter);
	GF_FilterPacket *pck, *dst;
	GpccCloud cloud;
	const u8 *data;
	u8 *output;
	u32 size;
	int res;

	if (ctx->done)
		return GF_EOS;
	pck = gf_filter_pid_get_packet(ctx->ipid);
	if (!pck)
	{
		if (gf_filter_pid_is_eos(ctx->ipid))
		{
			ctx->done = GF_TRUE;
			return GF_EOS;
		}
		return GF_OK;
	}
	data = gf_filter_pck_get_data(pck, &size);
	if (!data)
	{
		gf_filter_pid_drop_packet(ctx->ipid);
		return GF_IO_ERR;
	}
	ctx->done = GF_TRUE;
	res = gpcc_decode(data, size, &cloud);
	gf_filter_pid_drop_packet(ctx->ipid);
	if (res)
	{
		GF_Err e = (res == GPCC_ERR_MEMORY) ? GF_OUT_OF_MEM : GF_NON_COMPLIANT_BITSTREAM;
		GF_LOG(GF_LOG_ERROR, GF_LOG_CODEC, ("[GPCCDec] %s\n", cloud.message[0] ? cloud.message : (res == GPCC_ERR_MEMORY) ? "Out of memory" : (res == GPCC_ERR_EMPTY) ? "No point in this file" : "Damaged file"));
		gpcc_free(&cloud);
		/* no output pid yet: without this, the session waits for one */
		gf_filter_setup_failure(filter, e);
		return e;
	}
	if (cloud.message[0])
		GF_LOG(GF_LOG_WARNING, GF_LOG_CODEC, ("[GPCCDec] %s\n", cloud.message));
	GF_LOG(GF_LOG_INFO, GF_LOG_CODEC, ("[GPCCDec] %u points%s\n", (u32)cloud.points, cloud.colours ? " in colour" : cloud.reflectance ? " with their reflectance" : ""));

	ctx->opid = gf_filter_pid_new(filter);
	if (ctx->opid)
	{
		gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_STREAM_TYPE, &PROP_UINT(GF_STREAM_FILE));
		gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_FILE_EXT, &PROP_STRING("ply"));
		gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_MIME, &PROP_STRING("model/ply"));
	}
	dst = (ctx->opid && (cloud.size < 0xFFFFFFFF)) ? gf_filter_pck_new_alloc(ctx->opid, (u32)cloud.size, &output) : NULL;
	if (!dst)
	{
		gpcc_free(&cloud);
		return GF_OUT_OF_MEM;
	}
	memcpy(output, cloud.ply, cloud.size);
	gpcc_free(&cloud);
	gf_filter_pck_set_framing(dst, GF_TRUE, GF_TRUE);
	gf_filter_pck_set_sap(dst, GF_FILTER_SAP_1);
	gf_filter_pck_send(dst);
	gf_filter_pid_set_eos(ctx->opid);
	return GF_EOS;
}

static const char *gpccdec_probe_data(const u8 *data, u32 size, GF_FilterProbeScore *score)
{
	if (!gpcc_probe(data, size))
		return NULL;
	*score = GF_FPROBE_MAYBE_SUPPORTED;
	return "application/x-gpcc";
}

static const GF_FilterCapability GPCCDecCaps[] =
	{
		CAP_UINT(GF_CAPS_INPUT, GF_PROP_PID_STREAM_TYPE, GF_STREAM_FILE),
		CAP_STRING(GF_CAPS_INPUT, GF_PROP_PID_FILE_EXT, "gpcc"),
		CAP_STRING(GF_CAPS_INPUT, GF_PROP_PID_MIME, "application/x-gpcc"),
		CAP_UINT(GF_CAPS_OUTPUT, GF_PROP_PID_STREAM_TYPE, GF_STREAM_FILE),
};

GF_FilterRegister GPCCDecoderRegister = {
	.name = "gpccdec",
	GF_FS_SET_DESCRIPTION("G-PCC point cloud decoder")
		GF_FS_SET_HELP("This filter decodes point clouds compressed with MPEG G-PCC (ISO/IEC 23090-9) into PLY files, that a viewer of 3D models draws. A sequence gives its first cloud.")
			.private_size = sizeof(GF_GPCCDecCtx),
	/* a filter that turns a file into another one is only taken in the middle of a
	   chain with this flag: from the network to a scene of the compositor, say */
	.flags = GF_FS_REG_HIDE_WEIGHT,
	SETCAPS(GPCCDecCaps),
	.configure_pid = gpccdec_configure_pid,
	.process = gpccdec_process,
	.process_event = gpccdec_process_event,
	.probe_data = gpccdec_probe_data,
};

const GF_FilterRegister *EMSCRIPTEN_KEEPALIVE gpccdec_register(GF_FilterSession *session)
{
	return &GPCCDecoderRegister;
}
#include "filter_register.h"
__attribute__((constructor))
void register_gpccdec(void) {
    gf_filter_auto_register("gpccdec", gpccdec_register);
}
