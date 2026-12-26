/*
 *  Point clouds of MPEG G-PCC as PLY files, by MPEG's own test model (TMC13,
 *  BSD-3-Clause): see gpcc_decode.h.
 *
 *  This file is part of the Bevara filters, LGPL-2.1-or-later.
 */
#include "gpcc_decode.h"

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <new>

#include "PCCTMC3Decoder.h"
#include "io_hls.h"
#include "pcc_chrono.h"
#include "pointset_processing.h"

/* The test model times itself; no clock is needed here. */
namespace pcc { namespace chrono {
utime_inc_children_clock::time_point utime_inc_children_clock::now() noexcept { return time_point(); }
} }

using namespace pcc;

namespace {

const AttributeDescription *find_attribute(const CloudFrame &f, KnownAttributeLabel label)
{
	for (const auto &a : f.attrDesc)
		if (a.attributeLabel == label)
			return &a;
	return nullptr;
}

/* What stops the decoder once it has given a cloud. */
struct Done {};

/* The first cloud of a sequence. */
struct Receiver : PCCTMC3Decoder3::Callbacks
{
	CloudFrame frame;
	bool have = false;

	void onOutputCloud(const CloudFrame &f) override
	{
		if (!f.cloud.getPointCount())
			return;
		frame = f;
		have = true;
		throw Done();
	}
};

unsigned char to_byte(int v)
{
	return (unsigned char)(v < 0 ? 0 : v > 255 ? 255 : v);
}

int write_ply(CloudFrame &f, GpccCloud *out)
{
	PCCPointSet3 &cloud = f.cloud;
	const size_t n = cloud.getPointCount();
	const AttributeDescription *colour = find_attribute(f, KnownAttributeLabel::kColour);
	const AttributeDescription *refl = find_attribute(f, KnownAttributeLabel::kReflectance);
	const bool rgb = colour && cloud.hasColors();
	const bool grey = !rgb && refl && cloud.hasReflectances();
	/* YCgCo has one bit more than the colours it stands for */
	const bool ycgco = rgb && colour->params.cicp_matrix_coefficients_idx == ColourMatrix::kYCgCo;
	const int depth = rgb ? colour->bitdepth - (ycgco ? 1 : 0) : 8;
	const int shift = depth > 8 ? depth - 8 : 0;
	char head[320];
	int len, top = 1;
	size_t i;

	if (!n)
		return GPCC_ERR_EMPTY;
	if (rgb && colour->params.cicp_matrix_coefficients_idx == ColourMatrix::kBt709)
		convertYCbCrBt709ToGbr(cloud);
	else if (ycgco)
		convertYCgCoRToGbr(colour->bitdepth - 1, cloud);
	if (grey)
	{
		/* the brightest hundredth is white: one shiny point does not darken all */
		std::vector<uint32_t> count(65536);
		size_t above = 0;
		for (i = 0; i < n; i++)
			count[(uint16_t)cloud.getReflectance(i)]++;
		for (top = 65535; top > 1; top--)
			if ((above += count[top]) > n / 100)
				break;
	}
	len = snprintf(head, sizeof(head),
		"ply\nformat binary_little_endian 1.0\nelement vertex %zu\nproperty float x\nproperty float y\nproperty float z\n%send_header\n",
		n, rgb || grey ? "property uchar red\nproperty uchar green\nproperty uchar blue\n" : "");
	const size_t each = rgb || grey ? 15 : 12;
	if (n > ((size_t)-1 - sizeof(head)) / each)
		return GPCC_ERR_MEMORY;
	out->size = (size_t)len + n * each;
	out->ply = (unsigned char *)malloc(out->size);
	if (!out->ply)
		return GPCC_ERR_MEMORY;
	memcpy(out->ply, head, (size_t)len);
	unsigned char *p = out->ply + len;
	/* in the unit of the source, around its origin */
	const double scale = f.outputUnitLength / (double)(1 << f.outputFpBits);
	for (i = 0; i < n; i++, p += each)
	{
		Vec3<double> at;
		float xyz[3];
		for (int k = 0; k < 3; k++)
			at[k] = cloud[i][k] * scale + f.outputOrigin[k] * f.outputUnitLength;
		at = toXyz(f.geometry_axis_order, at);
		for (int k = 0; k < 3; k++)
			xyz[k] = (float)at[k];
		memcpy(p, xyz, 12);
		if (rgb)
		{
			const auto &c = cloud.getColor(i);   /* green, blue, red */
			p[12] = to_byte(c[2] >> shift);
			p[13] = to_byte(c[0] >> shift);
			p[14] = to_byte(c[1] >> shift);
		}
		else if (grey)
			p[12] = p[13] = p[14] = to_byte((int)((uint16_t)cloud.getReflectance(i) * 255LL / top));
	}
	out->points = n;
	out->colours = rgb;
	out->reflectance = grey;
	return GPCC_OK;
}

uint32_t rd32(const unsigned char *p)
{
	return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3];
}

}  // namespace

int gpcc_probe(const unsigned char *data, size_t size)
{
	size_t at = 0;
	int units = 0;
	/* the parameter sets come first, one of the sequence among them */
	while (units < 3 && at + 5 <= size)
	{
		uint32_t len = rd32(data + at + 1);
		if (data[at] > 9 || !len || (!units && (data[at] != 0 || len < 8 || len > 4096)))
			return 0;
		units++;
		if (len > size - at - 5)
			return units > 1;      /* the rest is not there yet */
		at += 5 + (size_t)len;
	}
	return units > 1;
}

int gpcc_decode(const unsigned char *data, size_t size, GpccCloud *out)
{
	Receiver got;

	memset(out, 0, sizeof(*out));
	try
	{
		DecoderParams params{};
		PCCTMC3Decoder3 decoder(params);
		PayloadBuffer buf;
		size_t at = 0;
		bool sps = false, gps = false, geometry = false;
		while (at + 5 <= size)
		{
			uint32_t len = rd32(data + at + 1);
			const unsigned type = data[at];
			at += 5;
			if (len > size - at)
			{
				snprintf(out->message, sizeof(out->message), "The file is cut");
				len = (uint32_t)(size - at);
			}
			/* units of later versions, and data for the user */
			if (type < 9 && len)
			{
				/* what the decoder takes for granted: the sequence, then the
				   geometry's parameters, then a geometry for the attributes */
				const bool needs_gps = type == 2 || type == 4 || type >= 6;
				if ((type && !sps) || (needs_gps && !gps) || ((type == 4 || type == 7) && !geometry))
				{
					snprintf(out->message, sizeof(out->message), "The parameters are missing");
					return GPCC_ERR_DATA;
				}
				buf.type = PayloadType(type);
				buf.assign((const char *)data + at, (const char *)data + at + len);
				if (decoder.decompress(&buf, &got))
				{
					snprintf(out->message, sizeof(out->message), "The decoder refuses a unit of type %u", type);
					return GPCC_ERR_DATA;
				}
				sps |= type == 0;
				gps |= type == 1;
				geometry |= type == 2;
			}
			at += len;
		}
		if (geometry)
			decoder.decompress(nullptr, &got);
	}
	catch (const Done &)
	{
	}
	catch (const std::bad_alloc &)
	{
		snprintf(out->message, sizeof(out->message), "Out of memory");
		return GPCC_ERR_MEMORY;
	}
	catch (const std::exception &e)
	{
		snprintf(out->message, sizeof(out->message), "%s", e.what());
		return GPCC_ERR_DATA;
	}

	if (!got.have)
		return GPCC_ERR_EMPTY;
	try
	{
		return write_ply(got.frame, out);
	}
	catch (const std::exception &)
	{
		snprintf(out->message, sizeof(out->message), "Out of memory");
		return GPCC_ERR_MEMORY;
	}
}

void gpcc_free(GpccCloud *c)
{
	free(c->ply);
	c->ply = nullptr;
	c->size = 0;
}
