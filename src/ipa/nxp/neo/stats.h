/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright 2025-2026 NXP
 *
 * NXP NEO ISP Statistics
 *
 * Copyright (C) 2024, Ideas On Board
 */

#pragma once

#include <map>
#include <stdint.h>

#include <linux/nxp_neoisp.h>

#include <libcamera/base/class.h>
#include <libcamera/base/span.h>
#include <libipa/v4l2_stats.h>

namespace libcamera {

namespace ipa::nxpneo {

enum class BlockStatsType : uint16_t {
	RCTemp,
	RDrc,
	RAf,
	RBnr,
	RNr,
	REe,
	RDf,
	MCTemp,
	MRgbIr,
	MHist,
	MDrc,
};

namespace details {

template<BlockStatsType S>
struct block_stats_type {
};

#define NXPNEO_BLOCK_STATS_TYPE(id, blockId, blockStruct)              \
	template<>                                                     \
	struct block_stats_type<BlockStatsType::blockId> {             \
		using type = struct neoisp_##blockStruct##_stats_es;   \
		using stat = struct neoisp_##blockStruct##_stats_s;    \
		static constexpr neoisp_stats_block_type_e blockType = \
			NEOISP_STATS_BLK_##id;                         \
	};

NXPNEO_BLOCK_STATS_TYPE(RCTEMP, RCTemp, ctemp_reg)
NXPNEO_BLOCK_STATS_TYPE(RDRC, RDrc, drc_reg)
NXPNEO_BLOCK_STATS_TYPE(RAF, RAf, af_reg)
NXPNEO_BLOCK_STATS_TYPE(RBNR, RBnr, bnr_reg)
NXPNEO_BLOCK_STATS_TYPE(RNR, RNr, nr_reg)
NXPNEO_BLOCK_STATS_TYPE(REE, REe, ee_reg)
NXPNEO_BLOCK_STATS_TYPE(RDF, RDf, df_reg)
NXPNEO_BLOCK_STATS_TYPE(MCTEMP, MCTemp, ctemp_mem)
NXPNEO_BLOCK_STATS_TYPE(MRGBIR, MRgbIr, rgbir_mem)
NXPNEO_BLOCK_STATS_TYPE(MHIST, MHist, hist_mem)
NXPNEO_BLOCK_STATS_TYPE(MDRC, MDrc, drc_mem)

struct stats_traits {
	using id_type = BlockStatsType;

	template<id_type Id>
	using id_to_details = block_stats_type<Id>;
};

} /* namespace details */

class NxpNeoStats : public V4L2Stats<details::stats_traits>
{
public:
	static constexpr unsigned int kVersion = V4L2_ISP_VERSION_V1;

	NxpNeoStats(Span<uint8_t> data)
		: V4L2Stats(data, kVersion)
	{
	}

	template<details::stats_traits::id_type id>
	auto block() const
	{
		using TBlock = typename details::block_stats_type<id>::type;
		using TStat = typename details::block_stats_type<id>::stat;

		const TBlock *blk = V4L2Stats<details::stats_traits>::template block<id>();
		if (!blk)
			return static_cast<const TStat *>(nullptr);

		return reinterpret_cast<const TStat *>(
			reinterpret_cast<const uint8_t *>(blk) + sizeof(v4l2_isp_block_header));
	}
};

} /* namespace ipa::nxpneo */

} /* namespace libcamera */
