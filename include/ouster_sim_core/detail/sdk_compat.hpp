// Copyright 2026 John C. Furey
// SPDX-License-Identifier: Apache-2.0

#pragma once

#if __has_include(<ouster/core/types.h>)
#include <ouster/core/lidar_frame.h>
#include <ouster/core/metadata.h>
#include <ouster/core/packet.h>
#include <ouster/core/types.h>
#include <ouster/core/xyzlut.h>
#else
#include <ouster/impl/packet_writer.h>
#include <ouster/lidar_scan.h>
#include <ouster/metadata.h>
#include <ouster/packet.h>
#include <ouster/types.h>
#include <ouster/xyzlut.h>
#endif

namespace ouster_sim_core::detail {

#if __has_include(<ouster/core/types.h>)
using SdkPacketWriter = ouster::sdk::core::PacketFormat;
using Scan = ouster::sdk::core::LidarFrame;
using Batcher = ouster::sdk::core::FrameBatcher;
#else
using SdkPacketWriter = ouster::sdk::core::impl::PacketWriter;
using Scan = ouster::sdk::core::LidarScan;
using Batcher = ouster::sdk::core::ScanBatcher;
#endif

class PacketWriter : public SdkPacketWriter {
public:
    explicit PacketWriter(const ouster::sdk::core::PacketFormat& format)
        : SdkPacketWriter(format) {}
};

inline bool batchPacket(Batcher& batcher, const ouster::sdk::core::LidarPacket& packet, Scan& scan)
{
#if __has_include(<ouster/core/types.h>)
    return batcher.batch(packet, scan);
#else
    return batcher(packet, scan);
#endif
}

}  // namespace ouster_sim_core::detail
