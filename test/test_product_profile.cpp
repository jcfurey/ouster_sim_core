// Copyright 2026 John C. Furey
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <cmath>

#include "ouster_sim_core/product_profile.hpp"

namespace ouster_sim_core {
namespace {

OusterProductProfile profile(
    const char * product, const char * revision,
    int firmware_major = 3, int firmware_minor = 1,
    int beams = 128, bool low_data = false)
{
    OusterProductProfileRequest request;
    request.product_line = product;
    request.hardware_revision = revision;
    request.firmware_major = firmware_major;
    request.firmware_minor = firmware_minor;
    request.beam_count = beams;
    request.low_data_profile = low_data;
    return resolveOusterProductProfile(request);
}

TEST(OusterProductProfile, CoversPublishedProductGenerations)
{
    const auto gen1 = profile("OS1-64", "gen1", 2, 2, 64);
    EXPECT_EQ(gen1.generation, OusterGeneration::Gen1);
    EXPECT_DOUBLE_EQ(gen1.detection_range_10_d90_m, 50.0);
    EXPECT_DOUBLE_EQ(gen1.detection_range_80_d90_m, 110.0);
    EXPECT_DOUBLE_EQ(gen1.minimum_range_m, 0.8);
    EXPECT_EQ(gen1.max_returns, 1);

    for (const char * revision : {"revC", "revD", "rev05"}) {
        const auto os1 = profile("OS1-64", revision, 2, 5, 64);
        EXPECT_EQ(os1.generation, OusterGeneration::Gen2);
        EXPECT_DOUBLE_EQ(os1.detection_range_10_d90_m, 45.0);
        EXPECT_DOUBLE_EQ(os1.detection_range_80_d90_m, 100.0);
        EXPECT_DOUBLE_EQ(os1.representable_range_m, 270.0);
        EXPECT_EQ(os1.max_returns, 1);
    }

    for (const char * revision : {"rev06", "rev06.2"}) {
        const auto os1 = profile("OS1-128", revision, 2, 5);
        EXPECT_EQ(os1.generation, OusterGeneration::Gen2);
        EXPECT_EQ(os1.max_returns, 2);
    }

    EXPECT_DOUBLE_EQ(
        profile("OS2-128", "rev06", 2, 4).representable_range_m,
        465.0);

    const auto rev7 = profile("OS1-128", "rev07");
    EXPECT_EQ(rev7.generation, OusterGeneration::Gen3);
    EXPECT_DOUBLE_EQ(rev7.detection_range_10_d90_m, 90.0);
    EXPECT_DOUBLE_EQ(rev7.detection_range_80_d90_m, 170.0);

    const auto rev8 = profile("OS1MAX-256", "rev08", 4, 0, 256);
    EXPECT_EQ(rev8.generation, OusterGeneration::Gen4);
    EXPECT_EQ(rev8.model, OusterModel::OS1Max);
    EXPECT_DOUBLE_EQ(rev8.detection_range_10_d90_m, 200.0);
    EXPECT_DOUBLE_EQ(rev8.detection_range_80_d90_m, 350.0);
    EXPECT_DOUBLE_EQ(rev8.representable_range_m, 500.0);
}

TEST(OusterProductProfile, CoversEveryRev8Model)
{
    const auto os0 = profile("OS0-128", "rev08", 4, 0);
    const auto os1 = profile("OS1-128", "rev08", 4, 0);
    const auto dome = profile("OSDome-128", "rev08", 4, 0);
    const auto max = profile("OS1MAX-256", "rev08", 4, 0, 256);

    for (const auto * value : {&os0, &os1, &dome, &max}) {
        EXPECT_TRUE(value->supported);
        EXPECT_EQ(value->generation, OusterGeneration::Gen4);
        EXPECT_DOUBLE_EQ(value->representable_range_m, 500.0);
    }
    EXPECT_DOUBLE_EQ(os0.detection_range_10_d90_m, 35.0);
    EXPECT_DOUBLE_EQ(os1.detection_range_10_d90_m, 90.0);
    EXPECT_DOUBLE_EQ(dome.detection_range_10_d90_m, 20.0);
    EXPECT_DOUBLE_EQ(dome.precision_min_std_m, 0.005);
    EXPECT_DOUBLE_EQ(dome.precision_max_std_m, 0.050);
    EXPECT_DOUBLE_EQ(max.detection_range_10_d90_m, 200.0);
}

TEST(OusterProductProfile, CoversEveryRev7Model)
{
    const auto os0 = profile("OS0-128", "rev07");
    const auto os1 = profile("OS1-64", "rev07", 3, 1, 64);
    const auto os2 = profile("OS2-128", "rev07", 2, 5);
    const auto dome = profile("OSDome-128", "rev07");

    EXPECT_DOUBLE_EQ(os0.detection_range_10_d90_m, 35.0);
    EXPECT_DOUBLE_EQ(os0.detection_range_80_d90_m, 75.0);
    EXPECT_DOUBLE_EQ(os1.detection_range_10_d90_m, 90.0);
    EXPECT_DOUBLE_EQ(os1.detection_range_80_d90_m, 170.0);
    EXPECT_DOUBLE_EQ(os2.detection_range_10_d90_m, 200.0);
    EXPECT_DOUBLE_EQ(os2.detection_range_80_d90_m, 350.0);
    EXPECT_DOUBLE_EQ(os2.minimum_range_m, 0.8);
    EXPECT_DOUBLE_EQ(dome.detection_range_10_d90_m, 20.0);
    EXPECT_DOUBLE_EQ(dome.detection_range_80_d90_m, 45.0);
    EXPECT_DOUBLE_EQ(dome.representable_range_m, 233.0);
    EXPECT_TRUE(os0.supported);
    EXPECT_TRUE(os1.supported);
    EXPECT_TRUE(os2.supported);
    EXPECT_TRUE(dome.supported);
}

TEST(OusterProductProfile, RecordedRev7ModelsCarryMeasuredSignalResponses)
{
    const auto os0 = profile("OS0-128", "rev07");
    const auto os1 = profile("OS1-64", "rev07", 3, 2, 64);
    const auto os1_71 = profile("OS1-128", "rev07.1", 3, 2);
    for (const auto * value : {&os0, &os1, &os1_71}) {
        EXPECT_TRUE(value->signal_response.measured());
        EXPECT_NO_THROW(validateSignalResponse(value->signal_response));
        EXPECT_DOUBLE_EQ(value->signal_response.columns_per_second, 10240.0);
    }

    // Spot values of the fitted responses at 1024x10 (independently computed
    // from the documented closed form): a dark target at OS1 mid range, and
    // the near-saturated returns both models give a bright target at 1 m.
    EXPECT_NEAR(
        evaluateSignalResponse(os1.signal_response, 0.1, 10.0, 1.0, 1.0).mean,
        1348.53, 0.01);
    EXPECT_NEAR(
        evaluateSignalResponse(os1.signal_response, 0.5, 1.0, 1.0, 1.0).mean,
        4281.59, 0.01);
    EXPECT_NEAR(
        evaluateSignalResponse(os0.signal_response, 0.5, 1.0, 1.0, 1.0).mean,
        3778.14, 0.01);
    // The OS0 collects about a ninth of the OS1's far-field signal.
    EXPECT_NEAR(
        evaluateSignalResponse(os0.signal_response, 0.5, 150.0, 1.0, 1.0).mean,
        6.18, 0.01);
    EXPECT_NEAR(
        evaluateSignalResponse(os1.signal_response, 0.5, 150.0, 1.0, 1.0).mean,
        43.73, 0.01);

    // Products without recordings keep the inverse-square model.
    for (const auto & value : {
             profile("OS2-128", "rev07", 2, 5),
             profile("OSDome-128", "rev07"),
             profile("OS1-128", "rev08", 4, 0),
             profile("OS1-64", "rev06", 2, 5, 64),
             profile("OS1-64", "gen1", 2, 2, 64)}) {
        EXPECT_FALSE(value.signal_response.measured()) << value.id;
    }
}

TEST(OusterProductProfile, RejectsImpossibleProductRevisionPairs)
{
    EXPECT_FALSE(profile("OS2-128", "rev08", 4, 0).supported);
    EXPECT_FALSE(profile("OSDome-128", "rev06", 2, 5).supported);
    EXPECT_FALSE(profile("OS0-128", "gen1", 1, 13).supported);
    EXPECT_FALSE(profile("OS2-128", "rev07.1", 3, 1).supported);
}

TEST(OusterProductProfile, IdentifiesGen1OS1WithUpdatedFirmware)
{
    OusterProductProfileRequest request;
    request.product_line = "OS-1-64";
    request.beam_count = 64;
    request.firmware_major = 2;
    request.firmware_minor = 4;
    for (const auto * pn : {"840-101396-03", "840-101855-02", "840-101855-03"}) {
        request.product_part_number = pn;
        const auto inferred = resolveOusterProductProfile(request);
        EXPECT_TRUE(inferred.supported);
        EXPECT_TRUE(inferred.revision_inferred);
        EXPECT_FALSE(inferred.fallback_revision);
        EXPECT_EQ(inferred.revision, OusterRevision::Gen1);
        EXPECT_DOUBLE_EQ(inferred.minimum_range_m, 0.8);
        EXPECT_DOUBLE_EQ(inferred.range_resolution_m, 0.003);
        EXPECT_EQ(inferred.max_returns, 1);
    }
    request.product_part_number = "840-000000-02";
    EXPECT_TRUE(resolveOusterProductProfile(request).fallback_revision);
    request.product_part_number = "840-101855-02";
    request.hardware_revision = "rev06";
    const auto overridden = resolveOusterProductProfile(request);
    EXPECT_EQ(overridden.revision, OusterRevision::Rev06);
    EXPECT_FALSE(overridden.revision_inferred);
}

TEST(OusterProductProfile, InfersRevisionFromPartNumbersAndFirmware)
{
    OusterProductProfileRequest old_part_number;
    old_part_number.product_line = "OS1-128";
    old_part_number.product_part_number = "860-105010-07";
    const auto rev7 = resolveOusterProductProfile(old_part_number);
    EXPECT_EQ(rev7.revision, OusterRevision::Rev07);
    EXPECT_TRUE(rev7.revision_inferred);
    EXPECT_FALSE(rev7.fallback_revision);

    auto revc_part_number = old_part_number;
    revc_part_number.product_part_number = "840105010C";
    const auto revc = resolveOusterProductProfile(revc_part_number);
    EXPECT_EQ(revc.revision, OusterRevision::RevC);
    EXPECT_TRUE(revc.revision_inferred);

    auto rev8_part_number = old_part_number;
    rev8_part_number.product_line = "OS1MAX-256";
    rev8_part_number.product_part_number = "OS1MAX-080-256-U-002-XX";
    const auto rev8 = resolveOusterProductProfile(rev8_part_number);
    EXPECT_EQ(rev8.revision, OusterRevision::Rev08);
    EXPECT_TRUE(rev8.revision_inferred);

    auto firmware_four = old_part_number;
    firmware_four.product_line = "OSDome-128";
    firmware_four.product_part_number = "synthetic";
    firmware_four.firmware_major = 4;
    const auto rev8_firmware =
        resolveOusterProductProfile(firmware_four);
    EXPECT_EQ(rev8_firmware.revision, OusterRevision::Rev08);
    EXPECT_TRUE(rev8_firmware.revision_inferred);
}

TEST(OusterProductProfile, MarksAmbiguousAndInvalidRevisionsAsFallback)
{
    OusterProductProfileRequest request;
    request.product_line = "OS2-128";
    request.product_part_number = "860-os2128";
    request.firmware_major = 2;
    request.firmware_minor = 5;
    const auto ambiguous = resolveOusterProductProfile(request);
    EXPECT_EQ(ambiguous.revision, OusterRevision::Rev06);
    EXPECT_TRUE(ambiguous.fallback_revision);

    // A revision the caller named but the catalog does not know is refused,
    // also where the part number or firmware would have settled it: running
    // another revision would look like the one asked for.
    for (const char * typo : {"definitely-not-a-revision", "rev7.0", "gen2"}) {
        request.hardware_revision = typo;
        const auto invalid = resolveOusterProductProfile(request);
        EXPECT_TRUE(invalid.unrecognized_revision) << typo;
        EXPECT_FALSE(invalid.supported) << typo;
        EXPECT_FALSE(invalid.fallback_revision) << typo;
        EXPECT_EQ(invalid.revision, OusterRevision::Unknown) << typo;
    }
    request.product_line = "OS1-64";
    request.product_part_number = "840-102145-D";
    request.hardware_revision = "rev7.0";
    const auto inferable = resolveOusterProductProfile(request);
    EXPECT_TRUE(inferable.unrecognized_revision);
    EXPECT_FALSE(inferable.supported);
    request.hardware_revision = "auto";
    const auto inferred = resolveOusterProductProfile(request);
    EXPECT_FALSE(inferred.unrecognized_revision);
    EXPECT_TRUE(inferred.supported);
    EXPECT_EQ(inferred.revision, OusterRevision::RevD);
}

TEST(OusterProductProfile, FirmwareAndPacketProfileAffectResolution)
{
    EXPECT_DOUBLE_EQ(
        profile("OS1-64", "rev05", 2, 2, 64).range_resolution_m,
        0.003);
    EXPECT_DOUBLE_EQ(
        profile("OS1-64", "rev05", 2, 5, 64).range_resolution_m,
        0.001);
    const auto rev7_low_data =
        profile("OS1-64", "rev07", 3, 1, 64, true);
    EXPECT_DOUBLE_EQ(rev7_low_data.range_resolution_m, 0.008);
    EXPECT_DOUBLE_EQ(rev7_low_data.representable_range_m, 233.0);

    // The physical range of newer hardware can exceed RNG15's packet
    // capacity. Packet selection must cap the reported channel range so the
    // encoder can never wrap it through the 15-bit wire field.
    const auto rev8_low_data =
        profile("OS1MAX-256", "rev08", 4, 0, 256, true);
    EXPECT_DOUBLE_EQ(rev8_low_data.range_resolution_m, 0.008);
    EXPECT_DOUBLE_EQ(
        rev8_low_data.representable_range_m,
        kRng15MaximumRepresentableRangeM);
}

TEST(OusterProductProfile, ModeScalesUseDocumentedGatheringRate)
{
    const auto value = profile("OS1-64", "rev07", 3, 1, 64);
    EXPECT_NEAR(ousterModeRangeScale(value, 1024, 10.0), 1.0, 1e-12);
    EXPECT_NEAR(ousterModeRangeScale(value, 512, 10.0), 1.19, 1e-12);
    EXPECT_NEAR(ousterModeRangeScale(value, 1024, 20.0),
                1.0 / 1.19, 1e-12);
    EXPECT_NEAR(ousterModeRangeScale(value, 1024, 40.0),
                1.0 / (1.19 * 1.19), 1e-12);

    EXPECT_NEAR(ousterModePrecisionScale(value, 1024, 10.0),
                1.0, 1e-12);
    EXPECT_NEAR(ousterModePrecisionScale(value, 512, 10.0),
                1.0 / std::sqrt(2.0), 1e-12);
    EXPECT_NEAR(ousterModePrecisionScale(value, 1024, 20.0),
                std::sqrt(2.0), 1e-12);

    const auto os2 = profile("OS2-128", "rev07", 2, 5);
    EXPECT_NEAR(ousterModeRangeScale(os2, 2048, 10.0), 1.0, 1e-12);
}

TEST(OusterProductProfile, ModeScalesAreClampedAndValidateInputs)
{
    const auto value = profile("OS1-64", "rev07", 3, 1, 64);
    EXPECT_NEAR(ousterModeRangeScale(value, 1, 1.0),
                1.19 * 1.19, 1e-12);
    EXPECT_NEAR(ousterModePrecisionScale(value, 4096, 40.0),
                2.0, 1e-12);
    EXPECT_DOUBLE_EQ(ousterModeRangeScale(value, 0, 10.0), 1.0);
    EXPECT_DOUBLE_EQ(ousterModeRangeScale(value, 1024, 0.0), 1.0);
    EXPECT_DOUBLE_EQ(ousterModePrecisionScale(value, -1, 10.0), 1.0);
}

}  // namespace
}  // namespace ouster_sim_core
