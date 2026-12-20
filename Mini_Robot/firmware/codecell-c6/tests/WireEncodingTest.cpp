// Shared little-endian helpers and velocity limit (#297), and golden bytes proving that the
// stored record, the store markers and the v1 codec still produce exactly the same bytes.
#include "ProvisioningFakes.hpp"
#include "WireEncoding.hpp"
#include "protocol/V1Wire.hpp"
#include "provisioning/ConfigStore.hpp"
#include "provisioning/RobotConfigRecord.hpp"
#include <gtest/gtest.h>
#include <array>
#include <cstdint>
#include <limits>
#include <span>
#include <string>

using namespace codecell;

namespace {
template <typename Bytes>
std::string hex(const Bytes& bytes)
{
    static constexpr char kDigits[] = "0123456789ABCDEF";
    std::string out;
    for (const auto b : bytes) {
        out += kDigits[b >> 4];
        out += kDigits[b & 0x0F];
    }
    return out;
}
} // namespace

TEST(WireEncodingTest, WritesAndReadsLittleEndian)
{
    std::array<std::uint8_t, 8> bytes{};
    encoding::writeU16(bytes, 0, 0xA1B2);
    encoding::writeU32(bytes, 2, 0x01020304U);
    encoding::writeI16(bytes, 6, -2);
    EXPECT_EQ(hex(bytes), "B2A104030201FEFF");
    EXPECT_EQ(encoding::readU16(bytes, 0), 0xA1B2);
    EXPECT_EQ(encoding::readU32(bytes, 2), 0x01020304U);
    EXPECT_EQ(encoding::readI16(bytes, 6), -2);
}

TEST(WireEncodingTest, SignedAndUnsignedExtremesRoundTrip)
{
    std::array<std::uint8_t, 4> bytes{};
    for (const std::int16_t value : {std::numeric_limits<std::int16_t>::min(), std::int16_t{-1}, std::int16_t{0},
                                     std::numeric_limits<std::int16_t>::max()}) {
        encoding::writeI16(bytes, 1, value);
        EXPECT_EQ(encoding::readI16(bytes, 1), value);
    }
    for (const std::uint32_t value : {0U, 0x80000000U, std::numeric_limits<std::uint32_t>::max()}) {
        encoding::writeU32(bytes, 0, value);
        EXPECT_EQ(encoding::readU32(bytes, 0), value);
    }
}

TEST(WireEncodingTest, OneVelocityLimitForTheCodecAndTheRecord)
{
    static_assert(encoding::kMaxRepresentableVelocity == 32767);
    static_assert(protocol::v1::kMaxAdvertisedVelocity == encoding::kMaxRepresentableVelocity);
    static_assert(provisioning::kMaxAdvertisedVelocityRaw == encoding::kMaxRepresentableVelocity);
    static_assert(encoding::kMaxRepresentableVelocity == std::numeric_limits<std::int16_t>::max());
}

TEST(WireEncodingTest, StoredRecordAndMarkerBytesAreUnchanged)
{
    // Captured from the implementation before #297; the stored format must not move.
    using namespace provisioning;
    // Schema 1, still read by the schema 2 decoder (fakes::encodeV1 rebuilds it from encode()).
    EXPECT_EQ(hex(fakes::encodeV1(fakes::validConfig(0x04030201U), 0xA1B2C3D4U)),
              "4D52434601002A00D4C3B2A101020304010102286842000060EA0000C8009600B80BC8006400E6D5D1AF");
    // Schema 2: the schema 1 payload at the same offsets, then min_output_percent, stop_mode,
    // kick_output_percent and kick_duration_ms.
    EXPECT_EQ(hex(encode(fakes::validConfig(0x04030201U), 0xA1B2C3D4U)),
              "4D52434602002E00D4C3B2A101020304010102286842000060EA0000C8009600B80BC800640000000000F424E0F2");
    EXPECT_EQ(hex(encodeMarker({MarkerKind::Provisioning, Slot::A, false})), "4D525458010100007233F245");
    EXPECT_EQ(hex(encodeMarker({MarkerKind::Provisioning, Slot::B, true})), "4D52545801010101A532EE2B");
    EXPECT_EQ(hex(encodeMarker({MarkerKind::FactoryReset, Slot::A, false})), "4D525458010200002B8DB447");
}
