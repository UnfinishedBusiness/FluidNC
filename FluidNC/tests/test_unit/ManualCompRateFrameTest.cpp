#include <gtest/gtest.h>
#include "Machine/ManualCompRateFrame.h"

using Machine::ManualCompRateFrame;

static uint32_t sendRate(ManualCompRateFrame& frame, uint32_t encoded) {
    uint32_t rate = 0;
    EXPECT_TRUE(frame.consume(ManualCompRateFrame::Start, rate));
    for (int bit = ManualCompRateFrame::Bits - 1; bit >= 0; --bit) {
        EXPECT_EQ(rate, 0u);
        EXPECT_TRUE(frame.consume(encoded & (1u << bit) ? ManualCompRateFrame::One : ManualCompRateFrame::Zero, rate));
    }
    return rate;
}

TEST(ManualCompRateFrame, AppliesOnlyTheCompleteAbsoluteRate) {
    ManualCompRateFrame frame;
    EXPECT_EQ(sendRate(frame, 12700), 12700u);
    EXPECT_EQ(sendRate(frame, 2540), 2540u);
    EXPECT_EQ(sendRate(frame, 0), 0u);
    EXPECT_EQ(sendRate(frame, 0xFFFFFF), 0xFFFFFFu);
}

TEST(ManualCompRateFrame, StopAndResetInterruptTheFrameWithoutBeingConsumed) {
    for (uint32_t stop : { 0xA8u, 0x18u, 0x21u, 0x3Fu }) {
        ManualCompRateFrame frame;
        uint32_t rate = 0;
        EXPECT_TRUE(frame.consume(ManualCompRateFrame::Start, rate));
        EXPECT_TRUE(frame.consume(ManualCompRateFrame::One, rate));
        EXPECT_FALSE(frame.consume(stop, rate));
        for (int bit = 0; bit < ManualCompRateFrame::Bits; ++bit) {
            EXPECT_TRUE(frame.consume(ManualCompRateFrame::One, rate));
            EXPECT_EQ(rate, 0u);
        }
        EXPECT_EQ(sendRate(frame, 25400), 25400u);
    }
}
