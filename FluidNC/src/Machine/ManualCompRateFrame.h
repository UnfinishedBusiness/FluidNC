// Copyright (c) 2026 - FluidNC contributors
// Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file.

#pragma once

#include <cstdint>

namespace Machine {
    // A self-contained realtime frame. Every symbol is distinct from the other
    // realtime commands, so even an incomplete frame cannot swallow STOP or RESET.
    class ManualCompRateFrame {
    public:
        static constexpr uint8_t Start = 0xAD;
        static constexpr uint8_t Zero  = 0xAE;
        static constexpr uint8_t One   = 0xAF;
        static constexpr uint8_t Bits  = 24;

        void reset() {
            remaining_ = 0;
            value_ = 0;
        }

        // A nonzero result is a complete rate in hundredths of mm/min.
        bool consume(uint32_t command, uint32_t& rate) {
            rate = 0;
            if (command == Start) {
                reset();
                remaining_ = Bits;
                return true;
            }
            if (command != Zero && command != One) {
                reset();
                return false;
            }
            if (remaining_ > 0) {
                value_ = (value_ << 1) | (command == One);
                if (--remaining_ == 0) rate = value_;
            }
            return true;
        }

    private:
        uint32_t value_ = 0;
        uint8_t remaining_ = 0;
    };
}
