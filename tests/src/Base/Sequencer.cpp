// SPDX-License-Identifier: LGPL-2.1-or-later

#include <gtest/gtest.h>

#include "Base/Sequencer.h"

namespace
{

class RecordingSequencer: public Base::SequencerBase
{
public:
    using SequencerBase::tryToCancel;
    int stops = 0;

protected:
    void stopStep() override
    {
        ++stops;
    }
};

}  // namespace

TEST(SequencerLauncher, nestedStopLeavesOuterSequenceRunning)
{
    RecordingSequencer sequencer;
    Base::SequencerLauncher outer("outer", 10);
    sequencer.tryToCancel();
    {
        Base::SequencerLauncher inner("inner", 100);
        inner.stop();
    }
    EXPECT_EQ(sequencer.stops, 0);
    EXPECT_TRUE(sequencer.wasCanceled());
}

TEST(SequencerLauncher, topLevelStopEndsSequence)
{
    RecordingSequencer sequencer;
    Base::SequencerLauncher seq("only", 10);
    seq.stop();
    EXPECT_EQ(sequencer.stops, 1);
}
