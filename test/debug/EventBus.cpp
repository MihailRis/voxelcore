#include <gtest/gtest.h>
#include "debug/EventBus.hpp"
#include <thread>

TEST(EventBus, ConcurrentWritersAndOverflow) {
    debug::EventBus bus;
    debug::AudioEvent event {debug::AudioEvent::Action::PLAY, 5, 1, 0, 0, 0, 1};
    bus.push(event);
    EXPECT_EQ(bus.read(0, 1).cursor, 0u);
    bus.enable();
    std::vector<std::thread> writers;
    for (int i = 0; i < 4; ++i) {
        writers.emplace_back([&] {
            for (int j = 0; j < 1000; ++j) bus.push(event);
        });
    }
    for (auto& writer : writers) writer.join();
    auto batch = bus.read(0, 4000, debug::EventBus::Filter::AUDIO);
    ASSERT_EQ(batch.events.size(), debug::EventBus::CAPACITY);
    EXPECT_EQ(batch.lost, 4000 - debug::EventBus::CAPACITY);
    EXPECT_EQ(batch.cursor, 4000u);
    for (size_t i = 1; i < batch.events.size(); ++i) {
        EXPECT_EQ(batch.events[i].id, batch.events[i-1].id + 1);
        EXPECT_GE(batch.events[i].timeUs, batch.events[i-1].timeUs);
    }
    auto skipped = bus.read(0, 1, debug::EventBus::Filter::LOG);
    EXPECT_TRUE(skipped.events.empty());
    EXPECT_EQ(skipped.cursor, batch.cursor);
}
