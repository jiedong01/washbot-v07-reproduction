#include "washbot_base_driver/link_publish_order.hpp"
#include <gtest/gtest.h>
#include <atomic>
#include <future>
#include <thread>
#include <vector>

TEST(LinkPublishOrder, TwoThreadsLateStampAndRealPublishStayOrdered) {
  washbot::LinkPublishOrder order;
  std::atomic<int64_t> clock{100};
  std::promise<void> a_captured, b_done;
  auto captured=a_captured.get_future(); auto done=b_done.get_future();
  std::vector<int64_t> published;
  auto publish=[&](int64_t stamp){published.push_back(stamp);};
  std::thread a([&]{
    auto stale=clock.fetch_add(1); (void)stale; a_captured.set_value(); done.wait();
    // Snapshot A was prepared first; its old early timestamp is deliberately not used.
    order.publish({},[&]{return clock.fetch_add(1);},[&]{return clock.load();},publish);
  });
  std::thread b([&]{captured.wait(); order.publish({},[&]{return clock.fetch_add(1);},[&]{return clock.load();},publish);b_done.set_value();});
  a.join();b.join();ASSERT_EQ(published.size(),2U);EXPECT_LT(published[0],published[1]);
  EXPECT_EQ(order.stats().reorder_count,0U);
}

TEST(LinkPublishOrder, DiagnosticCapturesOldEarlyStampInterleavingWithoutClamp) {
  washbot::LinkPublishOrder order;std::promise<void> captured,done;
  auto a_ready=captured.get_future();auto b_done=done.get_future();
  std::vector<int64_t> published;std::vector<washbot::LinkPublishRecord> evidence;
  std::thread a([&]{int64_t old=100;captured.set_value();b_done.wait();evidence=order.publish({},[&]{return old;},[]{return 102;},[&](int64_t s){published.push_back(s);});});
  std::thread b([&]{a_ready.wait();order.publish({},[]{return 101;},[]{return 101;},[&](int64_t s){published.push_back(s);});done.set_value();});
  a.join();b.join();ASSERT_EQ(published.size(),2U);EXPECT_EQ(published[1],100);
  EXPECT_EQ(order.stats().reorder_count,1U);ASSERT_EQ(evidence.size(),2U);
  EXPECT_NE(evidence[0].thread_id,evidence[1].thread_id);
}

TEST(LinkPublishOrder, ClockResetIsRecordedNotClamped) {
  washbot::LinkPublishOrder order;int64_t output=0;
  order.publish({},[]{return 1000;},[]{return 1000;},[&](int64_t s){output=s;});
  auto rows=order.publish({},[]{return 10;},[]{return 10;},[&](int64_t s){output=s;});
  EXPECT_EQ(output,10);EXPECT_EQ(order.stats().reorder_count,1U);EXPECT_FALSE(rows.empty());
}
