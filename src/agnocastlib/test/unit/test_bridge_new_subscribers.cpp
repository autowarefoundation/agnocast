#include "agnocast/bridge/agnocast_bridge_utils.hpp"

#include <gtest/gtest.h>

#include <cstddef>
#include <map>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{

class TopicsWithNewSubscribersTest : public ::testing::Test
{
protected:
  std::vector<std::string> check(const std::set<std::string> & stopped)
  {
    return agnocast::topics_with_new_subscribers(
      stopped, [this](const std::string & topic_name) { return subscribers_[topic_name]; },
      last_counts_);
  }

  std::map<std::string, size_t> subscribers_;
  std::map<std::string, size_t> last_counts_;
};

}  // namespace

TEST_F(TopicsWithNewSubscribersTest, returns_a_topic_once_its_subscriber_comes)
{
  EXPECT_TRUE(check({"/a", "/b"}).empty());

  subscribers_["/b"] = 1;

  EXPECT_EQ(check({"/a", "/b"}), std::vector<std::string>{"/b"});
}

TEST_F(TopicsWithNewSubscribersTest, returns_a_topic_that_has_subscribers_when_first_asked)
{
  subscribers_["/a"] = 1;

  EXPECT_EQ(check({"/a"}), std::vector<std::string>{"/a"});
}

TEST_F(TopicsWithNewSubscribersTest, leaves_out_a_topic_still_stopped_with_the_same_subscribers)
{
  subscribers_["/a"] = 1;
  check({"/a"});

  EXPECT_TRUE(check({"/a"}).empty());

  subscribers_["/a"] = 2;

  EXPECT_EQ(check({"/a"}), std::vector<std::string>{"/a"});
}

TEST_F(TopicsWithNewSubscribersTest, returns_a_topic_again_once_its_subscriber_left_and_came_back)
{
  subscribers_["/a"] = 1;
  check({"/a"});
  subscribers_["/a"] = 0;
  EXPECT_TRUE(check({"/a"}).empty());

  subscribers_["/a"] = 1;

  EXPECT_EQ(check({"/a"}), std::vector<std::string>{"/a"});
}

TEST_F(TopicsWithNewSubscribersTest, forgets_a_topic_that_is_not_stopped_any_more)
{
  subscribers_["/a"] = 1;
  check({"/a"});
  EXPECT_TRUE(check({}).empty());
  EXPECT_TRUE(last_counts_.empty());

  EXPECT_EQ(check({"/a"}), std::vector<std::string>{"/a"});
}

TEST_F(TopicsWithNewSubscribersTest, keeps_the_last_counts_when_counting_throws)
{
  subscribers_["/a"] = 1;
  check({"/a"});

  EXPECT_THROW(
    agnocast::topics_with_new_subscribers(
      {"/a"}, [](const std::string &) -> size_t { throw std::runtime_error("no graph"); },
      last_counts_),
    std::runtime_error);

  EXPECT_EQ(last_counts_.at("/a"), 1u);
}
