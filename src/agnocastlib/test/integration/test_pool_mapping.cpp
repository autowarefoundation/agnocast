#include "agnocast/agnocast_utils.hpp"

#include <gtest/gtest.h>
#include <sys/mman.h>
#include <unistd.h>

#include <cstdint>
#include <filesystem>

namespace agnocast
{
void * map_area(pid_t pid, uint64_t shm_addr, uint64_t shm_size, bool writable);

TEST(PoolMapping, releases_descriptors_while_both_views_remain_usable)
{
  // A negative ID cannot coincide with a real publisher.
  const auto id = -getpid();
  const auto name = create_shm_name(id);
  const auto size = static_cast<size_t>(sysconf(_SC_PAGESIZE));
  const auto descriptors = [] {
    using Iter = std::filesystem::directory_iterator;
    return std::distance(Iter("/proc/self/fd"), Iter{});
  };
  const auto before = descriptors();

  // Find two free pages for the fixed-address mappings.
  void * pages = mmap(nullptr, 2 * size, PROT_NONE, MAP_ANONYMOUS | MAP_PRIVATE, -1, 0);
  ASSERT_NE(pages, MAP_FAILED);
  const auto address = reinterpret_cast<uintptr_t>(pages);
  ASSERT_EQ(munmap(pages, 2 * size), 0);

  auto * writer = static_cast<unsigned char *>(map_area(id, address, size, true));
  ASSERT_NE(writer, nullptr);
  EXPECT_EQ(descriptors(), before);
  void * reader = map_area(id, address + size, size, false);
  EXPECT_EQ(shm_unlink(name.c_str()), 0);
  EXPECT_EQ(descriptors(), before);
  EXPECT_NE(reader, nullptr);
  if (reader) {
    *writer = 42;
    EXPECT_EQ(*static_cast<const unsigned char *>(reader), 42);
    EXPECT_EQ(munmap(reader, size), 0);
  }
  EXPECT_EQ(munmap(writer, size), 0);
}
}  // namespace agnocast
