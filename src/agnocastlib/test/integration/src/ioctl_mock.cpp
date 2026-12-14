#include "agnocast/agnocast_ioctl.hpp"

#include <sys/syscall.h>
#include <unistd.h>

#include <cstdarg>

extern "C" int ioctl(int fd, unsigned long request, ...)
{
  using agnocast::ioctl_receive_msg_args;
  using agnocast::ioctl_update_entry_args;

  if (request == AGNOCAST_RELEASE_SUB_REF_CMD) {
    return 0;
  }

  va_list args;
  va_start(args, request);
  void * arg_ptr = va_arg(args, void *);
  va_end(args);

  // This override also intercepts socket requests from DDS, such as FIONBIO.
  if (request != AGNOCAST_RECEIVE_MSG_CMD) {
    return static_cast<int>(syscall(SYS_ioctl, fd, request, arg_ptr));
  }

  auto * receive_args = static_cast<ioctl_receive_msg_args *>(arg_ptr);
  receive_args->ret_entry_num = 1;       // Do not change this value
  receive_args->ret_call_again = false;  // Required for pagination loop to exit
  receive_args->ret_entry_ids[0] = 0;    // dummy
  receive_args->ret_entry_addrs[0] = 0;  // dummy
  receive_args->ret_pub_shm_num = 0;     // Do not change this value

  return 0;
}
