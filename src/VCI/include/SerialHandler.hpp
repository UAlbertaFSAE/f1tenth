#ifndef CAN_FRAME
#define CAN_FRAME

#include <netinet/in.h>
#include <sys/socket.h>
#include <arpa/inet.h>

/*
  This class will probably create a new child process that's going to constantly
  be reading from a specific port -> So this can be made super easy if its just socket programming,
  and then some other helper methods that allows it to read

  Reads the CANBUS message protocol (byte data) from a jetson nano port -> Likely will just use C++
  socket programming here
*/

class Receiver {
  vector<struct signal> readSocket();

public:
  Receiver(auto host_addr, auto remote_addr, int num_threads) {
    this->host_addr_ = host_addr;
    this->remote_addr_ = remote_addr;

    for (int i = 0; i < num_threads; ++i) {
      pthread_t tid;
      pthread_create(&tid, nullptr, thread_job, this);

      thread_ids_.push_back(tid);
    }

    for (const pthread_t tid : thread_ids_)
      pthread_join(tid, nullptr);
  }

  static void *thread_job(void* arg);

  int bind_socket(int inet_family, int data_type);

  void read_data();
  void thread_job();

  void init_read_from() const;

private:
  int sock_fd_;
  shared_ptr<sockaddr_in> host_addr_;
  shared_ptr<sockaddr_in> remote_addr_;

  counting_semaphore<MESSAGE_QUEUE_LEN> semaphore_{0};
  vector<pthread_t> thread_ids_;

  int num_threads_;
  queue<RawFrame> frame_queue_;

  SignalMap signalMap;
};

/*
  Reads the CANFrame and transmits to CANBUS using serial port
*/
class Transceiver {};

#endif
