#include "../include/Receiver.h"
#include "../include/SignalMap.h"

#include <sys/socket.h>
#include <netinet/in.h>


using std::cout; using std::endl;

int Receiver::bind_socket(int inet_family, int data_type) {
    sock_fd_ = socket(inet_family, data_type, 0);

    // can put an empty :: to force the global C function
    if (::bind(sock_fd_, (sockaddr*) &host_addr_, sizeof(host_addr_)) < 0) {
        cout << "unsuccessful bind to host address" << endl;
        return -1;
    }

    return 0;
}

void Receiver::read_data() {
    socklen_t len  = sizeof(remote_addr_);
    uint8_t frame[CAN_FRAME_SIZE];

    while (true) { // need to break out of this while loop without creating a race condition
        size_t bytes_recv = recvfrom(sock_fd_, frame, CAN_FRAME_SIZE, MSG_WAITALL, (sockaddr* ) remote_addr_.get(), &len);

        if (bytes_recv != CAN_FRAME_SIZE)
            continue; // QoS -> If we're going to drop the frames or keep them

        const uint8_t ide = frame[13];
        uint32_t id = 0;

        for (int i = 0; i <= 11; ++i) id = id << 1 + frame[i]; // check if the OR stuff makes sense after

        if (ide) for (int i = 14; i <= 31; ++i) id = id << 1 | frame[i];

        uint8_t len_offset = frame[14];
        if (ide) len_offset = frame[32];

        uint8_t data_len = 0;
        for (int i = 0; i <= 4; ++i) data_len = data_len << 1 | frame[len_offset + i];

        uint8_t data_offset = frame[19];
        if (ide) data_offset = frame[39];

        uint64_t payload = 0;
        for (int i = 0; i <= (data_len*8); ++i) payload = payload << 1 | frame[data_offset + i];

        RawFrame rf(id, payload, data_len);
        frame_queue_.push(rf);

        semaphore_.release();
    }
}

void Receiver::thread_job() {
    semaphore_.acquire();

    // Look-up using the hash-map
    // no need for mutex lock for now since I'm only scaling it to one thread
    RawFrame rf = frame_queue_.front();
    frame_queue_.pop();

    uint32_t can_id = rf.can_id;

    Signal* curr = nullptr;

    if (auto iterator = signalMap.signal_map->find(can_id); iterator != signalMap.signal_map->end())
        curr = iterator->second;

    while (curr != nullptr && curr->next != nullptr) {
        cout << "(Here I'll begin to construct the CAN Frame" << endl;
        curr = curr->next;
    }

    // Sending the CAN frame
}