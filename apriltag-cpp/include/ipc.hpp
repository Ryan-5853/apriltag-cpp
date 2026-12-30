#pragma once
#include "common.hpp"
#include <pthread.h>

namespace apt {
constexpr size_t StatusCapacity=524288,CoordinatesCapacity=131072,JpegCapacity=8*1024*1024;
enum TestState {Idle,Collecting,Finalizing,Complete,Preparing};
struct Sample {
    uint64_t generation=0,frame_id=0,at_ns=0,driver_ns=0,dequeued_ns=0,decoded_ns=0;
    uint32_t sequence=0,gaps=0,skipped=0,encoded_bytes=0;
    std::array<double,MetricCount> values;
    int scan=Full,reason=NoTracks,tags=0,source=-1;double area=1,candidate_area=1;
    Sample(){values.fill(std::numeric_limits<double>::quiet_NaN());}
};
struct Shared {
    uint64_t magic=0;
    pthread_mutex_t packet_mu;pthread_cond_t packet_cv;
    std::atomic<bool> arm_ready{false};
    std::atomic<uint64_t> child_power_until{0}; // CLOCK_MONOTONIC, renewed by verified J6 samples
    std::atomic<int> target_clients{0};
    char target[1024];
    size_t target_size=0;
    uint64_t target_expires=0;
    uint64_t coordinate_seq=0,preview_seq=0;
    size_t status_size=0,coordinate_size=0,jpeg_size=0;
    char status[StatusCapacity],coordinates[CoordinatesCapacity];uint8_t jpeg[JpegCapacity];
    std::atomic<bool> shutdown{false},running{false};
    std::atomic<int> preview_clients{0},coordinate_clients{0};
    std::atomic<int> test_state{Idle},test_reason{0},test_active_writers{0},test_readers{0};
    std::atomic<uint64_t> test_generation{0},test_start_ns{0},test_end_ns{0},test_finished_ns{0};
    std::array<std::atomic<uint32_t>,StreamCount> counts{},overflows{};
    char test_config[8192]{},test_started_at[48]{};
    std::array<std::array<Sample,SampleLimit>,StreamCount> samples;
    // A subset of preview_clients. One encoder serves all viewers.
    std::atomic<int> demo_preview_clients{0};
};
class SharedMap {
    int fd_=-1;
public:
    Shared* ptr=nullptr;
    SharedMap(const std::string& path,bool create);
    ~SharedMap();
};
class PacketLock {
    Shared& s_;
public:
    explicit PacketLock(Shared& s);
    ~PacketLock(){pthread_mutex_unlock(&s_.packet_mu);}
};
void publishPackets(Shared& s,const std::string& coordinates,const std::string& status,const std::string& target={},uint64_t expires=0);
void publishJpeg(Shared& s,const std::vector<uchar>& jpeg);
std::string statusPacket(Shared& s);
std::string coordinatesPacket(Shared& s);

class Profiler {
    Shared& s_;
public:
    explicit Profiler(Shared& s):s_(s){}
    void start(double seconds,const json& cfg);
    void finish(int reason=1);
    void record(Stream stream,Sample sample,uint64_t stage_start);
    json progress();
    json report(bool include_samples);
};
json distribution(std::vector<double> values);
json rpc(const std::string& runtime,const json& request);
int controlListener(const std::string& runtime);
}
