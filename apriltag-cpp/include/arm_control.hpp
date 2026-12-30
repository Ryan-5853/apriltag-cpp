#include <atomic>
#pragma once
#include "common.hpp"
#include <optional>

namespace apt {
using ArmPoint = cv::Vec3d;
using ArmPose = std::array<int,5>;

struct ArmLevelModel {
    std::array<int,2> signs;
    std::array<int,2> reference;
    int wrist_zero;
    double degrees_per_tick,rms_deg;

    int wrist(int shoulder,int elbow) const;
    int errorTicks(const ArmPose& pose) const;
};

std::optional<ArmPose> armLevelStep(const ArmLevelModel& model,const ArmPose& previous,
                                   ArmPose target,const std::array<int,2>& wrist_limits,int step);

struct ArmLookupResult {
    std::optional<ArmPoint> target_camera, target_arm, uvh, offset;
    std::optional<std::array<int,4>> ticks;
    double yaw_deg = 0;
    std::string reason;
};

class ArmLookup {
    struct Data;
    std::shared_ptr<const Data> data_;
public:
    explicit ArmLookup(const json& table);
    ArmLookupResult query(ArmPoint tag, std::optional<int> yaw={}, std::optional<ArmPoint> seed={},
                          std::optional<ArmPoint> extension={}) const;
    ArmPoint radial(ArmPoint tag) const;
    ArmPoint aligned(ArmPoint delta) const;
    ArmPoint trackingPoint(ArmPoint exact, ArmPoint gap) const;
    bool reachable(ArmLookupResult& result) const;
    std::array<int,4> returnPose(const json& config) const;
    static constexpr int DefaultMinHeight=250;
    static constexpr int DefaultMaxHeight=400;
    static constexpr bool trackingHeightAllowed(double h,double minimum,double maximum=DefaultMaxHeight) {
        return h>=minimum && h<=maximum;
    }
    ArmLookupResult nearest(ArmPoint target,std::optional<int> yaw,
                            const ArmLookupResult& previous={},double min_height=DefaultMinHeight,double max_height=DefaultMaxHeight) const;
    json workspace() const;
    json slice(int index) const;
    const json& servos() const;
    const std::array<int,2>& fixed() const;
    const std::optional<std::array<int,4>>& homeTicks() const;
    const std::optional<ArmLevelModel>& levelModel() const;
    std::optional<int> gripperClose() const;
    std::optional<int> gripperOpen() const;
};

json armDefaults();
void validateArm(const json& arm);
std::vector<uint8_t> armGoals(const std::array<int,4>& ticks,
                              const std::optional<std::array<int,2>>& fixed,
                              int speed, int acceleration, bool include_gripper=true);
std::vector<uint8_t> armGripperGoal(int ticks, bool close);

class ArmControl {
    struct Impl;
    std::unique_ptr<Impl> impl_;
public:
    explicit ArmControl(const Config& config, const std::string& config_path, std::atomic<uint64_t>* power_until=nullptr);
    ~ArmControl();
    json targetPacket(const Result& result, uint64_t now, uint64_t& expires) const;
    void submit(const Result& result, uint64_t published);
    void enable(bool value);
    bool launchActive() const;
    json recovery(const json& request,std::atomic<bool>* ready=nullptr);
    void emergencyHome();
    void checkReturn(const json& config) const;
    int moveGripper(bool close);
    void configure(const json& config);
    void install(const std::string& staged_table);
    void clear(const std::string& expected_key);
    json status() const;
    json slice(int index) const;
};
}
