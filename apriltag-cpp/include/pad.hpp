#pragma once
#include <nlohmann/json.hpp>
#include <array>
#include <cstdint>
#include <mutex>
#include <thread>
#include <atomic>
#include <memory>
#include <vector>
#include <string>

namespace apt {
using LandingJson=nlohmann::json;
using V3=std::array<double,3>;
V3 cameraToPad(const LandingJson& j,const V3& camera_mm);
}
