#pragma once
#include "ipc.hpp"
#include <csignal>
namespace apt {
extern volatile sig_atomic_t interrupted;
int runEngine(Shared& shared,const std::string& runtime,const std::string& config);
int runWeb(Shared& shared,const std::string& runtime,const std::string& web,const std::string& host,int port,int child);
}
