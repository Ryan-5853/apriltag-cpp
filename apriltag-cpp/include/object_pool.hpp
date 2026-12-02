#pragma once
#include <functional>
#include <memory>
#include <mutex>
#include <vector>

namespace apt {
// A lease returns only after its last consumer releases it. Idle Result objects
// must release their Frame, otherwise they can exhaust the capture frame pool.
template<class T> class ObjectPool {
    struct State {
        std::mutex mutex;
        std::vector<std::unique_ptr<T>> objects;
        std::vector<T*> free;
        std::function<void(T&)> release;
    };
    std::shared_ptr<State> state_;
public:
    void reset(size_t count=0,std::function<void(T&)> initialize={},std::function<void(T&)> release={}){
        auto s=std::make_shared<State>();s->release=std::move(release);
        for(size_t i=0;i<count;++i){auto p=std::make_unique<T>();if(initialize)initialize(*p);s->free.push_back(p.get());s->objects.push_back(std::move(p));}
        state_=std::move(s);
    }
    std::shared_ptr<T> acquire(){
        auto s=state_;if(!s)return {};
        T* p;{std::lock_guard<std::mutex> lock(s->mutex);if(s->free.empty())return {};p=s->free.back();s->free.pop_back();}
        return std::shared_ptr<T>(p,[s](T* value){if(s->release)s->release(*value);std::lock_guard<std::mutex> lock(s->mutex);s->free.push_back(value);});
    }
};
}
