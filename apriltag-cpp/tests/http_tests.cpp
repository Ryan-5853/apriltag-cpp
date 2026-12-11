#include "common.hpp"
#include <arpa/inet.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>
#include <iostream>

static void testStream(const char* host, int port, const std::string& stream){
    int fd=-1;
    try{
        sockaddr_in address{};address.sin_family=AF_INET;address.sin_port=htons(uint16_t(port));
        if(inet_pton(AF_INET,host,&address.sin_addr)!=1)throw std::runtime_error("IPv4 address required");
        fd=socket(AF_INET,SOCK_STREAM|SOCK_CLOEXEC,0);
        if(fd<0||connect(fd,reinterpret_cast<sockaddr*>(&address),sizeof(address)))throw std::runtime_error("Cannot connect to service");
        std::string request="GET /api/"+stream+"/stream HTTP/1.1\r\nHost: "+std::string(host)+":"+std::to_string(port)+"\r\nAccept-Encoding: gzip, br\r\nConnection: close\r\n\r\n";
        send(fd,request.data(),request.size(),MSG_NOSIGNAL);
        const std::string marker="event: "+stream+"\ndata: ";
        uint64_t start=apt::nowNs(),first=0,last_id=0;
        std::string data;
        size_t events=0, offset=0;
        while(apt::nowNs()-start<2000000000ULL&&events<5){
            pollfd p{fd,POLLIN,0};if(poll(&p,1,200)<=0)continue;
            char bytes[8192];ssize_t size=recv(fd,bytes,sizeof(bytes),0);if(size<=0)break;data.append(bytes,size);
            for(size_t pos=data.find(marker,offset);pos!=std::string::npos;pos=data.find(marker,offset)){
                const auto begin=pos+marker.size(), end=data.find("\n\n",begin);
                if(end==std::string::npos)break;
                if(!first)first=apt::nowNs();
                const auto id=data.rfind("id: ",pos);
                if(id==std::string::npos)throw std::runtime_error("SSE event id missing");
                const auto sequence=std::stoull(data.substr(id+4,pos-id-5));
                const auto packet=apt::json::parse(data.substr(begin,end-begin));
                if(sequence<=last_id||!packet.at("tags").is_array())throw std::runtime_error("Invalid SSE result sequence or tags");
                if(stream=="detections")for(const auto& tag:packet.at("tags")){
                    if(tag.at("center_px").size()!=2||tag.at("corners_px").size()!=4)
                        throw std::runtime_error("Detection geometry missing");
                }
                last_id=sequence;
                ++events;
                offset=end+2;
            }
        }
        close(fd);fd=-1;
        auto end=data.find("\r\n\r\n");std::string headers=data.substr(0,end);
        if(headers.find("200 OK")==std::string::npos||headers.find("Content-Type: text/event-stream")==std::string::npos)throw std::runtime_error("SSE response missing");
        if(headers.find("Content-Encoding:")!=std::string::npos)throw std::runtime_error("SSE compression causes buffering");
        if(events<5||!first||first-start>500000000ULL)throw std::runtime_error("SSE did not deliver promptly");
        std::cout<<"PASS "<<stream<<": browser Accept-Encoding gzip/br; uncompressed SSE; "<<events<<" events; first="<<(first-start)/1e6<<" ms\n";
    }catch(...){if(fd>=0)close(fd);throw;}
}

int main(int argc,char** argv){
    try{
        const char* host=argc>1?argv[1]:"127.0.0.1";
        const int port=argc>2?std::stoi(argv[2]):5001;
        testStream(host,port,"coordinates");
        testStream(host,port,"detections");
        return 0;
    }catch(const std::exception& e){std::cerr<<"FAIL: "<<e.what()<<std::endl;return 1;}
}
