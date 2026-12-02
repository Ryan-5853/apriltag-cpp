#include "common.hpp"
#include <arpa/inet.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>
#include <iostream>

int main(int argc,char** argv){
    int fd=-1;
    try{
        const char* host=argc>1?argv[1]:"127.0.0.1";int port=argc>2?std::stoi(argv[2]):5001;
        sockaddr_in address{};address.sin_family=AF_INET;address.sin_port=htons(uint16_t(port));
        if(inet_pton(AF_INET,host,&address.sin_addr)!=1)throw std::runtime_error("IPv4 address required");
        fd=socket(AF_INET,SOCK_STREAM|SOCK_CLOEXEC,0);
        if(fd<0||connect(fd,reinterpret_cast<sockaddr*>(&address),sizeof(address)))throw std::runtime_error("Cannot connect to service");
        std::string request="GET /api/coordinates/stream HTTP/1.1\r\nHost: "+std::string(host)+":"+std::to_string(port)+"\r\nAccept-Encoding: gzip, br\r\nConnection: close\r\n\r\n";
        send(fd,request.data(),request.size(),MSG_NOSIGNAL);
        uint64_t start=apt::nowNs(),first=0;std::string data;size_t events=0;
        while(apt::nowNs()-start<2000000000ULL&&events<5){
            pollfd p{fd,POLLIN,0};if(poll(&p,1,200)<=0)continue;
            char bytes[8192];ssize_t size=recv(fd,bytes,sizeof(bytes),0);if(size<=0)break;data.append(bytes,size);
            events=0;size_t pos=0;while((pos=data.find("event: coordinates\n",pos))!=std::string::npos){++events;++pos;}
            if(events&&!first)first=apt::nowNs();
        }
        close(fd);fd=-1;
        auto end=data.find("\r\n\r\n");std::string headers=data.substr(0,end);
        if(headers.find("200 OK")==std::string::npos||headers.find("Content-Type: text/event-stream")==std::string::npos)throw std::runtime_error("SSE response missing");
        if(headers.find("Content-Encoding:")!=std::string::npos)throw std::runtime_error("SSE compression causes buffering");
        if(events<5||!first||first-start>500000000ULL)throw std::runtime_error("SSE did not deliver promptly");
        std::cout<<"PASS: browser Accept-Encoding gzip/br; uncompressed SSE; "<<events<<" events; first="<<(first-start)/1e6<<" ms\n";return 0;
    }catch(const std::exception& e){if(fd>=0)close(fd);std::cerr<<"FAIL: "<<e.what()<<std::endl;return 1;}
}
