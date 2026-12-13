#include <cerrno>
#include <vector>
#ifndef TCP_SOCKET_H
#define TCP_SOCKET_H
#include <google/protobuf/message.h>
#include <google/protobuf/descriptor.h>
#include <google/protobuf/io/zero_copy_stream_impl.h>
#include <google/protobuf/io/coded_stream.h>
#include <google/protobuf/io/zero_copy_stream_impl_lite.h>

#include <netinet/in.h>
#include <resolv.h>
#include <sys/types.h>
#include <sys/socket.h>
#include <arpa/inet.h>
#include <unistd.h>

#include <iostream>

/* specific for protobuf sending */
namespace core{
    template<class T>
    class ServerSocket {
        public:
        ServerSocket() {}
        ServerSocket(int sock) : socket_(sock) {}
        bool SocketHandler(T &msg) {
            // TCP can split even the four-byte little-endian prefix.
            unsigned char h[4];
            if (!exact(h,sizeof(h))) return false;
            uint32_t n=uint32_t(h[0]) | (uint32_t(h[1])<<8) |
                       (uint32_t(h[2])<<16) | (uint32_t(h[3])<<24);
            if (!n || n>1024*1024) return false; // bounded ROS robot telemetry
            std::vector<unsigned char> body(n);
            return exact(body.data(),n) && msg.ParseFromArray(body.data(),int(n));
        }
        void disconnect() {
            int result = close(this->socket_);
            if (result == 0) {
                std::cout << "Successfully close socket\n";
            } else {
                std::cerr << "Error closing socket\n";
            }
        }
        private:
        int socket_;
        bool exact(unsigned char* dst, size_t n) {
            while (n) {
                ssize_t count=recv(socket_,dst,n,0);
                if (count<0 && errno==EINTR) continue;
                if (count<=0) return false;
                dst+=count;
                n-=count;
            }
            return true;
        }
    };
    class ClientSocket {
        public:
        ClientSocket() {}
        ClientSocket(bool &ret) {
            this->socket_ = socket(AF_INET, SOCK_STREAM, 0);
            if(this->socket_ == -1){
                std::cerr << "Error create TCP client.\n";
            }
            int* sockopt_ptr = (int*)malloc(sizeof(int));
            *sockopt_ptr = 1;
            if( (setsockopt(this->socket_, SOL_SOCKET, SO_REUSEADDR, (char*)sockopt_ptr, sizeof(int)) == -1 )||
            (setsockopt(this->socket_, SOL_SOCKET, SO_KEEPALIVE, (char*)sockopt_ptr, sizeof(int)) == -1 ) ){
                std::cerr << "Error setting TCP client.\n";
                ret = false;
            }
            ret = true;
        }
        void disconnect() {
            int result = close(this->socket_);
            if (result == 0) {
                std::cout << "Successfully close socket\n";
            } else {
                std::cerr << "Error closing socket\n";
            }
        }
        bool Connect(std::string server_ip, uint32_t server_port) {
            sockaddr_in server_addr;
            server_addr.sin_family = AF_INET ;
            server_addr.sin_port = htons(server_port);
            memset(&(server_addr.sin_zero), 0, 8);
            server_addr.sin_addr.s_addr = inet_addr(server_ip.c_str());
            if( connect( this->socket_, (sockaddr*)&server_addr, sizeof(server_addr)) == -1 ){
                std::cerr << "Error connecting to TCP server.\n";
                return false;
            }
            return true;
        }
        bool Send(const std::string& data) {
            size_t offset=0;
            while (offset<data.size()) {
                ssize_t n=send(socket_,data.data()+offset,data.size()-offset,MSG_NOSIGNAL);
                if (n<0 && errno==EINTR) continue;
                if (n<=0) return false;
                offset+=n;
            }
            return true;
        }
        private:
        int socket_;
    };
    class AcceptorSocket {
        public:
        AcceptorSocket() {}
        AcceptorSocket(std::string server_ip, uint32_t &server_port, bool &ret) {
            this->socket_ = socket(AF_INET, SOCK_STREAM, 0);
            if (this->socket_ < 0) {
                std::cerr << "Error creating tcp socket.\n";
                ret = false;
            }
            int* sockopt_ptr = (int*)malloc(sizeof(int));
            *sockopt_ptr = 1;
            if( (setsockopt(this->socket_, SOL_SOCKET, SO_REUSEADDR, (char*)sockopt_ptr, sizeof(int)) == -1 )||
            (setsockopt(this->socket_, SOL_SOCKET, SO_KEEPALIVE, (char*)sockopt_ptr, sizeof(int)) == -1 ) ){
                std::cerr << "Error setting TCP server.\n";
                ret = false;
            }
            sockaddr_in serverAddr;
            serverAddr.sin_family = AF_INET;
            serverAddr.sin_port = htons(0);
            serverAddr.sin_addr.s_addr = inet_addr(server_ip.c_str());
            if (bind(this->socket_, (sockaddr*)&serverAddr, sizeof(serverAddr)) < 0) {
                std::cerr << "Error binding.\n";
                close(this->socket_);
                ret = false;
            }
            sockaddr_in addr;
            socklen_t addr_len = sizeof(addr);
            if (getsockname(this->socket_, (sockaddr*)&addr, &addr_len) == 0) {
                server_port = ntohs(addr.sin_port);
            }
            if(listen(this->socket_, 10) == -1 ){
                std::cerr << "Error Listening.\n";
                ret = false;
            }
            ret = true;
        }
        void disconnect() {
            int result = close(this->socket_);
            if (result == 0) {
                std::cout << "Successfully close acceptor socket\n";
            } else {
                std::cerr << "Error closing acceptor socket\n";
            }
        }
        bool Accept(int &s_sock) {
            int sock;
            socklen_t addr_size = sizeof(sockaddr_in);
            sockaddr_in sadr;
            if((sock = accept( this->socket_, (sockaddr*)&sadr, &addr_size))!= -1) {
                s_sock = sock;
                return true;
            }
            std::cerr << "Error Accepting.\n";
            return false;
        }
        private:
        int socket_;
    };
}

#endif