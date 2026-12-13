// Offline only. Real tcp decoder, socketpair and real NI wrapper with stubbed reads.
#include <cassert>
#include <thread>
#include <chrono>
#include <TCPSocket.h>
#include <fpga_handler.hpp>

static uint32_t failing=0;
extern "C" NiFpga_Status NiFpga_ReadI32(NiFpga_Session,uint32_t address,int32_t* value) {
    if (address==failing || failing==UINT32_MAX) return -50400;
    *value=123;
    return 0;
}
struct Payload {
    bool ParseFromArray(const void* bytes,int n) {
        return n==3 && memcmp(bytes,"abc",3)==0;
    }
};
bool test(const std::string& msg) {
    int fd[2];
    assert(socketpair(AF_UNIX,SOCK_STREAM,0,fd)==0);
    std::thread tx([&]{
        for (char c:msg) {
            send(fd[0],&c,1,MSG_NOSIGNAL);
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        close(fd[0]);
    });
    core::ServerSocket<Payload> rx(fd[1]);
    Payload p;
    bool ok=rx.SocketHandler(p);
    close(fd[1]);
    tx.join();
    return ok;
}
int main() {
    std::string h("\3\0\0\0",4);
    assert(test(h+"abc"));
    assert(!test(h.substr(0,2)));
    assert(!test(h+"ab"));
    assert(!test(h+"bad"));
    assert(!test(std::string(4,char(255))));
    ModuleIO io(0,0);
    for(int leg=-1;leg<7;leg++) {
        failing=leg<0?0:(leg==6?UINT32_MAX:io.r_ep_[leg]);
        for(int k=0;k<6;k++){
            auto v=io.read_ep_(k);
            assert((io.last_op<0)==(leg==k||leg==6));
            assert(v==(io.last_op<0?0:123));
        }
    }
    failing=0;
    assert(io.read_ep_(5)==123 && io.last_op==0 && io.status_<0);
    std::cout<<"socket framing + six individual/read-all failures and recovery passed\n";
}
