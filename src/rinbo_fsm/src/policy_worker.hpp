#pragma once
#include "policy_target.hpp"
#include "robot_config.hpp"
#include <cerrno>
#include <chrono>
#include <csignal>
#include <filesystem>
#include <fstream>
#include <fcntl.h>
#include <pwd.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>
#include <thread>

inline double monotonic_s() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
inline bool valid_policy_session(const std::string& s) {
    return s.size()==32 && s.find_first_not_of("0123456789abcdef")==std::string::npos;
}
inline std::string policy_state_dir() {
    const auto user=getpwuid(getuid());
    if(!user)throw std::runtime_error("cannot resolve policy owner");
    return std::string(user->pw_dir)+"/.local/state/rinbo_control/rl";
}
inline rclcpp::NodeOptions policy_options(const rinbo_config::RobotConfig& config) {
    auto values=config.parameters("rinbo_tripod_rslip");
    // Same validated physical limits/sample windows, two differently named flags.
    bool enabled=true,under=true,over=true;
    for(const auto& p:values) {
        if(p.get_name()=="safety.enabled")enabled=p.as_bool();
        if(p.get_name()=="safety.stop_on_voltage_sag")under=p.as_bool();
        if(p.get_name()=="safety.stop_on_over_voltage")over=p.as_bool();
    }
    if(under!=over)throw std::runtime_error("RL shared power guard requires matching voltage protections");
    values.emplace_back("safety.power_guard_enabled",enabled);
    values.emplace_back("safety.stop_on_voltage",under);
    return rclcpp::NodeOptions().use_global_arguments(false).parameter_overrides(values);
}

class PolicyWorker {
public:
#ifdef RINBO_FSM_OFFLINE_TEST
    explicit PolicyWorker(int fd):fd_(fd) {}
#endif
    explicit PolicyWorker(const std::string& session) {
        int fds[2];
        if(socketpair(AF_UNIX,SOCK_SEQPACKET|SOCK_CLOEXEC,0,fds))
            throw std::runtime_error("cannot create private policy channel");
        child_=fork();
        if(child_<0) {close(fds[0]);close(fds[1]);throw std::runtime_error("cannot fork policy worker");}
        if(child_==0) {
            close(fds[0]);
            const int worker_fd=fcntl(fds[1],F_DUPFD,3);
            close(fds[1]);
            const std::string fd=std::to_string(worker_fd);
            execl("/usr/bin/python3","python3",RINBO_POLICY_WORKER,"--fd",fd.c_str(),"--session",session.c_str(),nullptr);
            _exit(127);
        }
        close(fds[1]);fd_=fds[0];
        pollfd ready{fd_,POLLIN,0};char banner[9]{};
        if(poll(&ready,1,30000)<=0 || recv(fd_,banner,sizeof(banner),MSG_TRUNC)!=8 ||
            std::string(banner,8)!="RLPREADY") {
            close(fd_);fd_=-1;kill(child_,SIGKILL);waitpid(child_,nullptr,0);child_=-1;
            throw std::runtime_error("policy worker model preparation failed");
        }
    }
    ~PolicyWorker() {
        if(fd_>=0)close(fd_);
        if(child_>0) {
            kill(child_,SIGTERM);
            for(int i=0;i<20;++i) {
                if(waitpid(child_,nullptr,WNOHANG)==child_)return;
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
            kill(child_,SIGKILL);waitpid(child_,nullptr,0);
        }
    }
    bool send(const rinbo_fsm::policy::Observation& value) {
        const auto n=::send(fd_,value.data(),sizeof(value),MSG_DONTWAIT|MSG_NOSIGNAL);
        if(n<0 && (errno==EAGAIN || errno==EWOULDBLOCK))return false;
        if(n!=sizeof(value))throw std::runtime_error("policy worker channel closed");
        return true;
    }
    bool failed() {
        if(child_>0 && waitpid(child_,nullptr,WNOHANG)==child_) {child_=-1;failed_=true;}
        return failed_;
    }
    bool receive(rinbo_fsm::policy::Target& value) {
        const auto n=recv(fd_,value.data(),sizeof(value),MSG_DONTWAIT|MSG_TRUNC);
        if(n<0 && (errno==EAGAIN || errno==EWOULDBLOCK))return false;
        if(n!=sizeof(value))throw std::runtime_error("policy worker exited/invalid packet");
        return true;
    }
private:
    int fd_=-1;pid_t child_=-1;bool failed_=false;
};
