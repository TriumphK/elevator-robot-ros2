#pragma once

#include <csignal>
#include <string>
#include <vector>

#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

extern char** environ;

namespace xju_elevator
{
// 运行一个外部程序，不等它结束。析构时还没有结束就停掉
class ChildProcess
{
public:
    ChildProcess() = default;
    ChildProcess(const ChildProcess&) = delete;
    ChildProcess& operator=(const ChildProcess&) = delete;

    ~ChildProcess()
    {
        stop();
    }

    // command 是程序和参数。没有这个程序返回 false
    bool start(const std::vector<std::string>& command)
    {
        stop();
        std::vector<char*> args;
        for (const auto& arg : command)
        {
            args.push_back(const_cast<char*>(arg.c_str()));
        }
        args.push_back(nullptr);
        // 单独一个进程组，停的时候连它启动的程序一起停
        posix_spawnattr_t attributes;
        posix_spawnattr_init(&attributes);
        posix_spawnattr_setflags(&attributes, POSIX_SPAWN_SETPGROUP);
        posix_spawnattr_setpgroup(&attributes, 0);
        pid_t child = 0;
        const int error =
            command.empty() ? 1 : posix_spawnp(&child, args[0], nullptr, &attributes, args.data(), environ);
        posix_spawnattr_destroy(&attributes);
        pid = error == 0 ? child : 0;
        status = 0;
        return error == 0;
    }

    bool is_running()
    {
        if (pid > 0 && waitpid(pid, &status, WNOHANG) != 0)
        {
            pid = 0;
        }
        return pid > 0;
    }

    // 正常结束，而且程序自己也没有报错
    bool is_successful() const
    {
        return pid == 0 && WIFEXITED(status) && WEXITSTATUS(status) == 0;
    }

    void stop()
    {
        if (is_running())
        {
            kill(-pid, SIGKILL);
            waitpid(pid, &status, 0);
            pid = 0;
        }
    }

private:
    pid_t pid = 0;
    int status = 0;
};
} // namespace xju_elevator
