// Generic platform entry points — dispatch to the per-OS implementations

#include "platform.h"

#include <algorithm>
#include <cstdlib>

#if defined(_WIN32)
#include "platform_windows.h"
#else
#include "platform_posix.h"
#endif

#if defined(__APPLE__)
#include "platform_macos.h"
#elif defined(__linux__)
#include "platform_linux.h"
#endif

namespace fs = std::filesystem;

namespace kopenapi::platform
{

fs::path TempRoot()
{
#if defined(__APPLE__)
    return TempRootMacOS();
#else
    std::error_code ec;
    fs::path tmp = fs::temp_directory_path(ec);
    return ec ? fs::path("/tmp") : tmp;
#endif
}

fs::path DiscoveryDir()
{
#if defined(_WIN32)
    fs::path dir = EnvPathWindows("KOPENAPI_DISC_DIR");
#else
    fs::path dir = EnvPathPosix("KOPENAPI_DISC_DIR");
#endif
    return dir.empty() ? TempRoot() / "kicad" / "openapi" : dir;
}

static fs::path envPath(const char* name)
{
#if defined(_WIN32)
    return EnvPathWindows(name);
#else
    return EnvPathPosix(name);
#endif
}

fs::path LogDir()
{
    for (const char* name : { "KOPENAPI_RUN_ROOT", "KICAD_CONFIG_HOME" })
    {
        if (fs::path root = envPath(name); !root.empty())
            return root / "openapi-logs";
    }
#if defined(_WIN32)
    fs::path dir = UserLogDirWindows();
#elif defined(__APPLE__)
    fs::path dir = UserLogDirMacOS();
#else
    fs::path dir = UserLogDirPosix();
#endif
    return dir.empty() ? fs::path() : dir / "openapi-logs";
}

fs::path ExecutableDir(const char* argv0)
{
    fs::path exe;
#if defined(_WIN32)
    exe = ExecutablePathWindows();
#elif defined(__APPLE__)
    exe = ExecutablePathMacOS();
#elif defined(__linux__)
    exe = ExecutablePathLinux();
#endif
    if (exe.empty())
    {
        std::error_code ec;
        exe = fs::absolute(argv0 ? argv0 : "", ec);
    }
    return exe.parent_path();
}

std::string ExecutableName(const std::string& base)
{
#if defined(_WIN32)
    return base + ".exe";
#else
    return base;
#endif
}

long CurrentPid()
{
#if defined(_WIN32)
    return CurrentPidWindows();
#else
    return CurrentPidPosix();
#endif
}

bool ProcessAlive(long pid)
{
    if (pid <= 0)
    {
        return false;
    }
#if defined(_WIN32)
    return ProcessAliveWindows(pid);
#else
    return ProcessAlivePosix(pid);
#endif
}

void SetEnvPath(const char* name, const fs::path& value)
{
#if defined(_WIN32)
    SetEnvPathWindows(name, value);
#else
    SetEnvPathPosix(name, value);
#endif
}

void SetEnv(const std::string& name, const std::string& value)
{
#if defined(_WIN32)
    SetEnvWindows(name, value);
#else
    SetEnvPosix(name, value);
#endif
}

long SpawnDetached(const std::vector<std::string>& argv, const fs::path& logFile, std::string& error)
{
    if (argv.empty())
    {
        error = "empty command";
        return 0;
    }
#if defined(_WIN32)
    return SpawnDetachedWindows(argv, logFile, error);
#else
    return SpawnDetachedPosix(argv, logFile, error);
#endif
}

void KillProcess(long pid)
{
    if (pid <= 0)
    {
        return;
    }
#if defined(_WIN32)
    KillProcessWindows(pid);
#else
    KillProcessPosix(pid);
#endif
}

void ConfigureListenSocket(std::uintptr_t socket)
{
#if defined(_WIN32)
    ConfigureListenSocketWindows(socket);
#else
    ConfigureListenSocketPosix(socket);
#endif
}

void InstallTerminationHandler(void (*handler)())
{
#if defined(_WIN32)
    InstallTerminationHandlerWindows(handler);
#else
    InstallTerminationHandlerPosix(handler);
#endif
}

void InstallStopRequestHandler(void (*handler)())
{
#if defined(_WIN32)
    InstallStopRequestHandlerWindows(handler);
#else
    InstallStopRequestHandlerPosix(handler);
#endif
}

PipeProcess SpawnWithStdinPipe(const std::vector<std::string>& argv, const fs::path& logFile, std::string& error)
{
    if (argv.empty())
    {
        error = "empty command";
        return {};
    }
#if defined(_WIN32)
    return SpawnWithStdinPipeWindows(argv, logFile, error);
#else
    return SpawnWithStdinPipePosix(argv, logFile, error);
#endif
}

bool WritePipe(std::intptr_t handle, const void* data, std::size_t size)
{
    if (handle == -1)
    {
        return false;
    }
#if defined(_WIN32)
    return WritePipeWindows(handle, data, size);
#else
    return WritePipePosix(handle, data, size);
#endif
}

void ClosePipe(std::intptr_t handle)
{
    if (handle == -1)
    {
        return;
    }
#if defined(_WIN32)
    ClosePipeWindows(handle);
#else
    ClosePipePosix(handle);
#endif
}

int WaitProcess(long pid, int timeoutMs)
{
    if (pid <= 0)
    {
        return -1;
    }
#if defined(_WIN32)
    return WaitProcessWindows(pid, timeoutMs);
#else
    return WaitProcessPosix(pid, timeoutMs);
#endif
}

fs::path FindProgram(const std::string& name)
{
    std::vector<fs::path> dirs;
#if defined(_WIN32)
    const char separator = ';';
#else
    const char separator = ':';
#endif
    if (const char* path = std::getenv("PATH"))
    {
        std::string all = path;
        size_t start = 0;
        while (start <= all.size())
        {
            const size_t end = std::min(all.find(separator, start), all.size());
            if (end > start)
            {
                dirs.emplace_back(all.substr(start, end - start));
            }
            start = end + 1;
        }
    }
#if defined(__APPLE__)
    dirs.emplace_back("/opt/homebrew/bin");
    dirs.emplace_back("/usr/local/bin");
#elif defined(__linux__)
    dirs.emplace_back("/usr/local/bin");
    dirs.emplace_back("/usr/bin");
#endif
    for (const fs::path& dir : dirs)
    {
        std::error_code ec;
        const fs::path candidate = dir / ExecutableName(name);
        if (fs::is_regular_file(candidate, ec))
        {
            return candidate;
        }
    }
    return {};
}

ProcessMemoryInfo ProcessMemory()
{
#if defined(_WIN32)
    return ProcessMemoryWindows();
#elif defined(__APPLE__)
    return ProcessMemoryMacOS();
#elif defined(__linux__)
    return ProcessMemoryLinux();
#else
    return {};
#endif
}

SystemMemoryInfo SystemMemory()
{
#if defined(_WIN32)
    return SystemMemoryWindows();
#elif defined(__APPLE__)
    return SystemMemoryMacOS();
#elif defined(__linux__)
    return SystemMemoryLinux();
#else
    return {};
#endif
}

AllocatorInfo AllocatorStats()
{
#if defined(_WIN32)
    return AllocatorStatsWindows();
#elif defined(__APPLE__)
    return AllocatorStatsMacOS();
#elif defined(__linux__)
    return AllocatorStatsLinux();
#else
    return {};
#endif
}

int64_t AllocatorTrim()
{
#if defined(_WIN32)
    return AllocatorTrimWindows();
#elif defined(__APPLE__)
    return AllocatorTrimMacOS();
#elif defined(__linux__)
    return AllocatorTrimLinux();
#else
    return -1;
#endif
}

void AvoidFaultyAllocator()
{
#if defined(__APPLE__)
    AvoidFaultyAllocatorMacOS();
#endif
}

bool AllocatorFaulty()
{
#if defined(__APPLE__)
    return AllocatorFaultyMacOS();
#else
    return false;
#endif
}

THREAD::THREAD(std::size_t stackBytes, std::function<void()> body)
{
    auto* heapBody = new std::function<void()>(std::move(body));
#if defined(_WIN32)
    m_handle = StartThreadWindows(stackBytes, heapBody);
#else
    m_handle = StartThreadPosix(stackBytes, heapBody);
#endif

    if (!m_handle)
        delete heapBody;
}


THREAD::~THREAD()
{
    Join();
}


void THREAD::Join()
{
    if (!m_handle)
        return;

#if defined(_WIN32)
    JoinThreadWindows(m_handle);
#else
    JoinThreadPosix(m_handle);
#endif
    m_handle = nullptr;
}


void LowerCurrentThreadPriority()
{
#if defined(_WIN32)
    LowerCurrentThreadPriorityWindows();
#elif defined(__APPLE__)
    LowerCurrentThreadPriorityMacOS();
#elif defined(__linux__)
    LowerCurrentThreadPriorityLinux();
#endif
}

void KeepProcessResponsive()
{
#if defined(_WIN32)
    KeepProcessResponsiveWindows();
#elif defined(__APPLE__)
    KeepProcessResponsiveMacOS();
#endif
}

fs::path RunSnapshot(const fs::path& exe, std::string& note)
{
#if defined(__APPLE__)
    return RunSnapshotMacOS(exe, note);
#else
    note = "no snapshot on this system: runs from the build";
    return exe;
#endif
}

} // namespace kopenapi::platform
