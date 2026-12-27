/// @file kicadopenapi_memory.h
/// @brief Process and allocator memory for the API (memory_summary, memory_trim) and the automatic
/// allocator trim: memory freed by closing documents is given back to the OS on a background
/// thread once KiCad is idle (policy measured in POC-001: idle >= 1 s, footprint - live grown by
/// >= 64 MB since the last trim, >= 30 s between trims, never during user input or an API call). Env
/// KICAD_OPENAPI_AUTO_TRIM=0 turns the automatic trim off.
#ifndef KICADOPENAPI_MEMORY_H
#define KICADOPENAPI_MEMORY_H

#include <json_common.h>
#include <kicommon.h>

#include <string>


class KICOMMON_API KOPENAPI_MEMORY
{
public:
    /// @brief Starts the trim thread and the user-input filter (idempotent). Main thread.
    static void StartAutoTrim();

    /// @brief Stops both; safe to call more than once. Main thread.
    static void StopAutoTrim();

    /// @brief { os, process, allocator, unused, caches, auto_trim }; any thread
    static nlohmann::json Summary();

    /// @brief Trims now on the calling thread.
    /// @param aTrigger is recorded with the result ("api", "auto").
    /// @return { before, after, released, allocator_reported, ms }
    static nlohmann::json TrimNow( const std::string& aTrigger );

    /// @brief Background work that grows memory should stop: the OS reports pressure, or this
    /// process holds more than aProcessShare of the machine's RAM
    static bool UnderPressure( double aProcessShare );

    /// @brief First call of every program (not of a library or a Python module): may start the program again,
    /// see kopenapi::platform::AvoidFaultyAllocator
    static void AvoidFaultyAllocator();

    /// @brief Physical RAM of the machine (bytes), -1 when unknown
    static int64_t SystemTotal();

    /// @brief Memory still available to processes (free + reclaimable, bytes), -1 when unknown
    static int64_t SystemAvailable();

    /// @brief The calling thread at background priority (for work nobody waits on)
    static void LowerThreadPriority();
};

#endif
