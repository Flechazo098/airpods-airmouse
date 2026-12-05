#pragma once

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>

#include <filesystem>
#include <string>
#include <string_view>

inline constexpr wchar_t podmotion_radio_pipe[] = LR"(\\.\pipe\PodMotion.Radio.Aap)";
inline constexpr wchar_t podmotion_radio_service[] = L"PodMotionRadio";
inline constexpr wchar_t legacy_airpods_dcs_radio_service[] = L"AirPodsDcsRadio";

inline std::wstring active_radio_pipe() {
    wchar_t custom[256]{};
    const DWORD len = GetEnvironmentVariableW(L"PODMOTION_PIPE_NAME", custom, static_cast<DWORD>(std::size(custom)));
    constexpr std::wstring_view prefix = LR"(\\.\pipe\PodMotion.)";
    if (len > prefix.size() && len < std::size(custom)) {
        const std::wstring_view value(custom, len);
        if (value.starts_with(prefix) && value.find(L'\\', prefix.size()) == value.npos) {
            return std::wstring(value);
        }
    }
    return podmotion_radio_pipe;
}

inline std::filesystem::path backend_install_directory() {
    wchar_t custom[MAX_PATH]{};
    const DWORD custom_len = GetEnvironmentVariableW(L"PODMOTION_BACKEND_DIR", custom, static_cast<DWORD>(std::size(custom)));
    if (custom_len > 0 && custom_len < std::size(custom)) {
        return std::filesystem::path(std::wstring_view(custom, custom_len));
    }
    wchar_t program_files[MAX_PATH]{};
    const DWORD len = GetEnvironmentVariableW(L"ProgramFiles", program_files, static_cast<DWORD>(std::size(program_files)));
    if (len > 0 && len < std::size(program_files)) {
        return std::filesystem::path(std::wstring_view(program_files, len)) / L"PodMotion Backend";
    }
    return LR"(C:\Program Files\PodMotion Backend)";
}
