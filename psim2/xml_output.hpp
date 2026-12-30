// Streaming SUMO XML output. The simulation thread owns and closes each requested file.
#pragma once
#include <cstdio>
#include <string>

namespace ps {
FILE* openNamedOutput(const std::string& path);
std::string xmlEscape(const std::string& text);
std::string formatSumoTime(double seconds);

struct XmlOutput {
    XmlOutput() = default;
    XmlOutput(const XmlOutput&) = delete;
    XmlOutput& operator=(const XmlOutput&) = delete;
    ~XmlOutput();
    void open(const std::string& destination, const char* rootName, const char* schema);
    void close();
    FILE* file = nullptr;
private:
    bool seal(bool partial) noexcept;
    std::string path, root;
};
}  // namespace ps
