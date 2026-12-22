// Step scheduling follows SUMO 1.28 MSNet::simulationStep and NLBuilder.
#include "state.hpp"
#include "scene.hpp"
#include <filesystem>
#include <sstream>
#include <unistd.h>
#include <zlib.h>

namespace ps {
namespace {
namespace fs = std::filesystem;
std::vector<std::string> split(std::string value) {
    std::istringstream stream(value);
    std::vector<std::string> result;
    for (std::string part; std::getline(stream, part, ',');) {
        if (part.find_first_not_of(" \t") == std::string::npos) throw std::runtime_error("empty state value");
        result.push_back(part.substr(part.find_first_not_of(" \t"), part.find_last_not_of(" \t") - part.find_first_not_of(" \t") + 1));
    }
    if (result.empty() || value.back() == ',') throw std::runtime_error("empty state option");
    return result;
}
Time seconds(std::string value) {
    double factor = 1, result = 0;
    const bool negative = !value.empty() && value.front() == '-';
    if (negative) value.erase(0, 1);
    for (int i = 0; ; ++i) {
        const size_t colon = value.rfind(':');
        double v = sceneNumber(value.substr(colon == std::string::npos ? 0 : colon + 1), "state time");
        if (i > 3 || v < 0) throw std::runtime_error("invalid state time");
        result += v * factor;
        if (colon == std::string::npos) break;
        factor *= i == 2 ? 24 : 60;
        value.resize(colon);
    }
    if (!(result <= 9e12)) throw std::runtime_error("state time out of range");
    return TIME2STEPS(negative ? -result : result);
}

void publishFile(const std::string& path, const std::string& contents) {
    if (path.empty() || path.find('\0') != std::string::npos) throw std::runtime_error("invalid state path");
    std::string tmp = path + ".tmp.XXXXXX";
    int fd = mkstemp(tmp.data());
    if (fd < 0) throw std::runtime_error("cannot create state " + path);
    bool ok = false;
    if (fs::path(path).extension() == ".gz") {
        gzFile out = gzdopen(fd, "wb");
        if (out) {
            const bool wrote = gzwrite(out, contents.data(), contents.size()) == int(contents.size());
            ok = gzclose(out) == Z_OK && wrote;
        } else close(fd);
    } else {
        FILE* out = fdopen(fd, "wb");
        if (out) {
            const bool wrote = std::fwrite(contents.data(), 1, contents.size(), out) == contents.size();
            ok = std::fclose(out) == 0 && wrote;
        } else close(fd);
    }
    if (!ok || std::rename(tmp.c_str(), path.c_str()) != 0) {
        std::remove(tmp.c_str());
        throw std::runtime_error("cannot write state " + path);
    }
}
}  // namespace

void StateOptions::parse(const std::string& name, const std::string& value) {
    if (name == "--save-state.times") {
        for (const auto& t : split(value)) {
            try { times.push_back(seconds(t)); }
            catch (const std::runtime_error&) {
                throw std::runtime_error("Invalid time '" + t + "' for option 'save-state.times'. Invalid Number Format (double) " + t);
            }
        }
    } else if (name == "--save-state.files") files = split(value);
    else if (name == "--save-state.period") period = seconds(value);
    else if (name == "--save-state.period.keep") keep = sceneInteger(value);
    else if (name == "--save-state.prefix") prefix = value;
    else if (name == "--save-state.suffix") suffix = value;
    else if (name == "--save-state.precision") {
        precision = sceneInteger(value);
        precisionSet = true;
        if (precision < 0 || precision > 17) throw std::runtime_error("state precision must be 0 to 17");
    } else if (name == "--load-state") load = value;
    else if (name == "--load-state.offset") { offset = seconds(value); offsetSet = true; }
    else if (name == "--load-state.remove-vehicles") remove = split(value);
    else throw std::runtime_error("unknown option " + name);
}

void Sim::scheduledState() {
    const auto& o = opt.state;
    const auto it = std::find(o.times.begin(), o.times.end(), now);
    const bool periodic = o.period > 0 && now % o.period == 0;
    if (!periodic && it == o.times.end()) return;
    const auto path = o.prefix + "_" + formatSumoTime(STEPS2TIME(now)) + o.suffix;
    if (it != o.times.end()) saveState(o.files.empty() ? path : o.files[it - o.times.begin()]);
    if (!periodic) return;
    saveState(path);
    periodicFiles.erase(std::remove(periodicFiles.begin(), periodicFiles.end(), path), periodicFiles.end());
    periodicFiles.push_back(path);
    if (o.keep > 0 && periodicFiles.size() > size_t(o.keep)) {
        if (std::remove(periodicFiles.front().c_str()) && errno != ENOENT)
            throw std::runtime_error("cannot expire periodic state " + periodicFiles.front());
        periodicFiles.pop_front();
    }
}

void Sim::saveState(const std::string& path) {
    for (const auto& output : {stateScene, opt.xmlFcdPath, opt.xmlTripPath, opt.xmlSummaryPath, opt.xmlRoutePath,
                               opt.xmlStatisticsPath, opt.xmlStopPath, opt.xmlChangePath, opt.xmlPersonSummaryPath}) {
        std::error_code ec;
        if (!output.empty() && fs::equivalent(path, output, ec))
            throw std::runtime_error("state path conflicts with scene or output " + path);
    }
    for (const auto& file : sensors.files) {
        std::error_code ec;
        if (fs::equivalent(path, file.first, ec)) throw std::runtime_error("state path conflicts with measurement " + path);
    }
    if (!opt.sumoMode) {
        for (const auto* name : {"fcd.csv", "fcd.csv.gz", "personfcd.csv", "personfcd.csv.gz", "tripinfo.csv",
                                 "stopinfo.csv", "personinfo.csv", "collisions.csv", "summary.txt", "summary.csv",
                                 "edgedata.csv", "lanechange.csv", "lanechange.csv.gz", "deadlocks.xml"}) {
            if (fs::absolute(path).lexically_normal() == fs::absolute(opt.outPrefix + name).lexically_normal())
                throw std::runtime_error("state path conflicts with native output " + path);
        }
    }
    const auto contents = state::xml(*this, state::encode(*this));
    if (contents.size() > (2047u << 20)) throw std::runtime_error("state XML exceeds 2047 MiB");
    publishFile(path, contents);
}

void Sim::loadState(const std::string& path) {
    if (path.find('\0') != std::string::npos) throw std::runtime_error("invalid state filename");
    std::unique_ptr<gzFile_s, decltype(&gzclose)> input(gzopen(path.c_str(), "rb"), gzclose);
    if (!input) throw std::runtime_error("Loading state from '" + path + "' failed. Cannot read file '" + path + "'!");
    // gzread also accepts ordinary XML.
    char buffer[65536];
    std::string data;
    int n;
    while ((n = gzread(input.get(), buffer, sizeof(buffer))) > 0) {
        if (data.size() + n > (2047u << 20)) throw std::runtime_error("state XML exceeds 2047 MiB");
        data.append(buffer, n);
    }
    if (gzclose(input.release()) != Z_OK || n < 0) throw std::runtime_error("cannot read state " + path);
    state::readXml(*this, data, path);
}
}  // namespace ps
