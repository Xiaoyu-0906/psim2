// Internal exact checkpoints and the public SUMO 1.28 snapshot projection.
#pragma once
#include "model.hpp"
namespace ps::state {
void writeTypes(std::ostream& out, const Sim& s);
void writeWalkers(std::ostream& out, const Sim& s);
void writeLanes(std::ostream& out, const Sim& s);
void writeDriveWays(std::ostream& out, const Sim& s);
void writeConstraints(std::ostream& out, const Sim& s);
std::string encode(Sim& s);
std::string metadata(const Sim& s);
void restore(Sim& s, const std::string& image, Time time, const std::string& header);
std::string xml(Sim& s, const std::string& image);
void readXml(Sim& s, const std::string& data, const std::string& path);
void install(Sim& s, Sim& next, Time time);
void adjust(Sim& s, Time time);
}  // namespace ps::state
