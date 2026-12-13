// Public type projection follows SUMO 1.28 SUMOVTypeParameter::write and
// MSVehicleControl::saveState (DLR and contributors, EPL-2.0).
#include "state.hpp"
#include <cctype>
#include <charconv>
#include <iostream>
#include <limits>

namespace ps::state {
namespace {
using Fields = Sim::StateFields;

// Type settings configure future draws. Rounding a small deviation or time
// constant to the snapshot's position precision would change the model.
std::string decimal(double x) {
    char buf[64];
    const auto result = std::to_chars(buf, buf + sizeof(buf), x);
    if (result.ec != std::errc{} || !std::isfinite(x))
        throw std::runtime_error("invalid snapshot type parameter");
    return {buf, result.ptr};
}

std::string speedDistribution(const VType& t) {
    const auto mean = decimal(t.speedFactorMean);
    const auto deviation = decimal(t.speedFactorDev);
    if (t.speedFactorDev == 0 && t.speedFactorMin == 0.2 && t.speedFactorMax == 2)
        return "normc(" + mean + ",0)";
    return "normc(" + mean + "," + deviation + "," + decimal(t.speedFactorMin)
        + "," + decimal(t.speedFactorMax) + ")";
}

Fields declaration(const Sim& s, const VType& t) {
    auto it = s.stateTypeFields.find(t.id);
    if (it == s.stateTypeFields.end()) {
        // A private TraCI override inherits the original model and options.
        for (auto at = t.id.find('@'); at != std::string::npos; at = t.id.find('@', at + 1)) {
            const auto source = s.stateTypeFields.find(t.id.substr(0, at));
            if (source != s.stateTypeFields.end()) it = source;
        }
    }
    return it == s.stateTypeFields.end() ? Fields{} : it->second;
}

void writeType(std::ostream& out, const Sim& s, const VType& t) {
    Fields attrs = declaration(s, t);
    for (const auto& entry : t.cfAttrs) attrs[entry.first] = entry.second;
    // These fields are in native units or implement a different XML attribute.
    for (const auto* key : {"speedFactorMean", "speedFactorDev", "speedFactorMin", "speedFactorMax",
                            "shapeKind", "locomotiveLength", "timegapCrossing", "lcModel", "latAlignmentOffset",
                            "lengthSet", "maxSpeedSet", "decelSet", "emergencyDecelSet", "massSet"})
        attrs.erase(key);
    attrs["vClass"] = vclassName(t.vclass);
    attrs["speedFactor"] = speedDistribution(t);
    attrs["length"] = decimal(t.length);
    attrs["width"] = decimal(t.width);
    attrs["minGap"] = decimal(t.minGap);
    attrs["maxSpeed"] = decimal(t.maxSpeed);
    attrs["desiredMaxSpeed"] = decimal(t.desiredMaxSpeed);
    attrs["accel"] = decimal(t.accel);
    attrs["decel"] = decimal(t.decel);
    attrs["emergencyDecel"] = decimal(t.emergencyDecel);
    attrs["apparentDecel"] = decimal(t.apparentDecel);
    attrs["tau"] = decimal(t.tau);
    attrs["sigma"] = decimal(t.sigma);
    attrs["personCapacity"] = std::to_string(t.personCapacity);
    attrs["containerCapacity"] = std::to_string(t.containerCapacity);
    if (t.impatience == -std::numeric_limits<double>::max()) attrs["impatience"] = "off";
    if (t.actionStepLength > 0) attrs["actionStepLength"] = decimal(t.actionStepLength);
    if (t.maxSpeedLatSet) attrs["maxSpeedLat"] = decimal(t.maxSpeedLat);
    if (t.lcModel) attrs["laneChangeModel"] = t.lcModel == 1 ? "LC2013" : "SL2015";
    if (attrs.count("latAlignment")) {
        static constexpr std::array<const char*, 6> names = {"right", "center", "arbitrary", "nice", "compact", "left"};
        attrs["latAlignment"] = t.latAlignment == LA_GIVEN ? decimal(t.latAlignmentOffset) : names.at(t.latAlignment);
    }
    if (t.timegapCrossing >= 0) attrs["param.pedestrian.timegap-crossing"] = decimal(t.timegapCrossing);
    if (t.locomotiveLength > 0) attrs["param.locomotiveLength"] = decimal(t.locomotiveLength);
    // 1.28 does not admit this setting in AllowedJMAttrs or route.xsd.
    // Keep it as a generic parameter so the value survives a SUMO re-save.
    if (attrs.erase("jmStoplineCrossingGap")) {
        attrs["param.jmStoplineCrossingGap"] = decimal(t.jmStoplineCrossingGap);
        if (t.jmStoplineCrossingGap != 1.0 && !s.opt.noWarnings)
            std::cerr << "Warning: SUMO 1.28 stores jmStoplineCrossingGap for type '" << t.id
                      << "' as metadata and uses its default crossing gap of 1 m.\n";
    }
    if (t.rail) {
        for (const auto* key : {"speedTable", "tractionTable", "resistanceTable"}) {
            auto it = attrs.find(key);
            if (it != attrs.end()) std::replace(it->second.begin(), it->second.end(), ',', ' ');
        }
    }
    out << "    <vType id=\"" << xmlEscape(t.id) << "\"";
    bool nested = false;
    for (const auto& [key, value] : attrs) {
        if (key.rfind("param.", 0) == 0) { nested = true; continue; }
        if (key.empty() || key == "id" || !std::isalpha(static_cast<unsigned char>(key[0]))
            || key.find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_.-") != std::string::npos)
            throw std::runtime_error("invalid snapshot type attribute for " + t.id);
        out << " " << key << "=\"" << xmlEscape(value) << "\"";
    }
    if (!nested) { out << "/>\n"; return; }
    out << ">\n";
    for (const auto& [key, value] : attrs) {
        if (key.rfind("param.", 0) == 0)
            out << "        <param key=\"" << xmlEscape(key.substr(6)) << "\" value=\"" << xmlEscape(value) << "\"/>\n";
    }
    out << "    </vType>\n";
}
}  // namespace

void writeTypes(std::ostream& out, const Sim& s) {
    // A used or redefined default is a concrete type. A snapshot must also
    // supply types used only by vehicles that depart after the cut.
    std::map<std::string, const VType*> byName;
    for (const auto& type : s.types) byName[type.id] = &type;
    for (const auto& item : byName) writeType(out, s, *item.second);
    std::map<std::string, const std::vector<std::pair<int,double>>*> distributions;
    for (const auto& entry : s.typeDists) distributions[entry.first] = &entry.second;
    for (const auto& [name, members] : distributions) {
        out << "    <vTypeDistribution id=\"" << xmlEscape(name) << "\" vTypes=\"";
        std::string probs;
        for (const auto& [index, probability] : *members) {
            out << (probs.empty() ? "" : " ") << xmlEscape(s.types.at(index).id);
            if (!probs.empty()) probs += ' ';
            probs += decimal(probability);
        }
        out << "\" probs=\"" << probs << "\"/>\n";
    }
}
}  // namespace ps::state
