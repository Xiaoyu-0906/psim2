// Check byte-exact framing at both lengths, signed integers, IEEE doubles and bounded reads.
#include "../psim2/traci_codec.hpp"
#include <cassert>
int main() {
    using namespace ps::wire;
    Writer fields;
    fields.integer(-2); fields.real(1.5); fields.string("A");
    assert((fields.data == Bytes{255,255,255,254,63,248,0,0,0,0,0,0,0,0,0,1,65}));
    Reader r(fields.data);
    assert(r.integer()==-2 && r.real()==1.5 && r.string()=="A");
    r.end();
    for (int n : {0, 253, 254, 512}) {
        Writer payload, frame;
        payload.data.resize(n, 127);
        frame.command(2,payload);
        Reader top(frame.data);
        auto cmd=top.command();
        assert(cmd.byte()==2 && cmd.left()==static_cast<size_t>(n));
        assert(frame.data.size()==static_cast<size_t>(n+(n<=253?2:6)));
        top.end();
    }
    bool caught=false;
    try { Reader(fields.data).take(fields.data.size()+1); } catch (const Error&) { caught=true; }
    assert(caught);
}
