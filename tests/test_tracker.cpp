#include "navbridge/sensors.hpp"
#include <cassert>
#include <iostream>
using namespace navbridge;
int main() {
    assert(valid_interval(.05));
    for (double t : {0.0, -1.0, 1.0, double(NAN)})
        assert(!valid_interval(t));
    StereoSync<int, int, int> s;
    decltype(s)::Group g;
    auto frame = std::make_shared<int>(7);
    s.left(5, 100, frame, 100);
    s.right(4, 100, frame, 101);
    s.disparity(5, 100, frame, 102);
    assert(!s.take(102, g));
    s.right(5, 100, frame, 103);
    assert(s.take(103, g));
    assert(g.seq == 5 && *g.disparity == 7);
    frame.reset();
    assert(*g.disparity == 7);
    assert(!s.take(104, g));
    frame = std::make_shared<int>(8);
    s.left(6, 100, frame, 105);
    s.expire(200000000);
    s.right(6, 100, frame, 200000001);
    s.disparity(6, 100, frame, 200000002);
    assert(!s.take(200000002, g));
    for (int i = 7; i < 500; ++i)
        s.left(i, 100, frame, 200000003);
    assert(s.size() <= s.capacity);
    s.right(499, 100, frame, 200000004);
    s.disparity(499, 4000000, frame, 200000005);
    assert(!s.take(200000005, g));
    ImuInterpolator i;
    i.angular_velocity({10000000, 10000000, {{0, 0, 1}}});
    i.angular_velocity({20000000, 20000000, {{0, 0, 3}}});
    i.acceleration({15000000, 15000000, {{1, 2, 3}}});
    ImuInterpolator::Result r;
    assert(i.take(21000000, r));
    assert(std::abs(r.imu.gyro[2] - 2) < 1e-12);
    assert(r.h.sensor_ns == 15000000 && r.h.capture_ns == 15000000);
    assert(!i.take(21000000, r));
    i.angular_velocity({60000000, 60000000, {{0, 0, 4}}});
    i.acceleration({40000000, 40000000, {{0, 0, 9.8}}});
    assert(!i.take(61000000, r));
    assert(i.rejected > 0);
    // Small future SDK mappings stay queued until capture time, without
    // changing their timestamps or producing a false ImuOK transition.
    ImuInterpolator pending;
    const uint64_t now=10000000000ULL;
    pending.angular_velocity({1000000000,now+1000000,{{0,0,0}}});
    pending.acceleration({1000000000,now+1000000,{{0,0,9.805}}});
    assert(!pending.take(now,r) && pending.rejected==0);
    assert(pending.take(now+1000000,r));
    assert(r.h.capture_ns==now+1000000 && timestamp_recent(now+1000000,r.h.capture_ns,50000000));
    assert(!pending.take(now+1000000,r));
    StereoSync<int,int,int> held;
    auto owned=std::make_shared<int>(42);
    held.left(1,100,owned,now); held.right(1,100,owned,now); held.disparity(1,100,owned,now);
    const uint64_t capture=now+1000000;
    assert(timestamp_recent_or_pending(now,capture,150000000));
    assert(!timestamp_recent(now,capture,150000000));
    assert(!timestamp_recent_or_pending(now,now+2000001,150000000));
    assert(!held.take(now,g,[&](const decltype(held)::Group &){return !timestamp_pending(now,capture);}));
    assert(held.size()==1 && held.dropped==0);
    assert(held.take(capture,g,[&](const decltype(held)::Group &){return !timestamp_pending(capture,capture);}));
    assert(g.seq==1 && *g.left==42 && held.size()==0);
    assert(!elapsed_since(now,capture,2000000000ULL));
    assert(elapsed_since(now+3000000001ULL,now,2000000000ULL));
    ImuInterpolator batch;
    unsigned delivered=0;
    const uint64_t batch_now=20000000000ULL;
    for (unsigned j=0;j<40;++j) {
        const uint64_t sample=1000000000ULL+j*2000000ULL;
        const uint64_t host=batch_now-80000000ULL+j*2000000ULL;
        batch.angular_velocity({sample,host,{{0,0,0}}});
        batch.acceleration({sample,host,{{0,0,9.805}}});
        while(batch.take(batch_now,r))++delivered;
    }
    assert(delivered==40 && batch.rejected==0);
    Features f;
    Header h;
    h.session = 1;
    h.sequence = 1;
    h.kind = Kind::Features;
    h.flags = 7;
    h.capture_ns = h.sent_ns = 100;
    h.sensor_ns = 10;
    auto b = encode(h, f);
    Packet p;
    std::string why;
    assert(decode(b.data(), b.size(), p, why) && p.features.points.empty());
    std::cout << "PASS: intervals, synchronized owned buffers, no reuse, expiry, queue bounds, "
                 "skew, IMU interpolation/gaps, explicit feature loss\n";
}
