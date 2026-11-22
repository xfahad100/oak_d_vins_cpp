#include "../stereo_pair.hpp"
#include <cassert>
#include <cmath>
#include <limits>
#include <initializer_list>
int main() {
    double x = -1;
    assert(dense_stereo_right(320,200,16,640,400,x) && x==304);
    // Known stereo projection: f=400px, baseline=.075m, distance=2m -> 15px.
    const double f=400,b=.075,z=2;
    assert(dense_stereo_right(320,200,f*b/z,640,400,x));
    assert(std::abs(f*b/(320-x)-z)<1e-12);
    // Requiring an unrelated right detector corner previously loses this
    // perfectly measured correspondence; dense stereo has already matched it.
    double error;
    assert(!stereo_pair_error(320,200,15,301,200,error));
    assert(x==305);
    for(double d : {0.,-1.,321.,std::numeric_limits<double>::infinity(),
                    std::numeric_limits<double>::quiet_NaN()})
        assert(!dense_stereo_right(320,200,d,640,400,x));
    assert(!dense_stereo_right(-1,200,10,640,400,x));
    assert(!dense_stereo_right(320,400,10,640,400,x));
    assert(!dense_stereo_right(640,200,10,640,400,x));
    assert(dense_stereo_right(15,200,15,640,400,x) && x==0);
}
