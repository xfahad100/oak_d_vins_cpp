#include "../stereo_pair.hpp"
#include <cassert>
#include <limits>
int main() {
    double error = 0;
    assert(stereo_pair_error(320,200,10,310,200,error) && error == 0);
    assert(stereo_pair_error(320,200,10,308,201,error) && error == 5);
    assert(!stereo_pair_error(320,200,1,320.5,200,error)); // negative triangulated depth
    assert(!stereo_pair_error(320,200,1,320,200,error));   // infinite triangulated depth
    assert(!stereo_pair_error(320,200,10,310,201.01,error));
    assert(!stereo_pair_error(320,200,0,310,200,error));
    assert(!stereo_pair_error(320,200,10,std::numeric_limits<double>::quiet_NaN(),200,error));
}
