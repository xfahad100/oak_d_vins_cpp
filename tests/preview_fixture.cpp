#include "preview.hpp"
#include <iostream>
int main() {
    PreviewServer server(18080);
    std::vector<uint8_t> image(640 * 400, 120);
    std::cout << "ready" << std::endl;
    for (int i = 0; i < 200; ++i) {
        image[0] = uint8_t(i);
        server.submit(image, 640, 400);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
}
