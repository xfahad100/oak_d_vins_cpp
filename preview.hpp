#pragma once
#include <arpa/inet.h>
#include <atomic>
#include <chrono>
#include <cstring>
#include <mutex>
#include <opencv2/imgcodecs.hpp>
#include <poll.h>
#include <stdexcept>
#include <sys/socket.h>
#include <thread>
#include <unistd.h>
#include <vector>

// Preserves the user's port-8080 MJPEG preview. One bounded latest-frame slot;
// encoding and slow clients run outside the navigation thread. No detached threads.
class PreviewServer {
    std::atomic<bool> running{true};
    std::atomic<int> client{-1};
    int server = -1;
    std::thread worker;
    std::mutex mutex;
    std::vector<uint8_t> latest;
    uint64_t id = 0;
    int width = 0, height = 0;
    static bool send_all(int fd, const void *p, size_t n) {
        const char *b = static_cast<const char *>(p);
        while (n) {
            ssize_t s = send(fd, b, n, MSG_NOSIGNAL);
            if (s < 0 && errno == EINTR)
                continue;
            if (s <= 0)
                return false;
            b += s;
            n -= size_t(s);
        }
        return true;
    }
    void handle(int fd) {
        timeval timeout{1, 0};
        setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
        setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));
        char request[4096];
        ssize_t n = recv(fd, request, sizeof(request) - 1, 0);
        if (n <= 0)
            return;
        request[n] = 0;
        std::string line(request, size_t(n));
        if (line.compare(0, 12, "GET /stream ") == 0) {
            const char *header =
                "HTTP/1.1 200 OK\r\nCache-Control: no-cache\r\nConnection: close\r\nContent-Type: "
                "multipart/x-mixed-replace; boundary=frame\r\n\r\n";
            if (!send_all(fd, header, strlen(header)))
                return;
            uint64_t sent = 0;
            while (running) {
                std::vector<uint8_t> image;
                uint64_t current = 0;
                int w = 0, h = 0;
                {
                    std::lock_guard<std::mutex> lock(mutex);
                    if (sent != id) {
                        image = latest;
                        current = id;
                        w = width;
                        h = height;
                    }
                }
                if (!image.empty()) {
                    cv::Mat frame(h, w, CV_8UC1, image.data());
                    std::vector<uint8_t> jpeg;
                    if (!cv::imencode(".jpg", frame, jpeg, {cv::IMWRITE_JPEG_QUALITY, 75}))
                        return;
                    char part[128];
                    int len = snprintf(
                        part, sizeof(part),
                        "--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %zu\r\n\r\n",
                        jpeg.size());
                    if (len < 0 || !send_all(fd, part, size_t(len)) ||
                        !send_all(fd, jpeg.data(), jpeg.size()) || !send_all(fd, "\r\n", 2))
                        return;
                    sent = current;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
            }
        } else if (line.compare(0, 6, "GET / ") == 0 || line.compare(0, 7, "GET /?") == 0) {
            const std::string page =
                "<!doctype html><meta name=\"viewport\" "
                "content=\"width=device-width,initial-scale=1\"><title>OAK-D "
                "camera</"
                "title><style>body{margin:0;background:#111}img{max-width:100vw;max-height:100vh}</"
                "style><img src=\"/stream\" alt=\"Waiting for camera frames\">";
            const std::string response = "HTTP/1.1 200 OK\r\nContent-Type: text/html; "
                                         "charset=utf-8\r\nConnection: close\r\nContent-Length: " +
                                         std::to_string(page.size()) + "\r\n\r\n" + page;
            send_all(fd, response.data(), response.size());
        } else {
            const char *response =
                "HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\nConnection: close\r\n\r\n";
            send_all(fd, response, strlen(response));
        }
    }
    void run() {
        while (running) {
            pollfd p{server, POLLIN, 0};
            if (poll(&p, 1, 100) <= 0)
                continue;
            int fd = accept(server, nullptr, nullptr);
            if (fd < 0)
                continue;
            client = fd;
            try {
                handle(fd);
            } catch (const std::exception &) {
            }
            client = -1;
            close(fd);
        }
    }

  public:
    explicit PreviewServer(int port) {
        server = socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
        if (server < 0)
            throw std::runtime_error("preview socket");
        int reuse = 1;
        setsockopt(server, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
        sockaddr_in a{};
        a.sin_family = AF_INET;
        a.sin_addr.s_addr = htonl(INADDR_ANY);
        a.sin_port = htons(uint16_t(port));
        if (bind(server, reinterpret_cast<sockaddr *>(&a), sizeof(a)) || listen(server, 4)) {
            close(server);
            throw std::runtime_error("preview port in use");
        }
        worker = std::thread(&PreviewServer::run, this);
    }
    void submit(const std::vector<uint8_t> &data, int w, int h) {
        if (w <= 0 || h <= 0 || data.size() != size_t(w) * size_t(h))
            return;
        std::lock_guard<std::mutex> lock(mutex);
        latest = data;
        width = w;
        height = h;
        ++id;
    }
    ~PreviewServer() {
        running = false;
        shutdown(server, SHUT_RDWR);
        int fd = client.load();
        if (fd >= 0)
            shutdown(fd, SHUT_RDWR);
        if (worker.joinable())
            worker.join();
        close(server);
    }
};
