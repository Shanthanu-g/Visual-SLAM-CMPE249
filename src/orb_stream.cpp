// Live stereo adapter. The inherited Unix socket carries only images and poses.
// ORB-SLAM3 stdout/stderr remain diagnostic logs, outside the binary protocol.
#include <System.h>
#include <opencv2/imgproc.hpp>
#include <unistd.h>
#include <sys/socket.h>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <stdexcept>
#include <vector>

bool read_exact(int fd, void* data, size_t size) {
    auto* out = static_cast<char*>(data);
    while(size) {
        const auto count = ::read(fd, out, size);
        if(count == 0) return false;
        if(count < 0) { if(errno == EINTR) continue; throw std::runtime_error("Socket read failed"); }
        out += count; size -= count;
    }
    return true;
}
void write_exact(int fd, const void* data, size_t size) {
    const auto* input = static_cast<const char*>(data);
    while(size) {
        const auto count = ::send(fd, input, size, MSG_NOSIGNAL);
        if(count <= 0) { if(errno == EINTR) continue; throw std::runtime_error("Socket write failed"); }
        input += count; size -= count;
    }
}
template<class T> T field(int fd) {
    T value;
    if(!read_exact(fd, &value, sizeof(value))) throw std::runtime_error("Incomplete frame packet");
    return value;
}
int main(int argc, char** argv) {
    if(argc != 4) { std::cerr << "Usage: orb_stream VOCAB SETTINGS SOCKET_FD\n"; return 2; }
    try {
        const int fd = std::stoi(argv[3]);
        ORB_SLAM3::System slam(argv[1], argv[2], ORB_SLAM3::System::STEREO, false);
        write_exact(fd, "RDY!", 4);
        double last_timestamp = -1;
        std::uint64_t last_frame = 0;
        bool first = true;
        while(true) {
            char magic[4];
            if(!read_exact(fd, magic, 4) || std::memcmp(magic, "STOP", 4) == 0) break;
            if(std::memcmp(magic, "SLAM", 4) != 0) throw std::runtime_error("Invalid packet magic");
            const auto frame = field<std::uint64_t>(fd);
            const auto timestamp = field<double>(fd);
            const auto width = field<std::uint32_t>(fd);
            const auto height = field<std::uint32_t>(fd);
            const auto channels = field<std::uint32_t>(fd);
            if(width < 64 || width > 4096 || height < 64 || height > 2160 || channels != 4 ||
               !std::isfinite(timestamp) || timestamp <= last_timestamp || (!first && frame <= last_frame))
                throw std::runtime_error("Invalid dimensions or nonmonotonic frame");
            const size_t bytes = static_cast<size_t>(width) * height * channels;
            std::vector<unsigned char> left(bytes), right(bytes);
            if(!read_exact(fd, left.data(), bytes) || !read_exact(fd, right.data(), bytes)) break;
            cv::Mat left_gray, right_gray;
            cv::cvtColor(cv::Mat(height, width, CV_8UC4, left.data()), left_gray, cv::COLOR_BGRA2GRAY);
            cv::cvtColor(cv::Mat(height, width, CV_8UC4, right.data()), right_gray, cv::COLOR_BGRA2GRAY);
            const auto started = std::chrono::steady_clock::now();
            const auto Tcw = slam.TrackStereo(left_gray, right_gray, timestamp);
            const double milliseconds = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count();
            const std::int32_t state = slam.GetTrackingState();
            const std::uint64_t map_id = slam.GetCurrentMapId();
            const Eigen::Matrix4f Twc = Tcw.inverse().matrix();
            float matrix[16];
            for(int row=0; row<4; ++row) for(int col=0; col<4; ++col) matrix[4*row+col] = Twc(row,col);
            write_exact(fd, "POSE", 4);
            write_exact(fd, &frame, sizeof(frame));
            write_exact(fd, &state, sizeof(state));
            write_exact(fd, &map_id, sizeof(map_id));
            write_exact(fd, &milliseconds, sizeof(milliseconds));
            write_exact(fd, matrix, sizeof(matrix));
            first = false; last_timestamp = timestamp; last_frame = frame;
        }
        slam.Shutdown();
        ::close(fd);
        return 0;
    } catch(const std::exception& error) {
        std::cerr << error.what() << '\n'; return 1;
    }
}
