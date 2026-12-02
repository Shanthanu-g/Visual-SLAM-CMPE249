// Project adapter around the unmodified ORB-SLAM3 tracking API.
// Online poses are camera-to-world transforms; optimized exports are separate.
#include <System.h>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>
#include <sys/stat.h>

using Clock = std::chrono::steady_clock;
struct InputFrame { long id; double timestamp; std::string left, right; };

std::vector<std::string> csv_row(const std::string& text) {
    std::vector<std::string> cells;
    std::string cell;
    bool quoted = false;
    for (size_t i = 0; i < text.size(); ++i) {
        const char c = text[i];
        if (c == '"') {
            if (quoted && i + 1 < text.size() && text[i+1] == '"') { cell += '"'; ++i; }
            else quoted = !quoted;
        } else if (c == ',' && !quoted) { cells.push_back(cell); cell.clear(); }
        else if (c != '\r') cell += c;
    }
    if (quoted) throw std::runtime_error("Unclosed quote in manifest");
    cells.push_back(cell);
    return cells;
}

std::string input_path(const std::string& directory, const std::string& path) {
    if (path.empty()) throw std::runtime_error("Empty image path");
    return path[0] == '/' ? path : directory + '/' + path;
}

std::vector<InputFrame> read_manifest(const std::string& filename) {
    std::ifstream file(filename);
    if (!file) throw std::runtime_error("Cannot open manifest: " + filename);
    std::string line;
    std::getline(file, line);
    if (csv_row(line) != std::vector<std::string>{"frame_id", "timestamp_s", "left_path", "right_path"})
        throw std::runtime_error("Unexpected stereo manifest header");
    const auto separator = filename.find_last_of('/');
    const std::string directory = separator == std::string::npos ? "." : filename.substr(0, separator);
    std::vector<InputFrame> frames;
    while (std::getline(file, line)) {
        if (line.empty() || line == "\r") continue;
        auto cells = csv_row(line);
        if (cells.size() != 4) throw std::runtime_error("Manifest rows must contain four fields");
        size_t id_end = 0, time_end = 0;
        const long id = std::stol(cells[0], &id_end);
        const double timestamp = std::stod(cells[1], &time_end);
        if (id_end != cells[0].size() || time_end != cells[1].size() || id < 0 || !std::isfinite(timestamp) || timestamp < 0)
            throw std::runtime_error("Invalid frame id or timestamp");
        if (!frames.empty() && (id <= frames.back().id || timestamp <= frames.back().timestamp))
            throw std::runtime_error("Frame ids and timestamps must be strictly increasing");
        InputFrame frame{id, timestamp, input_path(directory, cells[2]), input_path(directory, cells[3])};
        if (!std::ifstream(frame.left) || !std::ifstream(frame.right))
            throw std::runtime_error("Missing stereo image for frame " + std::to_string(id));
        frames.push_back(frame);
    }
    if (frames.empty()) throw std::runtime_error("Empty stereo manifest");
    return frames;
}

int main(int argc, char** argv) {
    if (argc < 5 || argc > 7) {
        std::cerr << "Usage: stereo_runner VOCAB SETTINGS MANIFEST OUTPUT_DIR [--viewer] [--realtime]\n";
        return 2;
    }
    try {
        bool viewer = false, realtime = false;
        for (int i = 5; i < argc; ++i) {
            if (std::string(argv[i]) == "--viewer") viewer = true;
            else if (std::string(argv[i]) == "--realtime") realtime = true;
            else throw std::runtime_error("Unknown option: " + std::string(argv[i]));
        }
        const auto frames = read_manifest(argv[3]);
        const std::string output = argv[4];
        // Require a new run directory; never overwrite a previous experiment.
        if (mkdir(output.c_str(), 0755) != 0) throw std::runtime_error("Cannot create a new output directory: " + output);
        std::ofstream log(output + "/frames.csv"), online(output + "/trajectory_online.tum");
        log << "frame_id,timestamp_s,tracking_state,valid_pose,decode_ms,tracking_ms,wall_elapsed_s,tx,ty,tz,qx,qy,qz,qw\n";
        log << std::setprecision(12);
        online << std::setprecision(12);
        ORB_SLAM3::System slam(argv[1], argv[2], ORB_SLAM3::System::STEREO, viewer);
        const float scale = slam.GetImageScale();
        const auto started = Clock::now();
        size_t valid_count = 0, processed = 0;
        bool input_error = false;
        double total_tracking_ms = 0;
        for (const auto& frame : frames) {
            if (realtime) {
                const auto target = started + std::chrono::duration_cast<Clock::duration>(
                    std::chrono::duration<double>(frame.timestamp - frames.front().timestamp));
                std::this_thread::sleep_until(target);
            }
            const auto decode_start = Clock::now();
            auto left = cv::imread(frame.left, cv::IMREAD_UNCHANGED);
            auto right = cv::imread(frame.right, cv::IMREAD_UNCHANGED);
            if (left.empty() || right.empty() || left.size() != right.size()) {
                std::cerr << "Invalid stereo images at frame " << frame.id << '\n';
                input_error = true;
                break;
            }
            if (scale != 1.f) {
                cv::resize(left, left, cv::Size(left.cols * scale, left.rows * scale));
                cv::resize(right, right, cv::Size(right.cols * scale, right.rows * scale));
            }
            const auto track_start = Clock::now();
            const auto Tcw = slam.TrackStereo(left, right, frame.timestamp);
            const auto track_end = Clock::now();
            const int state = slam.GetTrackingState();
            const bool valid = state == 2 && Tcw.matrix().allFinite();
            const double decode_ms = std::chrono::duration<double, std::milli>(track_start - decode_start).count();
            const double tracking_ms = std::chrono::duration<double, std::milli>(track_end - track_start).count();
            const double elapsed = std::chrono::duration<double>(track_end - started).count();
            log << frame.id << ',' << frame.timestamp << ',' << state << ',' << (valid ? 1 : 0)
                << ',' << decode_ms << ',' << tracking_ms << ',' << elapsed;
            if (valid) {
                const auto Twc = Tcw.inverse();
                const auto t = Twc.translation();
                const auto q = Twc.unit_quaternion();
                log << ',' << t.x() << ',' << t.y() << ',' << t.z() << ','
                    << q.x() << ',' << q.y() << ',' << q.z() << ',' << q.w();
                online << frame.timestamp << ' ' << t.x() << ' ' << t.y() << ' ' << t.z() << ' '
                       << q.x() << ' ' << q.y() << ' ' << q.z() << ' ' << q.w() << '\n';
                ++valid_count;
            } else log << ",,,,,,,";
            log << '\n';
            ++processed;
            total_tracking_ms += tracking_ms;
            if (processed % 100 == 0) {
                log.flush(); online.flush();
                std::cerr << "Processed " << processed << '/' << frames.size() << " stereo pairs\n";
            }
        }
        const double execution_s = std::chrono::duration<double>(Clock::now() - started).count();
        slam.Shutdown();
        if (valid_count > 0) {
            slam.SaveTrajectoryTUM(output + "/trajectory_optimized.tum");
            slam.SaveKeyFrameTrajectoryTUM(output + "/keyframes_optimized.tum");
        } else {
            // Upstream's trajectory exporter assumes at least one keyframe.
            std::ofstream(output + "/trajectory_optimized.tum").close();
            std::ofstream(output + "/keyframes_optimized.tum").close();
        }
        cv::FileStorage summary(output + "/run.json", cv::FileStorage::WRITE | cv::FileStorage::FORMAT_JSON);
        summary << "status" << (input_error ? "input_error" : "complete")
                << "manifest" << std::string(argv[3]) << "settings" << std::string(argv[2])
                << "expected_frames" << static_cast<int>(frames.size()) << "processed_frames" << static_cast<int>(processed)
                << "valid_frames" << static_cast<int>(valid_count)
                << "tracking_availability" << static_cast<double>(valid_count) / frames.size()
                << "tracking_only_fps" << (total_tracking_ms > 0 ? processed * 1000.0 / total_tracking_ms : 0)
                << "execution_s_excluding_initialization_and_shutdown" << execution_s
                << "realtime_pacing" << realtime << "viewer" << viewer
                << "pose_convention" << "T_current_map_camera; metric stereo scale; map resets are not stitched"
                << "validity_policy" << "ORB-SLAM3 tracking state OK (2) and finite returned transform";
        return input_error ? 1 : 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
