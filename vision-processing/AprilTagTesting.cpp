// Drone Shape Detection
//   - Toggleable Web Video Stream http://192.168.4.1:8080
//   - Headless mode

#include <iostream>
#include <fstream>
#include <vector>
#include <string>
#include <cmath>
#include <chrono>
#include <thread>
#include <mutex>
#include <atomic>
#include <cstring>
#include <cstdlib>
#include <csignal>
#include <opencv2/opencv.hpp>

#if __has_include(<opencv2/objdetect/aruco_detector.hpp>)
#include <opencv2/objdetect/aruco_detector.hpp>
#elif __has_include(<opencv2/aruco.hpp>)
#include <opencv2/aruco.hpp>
#endif

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#pragma comment(lib, "ws2_32.lib")
typedef int socklen_t;
#define SEND_FLAGS 0
#define pclose _pclose
#else
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>
#define closesocket close
#define SOCKET int
#define INVALID_SOCKET -1
#define SOCKET_ERROR -1
#define SEND_FLAGS MSG_NOSIGNAL
#endif

// Known AprilTag Dimensions
const double FOCAL_LENGTH       = 935.0;
const double TAG_SIZE_INCHES    = 5.0 + 27.0 / 32.0; // black outer square

// Exit on Ctrl+C
static std::atomic<bool> g_running{true};
static void sigHandler(int) {
    g_running = false;
}

// Telemetry Structure
struct TagTelemetry {
    int id;
    double posX_in;
    double posY_in;
    double posZ_in;
    double range_in;
    double pitchDeg;
    double yawDeg;
    double rollDeg;
};

// Convert Rodrigues rotation vector from solvePnP to Pitch, Yaw, and Roll
void getEulerAngles(const cv::Mat& rvec, double& pitchRad, double& yawRad, double& rollRad) {
    cv::Mat rotMat;
    cv::Rodrigues(rvec, rotMat);
    pitchRad = std::atan2(-rotMat.at<double>(2, 0),
        std::sqrt(rotMat.at<double>(0, 0) * rotMat.at<double>(0, 0) + rotMat.at<double>(1, 0) * rotMat.at<double>(1, 0)));
    yawRad   = std::atan2(rotMat.at<double>(1, 0), rotMat.at<double>(0, 0));
    rollRad  = std::atan2(rotMat.at<double>(2, 1), rotMat.at<double>(2, 2));
}

// HTTP MJPEG Video Streamer (Port 8080)
class MJPEGStreamer {
public:
    MJPEGStreamer(int port = 8080) : port_(port), running_(false), server_fd_(INVALID_SOCKET) {}

    ~MJPEGStreamer() { stop(); }

    void start() {
#ifdef _WIN32
        WSADATA wsa;
        WSAStartup(MAKEWORD(2, 2), &wsa);
#else
        std::string killCmd = "fuser -k " + std::to_string(port_) + "/tcp 2>/dev/null";
        std::system(killCmd.c_str());
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
#endif
        server_fd_ = socket(AF_INET, SOCK_STREAM, 0);
        if (server_fd_ == INVALID_SOCKET) return;

        int opt = 1;
#ifdef _WIN32
        setsockopt(server_fd_, SOL_SOCKET, SO_REUSEADDR, (const char*)&opt, sizeof(opt));
#else
        setsockopt(server_fd_, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
#endif

        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_addr.s_addr = INADDR_ANY;
        addr.sin_port = htons(port_);

        if (bind(server_fd_, (sockaddr*)&addr, sizeof(addr)) == SOCKET_ERROR ||
            listen(server_fd_, 5) == SOCKET_ERROR) {
            std::cerr << "\n[Stream ERROR] Could not bind port " << port_ << "! Address in use or permission denied." << std::endl;
            closesocket(server_fd_);
            server_fd_ = INVALID_SOCKET;
            return;
        }

        running_ = true;
        server_thread_ = std::thread(&MJPEGStreamer::listenLoop, this);
    }

    void stop() {
        running_ = false;
        if (server_fd_ != INVALID_SOCKET) {
#ifndef _WIN32
            shutdown(server_fd_, SHUT_RDWR);
#endif
            closesocket(server_fd_);
            server_fd_ = INVALID_SOCKET;
        }
        {
            std::lock_guard<std::mutex> lock(clients_mutex_);
            for (SOCKET c : clients_) {
#ifndef _WIN32
                shutdown(c, SHUT_RDWR);
#endif
                closesocket(c);
            }
            clients_.clear();
            client_count_ = 0;
        }
        if (server_thread_.joinable()) server_thread_.join();
#ifdef _WIN32
        WSACleanup();
#endif
    }

    void updateFrame(const cv::Mat& frame) {
        if (!running_ || client_count_ == 0) return;

        auto now = std::chrono::steady_clock::now();
        double elapsed = std::chrono::duration<double, std::milli>(now - lastStreamTime_).count();
        if (elapsed < 80.0) return;
        lastStreamTime_ = now;

        cv::Mat streamFrame;
        if (frame.cols > 640) {
            cv::resize(frame, streamFrame, cv::Size(640, 400), 0, 0, cv::INTER_AREA);
        } else {
            streamFrame = frame;
        }

        std::vector<uchar> buf;
        std::vector<int> params = {cv::IMWRITE_JPEG_QUALITY, 55};
        cv::imencode(".jpg", streamFrame, buf, params);

        std::lock_guard<std::mutex> lock(clients_mutex_);
        std::string header = "--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " +
                             std::to_string(buf.size()) + "\r\n\r\n";

        for (auto it = clients_.begin(); it != clients_.end();) {
            SOCKET client = *it;
            int r1 = send(client, header.c_str(), static_cast<int>(header.size()), SEND_FLAGS);
            int r2 = send(client, (const char*)buf.data(), static_cast<int>(buf.size()), SEND_FLAGS);
            int r3 = send(client, "\r\n", 2, SEND_FLAGS);

            if (r1 == SOCKET_ERROR || r2 == SOCKET_ERROR || r3 == SOCKET_ERROR) {
                closesocket(client);
                it = clients_.erase(it);
                client_count_--;
            } else {
                ++it;
            }
        }
    }

    bool isRunning() const { return running_; }

private:
    void listenLoop() {
        while (running_) {
            sockaddr_in client_addr{};
            socklen_t client_len = sizeof(client_addr);
            SOCKET client_fd = accept(server_fd_, (sockaddr*)&client_addr, &client_len);
            if (client_fd == INVALID_SOCKET) {
                if (!running_) break;
                continue;
            }

            char req[2048] = {0};
            int bytesRecv = recv(client_fd, req, sizeof(req) - 1, 0);
            if (bytesRecv <= 0) {
                closesocket(client_fd);
                continue;
            }

            std::string request(req);
            if (request.find("GET /stream") != std::string::npos) {
                std::string http_header =
                    "HTTP/1.1 200 OK\r\n"
                    "Server: DroneVisionMJPEG\r\n"
                    "Connection: close\r\n"
                    "Max-Age: 0\r\n"
                    "Expires: 0\r\n"
                    "Cache-Control: no-cache, private\r\n"
                    "Pragma: no-cache\r\n"
                    "Content-Type: multipart/x-mixed-replace; boundary=frame\r\n\r\n";

                send(client_fd, http_header.c_str(), static_cast<int>(http_header.size()), SEND_FLAGS);

                std::lock_guard<std::mutex> lock(clients_mutex_);
                clients_.push_back(client_fd);
                client_count_++;
            } else {
                std::string html =
                    "<!DOCTYPE html>\n<html>\n<head>\n"
                    "<meta charset='utf-8'>\n"
                    "<meta name='viewport' content='width=device-width, initial-scale=1'>\n"
                    "<title>Drone Vision: AprilTag Tracking</title>\n"
                    "<style>\n"
                    "  body { margin: 0; padding: 12px; background: #121212; color: #eee; font-family: -apple-system, BlinkMacSystemFont, sans-serif; text-align: center; }\n"
                    "  h2 { margin: 6px 0; color: #00e5ff; letter-spacing: 0.5px; }\n"
                    "  p { margin: 4px 0 12px 0; color: #9e9e9e; font-size: 14px; }\n"
                    "  .card { max-width: 960px; margin: auto; background: #1e1e1e; padding: 15px; border-radius: 10px; box-shadow: 0 4px 16px rgba(0,0,0,0.6); }\n"
                    "  .feed { width: 100%; border-radius: 6px; border: 2px solid #37474f; display: block; }\n"
                    "</style>\n"
                    "</head>\n<body>\n"
                    "<div class='card'>\n"
                    "  <h2>Drone Vision: AprilTag 6-DoF Stream</h2>\n"
                    "  <p>Live Video Feed | Port 8080</p>\n"
                    "  <img class='feed' src='/stream' alt='Live AprilTag Stream'>\n"
                    "</div>\n"
                    "</body>\n</html>\n";

                std::string resp =
                    "HTTP/1.1 200 OK\r\n"
                    "Content-Type: text/html\r\n"
                    "Content-Length: " + std::to_string(html.size()) + "\r\n"
                    "Connection: close\r\n\r\n" + html;

                send(client_fd, resp.c_str(), static_cast<int>(resp.size()), SEND_FLAGS);
                closesocket(client_fd);
            }
        }
    }

    int port_;
    std::atomic<bool> running_;
    SOCKET server_fd_;
    std::thread server_thread_;
    std::vector<SOCKET> clients_;
    std::atomic<int> client_count_{0};
    std::mutex clients_mutex_;
    std::chrono::steady_clock::time_point lastStreamTime_{std::chrono::steady_clock::now()};
};

// Camera Streamer for OV9281 Camera with fallback to standard cv::VideoCapture for laptop camera
class CameraStream {
public:
    CameraStream() : usePipe_(false), running_(false), pipe_(nullptr), width_(1280), height_(800), frameBytes_(0) {}

    ~CameraStream() { release(); }

    bool open(int width = 1280, int height = 800, int fps = 30) {
        width_ = width;
        height_ = height;
        frameBytes_ = width_ * height_ * 3 / 2; // YUV420 total frame bytes

#ifndef _WIN32
        // Clean up any lingering camera processes
        std::system("pkill -9 rpicam-vid 2>/dev/null; pkill -9 libcamera-vid 2>/dev/null");
        std::this_thread::sleep_for(std::chrono::milliseconds(200));

        // Detect if rpicam-vid or libcamera-vid is available on the Pi
        std::string camTool = "";
        if (std::system("which rpicam-vid > /dev/null 2>&1") == 0) {
            camTool = "rpicam-vid";
        } else if (std::system("which libcamera-vid > /dev/null 2>&1") == 0) {
            camTool = "libcamera-vid";
        }

        if (!camTool.empty()) {
            std::cout << "[Camera] Found native camera utility: " << camTool << std::endl;
            std::cout << "[Camera] Launching " << width_ << "x" << height_ << " @ " << fps << " FPS via native pipe..." << std::endl;
            
            std::string cmd = camTool + " -t 0 -n --width " + std::to_string(width_) +
                              " --height " + std::to_string(height_) +
                              " --framerate " + std::to_string(fps) +
                              " --codec yuv420 -o - 2>/dev/null";
            
            pipe_ = popen(cmd.c_str(), "r");
            if (pipe_) {
                usePipe_ = true;
                running_ = true;
                worker_ = std::thread(&CameraStream::readerLoop, this);

                // Wait up to 6 seconds for first frame from OV9281
                for (int i = 0; i < 60; i++) {
                    {
                        std::lock_guard<std::mutex> lock(frameMutex_);
                        if (!currentFrame_.empty()) {
                            std::cout << "[Camera] Native OV9281 stream locked on ("
                                      << currentFrame_.cols << "x" << currentFrame_.rows << ")!" << std::endl;
                            return true;
                        }
                    }
                    std::this_thread::sleep_for(std::chrono::milliseconds(100));
                }
                std::cerr << "[Camera] Timeout waiting for frames from " << camTool << "!" << std::endl;
                release();
            }
        }
#endif

        // Fallback for Laptop Camera
        std::cout << "[Camera] Probing standard OpenCV VideoCapture..." << std::endl;
        cap_.open(0);
        if (cap_.isOpened()) {
            cap_.set(cv::CAP_PROP_FRAME_WIDTH, width_);
            cap_.set(cv::CAP_PROP_FRAME_HEIGHT, height_);
            return true;
        }
        return false;
    }

    bool grab(cv::Mat& outFrame) {
        if (usePipe_) {
            std::lock_guard<std::mutex> lock(frameMutex_);
            if (currentFrame_.empty()) return false;
            currentFrame_.copyTo(outFrame);
            return true;
        } else if (cap_.isOpened()) {
            cap_ >> outFrame;
            if (!outFrame.empty()) {
                cv::flip(outFrame, outFrame, -1); // 180 deg video flip
            }
            return !outFrame.empty();
        }
        return false;
    }

    bool isOpened() const {
        return (usePipe_ && running_) || cap_.isOpened();
    }

    void release() {
        running_ = false;
#ifndef _WIN32
        // Stop camera process first so fread() receives EOF immediately
        std::system("pkill -15 rpicam-vid 2>/dev/null; pkill -15 libcamera-vid 2>/dev/null");
#endif
        if (pipe_) {
            pclose(pipe_);
            pipe_ = nullptr;
        }
        if (worker_.joinable()) {
            worker_.join();
        }
        if (cap_.isOpened()) {
            cap_.release();
        }
        usePipe_ = false;
#ifndef _WIN32
        std::system("pkill -9 rpicam-vid 2>/dev/null; pkill -9 libcamera-vid 2>/dev/null");
#endif
    }

private:
    void readerLoop() {
        std::vector<uint8_t> buf(frameBytes_);
        while (running_ && pipe_) {
            size_t totalRead = 0;
            while (totalRead < frameBytes_ && running_) {
                size_t n = fread(buf.data() + totalRead, 1, frameBytes_ - totalRead, pipe_);
                if (n <= 0) {
                    running_ = false;
                    break;
                }
                totalRead += n;
            }
            if (totalRead == frameBytes_) {
                // In YUV420, the first (width_ * height_) bytes are the pure Y (grayscale luminance) channel
                cv::Mat gray(height_, width_, CV_8UC1, buf.data());
                // Flip the image 180 degrees
                cv::flip(gray, gray, -1);
                cv::Mat bgr;
                cv::cvtColor(gray, bgr, cv::COLOR_GRAY2BGR);
                {
                    std::lock_guard<std::mutex> lock(frameMutex_);
                    currentFrame_ = bgr.clone();
                }
            }
        }
    }

    bool usePipe_{false};
    std::atomic<bool> running_{false};
    FILE* pipe_{nullptr};
    std::thread worker_;
    std::mutex frameMutex_;
    cv::Mat currentFrame_;
    cv::VideoCapture cap_;
    int width_{1280};
    int height_{800};
    size_t frameBytes_{0};
};

// Printed Telemetry Formatter
void printTerminalTelemetry(const std::vector<TagTelemetry>& telemetryList, double fps) {
    static bool wasDetected = false;
    static auto lastDotTime = std::chrono::steady_clock::now();
    static auto lastDataTime = std::chrono::steady_clock::now();
    static int dotCount = 0;
    auto now = std::chrono::steady_clock::now();

    if (telemetryList.empty()) {
        if (wasDetected) {
            std::cout << "\nSearching for tags ." << std::flush;
            wasDetected = false;
            dotCount = 1;
            lastDotTime = now;
        } else {
            double dotElapsed = std::chrono::duration<double>(now - lastDotTime).count();
            if (dotElapsed >= 0.5) {
                std::cout << " ." << std::flush;
                dotCount++;
                if (dotCount >= 20) {
                    std::cout << "\nSearching for tags ." << std::flush;
                    dotCount = 1;
                }
                lastDotTime = now;
            }
        }
    } else {
        if (!wasDetected) {
            std::cout << "\n>>> TAG IDENTIFIED: ID " << telemetryList[0].id << " <<<" << std::endl;
            wasDetected = true;
            dotCount = 0;
            lastDataTime = now;
        }

        // Print telemetry throttled to 1
        double dataElapsed = std::chrono::duration<double>(now - lastDataTime).count();
        if (dataElapsed >= 1.0) {
            for (const auto& t : telemetryList) {
                char buf[256];
                std::snprintf(buf, sizeof(buf),
                    " [TAG %d] Pos: (X:%+5.1f, Y:%+5.1f, Z:%5.1f) in | Range: %5.1f in | P:%+3.0f deg | Y:%+3.0f deg | R:%+3.0f deg (%.0f FPS)",
                    t.id, t.posX_in, t.posY_in, t.posZ_in, t.range_in, t.pitchDeg, t.yawDeg, t.rollDeg, fps);
                std::cout << buf << std::endl;
            }
            lastDataTime = now;
        }
    }
}

// Main Vision Loop
int main(int argc, char** argv) {
    std::signal(SIGINT, sigHandler); // Ctrl+C handler
#ifndef _WIN32
    std::signal(SIGPIPE, SIG_IGN);
#endif

    // Check if user toggled video stream on/off
    bool enableStream = true;
    for (int i = 1; i < argc; i++) {
        if (std::string(argv[i]) == "--no-stream" || std::string(argv[i]) == "--nostream") {
            enableStream = false;
        }
    }

    // Check for calibrated focal length file
    double activeFocalLength = FOCAL_LENGTH;
    std::ifstream calFile("focal_length.txt");
    if (calFile.is_open()) {
        double loadedF = 0.0;
        if (calFile >> loadedF && loadedF > 200.0 && loadedF < 5000.0) {
            activeFocalLength = loadedF;
            std::cout << "[Calibration] Loaded calibrated focal length: " << activeFocalLength << " px" << std::endl;
        }
        calFile.close();
    }

    CameraStream cap;
    if (!cap.open(1280, 800, 30)) {
        std::cerr << "\n[ERROR] Unable to open camera device!" << std::endl;
        return -1;
    }

    cv::Mat frame;
    for (int retry = 0; retry < 30; retry++) {
        if (cap.grab(frame) && !frame.empty()) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    if (frame.empty()) {
        std::cerr << "\n[ERROR] Unable to capture frames from OV9281 camera!" << std::endl;
        return -1;
    }

    std::cout << "[Camera] Frame stream active: " << frame.cols << "x" << frame.rows << std::endl;

    cv::Mat cameraMatrix, distCoeffs = cv::Mat::zeros(4, 1, CV_64F);
    bool matrixInitialized = false;

    // 3D Model Blueprints for solvePnP
    float halfSize = static_cast<float>(TAG_SIZE_INCHES / 2.0);
    std::vector<cv::Point3f> tagModelPoints = {
        {-halfSize, -halfSize, 0.0f}, // Top-Left
        { halfSize, -halfSize, 0.0f}, // Top-Right
        { halfSize,  halfSize, 0.0f}, // Bottom-Right
        {-halfSize,  halfSize, 0.0f}  // Bottom-Left
    };

    // Configure AprilTag detector (Family: tag36h11)
    cv::aruco::Dictionary dictionary = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_APRILTAG_36h11);
    cv::aruco::DetectorParameters detectorParams;
    cv::aruco::ArucoDetector detector(dictionary, detectorParams);

    // Start Web Video Streamer if enabled
    MJPEGStreamer streamer(8080);
    if (enableStream) {
        streamer.start();
    }

    // Check if running in a desktop GUI environment (pass --gui to open X11 windows)
    bool hasGUI = false;
#ifdef _WIN32
    hasGUI = true;
#else
    for (int i = 1; i < argc; i++) {
        if (std::string(argv[i]) == "--gui") {
            hasGUI = true;
        }
    }
#endif

    auto lastPrintTime = std::chrono::steady_clock::now();
    auto fpsStartTime = std::chrono::steady_clock::now();
    int frameCount = 0;
    double liveFPS = 30.0;

    std::cout << "Searching for tags ." << std::flush;

    while (g_running) {
        if (!cap.grab(frame) || frame.empty()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            continue;
        }

        frameCount++;
        auto now = std::chrono::steady_clock::now();
        double elapsedSec = std::chrono::duration<double>(now - fpsStartTime).count();
        if (elapsedSec >= 1.0) {
            liveFPS = frameCount / elapsedSec;
            frameCount = 0;
            fpsStartTime = now;
        }

        // Initialize camera matrix once
        if (!matrixInitialized) {
            cameraMatrix = (cv::Mat_<double>(3, 3) <<
                activeFocalLength, 0.0, frame.cols / 2.0,
                0.0, activeFocalLength, frame.rows / 2.0,
                0.0, 0.0, 1.0
            );
            matrixInitialized = true;
        }

        // Detect AprilTags
        std::vector<int> tagIds;
        std::vector<std::vector<cv::Point2f>> tagCorners, rejected;
        detector.detectMarkers(frame, tagCorners, tagIds, rejected);

        std::vector<TagTelemetry> telemetryList;

        if (!tagIds.empty()) {
            // Draw marker outlines
            cv::aruco::drawDetectedMarkers(frame, tagCorners, tagIds);

            for (size_t i = 0; i < tagIds.size(); i++) {
                cv::Mat rvec, tvec;
                if (cv::solvePnP(tagModelPoints, tagCorners[i], cameraMatrix, distCoeffs, rvec, tvec)) {
                    double posX = tvec.at<double>(0);
                    double posY = tvec.at<double>(1);
                    double posZ = tvec.at<double>(2);
                    double range = std::sqrt(posX * posX + posY * posY + posZ * posZ);

                    double pitchRad = 0.0, yawRad = 0.0, rollRad = 0.0;
                    getEulerAngles(rvec, pitchRad, yawRad, rollRad);

                    telemetryList.push_back({
                        tagIds[i],
                        posX,
                        posY,
                        posZ,
                        range,
                        pitchRad * 180.0 / CV_PI,
                        yawRad   * 180.0 / CV_PI,
                        rollRad  * 180.0 / CV_PI
                    });

                    // Draw 3D coordinate frame axes on tag (Red=X, Green=Y, Blue=Z)
                    cv::drawFrameAxes(frame, cameraMatrix, distCoeffs, rvec, tvec, halfSize * 1.2f, 2);

                    // Overlay label on video
                    cv::Point2f center(0.0f, 0.0f);
                    for (const auto& pt : tagCorners[i]) { center.x += pt.x; center.y += pt.y; }
                    center.x /= 4.0f; center.y /= 4.0f;

                    char label[64];
                    std::snprintf(label, sizeof(label), "TAG %d [%.1f in]", tagIds[i], posZ);
                    cv::putText(frame, label, cv::Point(static_cast<int>(center.x - 45), static_cast<int>(center.y - 12)),
                                cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 255, 0), 2);
                }
            }
        }

        // Broadcast to Web Browser if streamer is active
        if (enableStream) {
            streamer.updateFrame(frame);
        }

        // Print clean terminal telemetry
        printTerminalTelemetry(telemetryList, liveFPS);

        // Show local GUI window only if a display server is running
        if (hasGUI) {
            cv::imshow("AprilTag Vision", frame);
            if (cv::waitKey(1) == 'q') break;
        }
    }

    std::cout << "\n[Vision] Shutting down cleanly..." << std::endl;
    if (enableStream) {
        streamer.stop();
    }
    cap.release();
    if (hasGUI) {
        cv::destroyAllWindows();
    }
    return 0;
}
