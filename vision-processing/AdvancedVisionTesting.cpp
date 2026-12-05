// Drone Shape Detection
//   - Toggleable Web Video Stream http://192.168.4.1:8080
//   - Headless mode

#include <iostream>
#include <fstream>
#include <vector>
#include <string>
#include <cmath>
#include <algorithm>
#include <chrono>
#include <thread>
#include <mutex>
#include <atomic>
#include <cstring>
#include <cstdlib>
#include <csignal>
#include <opencv2/opencv.hpp>
#include <opencv2/calib3d.hpp>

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

// Known Gate Dimensions (inches)
const double FOCAL_LENGTH           = 935.0;
const double KNOWN_SQUARE_WIDTH     = 11.25; // width of square opening
const double KNOWN_PENTAGON_WIDTH   = 11.75; // max width across upper corners
const double KNOWN_CIRCLE_DIAMETER  = 11.25; // inner diameter of circular gate

// Canny Edge Sensitivity
const double CANNY_LOW_THRESH       = 90.0;  // weak edge link threshold
const double CANNY_HIGH_THRESH      = 220.0; // strong edge threshold

// Exit on Ctrl+C
static std::atomic<bool> g_running{true};
static void sigHandler(int) {
    if (!g_running) {
        _exit(0); // Force exit if Ctrl+C pressed twice
    }
    g_running = false;
}

// Gate Telemetry Structure
struct GateTelemetry {
    std::string shape;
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

// Order 4 quadrilateral corners for solvePnP: [Top-Left, Top-Right, Bottom-Right, Bottom-Left]
std::vector<cv::Point2f> orderQuadPoints(const std::vector<cv::Point>& pts) {
    std::vector<cv::Point2f> ordered(4);
    std::vector<float> sum(4), diff(4);
    for (int i = 0; i < 4; i++) {
        sum[i]  = static_cast<float>(pts[i].x + pts[i].y);
        diff[i] = static_cast<float>(pts[i].x - pts[i].y);
    }
    int tl = static_cast<int>(std::min_element(sum.begin(), sum.end()) - sum.begin());
    int br = static_cast<int>(std::max_element(sum.begin(), sum.end()) - sum.begin());
    int tr = static_cast<int>(std::max_element(diff.begin(), diff.end()) - diff.begin());
    int bl = static_cast<int>(std::min_element(diff.begin(), diff.end()) - diff.begin());

    ordered[0] = cv::Point2f(static_cast<float>(pts[tl].x), static_cast<float>(pts[tl].y));
    ordered[1] = cv::Point2f(static_cast<float>(pts[tr].x), static_cast<float>(pts[tr].y));
    ordered[2] = cv::Point2f(static_cast<float>(pts[br].x), static_cast<float>(pts[br].y));
    ordered[3] = cv::Point2f(static_cast<float>(pts[bl].x), static_cast<float>(pts[bl].y));
    return ordered;
}

// Order 5 pentagon corners clockwise matching the 3D model (starting at Top Peak) for solvePnP
std::vector<cv::Point2f> orderPentagonPoints(const std::vector<cv::Point>& pts) {
    if (pts.size() != 5) return {};
    float cx = 0.0f, cy = 0.0f;
    for (const auto& p : pts) {
        cx += static_cast<float>(p.x);
        cy += static_cast<float>(p.y);
    }
    cx /= 5.0f;
    cy /= 5.0f;

    struct AngledPt {
        cv::Point2f pt;
        float angle;
    };
    std::vector<AngledPt> angled(5);
    for (int i = 0; i < 5; i++) {
        angled[i].pt    = cv::Point2f(static_cast<float>(pts[i].x), static_cast<float>(pts[i].y));
        angled[i].angle = std::atan2(static_cast<float>(pts[i].y) - cy, static_cast<float>(pts[i].x) - cx);
    }

    // Sort clockwise around centroid
    std::sort(angled.begin(), angled.end(), [](const AngledPt& a, const AngledPt& b) {
        return a.angle < b.angle;
    });

    // The apex/top peak is the vertex with minimum Y (highest in image)
    int apexIdx = 0;
    for (int i = 1; i < 5; i++) {
        if (angled[i].pt.y < angled[apexIdx].pt.y) {
            apexIdx = i;
        }
    }

    std::vector<cv::Point2f> ordered(5);
    for (int i = 0; i < 5; i++) {
        ordered[i] = angled[(apexIdx + i) % 5].pt;
    }
    return ordered;
}

// Single-pass shape classifier that reuses polygon approximation to feed solvePnP
struct ClassifiedGate {
    std::string name;
    std::vector<cv::Point> approx;
};

// Refine circle contours by removing outliers based on median radius
std::vector<cv::Point> trimCircleOutliers(const std::vector<cv::Point>& contour) {
    if (contour.size() < 12) return contour;
    cv::Moments m = cv::moments(contour);
    if (m.m00 == 0) return contour;
    double cx = m.m10 / m.m00;
    double cy = m.m01 / m.m00;

    std::vector<double> dists;
    dists.reserve(contour.size());
    for (const auto& p : contour) {
        dists.push_back(std::hypot(p.x - cx, p.y - cy));
    }
    std::vector<double> sortedDists = dists;
    std::nth_element(sortedDists.begin(), sortedDists.begin() + sortedDists.size() / 2, sortedDists.end());
    double medR = sortedDists[sortedDists.size() / 2];
    if (medR <= 0) return contour;

    std::vector<cv::Point> inliers;
    inliers.reserve(contour.size());
    for (size_t i = 0; i < contour.size(); i++) {
        if (dists[i] >= 0.55 * medR && dists[i] <= 1.30 * medR) {
            inliers.push_back(contour[i]);
        }
    }
    if (inliers.size() >= 8 && inliers.size() >= contour.size() * 0.45) {
        return inliers;
    }
    return contour;
}

ClassifiedGate analyzeContour(const std::vector<cv::Point>& contour) { // gate classification
    ClassifiedGate result{"Unknown", {}};
    double area = cv::contourArea(contour);
    if (area < 400) return result; // filtering small areas/noise

    double perim = cv::arcLength(contour, true);
    if (perim <= 0) return result;

    double circularity = 4.0 * CV_PI * area / (perim * perim); // computes circularity

    cv::Point2f center;
    float radius;
    cv::minEnclosingCircle(contour, center, radius);
    double circleArea = CV_PI * radius * radius;
    double fillRatio  = (circleArea > 0) ? (area / circleArea) : 0; // ratio of contour area to enclosing circle area

    // 1. Compute Convex Hull to Help Maintain Convexity
    std::vector<cv::Point> hull;
    cv::convexHull(contour, hull);
    double hullArea  = cv::contourArea(hull);
    double hullPerim = cv::arcLength(hull, true);
    double solidity  = (hullArea > 0) ? (area / hullArea) : 0.0;

    if (hullArea >= 400 && hullPerim > 0 && solidity > 0.82) {
        for (double epsFactor : {0.018, 0.026, 0.034, 0.044}) {
            std::vector<cv::Point> hullApprox;
            cv::approxPolyDP(hull, hullApprox, epsFactor * hullPerim, true);
            double polyRatio = cv::contourArea(hullApprox) / hullArea;

            if (hullApprox.size() == 3 && polyRatio > 0.88) { // check for triangle
                cv::Rect rect = cv::boundingRect(hullApprox);
                float ar = static_cast<float>(rect.width) / static_cast<float>(rect.height);
                if (ar > 0.45f && ar < 2.20f) {
                    result.approx = hullApprox;
                    result.name = "Triangle";
                    return result;
                }
            } else if (hullApprox.size() == 4 && polyRatio > 0.88) { // check for square
                cv::Rect rect = cv::boundingRect(hullApprox);
                float ar = static_cast<float>(rect.width) / static_cast<float>(rect.height);
                if (ar > 0.50f && ar < 1.80f && fillRatio > 0.40) {
                    result.approx = hullApprox;
                    result.name = "Square";
                    return result;
                }
            } else if (hullApprox.size() == 5 && polyRatio > 0.84) { // check for pentagon
                cv::Rect rect = cv::boundingRect(hullApprox);
                float ar = static_cast<float>(rect.width) / static_cast<float>(rect.height);
                if (ar > 0.50f && ar < 1.80f && circularity > 0.30) {
                    result.approx = hullApprox;
                    result.name = "Pentagon";
                    return result;
                }
            }
        }
    }

    // 2. Check for Circle
    cv::approxPolyDP(hull, result.approx, 0.018 * hullPerim, true);
    if (result.approx.size() >= 6 && contour.size() >= 5) {
        std::vector<cv::Point> cleanPts = trimCircleOutliers(contour);
        if (cleanPts.size() >= 8) {
            cv::RotatedRect ellipse = cv::fitEllipse(cleanPts);
            double ellipseArea = (CV_PI / 4.0) * ellipse.size.width * ellipse.size.height;
            double cleanArea   = cv::contourArea(cleanPts);
            double cleanPerim  = cv::arcLength(cleanPts, true);
            double cleanCirc   = (cleanPerim > 0) ? (4.0 * CV_PI * cleanArea / (cleanPerim * cleanPerim)) : 0.0;

            if (ellipseArea > 0 && cleanArea > 0 && ellipse.size.width > 5.0f && ellipse.size.height > 5.0f) {
                double areaDiffRatio = std::abs(cleanArea - ellipseArea) / ellipseArea;
                float axisRatio = std::min(ellipse.size.width, ellipse.size.height) /
                                  std::max(ellipse.size.width, ellipse.size.height);

                double a = ellipse.size.width * 0.5;
                double b = ellipse.size.height * 0.5;
                double ang = ellipse.angle * CV_PI / 180.0;
                double cosA = std::cos(ang), sinA = std::sin(ang);
                double sumSqErr = 0.0;
                for (const auto& p : cleanPts) {
                    double dx = p.x - ellipse.center.x;
                    double dy = p.y - ellipse.center.y;
                    double rx = dx * cosA + dy * sinA;
                    double ry = -dx * sinA + dy * cosA;
                    double normR = std::sqrt((rx / a) * (rx / a) + (ry / b) * (ry / b));
                    double err = normR - 1.0;
                    sumSqErr += err * err;
                }
                double rmsRadialErr = std::sqrt(sumSqErr / static_cast<double>(cleanPts.size()));

                if (areaDiffRatio < 0.34 && axisRatio > 0.48 && cleanCirc > 0.30 && rmsRadialErr < 0.16) {
                    result.approx = cleanPts;
                    result.name = "Circle";
                    return result;
                }
            }
        }
    }

    return result;
}

// HTTP MJPEG Video Streamer (Port 8080)
class MJPEGStreamer {
public:
    MJPEGStreamer(int port = 8080) : port_(port), running_(false), server_fd_(INVALID_SOCKET) {}
    ~MJPEGStreamer() { stop(); }

    void start() {
#ifndef _WIN32
        // Auto-free port if any lingering process held it open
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

        // Throttle web streaming to ~12 FPS
        auto now = std::chrono::steady_clock::now();
        double elapsed = std::chrono::duration<double, std::milli>(now - lastStreamTime_).count();
        if (elapsed < 80.0) return;
        lastStreamTime_ = now;

        // Downscale web preview to 640x400 (half res)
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

            // Stream endpoint: Chrome, Edge, VLC, or HTML <img> tag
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
                // Main Web Dashboard
                std::string html = 
                    "<!DOCTYPE html>\n<html>\n<head>\n"
                    "<meta charset='utf-8'>\n"
                    "<meta name='viewport' content='width=device-width, initial-scale=1'>\n"
                    "<title>Drone Vision: Gate Detection</title>\n"
                    "<style>\n"
                    "  body { margin: 0; padding: 12px; background: #121212; color: #eee; font-family: -apple-system, BlinkMacSystemFont, sans-serif; text-align: center; }\n"
                    "  h2 { margin: 6px 0; color: #00e5ff; letter-spacing: 0.5px; }\n"
                    "  p { margin: 4px 0 12px 0; color: #9e9e9e; font-size: 14px; }\n"
                    "  .card { max-width: 960px; margin: auto; background: #1e1e1e; padding: 15px; border-radius: 10px; box-shadow: 0 4px 16px rgba(0,0,0,0.6); }\n"
                    "  .feed { width: 100%; border-radius: 6px; border: 2px solid #37474f; display: block; }\n"
                    "</style>\n"
                    "</head>\n<body>\n"
                    "<div class='card'>\n"
                    "  <h2>Drone Vision: Gate Detection & 6-DoF Stream</h2>\n"
                    "  <p>Live Video Feed | Port 8080</p>\n"
                    "  <img class='feed' src='/stream' alt='Live Gate Stream'>\n"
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

    void release() {
        running_ = false;
#ifndef _WIN32
        std::system("pkill -15 rpicam-vid 2>/dev/null; pkill -15 libcamera-vid 2>/dev/null");
#endif
        if (pipe_) {
            pclose(pipe_);
            pipe_ = nullptr;
        }
        if (worker_.joinable()) worker_.join();
        if (cap_.isOpened()) cap_.release();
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
void printTerminalTelemetry(const std::vector<GateTelemetry>& telemetryList, double fps) {
    static bool wasDetected = false;
    static auto lastDotTime = std::chrono::steady_clock::now();
    static auto lastDataTime = std::chrono::steady_clock::now();
    static int dotCount = 0;
    auto now = std::chrono::steady_clock::now();

    if (telemetryList.empty()) {
        if (wasDetected) {
            std::cout << "\nSearching for gates ." << std::flush;
            wasDetected = false;
            dotCount = 1;
            lastDotTime = now;
        } else {
            double dotElapsed = std::chrono::duration<double>(now - lastDotTime).count();
            if (dotElapsed >= 0.5) {
                std::cout << " ." << std::flush;
                dotCount++;
                if (dotCount >= 20) {
                    std::cout << "\nSearching for gates ." << std::flush;
                    dotCount = 1;
                }
                lastDotTime = now;
            }
        }
    } else {
        if (!wasDetected) {
            std::cout << "\n>>> GATE IDENTIFIED: " << telemetryList[0].shape << " <<<" << std::endl;
            wasDetected = true;
            dotCount = 0;
            lastDataTime = now;
        }

        // Print telemetry limited to 1 Hz
        double dataElapsed = std::chrono::duration<double>(now - lastDataTime).count();
        if (dataElapsed >= 1.0) {
            for (const auto& g : telemetryList) {
                char buf[256];
                std::snprintf(buf, sizeof(buf),
                    " [%s] Pos: (X:%+5.1f, Y:%+5.1f, Z:%5.1f) in | Range: %5.1f in | P:%+3.0f deg | Y:%+3.0f deg | R:%+3.0f deg (%.0f FPS)",
                    g.shape.c_str(), g.posX_in, g.posY_in, g.posZ_in, g.range_in, g.pitchDeg, g.yawDeg, g.rollDeg, fps);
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

    // Pre-allocate image processing buffers outside loop
    cv::Mat gray, blur, thresh;
    cv::Mat morphKernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3));
    cv::Mat closeKernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(5, 5));
    cv::Mat cameraMatrix, distCoeffs = cv::Mat::zeros(4, 1, CV_64F);
    bool matrixInitialized = false;

    // 3D Model Blueprints for solvePnP
    // Square
    float sqHalfW = static_cast<float>(KNOWN_SQUARE_WIDTH / 2.0);
    std::vector<cv::Point3f> squareObjectPoints = {
        {-sqHalfW, -sqHalfW, 0.0f}, // Top-Left
        { sqHalfW, -sqHalfW, 0.0f}, // Top-Right
        { sqHalfW,  sqHalfW, 0.0f}, // Bottom-Right
        {-sqHalfW,  sqHalfW, 0.0f}  // Bottom-Left
    };

    // Pentagon
    float pentR = static_cast<float>(KNOWN_PENTAGON_WIDTH / (2.0f * std::cos(18.0f * CV_PI / 180.0f)));
    std::vector<cv::Point3f> pentagonObjectPoints = {
        { 0.0f,                                            -pentR,                                            0.0f }, // Top Peak (-90 deg)
        { pentR * std::cos(18.0f * (float)CV_PI / 180.0f), -pentR * std::sin(18.0f * (float)CV_PI / 180.0f), 0.0f }, // Upper-Right (-18 deg)
        { pentR * std::cos(54.0f * (float)CV_PI / 180.0f),  pentR * std::sin(54.0f * (float)CV_PI / 180.0f), 0.0f }, // Bottom-Right (+54 deg)
        {-pentR * std::cos(54.0f * (float)CV_PI / 180.0f),  pentR * std::sin(54.0f * (float)CV_PI / 180.0f), 0.0f }, // Bottom-Left (+126 deg)
        {-pentR * std::cos(18.0f * (float)CV_PI / 180.0f), -pentR * std::sin(18.0f * (float)CV_PI / 180.0f), 0.0f }  // Upper-Left (-162 deg)
    };

    auto lastPrintTime = std::chrono::steady_clock::now();
    auto fpsStartTime = std::chrono::steady_clock::now();
    int frameCount = 0;
    double liveFPS = 30.0;

    std::cout << "Searching for gates ." << std::flush;

    while (g_running) {
        if (!cap.grab(frame) || frame.empty()) { // Grabs latest frame from CameraStream
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            continue;
        }

        frameCount++; // Updates liveFPS
        auto now = std::chrono::steady_clock::now();
        double elapsedSec = std::chrono::duration<double>(now - fpsStartTime).count();
        if (elapsedSec >= 1.0) {
            liveFPS = frameCount / elapsedSec;
            frameCount = 0;
            fpsStartTime = now;
        }

        // Initialize Camera Matrix once on first frame
        if (!matrixInitialized) {
            cameraMatrix = (cv::Mat_<double>(3, 3) <<
                activeFocalLength, 0.0, frame.cols / 2.0,
                0.0, activeFocalLength, frame.rows / 2.0,
                0.0, 0.0, 1.0
            );
            matrixInitialized = true;
        }

        // 1. Preprocessing
        // Flattens Lens Vignetting and Uneven Lighting
        cv::cvtColor(frame, gray, cv::COLOR_BGR2GRAY);
        cv::Mat smallGray, smallBg, bg, normGray;
        cv::resize(gray, smallGray, cv::Size(), 0.25, 0.25, cv::INTER_AREA);
        cv::GaussianBlur(smallGray, smallBg, cv::Size(13, 13), 0);
        cv::resize(smallBg, bg, gray.size(), 0, 0, cv::INTER_LINEAR);
        cv::divide(gray, bg, normGray, 180.0);

        // Apply 5x5 Gaussian Blur before Canny
        cv::GaussianBlur(normGray, blur, cv::Size(5, 5), 0);
        cv::Canny(blur, thresh, CANNY_LOW_THRESH, CANNY_HIGH_THRESH);
        cv::morphologyEx(thresh, thresh, cv::MORPH_CLOSE, closeKernel);

        // 2. Hierarchical Contours (Parent = Gate Frame, Child = Opening Hole)
        std::vector<std::vector<cv::Point>> contours;
        std::vector<cv::Vec4i> hierarchy;
        cv::findContours(thresh, contours, hierarchy, cv::RETR_TREE, cv::CHAIN_APPROX_SIMPLE);

        std::vector<GateTelemetry> telemetryList;
        std::vector<cv::Point> detectedCenters;

        auto isNearDetected = [&](const cv::Point& pt) { // Skips duplicate detections within 55 px radius
            for (const auto& dc : detectedCenters) {
                if (std::hypot(pt.x - dc.x, pt.y - dc.y) < 55.0) {
                    return true;
                }
            }
            return false;
        };

        auto processCandidateOpening = [&](const std::vector<cv::Point>& openingContour, int parentIdx) {
            ClassifiedGate gate = analyzeContour(openingContour);
            if (gate.name == "Unknown") return false;

            cv::Moments m = cv::moments(openingContour);
            if (m.m00 == 0) return false;

            cv::Point center(static_cast<int>(m.m10 / m.m00), static_cast<int>(m.m01 / m.m00));
            if (isNearDetected(center)) return false;

            double posX = 0.0, posY = 0.0, posZ = 0.0;
            double pitchRad = 0.0, yawRad = 0.0, rollRad = 0.0;
            bool hasPose = false;

            cv::Mat rvec, tvec;
            float axisScale = sqHalfW;
            bool isPoly = false;
            cv::RotatedRect fitEl;
            double circleRatio = 1.0, circlePhi = 0.0;

            // CASE A: Polygon Gate w/ solvePnP
            if ((gate.name == "Square" && gate.approx.size() == 4) ||
                (gate.name == "Pentagon" && gate.approx.size() == 5)) {
                
                std::vector<cv::Point3f> modelPoints;
                std::vector<cv::Point2f> imagePoints;

                if (gate.name == "Square") {
                    modelPoints = squareObjectPoints;
                    imagePoints = orderQuadPoints(gate.approx);
                    axisScale   = sqHalfW;
                } else {
                    modelPoints = pentagonObjectPoints;
                    imagePoints = orderPentagonPoints(gate.approx);
                    axisScale   = static_cast<float>(KNOWN_PENTAGON_WIDTH / 2.0);
                }

                if (cv::solvePnP(modelPoints, imagePoints, cameraMatrix, distCoeffs, rvec, tvec)) {
                    posX = tvec.at<double>(0);
                    posY = tvec.at<double>(1);
                    posZ = tvec.at<double>(2);
                    getEulerAngles(rvec, pitchRad, yawRad, rollRad);
                    hasPose = true;
                    isPoly = true;
                }
            }
            // CASE B: Circular Gate w/ cv::fitEllipse
            else if (gate.name == "Circle" && gate.approx.size() >= 5) {
                fitEl = cv::fitEllipse(gate.approx);
                float majorAxis = std::max(fitEl.size.width, fitEl.size.height);
                float minorAxis = std::min(fitEl.size.width, fitEl.size.height);

                if (majorAxis > 5.0f) {
                    center = cv::Point(static_cast<int>(fitEl.center.x), static_cast<int>(fitEl.center.y));
                    if (isNearDetected(center)) return false;

                    posZ = (KNOWN_CIRCLE_DIAMETER * activeFocalLength) / majorAxis;
                    posX = ((fitEl.center.x - (frame.cols / 2.0)) * posZ) / activeFocalLength;
                    posY = ((fitEl.center.y - (frame.rows / 2.0)) * posZ) / activeFocalLength;

                    circleRatio = std::min(1.0, std::max(0.0, static_cast<double>(minorAxis / majorAxis)));
                    double tiltRad = std::acos(circleRatio);
                    circlePhi = fitEl.angle * (CV_PI / 180.0);

                    pitchRad = tiltRad * std::sin(circlePhi);
                    yawRad   = tiltRad * std::cos(circlePhi);
                    rollRad  = 0.0;
                    hasPose  = true;
                }
            }

            if (hasPose) {
                // Discard any false detection outside 8" to 85" distance
                if (posZ < 8.0 || posZ > 85.0) {
                    return false;
                }

                // Draw pose overlays
                if (isPoly) {
                    cv::drawFrameAxes(frame, cameraMatrix, distCoeffs, rvec, tvec, axisScale * 0.7f, 2);
                } else {
                    cv::ellipse(frame, fitEl, cv::Scalar(0, 255, 255), 2);
                    int arrowLen = static_cast<int>(20.0 * (1.0 - circleRatio) + 10.0);
                    cv::Point tiltVec(
                        static_cast<int>(center.x + arrowLen * std::cos(circlePhi)),
                        static_cast<int>(center.y + arrowLen * std::sin(circlePhi))
                    );
                    cv::arrowedLine(frame, center, tiltVec, cv::Scalar(0, 255, 255), 2, 8, 0, 0.3);
                }

                double range = std::sqrt(posX * posX + posY * posY + posZ * posZ);
                detectedCenters.push_back(center);
                telemetryList.push_back({
                    gate.name,
                    posX,
                    posY,
                    posZ,
                    range,
                    pitchRad * 180.0 / CV_PI,
                    yawRad   * 180.0 / CV_PI,
                    rollRad  * 180.0 / CV_PI
                });

                if (parentIdx >= 0 && parentIdx < static_cast<int>(contours.size())) {
                    cv::drawContours(frame, contours, parentIdx, cv::Scalar(0, 255, 0), 2);
                }
                std::vector<std::vector<cv::Point>> opList = { openingContour };
                cv::drawContours(frame, opList, 0, cv::Scalar(0, 0, 255), 2);

                cv::line(frame, cv::Point(center.x - 10, center.y), cv::Point(center.x + 10, center.y), cv::Scalar(0, 0, 255), 2);
                cv::line(frame, cv::Point(center.x, center.y - 10), cv::Point(center.x, center.y + 10), cv::Scalar(0, 0, 255), 2);
                cv::putText(frame, "Gate: " + gate.name, cv::Point(center.x - 30, center.y - 15),
                            cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 255, 255), 2);

                char posBuf[64], rotBuf[64];
                std::snprintf(posBuf, sizeof(posBuf), "Pos: (%.1f, %.1f, %.1f) in", posX, posY, posZ);
                std::snprintf(rotBuf, sizeof(rotBuf), "Rot: P:%d Y:%d R:%d deg",
                    static_cast<int>(pitchRad * 180.0 / CV_PI),
                    static_cast<int>(yawRad   * 180.0 / CV_PI),
                    static_cast<int>(rollRad  * 180.0 / CV_PI));

                cv::putText(frame, posBuf, cv::Point(center.x - 60, center.y + 20),
                            cv::FONT_HERSHEY_SIMPLEX, 0.45, cv::Scalar(0, 255, 255), 2);
                cv::putText(frame, rotBuf, cv::Point(center.x - 60, center.y + 40),
                            cv::FONT_HERSHEY_SIMPLEX, 0.45, cv::Scalar(255, 200, 0), 2);
                return true;
            }
            return false;
        };

        // Hierarchical Search w/ Parent-Child Contours
        if (!hierarchy.empty()) {
            for (size_t i = 0; i < contours.size(); i++) {
                double parentArea = cv::contourArea(contours[i]);
                if (parentArea < 1200 || parentArea > (frame.cols * frame.rows * 0.98)) continue;

                int childIdx = hierarchy[i][2];
                while (childIdx != -1) {
                    double childArea = cv::contourArea(contours[childIdx]);
                    if (childArea >= 400) {
                        double holeRatio = childArea / parentArea;
                        if (holeRatio >= 0.10 && holeRatio <= 0.96) {
                            if (processCandidateOpening(contours[childIdx], static_cast<int>(i))) {
                                break;
                            }
                        }
                    }
                    childIdx = hierarchy[childIdx][0];
                }
            }
        }

        // Fallback scan over single contours if no parent-child pairs were found
        for (size_t i = 0; i < contours.size(); i++) {
            double area = cv::contourArea(contours[i]);
            if (area >= 500 && area <= (frame.cols * frame.rows * 0.85)) {
                processCandidateOpening(contours[i], -1);
            }
        }

        // Hold last known telemetry for up to 10 frames if gate is lost
        static std::vector<GateTelemetry> s_prevTelemetry;
        static int s_lostFrames = 0;
        if (!telemetryList.empty()) {
            s_prevTelemetry = telemetryList;
            s_lostFrames = 0;
        } else if (!s_prevTelemetry.empty() && s_lostFrames < 10) {
            s_lostFrames++;
            telemetryList = s_prevTelemetry;
        } else {
            s_prevTelemetry.clear();
            s_lostFrames = 0;
        }

        // Broadcast to Web Browser if streamer is active
        if (enableStream) {
            streamer.updateFrame(frame);
        }

        // Print clean terminal telemetry
        printTerminalTelemetry(telemetryList, liveFPS);

        // Show local GUI window only if a display server is running
        if (hasGUI) {
            cv::imshow("Advanced Drone Vision (6-DoF Testing)", frame);
            cv::imshow("Threshold Mask", thresh);
            if (cv::waitKey(1) == 'q') break;
        }
    }

    std::cout << "\n[Vision] Shutting down..." << std::endl;
    if (enableStream) {
        streamer.stop();
    }
    cap.release();
    if (hasGUI) {
        cv::destroyAllWindows();
    }
    std::cout << "[Vision] Done." << std::endl;
    std::exit(0);
}
