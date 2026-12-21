#include <opencv2/geometry/3d.hpp>
#include <opencv2/imgproc.hpp>

#include <cstdio>
#include <iostream>
#include <stdexcept>
#include <vector>

int main(int argc, char** argv) {
    if (argc != 2) return 2;
    try {
        cv::FileStorage calibration(argv[1], cv::FileStorage::READ);
        std::vector<double> intrinsic, distortion;
        std::vector<int> resolution;
        std::string model;
        calibration["intrinsics"] >> intrinsic;
        calibration["distortion_coeffs"] >> distortion;
        calibration["resolution"] >> resolution;
        calibration["distortion_model"] >> model;
        if (intrinsic.size() != 4 || distortion.size() != 4 ||
            resolution.size() != 2 || resolution[0] != 1920 ||
            resolution[1] != 1080 || model != "equidistant") {
            throw std::runtime_error("Expected a 1920x1080 equidistant calibration.");
        }

        cv::setNumThreads(1);
        const cv::Size size(640, 360);
        const double scale = static_cast<double>(size.width) / resolution[0];
        const cv::Matx33d K(
            intrinsic[0] * scale, 0, (intrinsic[2] + 0.5) * scale - 0.5,
            0, intrinsic[1] * scale, (intrinsic[3] + 0.5) * scale - 0.5,
            0, 0, 1);
        const cv::Vec4d D(distortion[0], distortion[1], distortion[2], distortion[3]);
        cv::Matx33d outputK;
        cv::Mat map1, map2;
        cv::fisheye::estimateNewCameraMatrixForUndistortRectify(
            K, D, size, cv::Matx33d::eye(), outputK, 0.0);
        cv::fisheye::initUndistortRectifyMap(
            K, D, cv::Matx33d::eye(), outputK, size, CV_16SC2, map1, map2);

        cv::Mat frame(size, CV_8UC3), corrected(size, CV_8UC3);
        const auto bytes = frame.total() * frame.elemSize();
        while (true) {
            const auto received = std::fread(frame.data, 1, bytes, stdin);
            if (received == 0 && std::feof(stdin)) return 0;
            if (received != bytes) throw std::runtime_error("Incomplete input frame.");
            cv::remap(frame, corrected, map1, map2, cv::INTER_LINEAR);
            if (std::fwrite(corrected.data, 1, bytes, stdout) != bytes ||
                std::fflush(stdout) != 0) {
                throw std::runtime_error("Could not write corrected frame.");
            }
        }
    } catch (const std::exception& error) {
        std::cerr << "Corrected preview: " << error.what() << '\n';
        return 1;
    }
}
