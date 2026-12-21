#include <opencv2/calib.hpp>
#include <opencv2/geometry/3d.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/objdetect/aruco_detector.hpp>
#include <opencv2/videoio.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
constexpr int gridColumns = 7;
constexpr int gridRows = 5;
constexpr double tagSpacing = 0.3;

struct Observation {
    // Index is tag ID * 4 plus the decoder's clockwise corner index.
    std::array<cv::Point2f, gridColumns * gridRows * 4> indexedCorners{};
    std::vector<cv::Point2f> imagePoints;
    std::vector<cv::Point3f> objectPoints;
};

struct Reprojection {
    double squaredError = 0.0;
    size_t points = 0;
    double worstFrameRms = 0.0;

    double rms() const { return std::sqrt(squaredError / points); }

    void add(const Observation& view, const cv::Mat& intrinsics, const cv::Mat& distortion,
             const cv::Vec3d& rotation, const cv::Vec3d& translation) {
        std::vector<cv::Point2f> projected;
        cv::fisheye::projectPoints(view.objectPoints, projected, rotation, translation,
                                   intrinsics, distortion);
        const double error = cv::norm(view.imagePoints, projected, cv::NORM_L2SQR);
        squaredError += error;
        points += projected.size();
        worstFrameRms = std::max(worstFrameRms, std::sqrt(error / projected.size()));
    }
};

Observation detectGrid(const cv::Mat& frame, const cv::aruco::ArucoDetector& detector,
                       double tagEdge) {
    cv::Mat grayscale;
    cv::cvtColor(frame, grayscale, cv::COLOR_BGR2GRAY);
    std::vector<std::vector<cv::Point2f>> corners;
    std::vector<int> ids;
    detector.detectMarkers(grayscale, corners, ids);

    Observation result;
    result.indexedCorners.fill({-1, -1});
    // The PDF has ID 0 at the bottom left. ArUco returns bottom right, bottom
    // left, top left and top right for this board's printed orientation.
    const std::array<cv::Point2d, 4> offsets{{{1, 0}, {0, 0}, {0, 1}, {1, 1}}};
    for (size_t index = 0; index < ids.size(); ++index) {
        const int id = ids[index];
        if (id < 0 || id >= gridColumns * gridRows || result.indexedCorners[4 * id].x >= 0)
            continue;
        double minimumEdge = cv::norm(corners[index][3] - corners[index][0]);
        for (int corner = 1; corner < 4; ++corner)
            minimumEdge = std::min(minimumEdge, cv::norm(corners[index][corner] - corners[index][corner - 1]));
        if (minimumEdge < 18.0)
            continue;

        const double x = (id % gridColumns) * (1 + tagSpacing);
        const double y = (id / gridColumns) * (1 + tagSpacing);
        for (int corner = 0; corner < 4; ++corner) {
            result.indexedCorners[4 * id + corner] = corners[index][corner];
            result.imagePoints.push_back(corners[index][corner]);
            result.objectPoints.emplace_back((x + offsets[corner].x) * tagEdge,
                                             (y + offsets[corner].y) * tagEdge, 0);
        }
    }
    return result;
}

bool isSimilar(const Observation& candidate, const Observation& used, double shiftThreshold) {
    double squaredShift = 0.0;
    size_t commonCorners = 0;
    for (size_t index = 0; index < candidate.indexedCorners.size(); ++index) {
        const auto& current = candidate.indexedCorners[index];
        const auto& earlier = used.indexedCorners[index];
        if (current.x < 0 || earlier.x < 0)
            continue;
        const auto delta = current - earlier;
        squaredShift += delta.dot(delta);
        ++commonCorners;
    }
    return commonCorners >= std::min(candidate.imagePoints.size(), used.imagePoints.size()) * 0.75
        && squaredShift <= shiftThreshold * shiftThreshold * commonCorners;
}
} // namespace

int main(int argc, char** argv) {
    if (argc != 4)
        return 2;
    try {
        size_t parsed = 0;
        const double tagEdgeMm = std::stod(argv[2], &parsed);
        const std::string eye = argv[3];
        if (parsed != std::string(argv[2]).size() || !std::isfinite(tagEdgeMm) || tagEdgeMm <= 0)
            throw std::runtime_error("Tag edge must be a positive physical measurement in mm.");
        if (eye != "mono" && eye != "left-eye" && eye != "right-eye")
            throw std::runtime_error("Select mono, left-eye, or right-eye.");
        if (!std::filesystem::is_regular_file(argv[1]))
            throw std::runtime_error("Input must be a local video file.");
        cv::VideoCapture video(argv[1], cv::CAP_FFMPEG);
        if (!video.isOpened())
            throw std::runtime_error("Could not open the input video.");
        const double fps = video.get(cv::CAP_PROP_FPS);
        if (!std::isfinite(fps) || fps <= 0)
            throw std::runtime_error("Could not read the input video frame rate.");

        cv::aruco::DetectorParameters parameters;
        parameters.markerBorderBits = 2;
        parameters.cornerRefinementMethod = cv::aruco::CORNER_REFINE_APRILTAG;
        const cv::aruco::ArucoDetector detector(
            cv::aruco::getPredefinedDictionary(cv::aruco::DICT_APRILTAG_36h11), parameters);
        // Sample per half second. Longer takes use a wider interval.
        const int step = std::max({1, int(std::lround(fps / 2)),
                                   int(video.get(cv::CAP_PROP_FRAME_COUNT) / 200)});
        std::vector<Observation> observations;
        cv::Size imageSize;
        cv::Mat frame;
        int sampled = 0;
        int detections = 0;
        for (int frameIndex = 0; video.grab(); ++frameIndex) {
            if (frameIndex % step != 0 || !video.retrieve(frame))
                continue;
            const bool sideBySide = frame.cols >= 3 * frame.rows && frame.cols % 2 == 0;
            if ((eye == "mono") == sideBySide)
                throw std::runtime_error("The selected eye mode disagrees with the video dimensions.");
            if (eye != "mono") {
                const int width = frame.cols / 2;
                const int left = eye == "left-eye" ? 0 : width;
                frame = frame(cv::Rect(left, 0, width, frame.rows));
            }
            if (!imageSize.empty() && frame.size() != imageSize)
                throw std::runtime_error("Image dimensions changed within the recording.");
            imageSize = frame.size();
            ++sampled;
            auto view = detectGrid(frame, detector, tagEdgeMm / 1000.0);
            if (view.imagePoints.size() < 24)
                continue;
            ++detections;
            const double shiftThreshold = imageSize.height * 0.015;
            if (std::none_of(observations.begin(), observations.end(), [&](const Observation& used) {
                    return isSimilar(view, used, shiftThreshold);
                }))
                observations.push_back(std::move(view));
        }
        std::cerr << "Sampled " << sampled << " frames. " << detections
                  << " had six or more readable tags. Kept " << observations.size()
                  << " distinct board poses.\n";
        if (observations.size() < 15)
            throw std::runtime_error("At least 15 distinct poses are needed. Vary angle, distance, and position.");

        std::array<int, 12> coverage{};
        std::vector<std::vector<cv::Point3f>> objectPoints;
        std::vector<std::vector<cv::Point2f>> imagePoints;
        std::vector<size_t> training;
        std::vector<size_t> validation;
        for (size_t index = 0; index < observations.size(); ++index) {
            const auto& view = observations[index];
            if (index % 5 == 2) {
                validation.push_back(index);
                continue;
            }
            training.push_back(index);
            objectPoints.push_back(view.objectPoints);
            imagePoints.push_back(view.imagePoints);
            for (const auto& point : view.imagePoints) {
                const int column = std::clamp(int(4 * point.x / imageSize.width), 0, 3);
                const int row = std::clamp(int(3 * point.y / imageSize.height), 0, 2);
                ++coverage[row * 4 + column];
            }
        }
        const auto occupied = std::count_if(coverage.begin(), coverage.end(), [](int n) { return n >= 12; });
        std::cerr << "Training corners cover " << occupied << " of 12 image regions.\n";
        if (occupied < 8)
            throw std::runtime_error("Coverage is too narrow for a fisheye fit. Move the board toward edges and corners.");
        cv::Mat intrinsics, distortion;
        std::vector<cv::Vec3d> rotations, translations;
        const int flags = cv::fisheye::CALIB_FIX_SKEW | cv::fisheye::CALIB_RECOMPUTE_EXTRINSIC
                        | cv::fisheye::CALIB_CHECK_COND;
        cv::fisheye::calibrate(objectPoints, imagePoints, imageSize, intrinsics, distortion,
                              rotations, translations, flags,
                              {cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 50, 1e-8});

        Reprojection fitted, heldOut;
        for (size_t index = 0; index < training.size(); ++index)
            fitted.add(observations[training[index]], intrinsics, distortion, rotations[index], translations[index]);
        for (const auto index : validation) {
            const auto& view = observations[index];
            cv::Vec3d rotation, translation;
            if (!cv::fisheye::solvePnP(view.objectPoints, view.imagePoints, intrinsics, distortion,
                                       rotation, translation))
                throw std::runtime_error("Could not validate the fit against a withheld pose.");
            heldOut.add(view, intrinsics, distortion, rotation, translation);
        }
        std::cerr << "Fit RMS " << fitted.rms() << " px. Withheld-pose RMS "
                  << heldOut.rms() << " px. Worst withheld pose " << heldOut.worstFrameRms << " px.\n";
        if (!cv::checkRange(intrinsics) || !cv::checkRange(distortion) ||
            !std::isfinite(fitted.rms()) || !std::isfinite(heldOut.rms()) ||
            fitted.rms() > 2.0 || heldOut.rms() > 2.0 || heldOut.worstFrameRms > 4.0)
            throw std::runtime_error("Reprojection validation failed. Capture a sharper, more varied take.");

        cv::FileStorage result("", cv::FileStorage::WRITE | cv::FileStorage::MEMORY | cv::FileStorage::FORMAT_JSON);
        result << "camera_model" << "pinhole" << "distortion_model" << "equidistant"
               << "input_video" << argv[1] << "stream" << eye << "tag_edge_mm" << tagEdgeMm;
        result << "resolution" << "[" << imageSize.width << imageSize.height << "]";
        result << "intrinsics" << "[" << intrinsics.at<double>(0, 0) << intrinsics.at<double>(1, 1)
               << intrinsics.at<double>(0, 2) << intrinsics.at<double>(1, 2) << "]";
        result << "distortion_coeffs" << "[" << distortion.at<double>(0) << distortion.at<double>(1)
               << distortion.at<double>(2) << distortion.at<double>(3) << "]";
        result << "training_poses" << int(training.size()) << "withheld_poses" << int(validation.size())
               << "training_rms_px" << fitted.rms() << "withheld_rms_px" << heldOut.rms()
               << "worst_withheld_pose_rms_px" << heldOut.worstFrameRms;
        result << "training_corner_counts_by_image_region" << "[";
        for (const int count : coverage)
            result << count;
        result << "]";
        std::cout << result.releaseAndGetString();
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << "\n";
        return 1;
    }
}
