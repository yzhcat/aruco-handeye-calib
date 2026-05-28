/**
 * @file aruco_standalone.cpp
 * @brief Standalone ArUco marker detector (no ROS required).
 *
 * Reads camera parameters and marker config from a YAML file,
 * processes all images in an input directory, and writes:
 *   - Annotated result image (like /aruco_single/result)
 *   - Thresholded debug image (like /aruco_single/debug)
 *   - Pose text file for the target marker (like /aruco_single/pose)
 *   - CSV file with all detected markers across all images
 *
 * Build: cmake . && make
 * Run:   ./aruco_standalone config.yaml
 */

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <iomanip>

#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "aruco.h"
#include "cvdrawingutils.h"

namespace fs = std::filesystem;

// ---------------------------------------------------------------------------
// Config
// ---------------------------------------------------------------------------
struct Config
{
  cv::Mat cameraMatrix;
  cv::Mat distCoeffs;
  int imgWidth = 640;
  int imgHeight = 480;
  bool useRectified = true;

  int markerId = 582;
  double markerSize = 0.05;

  std::string detectionMode = "DM_FAST";
  float minMarkerSize = 0.02f;

  std::string inputDir;
  std::string outputDir;

  bool saveResultImage = false;
  bool saveDebugImage = false;
  bool savePoseFile = false;
};

// ---------------------------------------------------------------------------
// Load config from OpenCV FileStorage YAML
// ---------------------------------------------------------------------------
bool loadConfig(const std::string & path, Config & cfg)
{
  cv::FileStorage fs(path, cv::FileStorage::READ);
  if (!fs.isOpened()) {
    std::cerr << "ERROR: Cannot open config file: " << path << std::endl;
    return false;
  }

  fs["camera_matrix"] >> cfg.cameraMatrix;
  fs["distortion_coeffs"] >> cfg.distCoeffs;
  cfg.imgWidth = static_cast<int>(fs["image_width"]);
  cfg.imgHeight = static_cast<int>(fs["image_height"]);
  cfg.useRectified = static_cast<int>(fs["use_rectified"]) != 0;
  cfg.markerId = static_cast<int>(fs["marker_id"]);
  cfg.markerSize = static_cast<double>(fs["marker_size"]);
  cfg.detectionMode = static_cast<std::string>(fs["detection_mode"]);
  cfg.minMarkerSize = static_cast<float>(fs["min_marker_size"]);
  cfg.inputDir = static_cast<std::string>(fs["input_dir"]);
  cfg.outputDir = static_cast<std::string>(fs["output_dir"]);
  cfg.saveResultImage = static_cast<int>(fs["save_result_image"]) != 0;
  cfg.saveDebugImage = static_cast<int>(fs["save_debug_image"]) != 0;
  cfg.savePoseFile = static_cast<int>(fs["save_pose_file"]) != 0;

  fs.release();

  if (cfg.cameraMatrix.empty()) {
    std::cerr << "ERROR: camera_matrix not found in config" << std::endl;
    return false;
  }
  if (cfg.inputDir.empty() || cfg.outputDir.empty()) {
    std::cerr << "ERROR: input_dir and output_dir must be set" << std::endl;
    return false;
  }

  return true;
}

// ---------------------------------------------------------------------------
// Convert rotation vector (Rodrigues) to quaternion [x, y, z, w]
// ---------------------------------------------------------------------------
cv::Vec4d rvecToQuaternion(const cv::Mat & rvec)
{
  cv::Mat rot;
  cv::Rodrigues(rvec, rot);

  double m00 = rot.at<double>(0, 0), m01 = rot.at<double>(0, 1), m02 = rot.at<double>(0, 2);
  double m10 = rot.at<double>(1, 0), m11 = rot.at<double>(1, 1), m12 = rot.at<double>(1, 2);
  double m20 = rot.at<double>(2, 0), m21 = rot.at<double>(2, 1), m22 = rot.at<double>(2, 2);

  double qw = std::sqrt(std::max(0.0, 1.0 + m00 + m11 + m22)) / 2.0;
  double qx = std::sqrt(std::max(0.0, 1.0 + m00 - m11 - m22)) / 2.0;
  double qy = std::sqrt(std::max(0.0, 1.0 - m00 + m11 - m22)) / 2.0;
  double qz = std::sqrt(std::max(0.0, 1.0 - m00 - m11 + m22)) / 2.0;

  qx = std::copysign(qx, m21 - m12);
  qy = std::copysign(qy, m02 - m20);
  qz = std::copysign(qz, m10 - m01);

  return cv::Vec4d(qx, qy, qz, qw);
}

// ---------------------------------------------------------------------------
// Write a single marker's pose to a stream
// ---------------------------------------------------------------------------
void writeMarkerPose(std::ostream & os, const aruco::Marker & marker)
{
  cv::Vec4d q = rvecToQuaternion(marker.Tvec.empty() ? cv::Mat::zeros(3, 1, CV_64F) : marker.Rvec);
  cv::Point2f center = marker.getCenter();

  os << "marker_id: " << marker.id << "\n";
  if (!marker.Tvec.empty()) {
    os << std::fixed << std::setprecision(6);
    os << "translation: ["
       << marker.Tvec.at<float>(0) << ", "
       << marker.Tvec.at<float>(1) << ", "
       << marker.Tvec.at<float>(2) << "]\n";
    os << "rotation_quat: [" << q[0] << ", " << q[1] << ", " << q[2] << ", " << q[3] << "]\n";
  } else {
    os << "translation: [0.0, 0.0, 0.0]\n";
    os << "rotation_quat: [0.0, 0.0, 0.0, 1.0]\n";
  }
  os << "pixel_center: [" << center.x << ", " << center.y << "]\n";
}

// ---------------------------------------------------------------------------
// Main processing function
// ---------------------------------------------------------------------------
int main(int argc, char ** argv)
{
  if (argc < 2) {
    std::cerr << "Usage: " << argv[0] << " <config.yaml>" << std::endl;
    std::cerr << "       " << argv[0] << " --generate <id> [--gen-size <px>] [--gen-dict <dict>] [--gen-output <path>]" << std::endl;
    return 1;
  }

  std::string firstArg = argv[1];

  // ---- Generate marker image mode -------------------------------------------
  if (firstArg == "--generate" || firstArg == "-g") {
    if (argc < 3) {
      std::cerr << "ERROR: --generate requires a marker ID" << std::endl;
      return 1;
    }
    int genId = std::stoi(argv[2]);
    int genSize = 500;
    std::string genDict = "ARUCO";
    std::string genOutput = "marker_" + std::to_string(genId) + ".png";

    for (int i = 3; i < argc; ++i) {
      std::string arg = argv[i];
      if (arg == "--gen-size" && i + 1 < argc) { genSize = std::stoi(argv[++i]); }
      else if (arg == "--gen-dict" && i + 1 < argc) { genDict = argv[++i]; }
      else if (arg == "--gen-output" && i + 1 < argc) { genOutput = argv[++i]; }
    }

    aruco::Dictionary dict = aruco::Dictionary::loadPredefined(genDict);
    if (dict.size() == 0) {
      std::cerr << "ERROR: unknown dictionary: " << genDict << std::endl;
      std::cerr << "Available: ARUCO, ARUCO_MIP_36h12, ARUCO_MIP_25h7, ARUCO_MIP_16h3, "
                << "ARTAG, TAG16h5, TAG25h7, TAG25h9, TAG36h11, TAG36h10" << std::endl;
      return 1;
    }
    if (genId < 0 || genId >= static_cast<int>(dict.size())) {
      std::cerr << "ERROR: marker ID " << genId << " out of range (0-" << dict.size() - 1 << ") for dictionary " << genDict << std::endl;
      return 1;
    }

    cv::Mat markerImg = dict.getMarkerImage_id(genId, genSize / (dict.nbits() > 0 ? static_cast<int>(std::sqrt(dict.nbits())) + 2 : 8), true, false, true);
    cv::imwrite(genOutput, markerImg);
    std::cout << "Marker " << genId << " (" << genDict << ") saved to: " << genOutput
              << " (" << markerImg.cols << "x" << markerImg.rows << ")" << std::endl;
    return 0;
  }

  // ---- Detect mode ----------------------------------------------------------
  Config cfg;
  if (!loadConfig(argv[1], cfg)) return 1;

  std::cout << "=== ArUco Standalone Detector ===" << std::endl;
  std::cout << "Camera:     " << cfg.imgWidth << "x" << cfg.imgHeight
            << (cfg.useRectified ? " (rectified)" : " (raw)") << std::endl;
  std::cout << "Marker ID:  " << cfg.markerId << std::endl;
  std::cout << "Marker size:" << cfg.markerSize << " m" << std::endl;
  std::cout << "Detection:  " << cfg.detectionMode << std::endl;
  std::cout << "Input dir:  " << cfg.inputDir << std::endl;
  std::cout << "Output dir: " << cfg.outputDir << std::endl;
  std::cout << "Outputs:    markers.csv (always)"
            << " | result_img=" << (cfg.saveResultImage ? "ON" : "OFF")
            << " | debug_img=" << (cfg.saveDebugImage ? "ON" : "OFF")
            << " | pose_txt=" << (cfg.savePoseFile ? "ON" : "OFF") << std::endl;
  std::cout << "=================================" << std::endl;

  // ---- Prepare camera parameters -------------------------------------------
  aruco::CameraParameters camParams;
  if (cfg.useRectified) {
    cv::Mat cm(3, 4, CV_64FC1, 0.0);
    cfg.cameraMatrix.copyTo(cm(cv::Rect(0, 0, 3, 3)));
    cv::Mat dist(4, 1, CV_64FC1, 0.0);
    camParams.setParams(cm, dist, cv::Size(cfg.imgWidth, cfg.imgHeight));
  } else {
    cv::Mat cm(3, 4, CV_64FC1, 0.0);
    cfg.cameraMatrix.copyTo(cm(cv::Rect(0, 0, 3, 3)));
    camParams.setParams(cm, cfg.distCoeffs, cv::Size(cfg.imgWidth, cfg.imgHeight));
  }

  // ---- Prepare detector ----------------------------------------------------
  aruco::MarkerDetector detector;
  if (cfg.detectionMode == "DM_FAST") {
    detector.setDetectionMode(aruco::DM_FAST, cfg.minMarkerSize);
  } else if (cfg.detectionMode == "DM_VIDEO_FAST") {
    detector.setDetectionMode(aruco::DM_VIDEO_FAST, cfg.minMarkerSize);
  } else {
    detector.setDetectionMode(aruco::DM_NORMAL, cfg.minMarkerSize);
  }

  // ---- Ensure input / output dirs ------------------------------------------
  if (!fs::exists(cfg.inputDir) || !fs::is_directory(cfg.inputDir)) {
    std::cerr << "ERROR: Input directory does not exist: " << cfg.inputDir << std::endl;
    return 1;
  }
  fs::create_directories(cfg.outputDir);

  // ---- Image naming convention notice --------------------------------------
  std::cout << "\n"
            << "===== Image Naming Convention =====\n"
            << "Images are sorted by filename (lexicographic order) before processing.\n"
            << "This order determines the pairing with hand-pose rows in the merge step.\n"
            << "Recommended naming schemes:\n"
            << "  001.png, 002.png, 003.png        (zero-padded numeric)\n"
            << "  20240528_120000.png, ..._120100   (timestamp, uniformly formatted)\n"
            << "  pose_01.png, pose_02.png          (consistent prefix + numeric suffix)\n"
            << "\n"
            << "BAD naming (unpredictable sort):\n"
            << "  1.png, 10.png, 2.png             (no zero-padding: 10 sorts before 2)\n"
            << "  img_abc.png, 20240528_120000.png (mixed conventions, unclear order)\n"
            << "===================================\n"
            << std::endl;

  // ---- Collect and sort image paths ----------------------------------------
  std::vector<std::string> supportedExts = {".png", ".jpg", ".jpeg", ".bmp", ".tiff", ".tif", ".webp"};
  std::vector<fs::path> imagePaths;

  for (const auto & entry : fs::directory_iterator(cfg.inputDir)) {
    if (!entry.is_regular_file()) continue;

    std::string ext = entry.path().extension().string();
    std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);

    bool supported = false;
    for (const auto & s : supportedExts) {
      if (ext == s) { supported = true; break; }
    }
    if (!supported) continue;

    imagePaths.push_back(entry.path());
  }

  if (imagePaths.empty()) {
    std::cerr << "ERROR: No supported images found in: " << cfg.inputDir << std::endl;
    return 1;
  }

  std::sort(imagePaths.begin(), imagePaths.end());

  std::cout << "Found " << imagePaths.size() << " image(s). Processing order:\n";
  for (std::size_t i = 0; i < imagePaths.size(); ++i) {
    std::cout << "  [" << (i + 1) << "] " << imagePaths[i].filename().string() << "\n";
  }
  std::cout << std::endl;

  // ---- Open markers CSV ----------------------------------------------------
  std::string csvPath = cfg.outputDir + "/markers.csv";
  std::ofstream csvFile(csvPath);
  csvFile << "image,marker_id,tx,ty,tz,qx,qy,qz,qw,px,py\n";

  // ---- Process images (sorted order) ---------------------------------------
  int totalImages = 0;
  int totalDetections = 0;
  int targetDetections = 0;

  for (const auto & imagePath : imagePaths) {
    std::string filename = imagePath.stem().string();
    totalImages++;

    // Read image
    std::string imagePathStr = imagePath.string();
    cv::Mat img = cv::imread(imagePathStr, cv::IMREAD_COLOR);
    if (img.empty()) {
      std::cerr << "WARN: Cannot read image: " << imagePathStr << std::endl;
      continue;
    }

    // Detect markers
    std::vector<aruco::Marker> markers = detector.detect(img, camParams, cfg.markerSize, false);
    totalDetections += static_cast<int>(markers.size());

    std::cout << "[" << filename << "] " << markers.size() << " marker(s) detected";

    // --- Draw & save result image (optional) -----------------------------
    if (cfg.saveResultImage) {
      cv::Mat resultImg = img.clone();
      for (auto & m : markers) {
        m.draw(resultImg, cv::Scalar(255, 0, 0), 2);
      }
      if (camParams.isValid() && cfg.markerSize > 0) {
        for (auto & m : markers) {
          aruco::CvDrawingUtils::draw3dAxis(resultImg, m, camParams);
        }
      }
      std::string resultPath = cfg.outputDir + "/" + filename + "_result.png";
      cv::imwrite(resultPath, resultImg);
    }

    // --- Save debug (thresholded) image (optional) -----------------------
    if (cfg.saveDebugImage) {
      std::string debugPath = cfg.outputDir + "/" + filename + "_debug.png";
      cv::Mat thresh = detector.getThresholdedImage();
      if (!thresh.empty()) {
        cv::imwrite(debugPath, thresh);
      }
    }

    // --- Write pose file for target marker -------------------------------
    bool foundTarget = false;
    for (auto & m : markers) {
      // Write to CSV (always)
      cv::Vec4d q = rvecToQuaternion(m.Tvec.empty() ? cv::Mat::zeros(3, 1, CV_64F) : m.Rvec);
      cv::Point2f c = m.getCenter();
      csvFile << filename << "," << m.id << ","
              << (m.Tvec.empty() ? 0.0 : m.Tvec.at<float>(0)) << ","
              << (m.Tvec.empty() ? 0.0 : m.Tvec.at<float>(1)) << ","
              << (m.Tvec.empty() ? 0.0 : m.Tvec.at<float>(2)) << ","
              << q[0] << "," << q[1] << "," << q[2] << "," << q[3] << ","
              << c.x << "," << c.y << "\n";

      // Write individual pose file for the target marker (optional)
      if (m.id == cfg.markerId) {
        if (cfg.savePoseFile) {
          std::string posePath = cfg.outputDir + "/" + filename + "_pose.txt";
          std::ofstream poseFile(posePath);
          writeMarkerPose(poseFile, m);
        }
        foundTarget = true;
        targetDetections++;
      }
    }

    if (foundTarget)
      std::cout << "  [TARGET FOUND]";
    std::cout << std::endl;
  }

  csvFile.close();

  // ---- Summary -------------------------------------------------------------
  std::cout << "\n=== Summary ===" << std::endl;
  std::cout << "Images processed:       " << totalImages << std::endl;
  std::cout << "Total markers detected: " << totalDetections << std::endl;
  std::cout << "Target marker (" << cfg.markerId
            << ") found in: " << targetDetections << " image(s)" << std::endl;
  std::cout << "Output written to:      " << cfg.outputDir << std::endl;
  std::cout << "  - markers.csv:   all detected markers (always)" << std::endl;
  if (cfg.saveResultImage)
    std::cout << "  - *_result.png:  annotated image with markers & 3D axes" << std::endl;
  if (cfg.saveDebugImage)
    std::cout << "  - *_debug.png:   thresholded binary image" << std::endl;
  if (cfg.savePoseFile)
    std::cout << "  - *_pose.txt:    pose data for target marker" << std::endl;

  return 0;
}
