// A read-only SQLite cursor avoids asking an older RTAB binary to migrate the whole DB.
// Delegate the on-disk RVL image and CameraModel formats to RTAB-Map itself.
#include <rtabmap/core/CameraModel.h>
#include <rtabmap/core/Compression.h>
#include <sqlite3.h>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <stdexcept>

namespace fs = std::filesystem;

void exportFrames(const fs::path &dbPath, const fs::path &output) {
    sqlite3 *raw = nullptr;
    int rc = sqlite3_open_v2(dbPath.c_str(), &raw, SQLITE_OPEN_READONLY, nullptr);
    std::unique_ptr<sqlite3, decltype(&sqlite3_close)> db(raw, sqlite3_close);
    if (rc != SQLITE_OK) throw std::runtime_error(sqlite3_errmsg(raw));

    const char *query = "SELECT id, image, depth, calibration FROM Data ORDER BY id";
    sqlite3_stmt *cursor = nullptr;
    if (sqlite3_prepare_v2(raw, query, -1, &cursor, nullptr) != SQLITE_OK)
        throw std::runtime_error(sqlite3_errmsg(raw));
    std::unique_ptr<sqlite3_stmt, decltype(&sqlite3_finalize)> stmt(cursor, sqlite3_finalize);
    fs::create_directories(output / "rgb");
    fs::create_directories(output / "depth");
    std::ofstream calibration(output / "database-cameras.csv");
    calibration.exceptions(std::ios::failbit | std::ios::badbit);
    calibration << std::setprecision(17)
                << "node_id,width_px,height_px,fx_px,fy_px,cx_px,cy_px,distortion_abs_max,rectification_from_identity_max";
    for (int row = 0; row < 3; ++row)
        for (int col = 0; col < 4; ++col) calibration << ",T_base_footprint_optical_" << row << col;
    calibration << '\n';
    cv::setNumThreads(1);
    while ((rc = sqlite3_step(cursor)) == SQLITE_ROW) {
        const int id = sqlite3_column_int(cursor, 0);
        std::ostringstream filename;
        filename << std::setfill('0') << std::setw(4) << id;
        const auto blob = [&](int i) {
            return static_cast<const unsigned char *>(sqlite3_column_blob(cursor, i));
        };
        const int rgbBytes = sqlite3_column_bytes(cursor, 1);
        // All images of this capture are JPEG. Preserve original bytes for visual audit.
        if (rgbBytes < 2 || blob(1)[0] != 0xff || blob(1)[1] != 0xd8)
            throw std::runtime_error("Expected an archived JPEG for node " + std::to_string(id));
        rtabmap::CameraModel cam;
        unsigned int size = sqlite3_column_bytes(cursor, 3);
        if (!size || cam.deserialize(blob(3), size) != size || !cam.isValidForReprojection())
            throw std::runtime_error("Invalid camera model for node " + std::to_string(id));
        cv::Mat depth = rtabmap::uncompressImage(
            cv::Mat(1, sqlite3_column_bytes(cursor, 2), CV_8UC1, const_cast<unsigned char *>(blob(2))));
        if (depth.type() != CV_16UC1 || depth.size() != cam.imageSize())
            throw std::runtime_error("Expected registered millimetre depth for node " + std::to_string(id));
        if (!cv::imwrite((output / "depth" / (filename.str() + ".png")).string(), depth))
            throw std::runtime_error("Depth PNG write failed for node " + std::to_string(id));
        std::ofstream jpg(output / "rgb" / (filename.str() + ".jpg"), std::ios::binary);
        jpg.exceptions(std::ios::badbit | std::ios::failbit);
        jpg.write(reinterpret_cast<const char *>(blob(1)), rgbBytes);
        calibration << id << ',' << cam.imageWidth() << ',' << cam.imageHeight() << ','
                    << cam.fx() << ',' << cam.fy() << ',' << cam.cx() << ',' << cam.cy() << ','
                    << cv::norm(cam.D_raw(), cv::NORM_INF) << ','
                    << cv::norm(cam.R(), cv::Mat::eye(3, 3, CV_64F), cv::NORM_INF);
        for (int i = 0; i < 12; ++i) calibration << ',' << cam.localTransform()[i];
        calibration << '\n';
    }
    if (rc != SQLITE_DONE) throw std::runtime_error(sqlite3_errmsg(raw));
}

int main(int argc, char **argv) {
    if (argc != 3) { std::cerr << "usage: export_rgbd input.db output_dir\n"; return 2; }
    try { exportFrames(argv[1], argv[2]); }
    catch (const std::exception &err) { std::cerr << err.what() << '\n'; return 1; }
}
