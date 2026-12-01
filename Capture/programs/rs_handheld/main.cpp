// rs_handheld — handheld capture: one continuous recording with live AprilTag +
// depth view; press SPACE to save a point cloud (+ its tag detections) from
// the current viewpoint. All IMU samples are logged for later alignment.
//
// Output (<dir>/<YYYYMMDD_HHMMSS>/ = <session>):
//   <session>.db3                 whole recording (depth, colour, accel, gyro)
//   <session>_detections.csv      tags in every processed frame
//   imu_stream.csv                every accel/gyro sample (device timestamps)
//   frames.csv                    processed frame -> device timestamps / frame numbers
//   scan_info.txt                 device, streams, options, capture list
//   <session>_c<N>/               one folder per capture:
//       <session>_c<N>.ply, <session>_c<N>_detections.csv, imu_c<N>.csv,
//       <session>_c<N>_color.png, scan_info.txt
#include <librealsense2/rs.hpp>
#include <opencv2/opencv.hpp>
#include <opencv2/aruco.hpp>
#include <iostream>
#include <iomanip>
#include <string>
#include <csignal>
#include <atomic>
#include <chrono>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <ctime>
#include <functional>
#include <mutex>
#include <sstream>
#include <vector>
#include <sys/stat.h>

static std::atomic<bool> g_running{true};
static void signal_handler(int) { g_running = false; }

static void print_usage(const char* prog)
{
    std::cout << "Usage: " << prog << " [-D output_dir] [-r WxH] [--fps N] [-u depth_units_m] [-p preset]\n"
              << "          [-nTags N] [-debugTags] [--steady RAD_S] [--steady-timeout S]\n"
              << "  -D, --dir       Save the session into <output_dir>/<YYYYMMDD_HHMMSS>/ (default: .)\n"
              << "  -r, --res WxH   Depth + colour resolution     (default: 1280x720)\n"
              << "      --fps N     Depth + colour frame rate      (default: 30)\n"
              << "  -u, --units M   Depth units in metres          (default: 0.0001 = 0.1 mm)\n"
              << "  -p, --preset P  Visual preset, applied BEFORE the other depth options (default: high_density)\n"
              << "                  default|high_density|high_accuracy|medium_density|hand|remove_ir_pattern\n"
              << "  -nTags N        Expected tags in view; if fewer are found, rerun detection on\n"
              << "                  an illumination-flattened image (default: 4, 0 = off)\n"
              << "  -debugTags      Overlay rejected tag candidates (red) + counts on RGB window\n"
              << "      --steady R  After SPACE, wait for a frame with mean gyro rate below R rad/s\n"
              << "                  (default: 0.05, 0 = capture the next frame immediately)\n"
              << "      --steady-timeout S\n"
              << "                  Give up waiting after S seconds and save the steadiest frame\n"
              << "                  seen while waiting (default: 1.5)\n"
              << "  -h, --help      Show this message\n"
              << "Keys (in a display window): SPACE or c = capture, q or Esc = finish and save\n";
}

// ── Depth post-processing ─────────────────────────────────────────────────────
struct DepthFilters {
    rs2::decimation_filter   decimation;
    rs2::threshold_filter    threshold;
    rs2::disparity_transform to_disparity{true};
    rs2::spatial_filter      spatial;
    rs2::temporal_filter     temporal;
    rs2::disparity_transform to_depth{false};
    rs2::hole_filling_filter hole_fill;

    DepthFilters()
    {
        // threshold.set_option(RS2_OPTION_MIN_DISTANCE,0.1f);
        // threshold.set_option(RS2_OPTION_MAX_DISTANCE,1.0f);

        // spatial.set_option(RS2_OPTION_FILTER_SMOOTH_ALPHA, 0.8f); // Spatial filter over small history
        // spatial.set_option(RS2_OPTION_FILTER_SMOOTH_DELTA, 5.f); //threshold for disable low
        // spatial.set_option(RS2_OPTION_FILTER_MAGNITUDE, 1.f); // filter magnitude of 1

        // temporal.set_option(RS2_OPTION_FILTER_SMOOTH_ALPHA, 0.06f); //Set temporal filter to apply long filter windows
        // temporal.set_option(RS2_OPTION_FILTER_SMOOTH_DELTA, 100.f); //set the delta threshold high to avoid disabbling on smal temporal changes
        // temporal.set_option(RS2_OPTION_HOLES_FILL, 1.f); //select pixel only if valid in the past 8 frames

        // hole_fill.set_option(RS2_OPTION_HOLES_FILL, 1.f); //set hole filling option to :something
    }

    rs2::depth_frame process(rs2::depth_frame depth)
    {
        // depth = decimation.process(depth);
        // depth = threshold.process(depth);
        // depth = to_disparity.process(depth);
        // depth = spatial.process(depth);
        // depth = temporal.process(depth);
        // depth = to_depth.process(depth);
        // depth = hole_fill.process(depth);
        return depth.as<rs2::depth_frame>();
    }
};

// One context + pipeline for the whole session. rs_ctx must stay declared
// before pipe (member init order).
struct PipelineCtx {
    rs2::context          rs_ctx;
    rs2::pipeline         pipe{rs_ctx};
    rs2::pipeline_profile profile;   // reset after stop() to close the recording
    rs2::device           device;    // the physical camera (the profile's device is the recorder)
};

// Camera settings chosen on the command line (-r, --fps, -u, -p)
struct CamConfig {
    int         width       = 1280;
    int         height      = 720;
    int         fps         = 30;
    float       depth_units = 0.0001f;        // 0.1 mm (device default is 0.001 = 1 mm)
    std::string preset      = "high_density";
};

static int preset_value(const std::string& name)
{
    if (name == "default")           return RS2_RS400_VISUAL_PRESET_DEFAULT;
    if (name == "high_density")      return RS2_RS400_VISUAL_PRESET_HIGH_DENSITY;
    if (name == "high_accuracy")     return RS2_RS400_VISUAL_PRESET_HIGH_ACCURACY;
    if (name == "medium_density")    return RS2_RS400_VISUAL_PRESET_MEDIUM_DENSITY;
    if (name == "hand")              return RS2_RS400_VISUAL_PRESET_HAND;
    if (name == "remove_ir_pattern") return RS2_RS400_VISUAL_PRESET_REMOVE_IR_PATTERN;
    return -1;
}

static void try_set(rs2::sensor& s, rs2_option opt, float val, const char* name)
{
    try {
        if (s.supports(opt)) s.set_option(opt, val);
        else std::cerr << "  (" << name << " not supported on this device)\n";
    } catch (const rs2::error& e) {
        std::cerr << "  Failed to set " << name << ": " << e.what() << "\n";
    }
}

// Preset goes FIRST: loading a preset rewrites many depth controls, so anything
// set before it would be overwritten.
static void apply_depth_settings(rs2::depth_sensor& ds, const CamConfig& cam)
{
    try_set(ds, RS2_OPTION_VISUAL_PRESET, float(preset_value(cam.preset)), "visual preset");
    try_set(ds, RS2_OPTION_DEPTH_UNITS, cam.depth_units, "depth units");
    try_set(ds, RS2_OPTION_THERMAL_COMPENSATION, 1.0f, "thermal compensation");
}

// RS2 colour frame → cloned BGR Mat (safe after frame goes out of scope)
static cv::Mat to_bgr(const rs2::video_frame& f)
{
    cv::Mat m(f.get_height(), f.get_width(), CV_8UC3,
              (void*)f.get_data(), cv::Mat::AUTO_STEP);
    cv::Mat out;
    cv::cvtColor(m, out, cv::COLOR_RGB2BGR);
    return out;
}

// Colourised depth frame → cloned BGR Mat
static cv::Mat depth_to_mat(const rs2::frame& colorized)
{
    auto vf = colorized.as<rs2::video_frame>();
    return cv::Mat(vf.get_height(), vf.get_width(), CV_8UC3,
                   (void*)colorized.get_data(), cv::Mat::AUTO_STEP).clone();
}

// ── Detection result type ─────────────────────────────────────────────────────
struct Detection {
    int                      id;       // -1 when the square was found but bits didn't decode
    std::vector<cv::Point2f> corners;
    cv::Point2f              centre;
    bool                     decoded;
};

// ── CSV logging ───────────────────────────────────────────────────────────────
static std::ofstream open_csv(const std::string& path)
{
    std::ofstream f(path);
    f << "timestamp_ms,frame,marker_id,cx,cy,depth_m,"
      << "c0x,c0y,c1x,c1y,c2x,c2y,c3x,c3y,decoded\n";
    return f;
}

// Writes the IMU sample captured alongside the selected best frame.
static void write_imu_csv(const std::string& path, long long frame, double timestamp_ms,
                          rs2_vector accel, rs2_vector gyro)
{
    std::ofstream f(path);
    f << "frame,timestamp_ms,accel_x,accel_y,accel_z,gyro_x,gyro_y,gyro_z\n";
    f << std::fixed << std::setprecision(6)
      << frame << "," << timestamp_ms << ","
      << accel.x << "," << accel.y << "," << accel.z << ","
      << gyro.x  << "," << gyro.y  << "," << gyro.z  << "\n";
}

// depth_arg may be an empty frame (test mode) — depth_m written as 0.0 in that case.
static void log_detections(std::ofstream& f, long long frame, double timestamp_ms,
                            const std::vector<Detection>& detections,
                            const rs2::frame& depth_arg)
{
    rs2::depth_frame depth = depth_arg.as<rs2::depth_frame>();
    for (const auto& d : detections) {
        float depth_m = 0.0f;
        if (depth) {
            depth_m = depth.get_distance(
                std::max(0, std::min((int)d.centre.x, depth.get_width()  - 1)),
                std::max(0, std::min((int)d.centre.y, depth.get_height() - 1)));
        }
        f << std::fixed << std::setprecision(3)
          << timestamp_ms    << ","
          << frame           << ","
          << d.id            << ","
          << d.centre.x      << "," << d.centre.y << ","
          << depth_m         << ",";
        for (int i = 0; i < 4; ++i)
            f << d.corners[i].x << "," << d.corners[i].y << ",";
        f << (d.decoded ? 1 : 0) << "\n";
    }
    f.flush();
}

// ═════════════════════════════════════════════════════════════════════════════
//  MARKER DETECTION  — edit this section to experiment with AprilTag logic
// ═════════════════════════════════════════════════════════════════════════════

static const std::vector<int> TARGET_IDS = {0, 1, 2, 3, 4, 5, 6, 7, 12, 13, 14, 15, 16, 93, 94, 95};

// ── Undecoded-square filter (detect_all_markers) — tune these first ──────────
// OpenCV's rejected list also holds sand texture, shells, burrows etc.; a
// rejected square is only kept as an undecoded tag if it passes all of these.
constexpr float  CAND_MAX_SIDE_RATIO   = 2.0f;   // longest/shortest side — rejects slivers
constexpr float  CAND_MIN_SIDE_PX      = 15.0f;  // absolute side limits, used when no tag decoded
constexpr float  CAND_MAX_SIDE_PX      = 400.0f;
constexpr float  CAND_MEDIAN_SIDE_TOL  = 0.5f;   // else: +/- this fraction of median decoded side
constexpr int    CAND_CELL_PX          = 8;      // warped cell size for the border contrast check
constexpr double CAND_MIN_CONTRAST     = 8.0;    // white margin - black border (grey levels)
constexpr double CAND_MAX_BORDER_RATIO = 0.75;   // black border must be < this * white margin
constexpr int    CAND_MIN_SIDES_PASS   = 3;      // of 4 — one side may fail (shadow across it)
constexpr int    CAND_MIN_DATA_CELLS   = 4;      // need >= this many white AND black data cells
                                                 // (rejects solid dark blobs/shells; 0 = off)
constexpr float  CAND_DEDUP_FRAC       = 0.5f;   // duplicate if centres closer than this * side

// ── Second pass on an illumination-flattened image (when < expected tags) ────
constexpr double FLATTEN_SIGMA_PX      = 30.0;   // background blur: >> tag cell size, < shadow scale
constexpr bool   FLATTEN_USE_CLAHE     = false;  // true: CLAHE instead of divide-by-blur
constexpr double FLATTEN_CLAHE_CLIP    = 2.0;

// Centre = intersection of the quad's diagonals (perspective-correct, unlike the
// corner average). Falls back to the corner average if the diagonals are near-parallel.
static cv::Point2f quad_centre(const std::vector<cv::Point2f>& c)
{
    const cv::Point2f d1 = c[2] - c[0], d2 = c[3] - c[1];
    const float cross = d1.x * d2.y - d1.y * d2.x;
    if (std::fabs(cross) > 1e-2f * std::sqrt(d1.dot(d1) * d2.dot(d2))) {
        const cv::Point2f r = c[1] - c[0];
        return c[0] + ((r.x * d2.y - r.y * d2.x) / cross) * d1;
    }
    return (c[0] + c[1] + c[2] + c[3]) * 0.25f;
}

static float mean_side(const std::vector<cv::Point2f>& c)
{
    float sum = 0.0f;
    for (int i = 0; i < 4; ++i) sum += (float)cv::norm(c[(i + 1) % 4] - c[i]);
    return sum * 0.25f;
}

// Index of a result whose centre lies within CAND_DEDUP_FRAC * side of `centre`, else -1.
static int find_duplicate(const std::vector<Detection>& results, cv::Point2f centre, float side)
{
    for (size_t i = 0; i < results.size(); ++i)
        if (cv::norm(results[i].centre - centre) < CAND_DEDUP_FRAC * side) return (int)i;
    return -1;
}

// Warps the quad into a 10x10-cell image with the quad on cells 1..9. 36h11 layout is
// white margin (cell 0) | black border (1) | 6 data (2-7) | black border (8) | white margin (9).
// Border: per side, compares the margin band with the border band (central half of the
// cell thickness, corner cells skipped); needs CAND_MIN_SIDES_PASS of 4 sides to pass.
// Data: a real tag has both white and black data cells; a solid dark blob does not.
static bool border_contrast_ok(const cv::Mat& gray, const std::vector<cv::Point2f>& quad)
{
    const int   C  = CAND_CELL_PX;
    const float lo = 1.0f * C, hi = 9.0f * C;
    const std::vector<cv::Point2f> dst = {{lo, lo}, {hi, lo}, {hi, hi}, {lo, hi}};
    cv::Mat warped;
    cv::warpPerspective(gray, warped, cv::getPerspectiveTransform(quad, dst),
                        cv::Size(10 * C, 10 * C), cv::INTER_LINEAR, cv::BORDER_REPLICATE);

    auto band_mean = [&](bool horizontal, int cell) {
        const cv::Rect r = horizontal ? cv::Rect(2 * C, cell * C + C / 4, 6 * C, C / 2)
                                      : cv::Rect(cell * C + C / 4, 2 * C, C / 2, 6 * C);
        return cv::mean(warped(r))[0];
    };

    // {horizontal, margin cell, border cell} for top, bottom, left, right
    const int sides[4][3] = {{1, 0, 1}, {1, 9, 8}, {0, 0, 1}, {0, 9, 8}};
    int    passed = 0;
    double outside_sum = 0.0, border_sum = 0.0;
    for (const auto& s : sides) {
        const double outside = band_mean(s[0], s[1]);
        const double border  = band_mean(s[0], s[2]);
        outside_sum += outside;
        border_sum  += border;
        if (outside - border > CAND_MIN_CONTRAST && border < CAND_MAX_BORDER_RATIO * outside)
            ++passed;
    }
    if (passed < CAND_MIN_SIDES_PASS) return false;

    // Data cells 2..7, central half of each, classified against the margin/border midpoint
    const double mid = 0.125 * (outside_sum + border_sum);
    int n_white = 0, n_black = 0;
    for (int r = 2; r < 8; ++r)
        for (int c = 2; c < 8; ++c) {
            const double v = cv::mean(warped(cv::Rect(c * C + C / 4, r * C + C / 4, C / 2, C / 2)))[0];
            (v > mid ? n_white : n_black)++;
        }
    return n_white >= CAND_MIN_DATA_CELLS && n_black >= CAND_MIN_DATA_CELLS;
}

// Shape + size + border-contrast filter for a rejected candidate.
static bool candidate_ok(const cv::Mat& gray, const std::vector<cv::Point2f>& quad,
                         float min_side, float max_side)
{
    if (!cv::isContourConvex(quad)) return false;

    float shortest = (float)cv::norm(quad[1] - quad[0]), longest = shortest;
    for (int i = 1; i < 4; ++i) {
        const float s = (float)cv::norm(quad[(i + 1) % 4] - quad[i]);
        shortest = std::min(shortest, s);
        longest  = std::max(longest,  s);
    }
    if (longest > CAND_MAX_SIDE_RATIO * shortest)      return false;
    if (shortest < min_side || longest > max_side)     return false;
    return border_contrast_ok(gray, quad);
}

// Evens out sun/shadow: gray / heavy blur of itself, scaled to 128. The blur runs at
// quarter resolution (then upsampled) since a sigma-30 kernel at full res is slow.
static cv::Mat flatten_illumination(const cv::Mat& gray)
{
    cv::Mat out;
    if (FLATTEN_USE_CLAHE) {
        static cv::Ptr<cv::CLAHE> clahe = cv::createCLAHE(FLATTEN_CLAHE_CLIP, cv::Size(8, 8));
        clahe->apply(gray, out);
        return out;
    }
    cv::Mat f, small, bg;
    gray.convertTo(f, CV_32F);
    cv::resize(f, small, cv::Size(), 0.25, 0.25, cv::INTER_AREA);
    cv::GaussianBlur(small, small, cv::Size(0, 0), FLATTEN_SIGMA_PX * 0.25);
    cv::resize(small, bg, f.size(), 0, 0, cv::INTER_LINEAR);
    cv::divide(f, bg + 1.0, f, 128.0);   // +1 avoids divide-by-zero on black pixels
    f.convertTo(out, CV_8U);
    return out;
}

// Draws detections onto frame and logs new IDs to stdout.
// Decoded tags: green with ID. Undecoded squares (id -1): orange.
static void draw_detections(cv::Mat& frame, const std::vector<Detection>& detections)
{
    for (const auto& d : detections) {
        if (!d.decoded) {
            const cv::Scalar orange(0, 165, 255);
            std::vector<cv::Point> pts(d.corners.begin(), d.corners.end());
            cv::polylines(frame, pts, true, orange, 2);
            cv::circle(frame, d.centre, 4, orange, -1);
            cv::putText(frame,
                        "? (" + std::to_string(int(d.centre.x))
                        + "," + std::to_string(int(d.centre.y)) + ")",
                        d.centre + cv::Point2f(8, -8),
                        cv::FONT_HERSHEY_SIMPLEX, 0.5, orange, 1);
            continue;
        }
        std::vector<std::vector<cv::Point2f>> c = {d.corners};
        std::vector<int>                      id = {d.id};
        cv::aruco::drawDetectedMarkers(frame, c, id);
        cv::circle(frame, d.centre, 4, cv::Scalar(0, 255, 0), -1);
        cv::putText(frame,
                    "ID " + std::to_string(d.id)
                    + " (" + std::to_string(int(d.centre.x))
                    + "," + std::to_string(int(d.centre.y)) + ")",
                    d.centre + cv::Point2f(8, -8),
                    cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 255, 0), 1);
    }
}

// Detects every 36h11 tag visible — no ID filter. Used by -id and normal mode.
// Also keeps squares whose bits failed to decode (sun/shadow) as id -1, decoded = false,
// if they pass candidate_ok(). If fewer than expected_tags are found (0 = never), reruns
// on an illumination-flattened image and merges. Rejected candidates that fail the
// filter are appended to *filtered_out when given (debug overlay).
static std::vector<Detection> detect_all_markers(const cv::Mat& gray, int expected_tags = 0,
                                                 std::vector<std::vector<cv::Point2f>>* filtered_out = nullptr)
{
    static const cv::aruco::ArucoDetector detector = []() {
        cv::aruco::DetectorParameters p;

        // Adaptive threshold windows 5,13,...,45: small ones keep small/far tags,
        // large ones bridge strong sun/shadow gradients across a tag.
        p.adaptiveThreshWinSizeMin  = 5;
        p.adaptiveThreshWinSizeMax  = 45;
        p.adaptiveThreshWinSizeStep = 8;
        p.adaptiveThreshConstant    = 5;     // lower offset keeps washed-out (grey) black borders
        p.polygonalApproxAccuracyRate = 0.05; // looser polygon fit for blurred / slightly bent edges
        p.perspectiveRemovePixelPerCell         = 8;   // more samples per bit when decoding
        p.perspectiveRemoveIgnoredMarginPerCell = 0.3; // sample cell centres only, ignore edge bleed
        p.minOtsuStdDev = 3.0;               // still try Otsu on low-contrast tags
        p.maxErroneousBitsInBorderRate = 0.5; // tolerate border bits flipped by a shadow edge
        p.errorCorrectionRate = 1.0;          // use the full 36h11 error-correction capacity
        p.cornerRefinementMethod = cv::aruco::CORNER_REFINE_SUBPIX; // sub-pixel corners → steadier centres
        // Default 0.125 groups the white-margin outline with the black-border square
        // (1 cell apart) and only one reaches `rejected` — usually the margin, which
        // the border check then fails. Keep them separate so the true border is tested.
        p.minMarkerDistanceRate = 0.02;

        return cv::aruco::ArucoDetector(
            cv::aruco::getPredefinedDictionary(cv::aruco::DICT_APRILTAG_36h11), p);
    }();

    std::vector<Detection> results;
    std::vector<float>     decoded_sides;

    auto run_pass = [&](const cv::Mat& img) {
        std::vector<int>                      ids;
        std::vector<std::vector<cv::Point2f>> corners, rejected;
        detector.detectMarkers(img, corners, ids, rejected);

        for (size_t i = 0; i < ids.size(); ++i) {
            const float side = mean_side(corners[i]);
            const Detection d{ids[i], corners[i], quad_centre(corners[i]), true};
            const int dup = find_duplicate(results, d.centre, side);
            if (dup < 0)                   results.push_back(d);
            else if (!results[dup].decoded) results[dup] = d;  // now decodes: upgrade it
            else                           continue;
            decoded_sides.push_back(side);
        }

        // Side limits: absolute, or +/- CAND_MEDIAN_SIDE_TOL of the median decoded side
        float min_side = CAND_MIN_SIDE_PX, max_side = CAND_MAX_SIDE_PX;
        if (!decoded_sides.empty()) {
            std::vector<float> s = decoded_sides;
            std::nth_element(s.begin(), s.begin() + s.size() / 2, s.end());
            const float median = s[s.size() / 2];
            min_side = (1.0f - CAND_MEDIAN_SIDE_TOL) * median;
            max_side = (1.0f + CAND_MEDIAN_SIDE_TOL) * median;
        }

        for (const auto& q : rejected) {
            if (q.size() != 4) { if (filtered_out) filtered_out->push_back(q); continue; }
            const cv::Point2f centre = quad_centre(q);
            if (find_duplicate(results, centre, mean_side(q)) >= 0) continue;
            if (!candidate_ok(img, q, min_side, max_side)) {
                if (filtered_out) filtered_out->push_back(q);
                continue;
            }
            results.push_back({-1, q, centre, false});
        }
    };

    run_pass(gray);
    if (expected_tags > 0 && (int)results.size() < expected_tags)
        run_pass(flatten_illumination(gray));

    return results;
}

// Debug overlay: rejected candidates that failed the filter — thin red, centre dot.
static void draw_rejected(cv::Mat& frame, const std::vector<std::vector<cv::Point2f>>& quads)
{
    const cv::Scalar red(0, 0, 255);
    for (const auto& q : quads) {
        std::vector<cv::Point> pts(q.begin(), q.end());
        cv::polylines(frame, pts, true, red, 1);
        if (q.size() == 4) cv::circle(frame, quad_centre(q), 2, red, -1);
    }
}

// Debug overlay: per-frame counts of decoded / undecoded / filtered-out.
static void draw_detection_counts(cv::Mat& frame, const std::vector<Detection>& detections,
                                  size_t n_filtered)
{
    size_t n_decoded = 0;
    for (const auto& d : detections) n_decoded += d.decoded;
    cv::putText(frame,
                "decoded " + std::to_string(n_decoded)
                + "  undecoded " + std::to_string(detections.size() - n_decoded)
                + "  filtered " + std::to_string(n_filtered),
                cv::Point(10, frame.rows - 12),
                cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(255, 255, 255), 2);
}

// ── Session directory helpers ─────────────────────────────────────────────────

static std::string timestamp_str()
{
    std::time_t t  = std::time(nullptr);
    std::tm     tm = *std::localtime(&t);
    char buf[20];
    std::strftime(buf, sizeof(buf), "%Y%m%d_%H%M%S", &tm);
    return buf;
}

// Creates <parent>/<YYYYMMDD_HHMMSS>/ and returns the session directory path.
// Creates <parent> first if it doesn't exist.
static std::string make_session_dir(const std::string& parent, const std::string& name)
{
    mkdir(parent.c_str(), 0755);  // no-op if already exists
    std::string dir = parent + "/" + name;
    if (mkdir(dir.c_str(), 0755) != 0) {
        std::cerr << "Failed to create session directory: " << dir
                   << " (" << std::strerror(errno) << ")\n";
        std::exit(1);
    }
    return dir;
}

// "key: value" for every option a sensor / filter exposes, as read back now.
static void dump_options(std::ostream& f, const std::string& prefix, rs2::options o)
{
    for (rs2_option opt : o.get_supported_options()) {
        try {
            const float v = o.get_option(opt);
            f << prefix << rs2_option_to_string(opt) << ": " << v;
            if (const char* desc = o.get_option_value_description(opt, v))
                f << "  (" << desc << ")";
            f << "\n";
        } catch (const rs2::error&) {}   // some options are unreadable in some states
    }
}

// Full configuration of one scan, for post analysis. Read from the live device,
// so it must be called before pipe.stop(). `results` holds the per-scan outcome
// (mode, angle, best frame, files...) already formatted as "key: value" lines.
static void write_scan_info(const std::string& path, const std::string& cmdline,
                            const CamConfig& cam, const PipelineCtx& ctx,
                            DepthFilters& filters, int expected_tags,
                            const std::string& results)
{
    std::ofstream f(path);
    if (!f.is_open()) { std::cerr << "Failed to open " << path << "\n"; return; }
    f << std::setprecision(9);

    f << "# rs_handheld session configuration\n"
      << "written: " << timestamp_str() << "\n"
      << "command: " << cmdline << "\n"
      << results;

    f << "\n# requested\n"
      << "resolution: " << cam.width << "x" << cam.height << "@" << cam.fps << "\n"
      << "preset: "      << cam.preset << "\n"
      << "depth_units_m: " << cam.depth_units << "\n";

    rs2::device dev = ctx.device;
    f << "\n# device\n";
    for (int i = 0; i < RS2_CAMERA_INFO_COUNT; ++i) {
        const auto ci = rs2_camera_info(i);
        if (dev.supports(ci))
            f << "device." << rs2_camera_info_to_string(ci) << ": " << dev.get_info(ci) << "\n";
    }

    f << "\n# streams (actual)\n";
    for (auto& sp : ctx.profile.get_streams()) {
        const std::string name = sp.stream_name();
        f << "stream." << name << ": " << rs2_format_to_string(sp.format()) << " @" << sp.fps() << "fps";
        if (auto vp = sp.as<rs2::video_stream_profile>()) {
            const rs2_intrinsics in = vp.get_intrinsics();
            f << " " << in.width << "x" << in.height << "\n"
              << "stream." << name << ".intrinsics: fx=" << in.fx << " fy=" << in.fy
              << " ppx=" << in.ppx << " ppy=" << in.ppy
              << " model=" << rs2_distortion_to_string(in.model) << " coeffs="
              << in.coeffs[0] << "," << in.coeffs[1] << "," << in.coeffs[2] << ","
              << in.coeffs[3] << "," << in.coeffs[4] << "\n";
        } else {
            f << "\n";
        }
    }

    // Read back from the device: what was actually in effect for this scan
    f << "\n# sensor options (actual)\n";
    auto ds = dev.first<rs2::depth_sensor>();
    f << "depth_scale_m: " << ds.get_depth_scale() << "\n";
    for (auto& s : dev.query_sensors()) {
        const std::string sname = s.supports(RS2_CAMERA_INFO_NAME) ? s.get_info(RS2_CAMERA_INFO_NAME) : "sensor";
        dump_options(f, sname + ".", s);
    }

    f << "\n# depth post-processing (depth aligned to colour before filtering)\n"
      << "filter_chain: threshold > to_disparity > spatial > temporal > to_depth > hole_fill  (decimation off)\n";
    dump_options(f, "filter.threshold.", filters.threshold);
    dump_options(f, "filter.spatial.",   filters.spatial);
    dump_options(f, "filter.temporal.",  filters.temporal);
    dump_options(f, "filter.hole_fill.", filters.hole_fill);

    f << "\n# tag detection\n"
      << "expected_tags: " << expected_tags << "\n"
      << "CAND_MAX_SIDE_RATIO: "   << CAND_MAX_SIDE_RATIO   << "\nCAND_MIN_SIDE_PX: " << CAND_MIN_SIDE_PX
      << "\nCAND_MAX_SIDE_PX: "    << CAND_MAX_SIDE_PX      << "\nCAND_MEDIAN_SIDE_TOL: " << CAND_MEDIAN_SIDE_TOL
      << "\nCAND_CELL_PX: "        << CAND_CELL_PX          << "\nCAND_MIN_CONTRAST: " << CAND_MIN_CONTRAST
      << "\nCAND_MAX_BORDER_RATIO: " << CAND_MAX_BORDER_RATIO << "\nCAND_MIN_SIDES_PASS: " << CAND_MIN_SIDES_PASS
      << "\nCAND_MIN_DATA_CELLS: " << CAND_MIN_DATA_CELLS   << "\nCAND_DEDUP_FRAC: " << CAND_DEDUP_FRAC
      << "\nFLATTEN_SIGMA_PX: "    << FLATTEN_SIGMA_PX      << "\nFLATTEN_USE_CLAHE: " << FLATTEN_USE_CLAHE
      << "\nFLATTEN_CLAHE_CLIP: "  << FLATTEN_CLAHE_CLIP    << "\n";
}

// ── IMU logging ───────────────────────────────────────────────────────────────
// Fed from the pipeline callback thread. The synced framesets only carry one
// motion sample per video frame, so every accel/gyro sample is caught here.
struct ImuLog {
    std::mutex    m;
    std::ofstream file;              // imu_stream.csv
    rs2_vector    accel{}, gyro{};   // latest samples
    double        gyro_mag_sum = 0.0;// |gyro| summed since the last take()
    int           gyro_mag_n   = 0;
    long long     n_accel = 0, n_gyro = 0;

    void add(const rs2::motion_frame& mf)
    {
        const rs2_vector d       = mf.get_motion_data();
        const bool       is_gyro = mf.get_profile().stream_type() == RS2_STREAM_GYRO;
        std::lock_guard<std::mutex> lk(m);
        if (file.is_open())
            file << (is_gyro ? "gyro," : "accel,")
                 << std::fixed << std::setprecision(3) << mf.get_timestamp() << ","
                 << mf.get_frame_number() << ","
                 << std::setprecision(6) << d.x << "," << d.y << "," << d.z << "\n";
        if (is_gyro) {
            gyro = d;
            gyro_mag_sum += std::sqrt(d.x * d.x + d.y * d.y + d.z * d.z);
            ++gyro_mag_n;
            ++n_gyro;
        } else {
            accel = d;
            ++n_accel;
        }
    }

    // Latest accel/gyro, and the mean gyro rate since the previous call
    // (the motion during this video frame), in rad/s.
    double take(rs2_vector& a, rs2_vector& g)
    {
        std::lock_guard<std::mutex> lk(m);
        a = accel;
        g = gyro;
        const double mag = gyro_mag_n > 0 ? gyro_mag_sum / gyro_mag_n
                                          : std::sqrt(g.x * g.x + g.y * g.y + g.z * g.z);
        gyro_mag_sum = 0.0;
        gyro_mag_n   = 0;
        return mag;
    }

    void close()
    {
        std::lock_guard<std::mutex> lk(m);
        file.close();
    }
};

// Starts depth + colour + IMU with recording, frames delivered to `callback`.
static void start_pipeline(PipelineCtx& ctx, const std::string& output_file, const CamConfig& cam,
                           std::function<void(rs2::frame)> callback)
{
    auto devices = ctx.rs_ctx.query_devices();
    if (devices.size() == 0) throw std::runtime_error("No RealSense device connected");
    ctx.device = devices[0];
    auto pre_ds = ctx.device.first<rs2::depth_sensor>();
    apply_depth_settings(pre_ds, cam);

    rs2::config cfg;
    cfg.enable_device(ctx.device.get_info(RS2_CAMERA_INFO_SERIAL_NUMBER));
    cfg.enable_stream(RS2_STREAM_DEPTH, 0, cam.width, cam.height, RS2_FORMAT_Z16,  cam.fps);
    cfg.enable_stream(RS2_STREAM_COLOR, 0, cam.width, cam.height, RS2_FORMAT_RGB8, cam.fps);
    cfg.enable_stream(RS2_STREAM_ACCEL, RS2_FORMAT_MOTION_XYZ32F);
    cfg.enable_stream(RS2_STREAM_GYRO,  RS2_FORMAT_MOTION_XYZ32F);
    cfg.enable_record_to_file(output_file);
    ctx.profile = ctx.pipe.start(cfg, callback);

    // Same librealsense recorder workaround as rs_marker: register a notification
    // callback so the recorder restores it on teardown.
    for (auto& s : ctx.profile.get_device().query_sensors())
        s.set_notifications_callback([](rs2::notification n) {
            std::cerr << "\n[camera] " << n.get_description() << "\n";
        });

    auto ds = ctx.profile.get_device().first<rs2::depth_sensor>();
    if (std::fabs(ds.get_depth_scale() - cam.depth_units) > 1e-9f) {
        std::cerr << "Depth units read back as " << ds.get_depth_scale()
                  << " after start, re-applying " << cam.depth_units << "\n";
        apply_depth_settings(ds, cam);
    }
}

// Fraction of pixels with a depth value (1 - holes).
static double depth_fill(const rs2::depth_frame& depth)
{
    const auto* p = static_cast<const uint16_t*>(depth.get_data());
    const size_t n = size_t(depth.get_width()) * depth.get_height();
    size_t valid = 0;
    for (size_t i = 0; i < n; ++i) valid += p[i] != 0;
    return n ? double(valid) / n : 0.0;
}

// ── Captures ──────────────────────────────────────────────────────────────────
// A candidate frame for the next capture, held (keep()) until it is saved.
struct Candidate {
    rs2::depth_frame       depth{rs2::frame{}};
    rs2::video_frame       color{rs2::frame{}};
    cv::Mat                color_bgr;   // clean copy (no overlay) for the PNG
    std::vector<Detection> detections;
    long long              frame    = -1;
    double                 ts_ms    = 0.0;
    double                 gyro_mag = 1e9;
    double                 fill     = 0.0;
    rs2_vector             accel{}, gyro{};
};

static std::string save_capture(const Candidate& c, int n, bool timed_out,
                                const std::string& session_root, const std::string& run_ts,
                                rs2::pointcloud& pc)
{
    const std::string name = run_ts + "_c" + std::to_string(n);
    const std::string dir  = make_session_dir(session_root, name);

    pc.map_to(c.color);
    rs2::points points = pc.calculate(c.depth);
    points.export_to_ply(dir + "/" + name + ".ply", c.color);

    std::ofstream csv = open_csv(dir + "/" + name + "_detections.csv");
    log_detections(csv, c.frame, c.ts_ms, c.detections, c.depth);

    write_imu_csv(dir + "/imu_c" + std::to_string(n) + ".csv", c.frame, c.ts_ms, c.accel, c.gyro);
    cv::imwrite(dir + "/" + name + "_color.png", c.color_bgr);

    int n_decoded = 0;
    for (const auto& d : c.detections) n_decoded += d.decoded;
    std::ofstream info(dir + "/scan_info.txt");
    info << "# rs_handheld capture (session settings: ../scan_info.txt)\n"
         << "session: " << run_ts << "\n"
         << "capture: " << n << "\n"
         << "frame: " << c.frame << "\n"
         << "color_timestamp_ms: " << std::fixed << std::setprecision(3) << c.color.get_timestamp() << "\n"
         << "color_frame_number: " << c.color.get_frame_number() << "\n"
         << "host_timestamp_ms: " << c.ts_ms << "\n"
         << std::setprecision(4)
         << "gyro_mean_rad_s: " << c.gyro_mag << "\n"
         << "steady_timeout: " << (timed_out ? 1 : 0) << "\n"
         << "depth_fill: " << c.fill << "\n"
         << "tags_decoded: " << n_decoded << "\n"
         << "tags_undecoded: " << c.detections.size() - n_decoded << "\n";
    return dir;
}

// ─────────────────────────────────────────────────────────────────────────────

int main(int argc, char* argv[])
{
    std::string output_dir     = ".";
    int         expected_tags  = 4;
    bool        debug_tags     = false;
    double      steady_rad_s   = 0.05;
    double      steady_timeout = 1.5;
    CamConfig   cam;

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if ((arg == "-D" || arg == "--dir") && i + 1 < argc)
            output_dir = argv[++i];
        else if ((arg == "-nTags" || arg == "--nTags") && i + 1 < argc)
            expected_tags = std::stoi(argv[++i]);
        else if (arg == "-debugTags" || arg == "--debugTags")
            debug_tags = true;
        else if (arg == "--steady" && i + 1 < argc)
            steady_rad_s = std::stod(argv[++i]);
        else if (arg == "--steady-timeout" && i + 1 < argc)
            steady_timeout = std::stod(argv[++i]);
        else if ((arg == "-r" || arg == "--res") && i + 1 < argc) {
            if (std::sscanf(argv[++i], "%dx%d", &cam.width, &cam.height) != 2) {
                std::cerr << "Bad resolution '" << argv[i] << "', expected WxH (e.g. 848x480)\n"; return 1;
            }
        }
        else if (arg == "--fps" && i + 1 < argc)
            cam.fps = std::stoi(argv[++i]);
        else if ((arg == "-u" || arg == "--units") && i + 1 < argc)
            cam.depth_units = std::stof(argv[++i]);
        else if ((arg == "-p" || arg == "--preset") && i + 1 < argc) {
            cam.preset = argv[++i];
            if (preset_value(cam.preset) < 0) {
                std::cerr << "Unknown preset '" << cam.preset << "'\n"; print_usage(argv[0]); return 1;
            }
        }
        else if (arg == "-h" || arg == "--help") { print_usage(argv[0]); return 0; }
        else { std::cerr << "Unknown argument: " << arg << "\n"; print_usage(argv[0]); return 1; }
    }

    std::string cmdline = argv[0];
    for (int i = 1; i < argc; ++i) cmdline += std::string(" ") + argv[i];

    // Check for the camera before creating the session folder
    PipelineCtx ctx;
    if (ctx.rs_ctx.query_devices().size() == 0) {
        std::cerr << "No RealSense device connected\n";
        return 1;
    }

    const std::string run_ts       = timestamp_str();
    const std::string session_root = make_session_dir(output_dir, run_ts);
    const std::string bag_file     = session_root + "/" + run_ts + ".db3";
    const std::string csv_file     = session_root + "/" + run_ts + "_detections.csv";
    const std::string frames_file  = session_root + "/frames.csv";
    const std::string imu_file     = session_root + "/imu_stream.csv";
    const std::string info_file    = session_root + "/scan_info.txt";

    std::ofstream csv = open_csv(csv_file);
    std::ofstream frames_csv(frames_file);
    frames_csv << "frame,host_ms,color_timestamp_ms,depth_timestamp_ms,color_frame_number,"
               << "depth_frame_number,gyro_mean_rad_s,depth_fill,tags_decoded\n";

    ImuLog imu;
    imu.file.open(imu_file);
    imu.file << "stream,timestamp_ms,frame_number,x,y,z\n";

    std::signal(SIGINT,  signal_handler);
    std::signal(SIGTERM, signal_handler);

    // Callback thread: motion samples → ImuLog, video framesets → queue for the
    // main loop. The queue holds 2; if display/detection falls behind, frames are
    // dropped from the live view only — the recorder still writes every frame.
    rs2::frame_queue video_q(2, true);
    auto on_frame = [&](rs2::frame f) {
        if (auto fs = f.as<rs2::frameset>()) {
            for (size_t i = 0; i < fs.size(); ++i)
                if (auto mf = fs[i].as<rs2::motion_frame>()) imu.add(mf);
            if (fs.first_or_default(RS2_STREAM_COLOR) && fs.first_or_default(RS2_STREAM_DEPTH))
                video_q.enqueue(fs);
        } else if (auto mf = f.as<rs2::motion_frame>()) {
            imu.add(mf);
        }
    };

    try {
        start_pipeline(ctx, bag_file, cam, on_frame);
    } catch (const std::exception& e) {
        std::cerr << "Failed to start RealSense pipeline: " << e.what() << "\n";
        return 1;
    }

    std::cout << "HANDHELD CAPTURE — AprilTag 36h11, all tags\n"
              << "Streams : Depth + Color " << cam.width << "x" << cam.height << "@" << cam.fps
              << " | Accel | Gyro (all samples logged)\n"
              << "Depth   : preset " << cam.preset << ", units " << cam.depth_units << " m\n"
              << "Session : " << session_root << "\n"
              << "Steady  : " << (steady_rad_s > 0
                                      ? "gyro < " + std::to_string(steady_rad_s) + " rad/s, timeout "
                                        + std::to_string(steady_timeout) + " s"
                                      : std::string("off (instant capture)")) << "\n"
              << "SPACE/c = capture, q/Esc = finish\n"
              << std::string(60, '-') << "\n";

    DepthFilters    filters;
    rs2::align      align_to_color(RS2_STREAM_COLOR);
    rs2::colorizer  colorizer;
    rs2::pointcloud pc;

    const char* RGB_WIN   = "RGB + markers (handheld)";
    const char* DEPTH_WIN = "Depth (handheld)";
    cv::namedWindow(RGB_WIN, cv::WINDOW_NORMAL);
    cv::resizeWindow(RGB_WIN, 1280, 720);
    cv::namedWindow(DEPTH_WIN, cv::WINDOW_NORMAL);
    cv::resizeWindow(DEPTH_WIN, 1280, 720);

    using clock = std::chrono::steady_clock;
    const auto t_start = clock::now();
    long long  frame_count = 0;
    int        n_captures  = 0;
    std::vector<std::string> capture_dirs;
    std::string timestamp_domain;

    bool              armed = false;
    clock::time_point armed_at;
    Candidate         best;             // steadiest frame since arming
    std::string       flash_msg;        // "Saved capture N", shown briefly
    clock::time_point flash_until;

    while (g_running) {
        rs2::frame f;
        if (!video_q.try_wait_for_frame(&f, 100)) {
            if (cv::waitKey(1) == 'q') break;
            continue;
        }
        rs2::frameset frames = align_to_color.process(f.as<rs2::frameset>());
        rs2::depth_frame raw_depth   = frames.get_depth_frame();
        rs2::video_frame color_frame = frames.get_color_frame();
        if (!raw_depth || !color_frame) continue;
        if (timestamp_domain.empty())
            timestamp_domain = rs2_timestamp_domain_to_string(color_frame.get_frame_timestamp_domain());

        rs2::depth_frame filtered = filters.process(raw_depth);
        rs2_vector accel, gyro;
        const double gyro_mag = imu.take(accel, gyro);
        const double ts_ms    = std::chrono::duration<double, std::milli>(clock::now() - t_start).count();
        const double fill     = depth_fill(filtered);

        cv::Mat color_bgr = to_bgr(color_frame);
        cv::Mat depth_bgr = depth_to_mat(colorizer.colorize(filtered));
        cv::Mat gray;
        cv::cvtColor(color_bgr, gray, cv::COLOR_BGR2GRAY);

        std::vector<std::vector<cv::Point2f>> filtered_out;
        auto detections = detect_all_markers(gray, expected_tags,
                                             debug_tags ? &filtered_out : nullptr);
        int n_decoded = 0;
        for (const auto& d : detections) n_decoded += d.decoded;
        if (!detections.empty())
            log_detections(csv, frame_count, ts_ms, detections, filtered);

        frames_csv << frame_count << "," << std::fixed << std::setprecision(3) << ts_ms << ","
                   << color_frame.get_timestamp() << "," << raw_depth.get_timestamp() << ","
                   << color_frame.get_frame_number() << "," << raw_depth.get_frame_number() << ","
                   << std::setprecision(5) << gyro_mag << "," << std::setprecision(4) << fill << ","
                   << n_decoded << "\n";

        // ── Capture: wait for a steady frame, else the steadiest by the timeout ──
        if (armed) {
            if (gyro_mag < best.gyro_mag) {
                best.depth      = filtered;
                best.color      = color_frame;
                best.depth.keep();
                best.color.keep();
                best.color_bgr  = color_bgr.clone();   // before the overlay is drawn
                best.detections = detections;
                best.frame      = frame_count;
                best.ts_ms      = ts_ms;
                best.gyro_mag   = gyro_mag;
                best.fill       = fill;
                best.accel      = accel;
                best.gyro       = gyro;
            }
            const bool steady    = steady_rad_s <= 0 || gyro_mag < steady_rad_s;
            const bool timed_out = std::chrono::duration<double>(clock::now() - armed_at).count() >= steady_timeout;
            if (steady || timed_out) {
                // A steady frame is always the one just stored as best
                const std::string dir = save_capture(best, ++n_captures, !steady, session_root, run_ts, pc);
                capture_dirs.push_back(dir);
                std::cout << "Capture " << n_captures << ": frame " << best.frame
                          << ", gyro " << std::setprecision(3) << best.gyro_mag << " rad/s"
                          << (steady ? "" : " (timeout — steadiest frame)")
                          << ", " << n_decoded << " tags decoded → " << dir << "\n";
                flash_msg   = "Saved capture " + std::to_string(n_captures) + (steady ? "" : " (not steady)");
                flash_until = clock::now() + std::chrono::milliseconds(1200);
                armed = false;
                best  = Candidate{};
            }
        }

        // ── Overlay ──────────────────────────────────────────────────────────────
        if (debug_tags) {
            draw_rejected(color_bgr, filtered_out);
            draw_detection_counts(color_bgr, detections, filtered_out.size());
        }
        draw_detections(color_bgr, detections);

        const bool is_steady = steady_rad_s <= 0 || gyro_mag < steady_rad_s;
        std::ostringstream status;
        status << "captures " << n_captures << "   tags " << n_decoded
               << "   depth " << int(fill * 100) << "%   gyro "
               << std::fixed << std::setprecision(3) << gyro_mag << " rad/s";
        cv::putText(color_bgr, status.str(), cv::Point(10, 30),
                    cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(255, 255, 255), 2);
        cv::putText(color_bgr, is_steady ? "STEADY" : "MOVING", cv::Point(10, 62),
                    cv::FONT_HERSHEY_SIMPLEX, 0.8,
                    is_steady ? cv::Scalar(0, 220, 0) : cv::Scalar(0, 140, 255), 2);
        if (armed)
            cv::putText(color_bgr, "ARMED - hold still", cv::Point(150, 62),
                        cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(0, 220, 255), 2);
        else if (clock::now() < flash_until)
            cv::putText(color_bgr, flash_msg, cv::Point(150, 62),
                        cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(0, 255, 0), 2);
        cv::putText(color_bgr, "SPACE: capture   q: finish", cv::Point(10, color_bgr.rows - 40),
                    cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(255, 255, 255), 1);

        cv::imshow(RGB_WIN, color_bgr);
        cv::imshow(DEPTH_WIN, depth_bgr);
        const int key = cv::waitKey(1);
        if (key == 'q' || key == 27) break;
        if ((key == ' ' || key == 'c') && !armed) {
            armed    = true;
            armed_at = clock::now();
            best     = Candidate{};
        }

        ++frame_count;
    }

    best = Candidate{};   // drop held frames before the stream stops

    // ── Session configuration (read from the device, so before stop) ─────────
    {
        long long n_accel, n_gyro;
        {
            std::lock_guard<std::mutex> lk(imu.m);
            n_accel = imu.n_accel;
            n_gyro  = imu.n_gyro;
        }
        const double run_s = std::chrono::duration<double>(clock::now() - t_start).count();
        std::ostringstream r;
        r << "mode: handheld\n"
          << "session: " << run_ts << "\n"
          << "frames_processed: " << frame_count << "\n"
          << "session_duration_s: " << std::fixed << std::setprecision(3) << run_s << "\n"
          << std::defaultfloat << std::setprecision(6)
          << "timestamp_domain: " << timestamp_domain << "\n"
          << "imu_accel_samples: " << n_accel << "\nimu_gyro_samples: " << n_gyro << "\n"
          << "steady_rad_s: " << steady_rad_s << "\nsteady_timeout_s: " << steady_timeout << "\n"
          << "record: " << bag_file << "\ncsv: " << csv_file << "\n"
          << "frames_csv: " << frames_file << "\nimu_stream: " << imu_file << "\n"
          << "captures: " << n_captures << "\n";
        for (const auto& d : capture_dirs) r << "capture_dir: " << d << "\n";
        write_scan_info(info_file, cmdline, cam, ctx, filters, expected_tags, r.str());
    }

    ctx.pipe.stop();
    ctx.profile = rs2::pipeline_profile{};  // destroys the recorder → .db3 closed
    imu.close();
    cv::destroyAllWindows();

    std::cout << "\n" << std::string(60, '-') << "\n"
              << "Frames   : " << frame_count << "\n"
              << "Captures : " << n_captures << "\n"
              << "Session  : " << session_root << "\n"
              << "Record   : " << bag_file << "\n"
              << "IMU      : " << imu_file << "\n"
              << "Config   : " << info_file << "\n";
    return 0;
}
