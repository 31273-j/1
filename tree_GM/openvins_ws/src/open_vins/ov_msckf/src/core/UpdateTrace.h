#ifndef OV_MSCKF_UPDATE_TRACE_H
#define OV_MSCKF_UPDATE_TRACE_H

#include <Eigen/Core>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <mutex>
#include <string>
#include <unistd.h>

namespace ov_msckf {

// 只在录包入口设置目录时写诊断。相机和 IMU 的时钟列可分别对齐图像和原始位姿。
class UpdateTrace {
public:
  static UpdateTrace &instance() {
    static UpdateTrace trace;
    return trace;
  }
  bool enabled() const { return directory != nullptr && *directory != '\0'; }
  static double missing() { return std::numeric_limits<double>::quiet_NaN(); }

  void write(double camera_time, double imu_time, double previous_state_time, const char *stage,
             const Eigen::Vector3d &before, const Eigen::Vector3d &after, int input_count = -1, int used_count = -1,
             double disparity = missing(), int disparity_passed = -1, double chi2 = missing(), double chi2_limit = missing(),
             double speed = missing(), double speed_limit = missing()) {
    std::lock_guard<std::mutex> lock(mutex);
    if (failed) return;
    if (file == nullptr) {
      const auto path = std::string(directory) + "/update-trace-" + std::to_string(std::llround(camera_time * 1e9)) + "-" +
                        std::to_string(getpid()) + ".csv";
      // 独占创建，重复回放也不覆盖已有诊断。使用标准缓冲，避免逐行刷新占用相机更新线程。
      file = std::fopen(path.c_str(), "wx");
      if (file == nullptr || std::fputs("camera_stamp_s,imu_stamp_s,previous_state_camera_stamp_s,stage,"
                                        "before_x_m,before_y_m,before_z_m,after_x_m,after_y_m,after_z_m,"
                                        "input_features,used_features,disparity_px,disparity_passed,chi2,chi2_limit,"
                                        "speed_mps,speed_limit_mps\n", file) < 0) {
        disable();
        return;
      }
    }
    // 未执行的计数记为 -1，未计算的浮点量记为 nan，与有效的零修正区分。
    if (std::fprintf(file, "%.9f,%.9f,%.9f,%s,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%d,%d,%.8g,%d,%.8g,%.8g,%.8g,%.8g\n",
                     camera_time, imu_time, previous_state_time, stage, before.x(), before.y(), before.z(),
                     after.x(), after.y(), after.z(), input_count, used_count, disparity, disparity_passed,
                     chi2, chi2_limit, speed, speed_limit) < 0) disable();
  }

private:
  UpdateTrace() = default;
  ~UpdateTrace() {
    if (file != nullptr && std::fclose(file) != 0 && !failed) std::perror("[OpenVINS] update trace");
  }
  void disable() {
    failed = true;
    std::perror("[OpenVINS] update trace");
  }
  const char *const directory = std::getenv("OPENVINS_UPDATE_TRACE_DIR");
  std::mutex mutex;
  std::FILE *file = nullptr;
  bool failed = false;
};
} // namespace ov_msckf
#endif
