// ============================================================
// 大作业：主程序 standard
// 目标：detector -> solver 整条链路：识别敌方红色装甲板，并标记出
//       四块装甲板位置（识别到的主装甲板标识不得同于其他装甲板）。
//
// 你需要完成（可参考 tests/smoke_test.cpp 的模块用法）：
//   1. 构造 auto_aim::Detector 与 auto_aim::Solver（都传入 config_path）
//   2. 输入源：按 yaml 的 source_type 切换
//        - "hikrobot"：io::Camera（海康相机，封装见 io/camera.hpp）
//        - "video"    ：cv::VideoCapture（离线视频）
//      封装成统一读取函数（如 read_frame(cv::Mat &)）
//   3. 主循环：
//        - 读帧 -> detector.detect(img) 得到候选装甲板
//        - 选置信度最高的一块 -> solver.solve() 解出相机系下位姿
//        - 画出识别到的装甲板（solver.project_armor 投影回图像）
//        - 以识别到的装甲板为基准，推出车体上其余三块装甲板并画出
//          （车体中心到装甲板中心距离 0.210m，绕车体竖直轴旋转 90/180/270 度）
//        - cv::imshow 显示，Esc 或 q 退出
//   4. 在 CMakeLists.txt 中把 standard 可执行目标加回来
//
// 提示：
//   - tools::draw_points / tools::logger 可直接使用
//   - 离线视频建议按帧率限速播放（避免几秒就播完）
//   - 识别不到时先检查 configs/auto_aim.yaml 的 enemy_color 与 threshold
// ============================================================

#include <opencv2/opencv.hpp>
#include <string>

#include "io/camera.hpp"
#include "tasks/auto_aim/armor.hpp"
#include "tasks/auto_aim/detector.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tools/exiter.hpp"
#include "tools/img_tools.hpp"
#include "tools/logger.hpp"
#include "tools/yaml.hpp"

#include <chrono>
#include <cmath>
#include <stdexcept>

const std::string keys =
        "{help h usage ? |                        | 输出命令行参数说明}"
        "{@config-path   | configs/auto_aim.yaml | 位置参数，yaml配置文件路径 }";

Eigen::Matrix3d rotation_about_z(double degree);

int main(int argc, char *argv[]) {
    tools::Exiter exiter;

    cv::CommandLineParser cli(argc, argv, keys);
    auto config_path = cli.get<std::string>(0);
    if (cli.has("help") || config_path.empty()) {
        cli.printMessage();
        return 0;
    }

    auto yaml = tools::load(config_path);

    auto source_type = yaml["source_type"].as<std::string>();
    auto video_path = yaml["video_path"].as<std::string>();

    // TODO(作业): 从这里开始实现——
    //   1. 构造 Detector / Solver
    //   2. 实现输入源与 read_frame
    //   3. 主循环：识别 -> 解算 -> 绘制四块装甲板 -> 显示
    //   4. Esc/q 退出，释放资源

    auto_aim::Detector detector(config_path);
    auto_aim::Solver solver(config_path);

    bool is_video = (source_type == "video");
    if (source_type != "video" && source_type != "hikrobot") {
        throw std::runtime_error("输入源类型错误");
    }

    cv::VideoCapture cap;
    io::Camera *camera = nullptr; // 海康相机指针
    bool video_loop = false;
    int video_delay_ms = 1;

    if (is_video) {
        cap.open(video_path);
        if (!cap.isOpened()) {
            throw std::runtime_error("无法打开视频文件");
        }

        video_loop = yaml["video_loop"].as<bool>();

        auto playback_fps = yaml["video_playback_fps"].as<double>();
        if (playback_fps <= 0) playback_fps = 30.0;
        video_delay_ms = 1000 / playback_fps;
        if (video_delay_ms < 1) video_delay_ms = 1;
    } else {
        camera = new io::Camera(config_path);
    }

    double armor_distance = 0.210; // 车体中心到装甲板中心的距离，单位：米

    cv::Mat img;
    while (!exiter.exit()) {
        if (is_video) {
            if (!cap.read(img)) {
                // 不循环播放
                if (!video_loop) break;
                // 循环播放
                cap.release();
                if (!cap.open(video_path)) break;
                if (!cap.read(img)) break;
            }
        } else {
            std::chrono::steady_clock::time_point timestamp;
            camera->read(img, timestamp);
            if (img.empty()) break;
        }

        // 遍历找置信度最大的装甲板
        auto armors = detector.detect(img);
        if (!armors.empty()) {
            auto_aim::Armor *best = &armors.front();
            for (auto &armor: armors) {
                if (armor.confidence > best->confidence) {
                    best = &armor;
                }
            }

            // 解算主装甲板的位置和旋转
            solver.solve(*best);

            if (best->xyz_in_camera.z() > 0) {
                Eigen::Vector3d center =
                        best->xyz_in_camera + armor_distance * best->ypr_in_camera.col(0);

                for (int i = 1; i <= 3; i++) {
                    double degree = i * 90.0;
                    Eigen::Matrix3d R = best->ypr_in_camera * rotation_about_z(degree);
                    Eigen::Vector3d xyz = center - armor_distance * R.col(0);

                    // 黄色画出推算出来的装甲板
                    auto points = solver.project_armor(xyz, R);
                    tools::draw_points(img, points, {0, 255, 255}, 2);
                }

                // 绿色画出主装甲板
                auto main_points = solver.project_armor(*best);
                tools::draw_points(img, main_points, {0, 255, 0}, 2);
            }
        }

        cv::imshow("standard", img);
        int key = cv::waitKey(is_video ? video_delay_ms : 1);
        if (key == 27 || key == 'q' || key == 'Q') break;
    }

    // 释放资源
    if (cap.isOpened()) cap.release();
    if (camera != nullptr) delete camera;
    cv::destroyAllWindows();

    return 0;
}

Eigen::Matrix3d rotation_about_z(double degree) {
    double rad = degree * CV_PI / 180.0;
    double c = std::cos(rad);
    double s = std::sin(rad);

    Eigen::Matrix3d R;
    R << c, -s, 0,
        s, c, 0,
        0, 0, 1;
    return R;
}
