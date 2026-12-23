// 大作业：solver 实现（装甲板 3D 建模 + PnP 解算）
// 你需要按 solver.hpp 中的接口完成：
//   1. 构造函数：从 config_path 的 yaml 读取相机内参 camera_matrix 与畸变系数
//      distort_coeffs，并建立装甲板 3D 模型 object_points_
//      （局部系：x=法线、y=水平、z=竖直向上；尺寸：宽 0.133m、高 0.057m）
//   2. solve()：对传入的 Armor 用 solvePnP 解算，把结果写入
//      armor.xyz_in_camera（位置，m）与 armor.ypr_in_camera（旋转矩阵）
//   3. project_armor()：把装甲板 3D 模型投影回图像，得到四个角点的像素坐标

#include "solver.hpp"

#include <yaml-cpp/yaml.h>

#include <stdexcept>
#include <vector>

namespace auto_aim
{
Solver::Solver(const std::string & config_path)
{
  // TODO(作业): 读取 yaml 中的 camera_matrix / distort_coeffs，构建 object_points_
  auto yaml = YAML::LoadFile(config_path);

  // 读取相机内参和畸变系数
  auto camera_matrix = yaml["camera_matrix"].as<std::vector<double>>();
  auto distort_coeffs = yaml["distort_coeffs"].as<std::vector<double>>();

  if (camera_matrix.size() != 9) {
    throw std::runtime_error("相机内参个数不符");
  }
  if (distort_coeffs.size() != 5) {
    throw std::runtime_error("畸变系数个数不符");
  }

  camera_matrix_ = cv::Mat(3, 3, CV_64F);
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      camera_matrix_.at<double>(i, j) = camera_matrix[i * 3 + j];
    }
  }

  distort_coeffs_ = cv::Mat(1, 5, CV_64F);
  for (int i = 0; i < 5; i++) {
    distort_coeffs_.at<double>(0, i) = distort_coeffs[i];
  }

  float half_width = 0.133f / 2;
  float half_height = 0.057f / 2;

  object_points_.push_back(cv::Point3f(0.0f, half_width, half_height));
  object_points_.push_back(cv::Point3f(0.0f, -half_width, half_height));
  object_points_.push_back(cv::Point3f(0.0f, -half_width, -half_height));
  object_points_.push_back(cv::Point3f(0.0f, half_width, -half_height));
}

void Solver::solve(Armor & armor) const
{
  // TODO(作业): solvePnP，写入 armor.xyz_in_camera / armor.ypr_in_camera

  armor.xyz_in_camera.setZero();
  armor.ypr_in_camera.setIdentity();

  if (armor.points.size() != 4) {
    throw std::runtime_error("装甲板角点数量不正确");
  }

  cv::Vec3d r_vec, t_vec;
  bool pnp_success = cv::solvePnP(
    object_points_, armor.points, camera_matrix_, distort_coeffs_,
    r_vec, t_vec, false,cv::SOLVEPNP_IPPE);

  if (!pnp_success) {
    throw std::runtime_error("装甲板位姿解算失败");
  }

  cv::Mat R;
  cv::Rodrigues(r_vec, R);

  cv::cv2eigen(t_vec, armor.xyz_in_camera);
  cv::cv2eigen(R, armor.ypr_in_camera);
}

std::vector<cv::Point2f> Solver::project_armor(const Armor & armor) const
{
  // TODO(作业): 可调用下方重载
  return project_armor(armor.xyz_in_camera, armor.ypr_in_camera);
}

std::vector<cv::Point2f> Solver::project_armor(
  const Eigen::Vector3d & xyz_in_camera, const Eigen::Matrix3d & ypr_in_camera) const
{
  // TODO(作业): projectPoints 投影，返回四个角点像素坐标
  cv::Mat R;
  cv::eigen2cv(ypr_in_camera, R);

  cv::Mat r_vec;
  cv::Rodrigues(R, r_vec);

  cv::Vec3d t_vec(xyz_in_camera[0], xyz_in_camera[1], xyz_in_camera[2]);
  std::vector<cv::Point2f> points;

  cv::projectPoints(
    object_points_, r_vec, t_vec,
    camera_matrix_, distort_coeffs_, points);
  return points;
}

}  // namespace auto_aim
