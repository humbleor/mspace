#include <ros/ros.h>
#include <geometry_msgs/Vector3.h>
#include <geometry_msgs/PoseStamped.h>
#include <visualization_msgs/MarkerArray.h>
#include <sensor_msgs/PointCloud2.h>
#include <nav_msgs/Odometry.h>
#include "drone_detect_lidar/TreeDetection.h"
#include "drone_detect_lidar/TreeRelativePose.h"
#include "drone_detect_lidar/triangle_matcher.h"

#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <Eigen/Eigen>
#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_map>
#include <mutex>

/**
 * @brief 基于三角形哈希匹配的多机相对定位节点
 *
 * 流程 (参考 HashReg):
 *   第0步: 距离过滤 — 两机间距超过阈值则跳过
 *   第1步: 收集自身 + 邻居 TreeDetection
 *   第2步: 三角形哈希匹配 + 投票验证
 *     2a: 构造非退化三角形 (三边长排序 + 等腰/等边剔除)
 *     2b: 自身三角形建哈希表，邻居三角形粗糙匹配 (11^3 voxel 搜索)
 *     2c: 投票验证 — 每个候选对求变换，选一致性最好的
 *     2d: 保留最佳候选的一对一树对
 *   第3步: 数量检查 — 最少共有树数量
 *   第4步: 2D SVD 闭式解 — 求 (dx, dy, yaw)
 *   第5步: 质量检查和多帧一致性验证
 *   第6步: 发布 tree_pose_error
 */

using drone_detect_lidar::Triangle2D;
using drone_detect_lidar::TriMatch;
using drone_detect_lidar::TriKey;
using drone_detect_lidar::TriKeyHash;
using drone_detect_lidar::TriangleMatchConfig;

namespace {
using drone_detect_lidar::Tree;
using drone_detect_lidar::TreeDetection;

// TrunkMapper caps cylinder tilt at 30 deg; ignore degenerate or near-horizontal axes.
constexpr double kMinAxisZ = 0.819;  // cos(35 deg)

bool hasValidAxis(const Tree& tree) {
  const Eigen::Vector3d raw(tree.axis_x, tree.axis_y, tree.axis_z);
  if (!raw.allFinite()) return false;
  const double n = raw.norm();
  return n > 1e-6 && std::abs(raw.z()) / n >= kMinAxisZ;
}

Eigen::Vector3d unitAxis(const Tree& tree) {
  if (!hasValidAxis(tree)) return Eigen::Vector3d::UnitZ();
  Eigen::Vector3d axis(tree.axis_x, tree.axis_y, tree.axis_z);
  axis.normalize();
  return axis.z() < 0.0 ? -axis : axis;
}

double zTop(const Tree& tree, const Eigen::Vector3d& axis) {
  return tree.z_base + std::max(0.0, tree.height) * axis.z();
}

// Evaluate trunk center XY at height z, clamped to the observed segment [z_base, z_top].
Eigen::Vector2d xyAtZ(const Tree& tree, double z, double* z_clamped_out = nullptr) {
  if (!(tree.height > 0.0) || !std::isfinite(tree.z_base) || !std::isfinite(z)) {
    if (z_clamped_out) *z_clamped_out = std::numeric_limits<double>::quiet_NaN();
    return Eigen::Vector2d(tree.x, tree.y);
  }
  const Eigen::Vector3d axis = unitAxis(tree);
  const double z_hi = zTop(tree, axis);
  const double z_clamped = std::min(z_hi, std::max(tree.z_base, z));
  if (z_clamped_out) *z_clamped_out = z_clamped;
  const double scale = (z_clamped - tree.z_base) / axis.z();
  return Eigen::Vector2d(tree.x + scale * axis.x(), tree.y + scale * axis.y());
}

// Midpoint of vertical overlap (or closest endpoints if disjoint); NaN if heights are missing.
double pairEvalZ(const Tree& a, const Tree& b) {
  if (!(a.height > 0.0 && b.height > 0.0) ||
      !std::isfinite(a.z_base) || !std::isfinite(b.z_base))
    return std::numeric_limits<double>::quiet_NaN();
  const double a_hi = zTop(a, unitAxis(a));
  const double b_hi = zTop(b, unitAxis(b));
  return 0.5 * (std::max(a.z_base, b.z_base) + std::min(a_hi, b_hi));
}

double medianValue(std::vector<double>& values) {
  const size_t mid = values.size() / 2;
  std::nth_element(values.begin(), values.begin() + mid, values.end());
  return values[mid];
}

double commonSliceZ(const std::vector<Tree>& self_trees, const std::vector<Tree>& neighbor_trees) {
  auto collect = [](const std::vector<Tree>& trees, std::vector<double>& lo, std::vector<double>& hi) {
    lo.reserve(trees.size());
    hi.reserve(trees.size());
    for (const auto& t : trees) {
      if (!(t.height > 0.0) || !std::isfinite(t.z_base)) continue;
      lo.push_back(t.z_base);
      hi.push_back(zTop(t, unitAxis(t)));
    }
  };
  std::vector<double> s_lo, s_hi, n_lo, n_hi;
  collect(self_trees, s_lo, s_hi);
  collect(neighbor_trees, n_lo, n_hi);
  if (s_lo.empty() || n_lo.empty())
    return std::numeric_limits<double>::quiet_NaN();
  return 0.5 * (std::max(medianValue(s_lo), medianValue(n_lo)) +
                std::min(medianValue(s_hi), medianValue(n_hi)));
}

bool duplicateStem(const Tree& a, const Tree& b) {
  if (!(a.diameter > 0 && b.diameter > 0 && a.height > 0 && b.height > 0) ||
      !std::isfinite(a.z_base) || !std::isfinite(b.z_base))
    return false;
  const double radius = 0.5 * std::min(a.diameter, b.diameter);
  const double a_hi = zTop(a, unitAxis(a));
  const double b_hi = zTop(b, unitAxis(b));
  const double a_span = a_hi - a.z_base;
  const double b_span = b_hi - b.z_base;
  const double overlap = std::min(a_hi, b_hi) - std::max(a.z_base, b.z_base);
  if (overlap < 0.5 * std::min(a_span, b_span))
    return false;
  const double z_ov = 0.5 * (std::max(a.z_base, b.z_base) + std::min(a_hi, b_hi));
  return (xyAtZ(a, z_ov) - xyAtZ(b, z_ov)).norm() < radius;
}

// Work on a single UAV snapshot. Never change the published map or mix frames.
TreeDetection::ConstPtr fuseDuplicateTrees(const TreeDetection::ConstPtr& msg) {
  std::vector<const Tree*> ordered;
  ordered.reserve(msg->trees.size());
  for (const auto& tree : msg->trees)
    ordered.push_back(&tree);
  // Stable track order resolves ambiguous A-B-C chains independently of delivery order.
  std::stable_sort(ordered.begin(), ordered.end(),
                   [](const Tree* a, const Tree* b) { return a->id < b->id; });

  using Group = std::vector<const Tree*>;
  std::vector<Group> groups;
  for (const Tree* tree : ordered) {
    auto group = std::find_if(groups.begin(), groups.end(), [&](const Group& g) {
      return std::all_of(g.begin(), g.end(), [&](const Tree* other) {
        return duplicateStem(*tree, *other);
      });
    });
    if (group == groups.end())
      groups.push_back({tree});
    else
      group->push_back(tree);
  }
  if (groups.size() == msg->trees.size())
    return msg;

  TreeDetection::Ptr fused(new TreeDetection);
  fused->header = msg->header;
  fused->drone_id = msg->drone_id;
  fused->odometry = msg->odometry;
  fused->trees.reserve(groups.size());
  for (const Group& group : groups) {
    // Keep the most reliable track's metadata. Duplicates must not add confidence.
    const Tree* best = group.front();
    for (const Tree* tree : group) {
      if (std::tie(tree->confidence, tree->height) > std::tie(best->confidence, best->height))
        best = tree;
    }
    fused->trees.push_back(*best);
    if (group.size() == 1) continue;

    bool any_axis = false;
    double axis_weight_sum = 0.0;
    Eigen::Vector3d axis_accum = Eigen::Vector3d::Zero();
    for (const Tree* tree : group) {
      if (!hasValidAxis(*tree)) continue;
      any_axis = true;
      const double w = std::max(0.0, tree->confidence);
      axis_weight_sum += w;
      axis_accum += w * unitAxis(*tree);
    }
    Eigen::Vector3d fused_axis = unitAxis(*best);
    if (any_axis && axis_weight_sum > 0.0 && axis_accum.norm() > 1e-6) {
      Eigen::Vector3d cand = axis_accum.normalized();
      if (cand.z() < 0.0) cand = -cand;
      if (cand.z() >= kMinAxisZ) fused_axis = cand;
    }

    double sum = 0.0;
    Eigen::Vector2d center_base = Eigen::Vector2d::Zero();
    for (const Tree* tree : group) {
      const double weight = std::max(0.0, tree->confidence);
      sum += weight;
      const double z_ov = pairEvalZ(*tree, *best);
      double z_used = best->z_base;
      const Eigen::Vector2d p_ov = xyAtZ(*tree, z_ov, &z_used);
      Eigen::Vector2d p_at_best_base = p_ov;
      if (std::isfinite(z_used) && std::isfinite(best->z_base)) {
        const double scale = (z_used - best->z_base) / fused_axis.z();
        p_at_best_base -= scale * fused_axis.head<2>();
      }
      center_base += weight * p_at_best_base;
    }
    if (sum > 0.0) {
      fused->trees.back().x = center_base.x() / sum;
      fused->trees.back().y = center_base.y() / sum;
      if (any_axis) {
        fused->trees.back().axis_x = fused_axis.x();
        fused->trees.back().axis_y = fused_axis.y();
        fused->trees.back().axis_z = fused_axis.z();
      }
    }
  }
  return fused;
}

struct PlanarEstimate {
  ros::Time self_stamp, neighbor_stamp;
  double x = 0., y = 0., yaw = 0.;
  bool valid() const { return !self_stamp.isZero() && !neighbor_stamp.isZero(); }
};

struct MatchHistory {
  ros::Time self_stamp, neighbor_stamp;
  PlanarEstimate accepted, pending;
};
}  // namespace

class TreeLocNode {
public:
  TreeLocNode(ros::NodeHandle& nh)
    : nh_(nh), has_self_trees_(false), has_neighbor_trees_(false),
      has_self_odom_(false), has_neighbor_odom_(false), last_fitness_(1e6),
      tri_frame_counter_(0) {

    loadParameters();

    self_tree_sub_ = nh_.subscribe("self_tree_detection", 10,
                                   &TreeLocNode::selfTreeCallback, this);
    neighbor_tree_sub_ = nh_.subscribe("neighbor_tree_detection", 10,
                                       &TreeLocNode::neighborTreeCallback, this);
    self_odom_sub_ = nh_.subscribe("self_odom", 100,
                                   &TreeLocNode::selfOdomCallback, this);
    neighbor_odom_sub_ = nh_.subscribe("neighbor_odom", 100,
                                       &TreeLocNode::neighborOdomCallback, this);

    tree_pose_error_pub_ = nh_.advertise<geometry_msgs::Vector3>("tree_pose_error", 10);
    tree_relative_pose_pub_ = nh_.advertise<geometry_msgs::PoseStamped>("tree_relative_pose", 10);
    tree_relative_pose_msg_pub_ = nh_.advertise<drone_detect_lidar::TreeRelativePose>("tree_relative_pose_msg", 10);
    matched_tree_pairs_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("matched_tree_pairs", 10);
    tri_descriptors_pub_ = nh_.advertise<visualization_msgs::MarkerArray>("tri_descriptors", 10);

    compute_timer_ = nh_.createTimer(ros::Duration(1.0 / compute_frequency_),
                                     &TreeLocNode::computeTimerCallback, this);

    ROS_INFO("[TreeLocNode] Initialized for drone_%d", drone_id_);
  }

private:
  ros::NodeHandle& nh_;
  ros::Subscriber self_tree_sub_;
  ros::Subscriber neighbor_tree_sub_;
  ros::Subscriber self_odom_sub_;
  ros::Subscriber neighbor_odom_sub_;
  ros::Publisher tree_pose_error_pub_;
  ros::Publisher tree_relative_pose_pub_;
  ros::Publisher tree_relative_pose_msg_pub_;
  ros::Publisher matched_tree_pairs_pub_;
  ros::Publisher tri_descriptors_pub_;
  ros::Timer compute_timer_;

  int drone_id_;
  double compute_frequency_;
  int tri_rebuild_interval_;
  int tri_frame_counter_;
  double drone_dist_threshold_;
  int min_common_trees_;
  double max_translation_;
  double max_yaw_deg_;
  double max_match_residual_;
  double max_centroid_dist_;
  double max_source_age_;
  double max_clock_skew_;
  bool merge_duplicate_trees_;
  bool temporal_consistency_;
  double temporal_translation_m_, temporal_yaw_deg_, temporal_window_s_;
  std::unordered_map<uint32_t, MatchHistory> histories_;
  ros::Time last_check_;

  // Triangle matching parameters (HashReg style)
  TriangleMatchConfig tri_config_;

  std::mutex data_mutex_;
  bool has_self_trees_, has_neighbor_trees_;
  bool has_self_odom_, has_neighbor_odom_;
  drone_detect_lidar::TreeDetection::ConstPtr self_trees_;
  drone_detect_lidar::TreeDetection::ConstPtr neighbor_trees_;
  nav_msgs::Odometry::ConstPtr self_odom_;
  nav_msgs::Odometry::ConstPtr neighbor_odom_;
  double last_fitness_;

  void loadParameters() {
    nh_.param("drone_id", drone_id_, 0);
    nh_.param("compute_frequency", compute_frequency_, 5.0);
    nh_.param("tri_rebuild_interval", tri_rebuild_interval_, 5);
    nh_.param("drone_dist_threshold", drone_dist_threshold_, 10.0);
    nh_.param("min_common_trees", min_common_trees_, 4);
    nh_.param("max_translation", max_translation_, 3.0);
    nh_.param("max_yaw_deg", max_yaw_deg_, 20.0);
    nh_.param("max_match_residual", max_match_residual_, 0.5);
    nh_.param("max_centroid_dist", max_centroid_dist_, 3.0);
    nh_.param("max_source_age", max_source_age_, 0.0);
    nh_.param("max_clock_skew", max_clock_skew_, 0.5);
    nh_.param("merge_duplicate_trees", merge_duplicate_trees_, true);
    nh_.param("temporal_consistency", temporal_consistency_, true);
    nh_.param("temporal_translation_m", temporal_translation_m_, 0.20);
    nh_.param("temporal_yaw_deg", temporal_yaw_deg_, 3.0);
    nh_.param("temporal_window_s", temporal_window_s_, 6.0);
    if (!std::isfinite(max_clock_skew_) || max_clock_skew_ < 0.0) max_clock_skew_ = 0.0;
    if (!std::isfinite(temporal_window_s_) || temporal_window_s_ <= 0.0) temporal_window_s_ = 6.0;

    nh_.param("triangle_knn", tri_config_.triangle_knn, tri_config_.triangle_knn);
    nh_.param("triangle_min_side", tri_config_.triangle_min_side, tri_config_.triangle_min_side);
    nh_.param("triangle_max_side", tri_config_.triangle_max_side, tri_config_.triangle_max_side);
    nh_.param("isosceles_threshold", tri_config_.isosceles_threshold, tri_config_.isosceles_threshold);
    nh_.param("equilateral_threshold", tri_config_.equilateral_threshold, tri_config_.equilateral_threshold);
    nh_.param("rough_dis_ratio", tri_config_.rough_dis_ratio, tri_config_.rough_dis_ratio);
    nh_.param("geom_verify_dist", tri_config_.geom_verify_dist, tri_config_.geom_verify_dist);
  }

  void selfTreeCallback(const drone_detect_lidar::TreeDetection::ConstPtr& msg) {
    try {
      const auto trees = merge_duplicate_trees_ ? fuseDuplicateTrees(msg) : msg;
      std::lock_guard<std::mutex> lock(data_mutex_);
      self_trees_ = trees;
      has_self_trees_ = true;
    } catch (const std::exception& e) {
      ROS_ERROR_THROTTLE(2.0, "[TreeLocNode] Exception in selfTreeCallback: %s", e.what());
    }
  }

  void neighborTreeCallback(const drone_detect_lidar::TreeDetection::ConstPtr& msg) {
    try {
      const auto trees = merge_duplicate_trees_ ? fuseDuplicateTrees(msg) : msg;
      std::lock_guard<std::mutex> lock(data_mutex_);
      neighbor_trees_ = trees;
      has_neighbor_trees_ = true;
    } catch (const std::exception& e) {
      ROS_ERROR_THROTTLE(2.0, "[TreeLocNode] Exception in neighborTreeCallback: %s", e.what());
    }
  }

  void selfOdomCallback(const nav_msgs::Odometry::ConstPtr& msg) {
    try {
      std::lock_guard<std::mutex> lock(data_mutex_);
      self_odom_ = msg;
      has_self_odom_ = true;
    } catch (const std::exception& e) {
      ROS_ERROR_THROTTLE(2.0, "[TreeLocNode] Exception in selfOdomCallback: %s", e.what());
    }
  }

  void neighborOdomCallback(const nav_msgs::Odometry::ConstPtr& msg) {
    try {
      std::lock_guard<std::mutex> lock(data_mutex_);
      neighbor_odom_ = msg;
      has_neighbor_odom_ = true;
    } catch (const std::exception& e) {
      ROS_ERROR_THROTTLE(2.0, "[TreeLocNode] Exception in neighborOdomCallback: %s", e.what());
    }
  }

  // ===== Triangle construction (HashReg build_stdesc style) =====
  std::vector<Triangle2D, Eigen::aligned_allocator<Triangle2D>>
  buildTriangles(const std::vector<Eigen::Vector2d>& pts) {
    std::vector<Triangle2D, Eigen::aligned_allocator<Triangle2D>> tris;
    size_t N = pts.size();
    if (N < 3) return tris;

    // Build PCL KDTree for efficient KNN
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
    cloud->points.resize(N);
    for (size_t i = 0; i < N; i++) {
      cloud->points[i].x = pts[i].x();
      cloud->points[i].y = pts[i].y();
      cloud->points[i].z = 0.0;
    }
    pcl::KdTreeFLANN<pcl::PointXYZ> kdtree;
    kdtree.setInputCloud(cloud);

    const int K = std::min(static_cast<int>(N), std::max(3, tri_config_.triangle_knn));

    std::set<std::tuple<int,int,int>> seen;

    for (size_t i = 0; i < N; i++) {
      // Find K nearest neighbors via KDTree
      std::vector<int> nn_indices(K);
      std::vector<float> nn_sqr_dists(K);
      int found = kdtree.nearestKSearch(cloud->points[i], K, nn_indices, nn_sqr_dists);
      if (found < 3) continue;

      // Form triangles with pairs of neighbors (skip index 0 = self)
      for (int m = 1; m < found - 1; m++) {
        for (int n_idx = m + 1; n_idx < found; n_idx++) {
          int j = nn_indices[m];
          int k = nn_indices[n_idx];

          const Eigen::Vector2d& A = pts[i];
          const Eigen::Vector2d& B = pts[j];
          const Eigen::Vector2d& C = pts[k];

          // Side lengths
          double d_ab = (A - B).norm();
          double d_ac = (A - C).norm();
          double d_bc = (B - C).norm();

          // Order each vertex by its opposite edge, independent of detection
          // order and of which vertex the nearest-neighbor search started at.
          const double opposite[] = {d_bc, d_ac, d_ab};
          int order[] = {0, 1, 2};
          std::sort(order, order + 3, [&](int lhs, int rhs) {
            return opposite[lhs] < opposite[rhs];
          });
          const double a = opposite[order[0]], b = opposite[order[1]], c = opposite[order[2]];

          // Filter: side length range
          if (a < tri_config_.triangle_min_side || c > tri_config_.triangle_max_side) continue;

          // Filter: isosceles / equilateral (HashReg style)
          if (std::abs(a - b) < tri_config_.isosceles_threshold) continue;
          if (std::abs(b - c) < tri_config_.isosceles_threshold) continue;
          if (std::abs(a - c) < tri_config_.equilateral_threshold) continue;

          // Deduplicate
          int idx[3] = {static_cast<int>(i), j, k};
          std::sort(idx, idx + 3);
          auto key = std::make_tuple(idx[0], idx[1], idx[2]);
          if (seen.count(key)) continue;
          seen.insert(key);

          Triangle2D tri;
          const Eigen::Vector2d vertices[] = {A, B, C};
          const int ids[] = {static_cast<int>(i), j, k};
          tri.A = vertices[order[0]];
          tri.B = vertices[order[1]];
          tri.C = vertices[order[2]];
          tri.a = a;
          tri.b = b;
          tri.c = c;
          tri.signed_area2 = (tri.B.x() - tri.A.x()) * (tri.C.y() - tri.A.y()) -
                             (tri.B.y() - tri.A.y()) * (tri.C.x() - tri.A.x());
          tri.center = (A + B + C) / 3.0;
          for (int v = 0; v < 3; ++v)
            tri.idx[v] = ids[order[v]];

          tris.push_back(tri);
        }
      }
    }

    return tris;
  }

  // ===== Triangle solver (HashReg triangle_solver, 2D version) =====
  std::pair<Eigen::Vector2d, Eigen::Matrix2d>
  triangleSolver(const Triangle2D& src, const Triangle2D& dst) {
    // Centerized vertices
    Eigen::Matrix<double, 2, 3> src_mat, dst_mat;
    src_mat.col(0) = src.A - src.center;
    src_mat.col(1) = src.B - src.center;
    src_mat.col(2) = src.C - src.center;
    dst_mat.col(0) = dst.A - dst.center;
    dst_mat.col(1) = dst.B - dst.center;
    dst_mat.col(2) = dst.C - dst.center;

    Eigen::Matrix2d H = src_mat * dst_mat.transpose();

    Eigen::JacobiSVD<Eigen::Matrix2d> svd(H, Eigen::ComputeFullU | Eigen::ComputeFullV);
    Eigen::Matrix2d U = svd.matrixU();
    Eigen::Matrix2d V = svd.matrixV();

    Eigen::Matrix2d R = V * U.transpose();
    if (R.determinant() < 0) {
      V.col(1) *= -1.0;
      R = V * U.transpose();
    }

    Eigen::Vector2d t = dst.center - R * src.center;
    return {t, R};
  }

  // ===== Voxel search round vectors =====
  // Search ±voxel_radius bins in each dimension (bin = 10cm for edge length hash key).
  // LiDAR tree detection has ~2-5cm position error per tree, which translates to
  // several cm of triangle side length error.  10cm bins with ±2-bin search covers
  // ±20cm of side-length variation — enough for viewpoint-dependent centroid drift.
  // Hash table: 5³ = 125 voxels searched per neighbor triangle.
  static const int kVoxelRadius = 2;

  std::vector<Eigen::Vector3i> getVoxelRound() {
    std::vector<Eigen::Vector3i> voxels;
    voxels.reserve((2 * kVoxelRadius + 1) * (2 * kVoxelRadius + 1) * (2 * kVoxelRadius + 1));
    for (int dx = -kVoxelRadius; dx <= kVoxelRadius; dx++)
      for (int dy = -kVoxelRadius; dy <= kVoxelRadius; dy++)
        for (int dz = -kVoxelRadius; dz <= kVoxelRadius; dz++)
          voxels.push_back(Eigen::Vector3i(dx, dy, dz));
    return voxels;
  }

  TriKey makeKey(double a, double b, double c) {
    // 10cm bin granularity: round side length to nearest 0.1m.
    // Together with kVoxelRadius=2, this ±2 bins (±20cm) covers
    // the typical tree-position jitter observed across drone viewpoints.
    return std::make_tuple(
      (int)std::round(a * 10),
      (int)std::round(b * 10),
      (int)std::round(c * 10));
  }

  double edgeDist(const Triangle2D& t1, const Triangle2D& t2) {
    double da = t1.a - t2.a, db = t1.b - t2.b, dc = t1.c - t2.c;
    return std::sqrt(da*da + db*db + dc*dc);
  }

  void publishTriDescriptors(
      const std::vector<Triangle2D, Eigen::aligned_allocator<Triangle2D>>& self_tris,
      const std::vector<Triangle2D, Eigen::aligned_allocator<Triangle2D>>& neighbor_tris,
      const std::string& frame_id) {

    visualization_msgs::MarkerArray markers;

    // Clear previous markers
    visualization_msgs::Marker clear;
    clear.header.stamp = ros::Time::now();
    clear.header.frame_id = frame_id;
    clear.ns = "tri_descriptors";
    clear.action = visualization_msgs::Marker::DELETEALL;
    markers.markers.push_back(clear);

    auto buildLineMarker = [&](const std::string& ns, int id,
                               const std::vector<Triangle2D, Eigen::aligned_allocator<Triangle2D>>& tris,
                               float r, float g, float b) {
      visualization_msgs::Marker m;
      m.header.stamp = ros::Time::now();
      m.header.frame_id = frame_id;
      m.ns = ns;
      m.id = id;
      m.type = visualization_msgs::Marker::LINE_LIST;
      m.action = visualization_msgs::Marker::ADD;
      m.pose.orientation.w = 1.0;
      m.scale.x = 0.05;
      m.color.r = r; m.color.g = g; m.color.b = b; m.color.a = 0.6;

      size_t limit = std::min(tris.size(), (size_t)500);
      for (size_t i = 0; i < limit; i++) {
        geometry_msgs::Point pa, pb, pc;
        pa.x = tris[i].A.x(); pa.y = tris[i].A.y(); pa.z = 0.0;
        pb.x = tris[i].B.x(); pb.y = tris[i].B.y(); pb.z = 0.0;
        pc.x = tris[i].C.x(); pc.y = tris[i].C.y(); pc.z = 0.0;
        m.points.push_back(pa); m.points.push_back(pb);
        m.points.push_back(pb); m.points.push_back(pc);
        m.points.push_back(pc); m.points.push_back(pa);
      }
      return m;
    };

    markers.markers.push_back(
        buildLineMarker("self_tris", 0, self_tris, 1.0f, 0.0f, 0.0f));
    markers.markers.push_back(
        buildLineMarker("neighbor_tris", 1, neighbor_tris, 0.0f, 1.0f, 0.0f));

    if (!markers.markers[1].points.empty() || !markers.markers[0].points.empty()) {
      tri_descriptors_pub_.publish(markers);
    }
  }

  void computeTimerCallback(const ros::TimerEvent&) {
    try {
    // Thread-safe snapshot of shared data
    drone_detect_lidar::TreeDetection::ConstPtr self_trees_snap;
    drone_detect_lidar::TreeDetection::ConstPtr neighbor_trees_snap;
    nav_msgs::Odometry::ConstPtr self_odom_snap;
    nav_msgs::Odometry::ConstPtr neighbor_odom_snap;
    {
      std::lock_guard<std::mutex> lock(data_mutex_);
      if (!has_self_trees_ || !has_neighbor_trees_ ||
          !has_self_odom_ || !has_neighbor_odom_) {
        ROS_WARN_THROTTLE(5.0, "[TreeLocNode] Waiting for data: self_trees=%d, neighbor_trees=%d, self_odom=%d, neighbor_odom=%d",
                         has_self_trees_, has_neighbor_trees_, has_self_odom_, has_neighbor_odom_);
        return;
      }
      self_trees_snap = self_trees_;
      neighbor_trees_snap = neighbor_trees_;
      self_odom_snap = self_odom_;
      neighbor_odom_snap = neighbor_odom_;
    }

    const auto now = ros::Time::now();
    const auto self_stamp = self_trees_snap->header.stamp;
    const auto neighbor_stamp = neighbor_trees_snap->header.stamp;
    const auto match_stamp = std::min(self_stamp, neighbor_stamp);
    const double temporal_window = max_source_age_ > 0.0 ? max_source_age_ : temporal_window_s_;
    const auto fresh = [&](const ros::Time& stamp) {
      if (stamp.isZero()) return false;
      const double age = (now - stamp).toSec();
      return age >= -max_clock_skew_ && age <= max_source_age_;
    };
    if (max_source_age_ > 0.0) {
      const auto self_odom_stamp = self_odom_snap->header.stamp;
      const auto neighbor_odom_stamp = neighbor_odom_snap->header.stamp;
      if (!fresh(self_odom_stamp) || !fresh(neighbor_odom_stamp) ||
          !fresh(self_stamp) || !fresh(neighbor_stamp)) {
        const auto age_or_nan = [&](const ros::Time& stamp) {
          return stamp.isZero() ? std::numeric_limits<double>::quiet_NaN() : (now - stamp).toSec();
        };
        ROS_WARN_THROTTLE(5.0,
                          "[TreeLocNode] Dropping stale or future-skewed input "
                          "(max_source_age=%.2fs, max_clock_skew=%.2fs): "
                          "age_s(self_tree=%.2f, neighbor_tree=%.2f, self_odom=%.2f, neighbor_odom=%.2f)",
                          max_source_age_, max_clock_skew_,
                          age_or_nan(self_stamp), age_or_nan(neighbor_stamp),
                          age_or_nan(self_odom_stamp), age_or_nan(neighbor_odom_stamp));
        return;
      }
    }
    if (temporal_consistency_ && (self_stamp.isZero() || neighbor_stamp.isZero())) {
      ROS_WARN_THROTTLE(5.0,
                        "[TreeLocNode] Zero tree timestamp (self_zero=%d, neighbor_zero=%d); "
                        "skipping temporal consistency match",
                        static_cast<int>(self_stamp.isZero()),
                        static_cast<int>(neighbor_stamp.isZero()));
      return;
    }

    MatchHistory* history = nullptr;
    PlanarEstimate previous_pending;
    if (temporal_consistency_) {
      if (now < last_check_) histories_.clear();  // Simulated clock restarted.
      last_check_ = now;
      history = &histories_[neighbor_trees_snap->drone_id];
      if (self_stamp <= history->self_stamp || neighbor_stamp <= history->neighbor_stamp)
        return;
      history->self_stamp = self_stamp;
      history->neighbor_stamp = neighbor_stamp;
      // An intervening failed registration breaks a pending confirmation.
      previous_pending = history->pending;
      history->pending = {};
    }

    // ===== Step 0: Distance filter =====
    Eigen::Vector3d p_self(
      self_odom_snap->pose.pose.position.x,
      self_odom_snap->pose.pose.position.y,
      self_odom_snap->pose.pose.position.z);
    Eigen::Vector3d p_neighbor(
      neighbor_odom_snap->pose.pose.position.x,
      neighbor_odom_snap->pose.pose.position.y,
      neighbor_odom_snap->pose.pose.position.z);

    double drone_dist = (p_self - p_neighbor).norm();
    if (drone_dist > drone_dist_threshold_) {
      ROS_WARN_THROTTLE(5.0, "[TreeLocNode] Drones too far: %.1f m (threshold %.1f m). "
                       "self_odom=(%.1f,%.1f) neighbor_odom=(%.1f,%.1f)",
                       drone_dist, drone_dist_threshold_,
                       p_self[0], p_self[1], p_neighbor[0], p_neighbor[1]);
      return;
    }

    // ===== Step 1: Collect trees =====
    const auto& self_trees = self_trees_snap->trees;
    const auto& neighbor_trees = neighbor_trees_snap->trees;

    const int required = std::max(3, min_common_trees_);
    if (self_trees.size() < static_cast<size_t>(required) ||
        neighbor_trees.size() < static_cast<size_t>(required)) {
      ROS_WARN_THROTTLE(5.0, "[TreeLocNode] Not enough trees: self=%zu, neighbor=%zu (need >=%d each)",
                       self_trees.size(), neighbor_trees.size(), required);
      return;
    }

    // ===== Step 2: Triangle hash matching + voting verification =====
    // Evaluate leaning trunks at a common slice height (clamped to each observed
    // segment to avoid extrapolation) so UAVs flying at different altitudes build
    // geometrically consistent triangles.
    const double z_slice = commonSliceZ(self_trees, neighbor_trees);
    std::vector<Eigen::Vector2d> self_pts(self_trees.size());
    std::vector<Eigen::Vector2d> neighbor_pts(neighbor_trees.size());
    std::vector<double> self_eval_z(self_trees.size(), std::numeric_limits<double>::quiet_NaN());
    std::vector<double> neighbor_eval_z(neighbor_trees.size(), std::numeric_limits<double>::quiet_NaN());
    bool has_nonvertical = false;
    for (size_t i = 0; i < self_trees.size(); ++i) {
      self_pts[i] = xyAtZ(self_trees[i], z_slice, &self_eval_z[i]);
      if (hasValidAxis(self_trees[i]) && unitAxis(self_trees[i]).head<2>().squaredNorm() > 1e-8)
        has_nonvertical = true;
    }
    for (size_t i = 0; i < neighbor_trees.size(); ++i) {
      neighbor_pts[i] = xyAtZ(neighbor_trees[i], z_slice, &neighbor_eval_z[i]);
      if (hasValidAxis(neighbor_trees[i]) && unitAxis(neighbor_trees[i]).head<2>().squaredNorm() > 1e-8)
        has_nonvertical = true;
    }

    // 2a. Build triangles
    auto self_tris = buildTriangles(self_pts);
    auto neighbor_tris = buildTriangles(neighbor_pts);

    if (self_tris.empty() || neighbor_tris.empty()) {
      ROS_WARN_THROTTLE(5.0, "[TreeLocNode] No valid triangles: self=%zu, neighbor=%zu (from %zu, %zu trees)",
                       self_tris.size(), neighbor_tris.size(),
                       self_trees.size(), neighbor_trees.size());
      return;
    }

    ROS_INFO("[TreeLocNode] Triangles: self=%zu, neighbor=%zu",
             self_tris.size(), neighbor_tris.size());

    if (!self_tris.empty() && !neighbor_tris.empty()) {
      ROS_INFO("[TreeLocNode] Self tri[0]: sides=(%.3f,%.3f,%.3f) center=(%.1f,%.1f)",
               self_tris[0].a, self_tris[0].b, self_tris[0].c,
               self_tris[0].center.x(), self_tris[0].center.y());
      ROS_INFO("[TreeLocNode] Neighbor tri[0]: sides=(%.3f,%.3f,%.3f) center=(%.1f,%.1f)",
               neighbor_tris[0].a, neighbor_tris[0].b, neighbor_tris[0].c,
               neighbor_tris[0].center.x(), neighbor_tris[0].center.y());
      ROS_INFO("[TreeLocNode] Self tree[0]: (%.1f,%.1f), Neighbor tree[0]: (%.1f,%.1f)",
               self_trees[0].x, self_trees[0].y,
               neighbor_trees[0].x, neighbor_trees[0].y);
      ROS_INFO("[TreeLocNode] odom_self=(%.1f,%.1f) odom_neighbor=(%.1f,%.1f) drone_dist=%.1f",
               p_self[0], p_self[1], p_neighbor[0], p_neighbor[1], drone_dist);
    }

    // Publish triangle descriptors every tri_rebuild_interval_ frames
    if (tri_frame_counter_ % tri_rebuild_interval_ == 0) {
      publishTriDescriptors(self_tris, neighbor_tris, self_odom_snap->header.frame_id);
    }
    tri_frame_counter_++;

    // 2b. Build hash table for self triangles
    std::unordered_map<TriKey, std::vector<int>, TriKeyHash> self_tri_map;
    for (size_t i = 0; i < self_tris.size(); i++) {
      TriKey key = makeKey(self_tris[i].a, self_tris[i].b, self_tris[i].c);
      self_tri_map[key].push_back((int)i);
    }

    // 2b. Rough matching: neighbor triangles search in hash space
    auto voxel_round = getVoxelRound();
    std::vector<TriMatch> candidate_matches;

    int hash_hits = 0;
    int edge_pass = 0;
    int centroid_pass = 0;

    for (size_t ni = 0; ni < neighbor_tris.size(); ni++) {
      TriKey key = makeKey(neighbor_tris[ni].a, neighbor_tris[ni].b, neighbor_tris[ni].c);
      double side_norm = neighbor_tris[ni].a + neighbor_tris[ni].b + neighbor_tris[ni].c;
      double dis_threshold = side_norm * tri_config_.rough_dis_ratio;

      for (auto& v : voxel_round) {
        TriKey search_key(
          std::get<0>(key) + v[0],
          std::get<1>(key) + v[1],
          std::get<2>(key) + v[2]);
        auto it = self_tri_map.find(search_key);
        if (it == self_tri_map.end()) continue;

        for (int si : it->second) {
          hash_hits++;
          // Proper 2D rigid motions preserve vertex orientation; reject clear mirror pairs.
          const auto& s_tri = self_tris[si];
          const auto& n_tri = neighbor_tris[ni];
          if (s_tri.signed_area2 * n_tri.signed_area2 < 0.0 &&
              s_tri.c > 0.0 && n_tri.c > 0.0 &&
              std::min(std::abs(s_tri.signed_area2) / s_tri.c,
                       std::abs(n_tri.signed_area2) / n_tri.c) > tri_config_.geom_verify_dist) {
            continue;
          }
          if (edgeDist(s_tri, n_tri) < dis_threshold) {
            edge_pass++;
            double centroid_dist = (s_tri.center - n_tri.center).norm();
            if (centroid_dist > max_centroid_dist_) continue;
            centroid_pass++;

            candidate_matches.push_back({si, (int)ni});
          }
        }
      }
    }

    ROS_INFO("[TreeLocNode] Matching stats: hash_hits=%d, edge_pass=%d, centroid_pass=%d, candidates=%zu",
             hash_hits, edge_pass, centroid_pass, candidate_matches.size());

    if (candidate_matches.empty()) {
      ROS_INFO_THROTTLE(2.0, "[TreeLocNode] No triangle matches found");
      return;
    }

    ROS_INFO("[TreeLocNode] Candidate triangle pairs after centroid filter: %zu",
              candidate_matches.size());

    // 2c. Voting verification (HashReg candidate_frames_verify)
    // Trees are in world coordinates, so odometry-based prior is not applicable
    // (tree-to-tree transform ≈ sensor drift, NOT drone-to-drone separation).
    // Rely purely on geometric voting to identify correct matches.
    struct MatchedPair {
      size_t self_idx, neighbor_idx;
      double squared_error;
    };
    std::vector<MatchedPair> matched_pairs, edges, pairs;
    std::vector<bool> self_used(self_trees.size()), neighbor_used(neighbor_trees.size());
    const double radius = tri_config_.geom_verify_dist;
    if (!(radius > 0.0)) return;
    double best_error = 0.0;

    for (const auto& candidate : candidate_matches) {
      const auto transform = triangleSolver(self_tris[candidate.self_idx],
                                            neighbor_tris[candidate.neighbor_idx]);
      edges.clear();
      for (size_t i = 0; i < self_pts.size(); ++i) {
        const Eigen::Vector2d transformed = transform.second * self_pts[i] + transform.first;
        for (size_t j = 0; j < neighbor_pts.size(); ++j) {
          double d2;
          if (has_nonvertical &&
              std::isfinite(self_eval_z[i]) && std::isfinite(neighbor_eval_z[j]) &&
              std::abs(self_eval_z[i] - neighbor_eval_z[j]) > 1e-6) {
            // Sloped terrain fallback: re-evaluate this pair at its own overlap height.
            const double z_ij = pairEvalZ(self_trees[i], neighbor_trees[j]);
            const Eigen::Vector2d p_ij = xyAtZ(self_trees[i], z_ij);
            const Eigen::Vector2d q_ij = xyAtZ(neighbor_trees[j], z_ij);
            d2 = (q_ij - (transform.second * p_ij + transform.first)).squaredNorm();
          } else {
            d2 = (neighbor_pts[j] - transformed).squaredNorm();
          }
          if (d2 < radius * radius) edges.push_back({i, j, d2});
        }
      }

      // Greedy nearest edges, with neither endpoint allowed to vote twice.
      std::stable_sort(edges.begin(), edges.end(), [](const MatchedPair& a, const MatchedPair& b) {
        return a.squared_error < b.squared_error;
      });
      std::fill(self_used.begin(), self_used.end(), false);
      std::fill(neighbor_used.begin(), neighbor_used.end(), false);
      pairs.clear();
      double error = 0.0;
      for (const auto& edge : edges) {
        if (self_used[edge.self_idx] || neighbor_used[edge.neighbor_idx]) continue;
        self_used[edge.self_idx] = neighbor_used[edge.neighbor_idx] = true;
        pairs.push_back(edge);
        error += edge.squared_error;
      }
      // Reuse the exact winning pairs for SVD and visualization.
      if (pairs.size() > matched_pairs.size() ||
          (pairs.size() == matched_pairs.size() && error < best_error)) {
        matched_pairs.swap(pairs);
        best_error = error;
      }
    }

    // ===== Step 3: Quantity check =====
    if (static_cast<int>(matched_pairs.size()) < required) {
      ROS_WARN_THROTTLE(2.0, "[TreeLocNode] Not enough common trees: %zu (need %d)",
                        matched_pairs.size(), required);
      return;
    }

    // ===== Step 4: Weighted 2D SVD =====
    // Weight each pair by the geometric mean of the two trees' detection confidence,
    // giving more influence to high-quality tree detections (high linearity, roundness, point count).
    int n = matched_pairs.size();
    Eigen::VectorXd weights(n);
    double weight_sum = 0.0;
    for (int i = 0; i < n; i++) {
      double w_self  = self_trees[matched_pairs[i].self_idx].confidence;
      double w_neigh = neighbor_trees[matched_pairs[i].neighbor_idx].confidence;
      // Geometric mean: down-weights pairs where either detection is low confidence
      weights(i) = std::sqrt(std::max(w_self, 1e-6) * std::max(w_neigh, 1e-6));
      weight_sum += weights(i);
    }
    // Normalize so weights sum to 1 (numerical stability, doesn't change the solution)
    weights /= weight_sum;

    // Evaluate each matched trunk pair at its own vertical overlap midpoint so
    // leaning trunks observed at different heights share an unbiased XY reference.
    std::vector<Eigen::Vector2d> matched_self_pts(n), matched_peer_pts(n);
    for (int i = 0; i < n; ++i) {
      const Tree& st = self_trees[matched_pairs[i].self_idx];
      const Tree& nt = neighbor_trees[matched_pairs[i].neighbor_idx];
      const double z_ij = pairEvalZ(st, nt);
      matched_self_pts[i] = xyAtZ(st, z_ij);
      matched_peer_pts[i] = xyAtZ(nt, z_ij);
    }

    // Weighted centroids
    Eigen::Vector2d mu_P(0, 0), mu_Q(0, 0);
    for (int i = 0; i < n; i++) {
      mu_P += weights(i) * matched_self_pts[i];
      mu_Q += weights(i) * matched_peer_pts[i];
    }

    // Weighted centered points (scaled by sqrt(w_i))
    Eigen::MatrixXd P_w(2, n), Q_w(2, n);
    for (int i = 0; i < n; i++) {
      double sqrt_w = std::sqrt(weights(i));
      P_w.col(i) = sqrt_w * (matched_self_pts[i] - mu_P);
      Q_w.col(i) = sqrt_w * (matched_peer_pts[i] - mu_Q);
    }

    Eigen::Matrix2d H = P_w * Q_w.transpose();

    Eigen::JacobiSVD<Eigen::Matrix2d> svd(H, Eigen::ComputeFullU | Eigen::ComputeFullV);
    Eigen::Matrix2d U = svd.matrixU();
    Eigen::Matrix2d V = svd.matrixV();

    Eigen::Matrix2d R = V * U.transpose();
    if (R.determinant() < 0) {
      V.col(1) *= -1.0;
      R = V * U.transpose();
    }

    Eigen::Vector2d t = mu_Q - R * mu_P;
    double yaw = std::atan2(R(1, 0), R(0, 0));

    // ===== Step 5: Quality checks =====
    double trans_norm = t.norm();
    double yaw_deg = std::abs(yaw) * 180.0 / M_PI;

    // Weighted RMS residual (using same weights as SVD)
    double wrms_residual = 0;
    for (int i = 0; i < n; i++) {
      const Eigen::Vector2d err = matched_peer_pts[i] - (R * matched_self_pts[i] + t);
      wrms_residual += weights(i) * err.squaredNorm();
    }
    wrms_residual = std::sqrt(wrms_residual);  // weights already sum to 1

    if (trans_norm > max_translation_) {
      ROS_WARN("[TreeLocNode] Translation too large: %.3f m", trans_norm);
      return;
    }
    if (yaw_deg > max_yaw_deg_) {
      ROS_WARN("[TreeLocNode] Yaw too large: %.1f deg", yaw_deg);
      return;
    }
    if (wrms_residual > max_match_residual_) {
      ROS_WARN("[TreeLocNode] Weighted RMS residual too large: %.3f m", wrms_residual);
      return;
    }

    if (history) {
      const PlanarEstimate current{self_stamp, neighbor_stamp, t(0), t(1), yaw};
      const auto agrees = [&](const PlanarEstimate& other) {
        if (!other.valid()) return false;
        const double self_dt = (self_stamp - other.self_stamp).toSec();
        const double neighbor_dt = (neighbor_stamp - other.neighbor_stamp).toSec();
        if (self_dt < 0.0 || self_dt > temporal_window ||
            neighbor_dt < 0.0 || neighbor_dt > temporal_window)
          return false;
        if (max_source_age_ > 0.0 &&
            (!fresh(other.self_stamp) || !fresh(other.neighbor_stamp)))
          return false;
        const double angle = std::remainder(current.yaw - other.yaw, 2.0 * M_PI);
        return std::hypot(current.x - other.x, current.y - other.y) <= temporal_translation_m_ &&
               std::abs(angle) * 180.0 / M_PI <= temporal_yaw_deg_;
      };
      // A single outlier cannot displace an accepted pose. A sustained change can.
      if (!agrees(history->accepted) && !agrees(previous_pending)) {
        history->pending = current;
        ROS_INFO("[TreeLocNode] Holding estimate for temporal confirmation "
                 "(matched=%d, trans=(%.3f, %.3f), yaw=%.2f deg)",
                 n, t(0), t(1), yaw_deg);
        return;
      }
      history->accepted = current;
    }

    // ===== Step 6: Publish =====
    last_fitness_ = wrms_residual;

    geometry_msgs::Vector3 error_msg;
    error_msg.x = t(0);
    error_msg.y = t(1);
    error_msg.z = yaw;
    tree_pose_error_pub_.publish(error_msg);

    drone_detect_lidar::TreeRelativePose rel_msg;
    // When max_source_age > 0, clocks are expected to be synchronized so use min(self, neighbor);
    // otherwise stay on the local host clock (self_stamp) to avoid cross-host clock offset leakage.
    rel_msg.header.stamp = max_source_age_ > 0.0
        ? match_stamp
        : (temporal_consistency_ ? self_stamp : ros::Time::now());
    rel_msg.header.frame_id = self_odom_snap->header.frame_id;
    rel_msg.src_drone_id = drone_id_;
    rel_msg.dst_drone_id = neighbor_trees_snap->drone_id;
    rel_msg.dx = t(0);
    rel_msg.dy = t(1);
    rel_msg.yaw = yaw;
    double sigma2 = (wrms_residual * wrms_residual) / std::max(1, n);
    rel_msg.covariance[0] = sigma2;
    rel_msg.covariance[4] = sigma2;
    rel_msg.covariance[8] = sigma2;
    rel_msg.rms_residual = wrms_residual;
    rel_msg.num_matched_trees = n;
    tree_relative_pose_msg_pub_.publish(rel_msg);

    geometry_msgs::PoseStamped pose_msg;
    pose_msg.header.stamp = ros::Time::now();
    pose_msg.header.frame_id = self_odom_snap->header.frame_id;
    pose_msg.pose.position.x = trans_norm;
    pose_msg.pose.orientation.w = std::cos(yaw / 2.0);
    pose_msg.pose.orientation.z = std::sin(yaw / 2.0);
    tree_relative_pose_pub_.publish(pose_msg);

    sensor_msgs::PointCloud2 pair_vis;
    pcl::PointCloud<pcl::PointXYZ> pcl_cloud;
    pcl_cloud.reserve(n * 2);
    for (int i = 0; i < n; i++) {
      pcl_cloud.push_back(pcl::PointXYZ(
        matched_self_pts[i].x(), matched_self_pts[i].y(), 0.0));
      pcl_cloud.push_back(pcl::PointXYZ(
        matched_peer_pts[i].x(), matched_peer_pts[i].y(), 0.0));
    }
    pcl::toROSMsg(pcl_cloud, pair_vis);
    pair_vis.header.stamp = ros::Time::now();
    pair_vis.header.frame_id = self_odom_snap->header.frame_id;
    matched_tree_pairs_pub_.publish(pair_vis);

    ROS_INFO("[TreeLocNode] drone_dist=%.1fm, matched=%d, trans=(%.3f, %.3f), "
             "yaw=%.2f deg, wrms=%.3fm",
             drone_dist, n, t(0), t(1), yaw_deg, wrms_residual);

    } catch (const std::exception& e) {
      ROS_ERROR_THROTTLE(2.0, "[TreeLocNode] Exception in computeTimerCallback: %s", e.what());
    } catch (...) {
      ROS_ERROR_THROTTLE(2.0, "[TreeLocNode] Unknown exception in computeTimerCallback");
    }
  }
};

int main(int argc, char** argv) {
  try {
    ros::init(argc, argv, "tree_loc_node");
    ros::NodeHandle nh("~");
    TreeLocNode node(nh);
    ros::spin();
    return 0;
  } catch (const std::exception& e) {
    ROS_FATAL("tree_loc_node crashed: %s", e.what());
    return 1;
  } catch (...) {
    ROS_FATAL("tree_loc_node crashed with unknown exception");
    return 1;
  }
}
