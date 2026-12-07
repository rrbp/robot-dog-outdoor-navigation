/* 
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#include "voxel_map.h"
using namespace Eigen;
namespace
{
inline double symQuad3(const Eigen::Vector3d &v, const Eigen::Matrix3d &M) noexcept
{
  const double v0 = v[0], v1 = v[1], v2 = v[2];
  return v0 * (M(0, 0) * v0 + 2.0 * (M(0, 1) * v1 + M(0, 2) * v2)) +
         v1 * (M(1, 1) * v1 + 2.0 * M(1, 2) * v2) +
         v2 * (M(2, 2) * v2);
}

inline double symQuad6(const Eigen::Vector3d &a, const Eigen::Vector3d &b, const Eigen::Matrix<double, 6, 6> &M) noexcept
{
  const double v[6] = {a[0], a[1], a[2], b[0], b[1], b[2]};
  double sum = 0.0;
  for (int i = 0; i < 6; ++i)
  {
    double row = M(i, i) * v[i];
    for (int j = i + 1; j < 6; ++j) row += 2.0 * M(i, j) * v[j];
    sum += v[i] * row;
  }
  return sum;
}
} // namespace

// Mathematically exact closed-form identity:
// cov = range_var * d*d^T + (r^2 * sin^2(deg)) * (I - d*d^T)
//     = perp_var * I + (range_var - perp_var) * d*d^T
void calcBodyCov(Eigen::Vector3d &pb, const float range_inc, const float degree_inc, Eigen::Matrix3d &cov)
{
  if (pb[2] == 0) pb[2] = 0.0001;
  const double x = pb[0], y = pb[1], z = pb[2];
  const double r2 = x * x + y * y + z * z;
  const double inv_r2 = 1.0 / r2;
  const double range_var = static_cast<double>(range_inc) * static_cast<double>(range_inc);
  const double s = std::sin(DEG2RAD(static_cast<double>(degree_inc)));
  const double perp_var = r2 * s * s;
  const double k = (range_var - perp_var) * inv_r2;

  const double kxy = k * x * y;
  const double kxz = k * x * z;
  const double kyz = k * y * z;
  cov(0, 0) = perp_var + k * x * x;
  cov(1, 1) = perp_var + k * y * y;
  cov(2, 2) = perp_var + k * z * z;
  cov(0, 1) = cov(1, 0) = kxy;
  cov(0, 2) = cov(2, 0) = kxz;
  cov(1, 2) = cov(2, 1) = kyz;
}

void loadVoxelConfig(rclcpp::Node::SharedPtr &node, VoxelMapConfig &voxel_config)
{
  auto try_declare = [node]<typename ParameterT>(const std::string & name,
    const ParameterT & default_value)
  {
    if (!node->has_parameter(name))
    {
      return node->declare_parameter<ParameterT>(name, default_value);
    }
    else
    {
      return node->get_parameter(name).get_value<ParameterT>();
    }
  };

  // declare parameter
  try_declare.template operator()<bool>("publish.pub_plane_en", false);
  try_declare.template operator()<int>("lio.max_layer", 1);
  try_declare.template operator()<double>("lio.voxel_size", 0.5);
  try_declare.template operator()<double>("lio.min_eigen_value", 0.01);
  try_declare.template operator()<double>("lio.sigma_num", 3);
  try_declare.template operator()<double>("lio.beam_err", 0.02);
  try_declare.template operator()<double>("lio.dept_err", 0.05);

  // Declaration of parameter of type std::vector<int> won't build, https://github.com/ros2/rclcpp/issues/1585  
  try_declare.template operator()<vector<int64_t>>("lio.layer_init_num", std::vector<int64_t>{5,5,5,5,5}); 
  try_declare.template operator()<int>("lio.max_points_num", 50);
  try_declare.template operator()<int>("lio.max_iterations", 5);
  try_declare.template operator()<bool>("local_map.map_sliding_en", false);
  try_declare.template operator()<int>("local_map.half_map_size", 100);
  try_declare.template operator()<double>("local_map.sliding_thresh", 8.0);

  try_declare.template operator()<bool>("local_map.lru_enabled", false);
  try_declare.template operator()<int>("local_map.lru_capacity", 0);

  // get parameter
  node->get_parameter("publish.pub_plane_en", voxel_config.is_pub_plane_map_);
  node->get_parameter("lio.max_layer", voxel_config.max_layer_);
  node->get_parameter("lio.voxel_size", voxel_config.max_voxel_size_);
  node->get_parameter("lio.min_eigen_value", voxel_config.planner_threshold_);
  node->get_parameter("lio.sigma_num", voxel_config.sigma_num_);
  node->get_parameter("lio.beam_err", voxel_config.beam_err_);
  node->get_parameter("lio.dept_err", voxel_config.dept_err_);
  node->get_parameter("lio.layer_init_num", voxel_config.layer_init_num_);
  node->get_parameter("lio.max_points_num", voxel_config.max_points_num_);
  node->get_parameter("lio.max_iterations", voxel_config.max_iterations_);
  node->get_parameter("local_map.map_sliding_en", voxel_config.map_sliding_en);
  node->get_parameter("local_map.half_map_size", voxel_config.half_map_size);
  node->get_parameter("local_map.sliding_thresh", voxel_config.sliding_thresh);
  node->get_parameter("local_map.lru_enabled", voxel_config.lru_enabled);
  node->get_parameter("local_map.lru_capacity", voxel_config.lru_capacity);
}

void VoxelOctoTree::init_plane(const std::vector<pointWithVar> &points, VoxelPlane *plane)
{
  plane->plane_var_ = Eigen::Matrix<double, 6, 6>::Zero();
  plane->covariance_ = Eigen::Matrix3d::Zero();
  plane->center_ = Eigen::Vector3d::Zero();
  plane->normal_ = Eigen::Vector3d::Zero();
  plane->points_size_ = static_cast<int>(points.size());
  plane->radius_ = 0;
  for (const auto &pv : points)
  {
    plane->covariance_.noalias() += pv.point_w * pv.point_w.transpose();
    plane->center_ += pv.point_w;
  }
  const double inv_n = 1.0 / static_cast<double>(plane->points_size_);
  plane->center_ *= inv_n;
  plane->covariance_ = plane->covariance_ * inv_n - plane->center_ * plane->center_.transpose();
  // Closed-form 3x3 symmetric eigensolver (exact ascending order, ~4-5x faster than QR).
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es;
  es.computeDirect(plane->covariance_, Eigen::ComputeEigenvectors);
  const Eigen::Matrix3d &evecs = es.eigenvectors();
  const Eigen::Vector3d &evals = es.eigenvalues();
  constexpr int evalsMin = 0, evalsMid = 1, evalsMax = 2;
  if (evals(evalsMin) < planer_threshold_)
  {
    // Algebraically factored J * var * J^T:
    // J = [A_i; inv_n * I], where A_i = u1*r1^T + u2*r2^T.
    const Eigen::Vector3d u0 = evecs.col(0);
    const Eigen::Vector3d u1 = evecs.col(1);
    const Eigen::Vector3d u2 = evecs.col(2);
    const double s1 = inv_n / (evals[0] - evals[1]);
    const double s2 = inv_n / (evals[0] - evals[2]);

    Eigen::Matrix3d cov_nn = Eigen::Matrix3d::Zero();
    Eigen::Matrix3d cov_nq = Eigen::Matrix3d::Zero();
    Eigen::Matrix3d sum_var = Eigen::Matrix3d::Zero();
    for (const auto &pv : points)
    {
      const Eigen::Vector3d d = pv.point_w - plane->center_;
      const double d_u0 = d.dot(u0);
      const double d_u1 = d.dot(u1);
      const double d_u2 = d.dot(u2);
      const Eigen::Vector3d f1 = s1 * (d_u1 * u0 + d_u0 * u1);
      const Eigen::Vector3d f2 = s2 * (d_u2 * u0 + d_u0 * u2);
      // A_i = u1 * f1^T + u2 * f2^T -> A_i * var = u1 * (var * f1)^T + u2 * (var * f2)^T
      const Eigen::Vector3d vf1 = pv.var * f1;
      const Eigen::Vector3d vf2 = pv.var * f2;
      const Eigen::Matrix3d A_var = u1 * vf1.transpose() + u2 * vf2.transpose();
      cov_nn.noalias() += u1 * ((f1.dot(vf1)) * u1.transpose() + (f2.dot(vf1)) * u2.transpose())
                        + u2 * ((f1.dot(vf2)) * u1.transpose() + (f2.dot(vf2)) * u2.transpose());
      cov_nq.noalias() += A_var;
      sum_var.noalias() += pv.var;
    }
    cov_nq *= inv_n;
    plane->plane_var_.block<3, 3>(0, 0) = cov_nn;
    plane->plane_var_.block<3, 3>(0, 3) = cov_nq;
    plane->plane_var_.block<3, 3>(3, 0) = cov_nq.transpose();
    plane->plane_var_.block<3, 3>(3, 3) = sum_var * (inv_n * inv_n);

    plane->normal_ = evecs.col(evalsMin);
    plane->y_normal_ = evecs.col(evalsMid);
    plane->x_normal_ = evecs.col(evalsMax);
    plane->min_eigen_value_ = evals(evalsMin);
    plane->mid_eigen_value_ = evals(evalsMid);
    plane->max_eigen_value_ = evals(evalsMax);
    plane->radius_ = sqrt(evals(evalsMax));
    plane->d_ = -(plane->normal_(0) * plane->center_(0) + plane->normal_(1) * plane->center_(1) + plane->normal_(2) * plane->center_(2));
    plane->is_plane_ = true;
    plane->is_update_ = true;
    if (!plane->is_init_)
    {
      plane->id_ = voxel_plane_id;
      voxel_plane_id++;
      plane->is_init_ = true;
    }
  }
  else
  {
    plane->is_update_ = true;
    plane->is_plane_ = false;
  }
}

void VoxelOctoTree::init_octo_tree()
{
  if (temp_points_.size() > points_size_threshold_)
  {
    init_plane(temp_points_, plane_ptr_);
    if (plane_ptr_->is_plane_ == true)
    {
      octo_state_ = 0;
      // new added
      if (temp_points_.size() > max_points_num_)
      {
        update_enable_ = false;
        std::vector<pointWithVar>().swap(temp_points_);
        new_points_ = 0;
      }
    }
    else
    {
      octo_state_ = 1;
      cut_octo_tree();
    }
    init_octo_ = true;
    new_points_ = 0;
  }
}

void VoxelOctoTree::cut_octo_tree()
{
  if (layer_ >= max_layer_)
  {
    octo_state_ = 0;
    return;
  }
  for (size_t i = 0; i < temp_points_.size(); i++)
  {
    int xyz[3] = {0, 0, 0};
    if (temp_points_[i].point_w[0] > voxel_center_[0]) { xyz[0] = 1; }
    if (temp_points_[i].point_w[1] > voxel_center_[1]) { xyz[1] = 1; }
    if (temp_points_[i].point_w[2] > voxel_center_[2]) { xyz[2] = 1; }
    int leafnum = 4 * xyz[0] + 2 * xyz[1] + xyz[2];
    if (leaves_[leafnum] == nullptr)
    {
      leaves_[leafnum] = new VoxelOctoTree(max_layer_, layer_ + 1, layer_init_num_[layer_ + 1], max_points_num_, planer_threshold_);
      leaves_[leafnum]->layer_init_num_ = layer_init_num_;
      leaves_[leafnum]->voxel_center_[0] = voxel_center_[0] + (2 * xyz[0] - 1) * quater_length_;
      leaves_[leafnum]->voxel_center_[1] = voxel_center_[1] + (2 * xyz[1] - 1) * quater_length_;
      leaves_[leafnum]->voxel_center_[2] = voxel_center_[2] + (2 * xyz[2] - 1) * quater_length_;
      leaves_[leafnum]->quater_length_ = quater_length_ / 2;
    }
    leaves_[leafnum]->temp_points_.push_back(temp_points_[i]);
    leaves_[leafnum]->new_points_++;
  }
  for (uint i = 0; i < 8; i++)
  {
    if (leaves_[i] != nullptr)
    {
      if (leaves_[i]->temp_points_.size() > leaves_[i]->points_size_threshold_)
      {
        init_plane(leaves_[i]->temp_points_, leaves_[i]->plane_ptr_);
        if (leaves_[i]->plane_ptr_->is_plane_)
        {
          leaves_[i]->octo_state_ = 0;
          // new added
          if (leaves_[i]->temp_points_.size() > leaves_[i]->max_points_num_)
          {
            leaves_[i]->update_enable_ = false;
            std::vector<pointWithVar>().swap(leaves_[i]->temp_points_);
            new_points_ = 0;
          }
        }
        else
        {
          leaves_[i]->octo_state_ = 1;
          leaves_[i]->cut_octo_tree();
        }
        leaves_[i]->init_octo_ = true;
        leaves_[i]->new_points_ = 0;
      }
    }
  }
}

void VoxelOctoTree::UpdateOctoTree(const pointWithVar &pv)
{
  if (!init_octo_)
  {
    new_points_++;
    temp_points_.push_back(pv);
    if (temp_points_.size() > points_size_threshold_) { init_octo_tree(); }
  }
  else
  {
    if (plane_ptr_->is_plane_)
    {
      if (update_enable_)
      {
        new_points_++;
        temp_points_.push_back(pv);
        if (new_points_ > update_size_threshold_)
        {
          init_plane(temp_points_, plane_ptr_);
          new_points_ = 0;
        }
        if (temp_points_.size() >= max_points_num_)
        {
          update_enable_ = false;
          std::vector<pointWithVar>().swap(temp_points_);
          new_points_ = 0;
        }
      }
    }
    else
    {
      if (layer_ < max_layer_)
      {
        int xyz[3] = {0, 0, 0};
        if (pv.point_w[0] > voxel_center_[0]) { xyz[0] = 1; }
        if (pv.point_w[1] > voxel_center_[1]) { xyz[1] = 1; }
        if (pv.point_w[2] > voxel_center_[2]) { xyz[2] = 1; }
        int leafnum = 4 * xyz[0] + 2 * xyz[1] + xyz[2];
        if (leaves_[leafnum] != nullptr) { leaves_[leafnum]->UpdateOctoTree(pv); }
        else
        {
          leaves_[leafnum] = new VoxelOctoTree(max_layer_, layer_ + 1, layer_init_num_[layer_ + 1], max_points_num_, planer_threshold_);
          leaves_[leafnum]->layer_init_num_ = layer_init_num_;
          leaves_[leafnum]->voxel_center_[0] = voxel_center_[0] + (2 * xyz[0] - 1) * quater_length_;
          leaves_[leafnum]->voxel_center_[1] = voxel_center_[1] + (2 * xyz[1] - 1) * quater_length_;
          leaves_[leafnum]->voxel_center_[2] = voxel_center_[2] + (2 * xyz[2] - 1) * quater_length_;
          leaves_[leafnum]->quater_length_ = quater_length_ / 2;
          leaves_[leafnum]->UpdateOctoTree(pv);
        }
      }
      else
      {
        if (update_enable_)
        {
          new_points_++;
          temp_points_.push_back(pv);
          if (new_points_ > update_size_threshold_)
          {
            init_plane(temp_points_, plane_ptr_);
            new_points_ = 0;
          }
          if (temp_points_.size() > max_points_num_)
          {
            update_enable_ = false;
            std::vector<pointWithVar>().swap(temp_points_);
            new_points_ = 0;
          }
        }
      }
    }
  }
}

VoxelOctoTree *VoxelOctoTree::find_correspond(Eigen::Vector3d pw)
{
  if (!init_octo_ || plane_ptr_->is_plane_ || (layer_ >= max_layer_)) return this;

  int xyz[3] = {0, 0, 0};
  xyz[0] = pw[0] > voxel_center_[0] ? 1 : 0;
  xyz[1] = pw[1] > voxel_center_[1] ? 1 : 0;
  xyz[2] = pw[2] > voxel_center_[2] ? 1 : 0;
  int leafnum = 4 * xyz[0] + 2 * xyz[1] + xyz[2];

  // printf("leafnum: %d. \n", leafnum);

  return (leaves_[leafnum] != nullptr) ? leaves_[leafnum]->find_correspond(pw) : this;
}

VoxelOctoTree *VoxelOctoTree::Insert(const pointWithVar &pv)
{
  if ((!init_octo_) || (init_octo_ && plane_ptr_->is_plane_) || (init_octo_ && (!plane_ptr_->is_plane_) && (layer_ >= max_layer_)))
  {
    new_points_++;
    temp_points_.push_back(pv);
    return this;
  }

  if (init_octo_ && (!plane_ptr_->is_plane_) && (layer_ < max_layer_))
  {
    int xyz[3] = {0, 0, 0};
    xyz[0] = pv.point_w[0] > voxel_center_[0] ? 1 : 0;
    xyz[1] = pv.point_w[1] > voxel_center_[1] ? 1 : 0;
    xyz[2] = pv.point_w[2] > voxel_center_[2] ? 1 : 0;
    int leafnum = 4 * xyz[0] + 2 * xyz[1] + xyz[2];
    if (leaves_[leafnum] != nullptr) { return leaves_[leafnum]->Insert(pv); }
    else
    {
      leaves_[leafnum] = new VoxelOctoTree(max_layer_, layer_ + 1, layer_init_num_[layer_ + 1], max_points_num_, planer_threshold_);
      leaves_[leafnum]->layer_init_num_ = layer_init_num_;
      leaves_[leafnum]->voxel_center_[0] = voxel_center_[0] + (2 * xyz[0] - 1) * quater_length_;
      leaves_[leafnum]->voxel_center_[1] = voxel_center_[1] + (2 * xyz[1] - 1) * quater_length_;
      leaves_[leafnum]->voxel_center_[2] = voxel_center_[2] + (2 * xyz[2] - 1) * quater_length_;
      leaves_[leafnum]->quater_length_ = quater_length_ / 2;
      return leaves_[leafnum]->Insert(pv);
    }
  }
  return nullptr;
}

void VoxelMapManager::StateEstimation(StatesGroup &state_propagat)
{
  const size_t n_pts = feats_down_body_->size();
  cross_mat_list_.resize(n_pts);
  body_cov_list_.resize(n_pts);
  point_imu_list_.resize(n_pts);
  point_world_prop_list_.resize(n_pts);
  var_prop_list_.resize(n_pts);
  pv_list_.resize(n_pts);

  const M3D R_prop_ext = state_propagat.rot_end * extR_;
  const M3D R_prop_ext_T = R_prop_ext.transpose();
  const M3D &R_prop = state_propagat.rot_end;
  const V3D &t_prop = state_propagat.pos_end;
  const float dept_err = static_cast<float>(config_setting_.dept_err_);
  const float beam_err = static_cast<float>(config_setting_.beam_err_);

  // Precompute all state_propagat-dependent quantities ONCE across all ICP iterations!
  for (size_t i = 0; i < n_pts; i++)
  {
    const auto &fp = feats_down_body_->points[i];
    V3D point_b(fp.x, fp.y, fp.z);
    if (point_b[2] == 0) { point_b[2] = 0.001; }
    M3D var;
    calcBodyCov(point_b, dept_err, beam_err, var);
    body_cov_list_[i] = var;

    const V3D point_imu = extR_ * point_b + extT_;
    point_imu_list_[i] = point_imu;
    M3D point_crossmat;
    point_crossmat << SKEW_SYM_MATRX(point_imu);
    cross_mat_list_[i] = point_crossmat;

    point_world_prop_list_[i] = R_prop * point_imu + t_prop;
    var_prop_list_[i].noalias() = R_prop_ext * var * R_prop_ext_T;

    pv_list_[i].point_b << fp.x, fp.y, fp.z;
    pv_list_[i].body_var = var;
  }

  int rematch_num = 0;
  MD(DIM_STATE, DIM_STATE) G, H_T_H, I_STATE;
  G.setZero();
  H_T_H.setZero();
  I_STATE.setIdentity();

  bool flg_EKF_converged = false, EKF_stop_flg = false;
  for (int iterCount = 0; iterCount < config_setting_.max_iterations_; iterCount++)
  {
    const M3D &R_cur = state_.rot_end;
    const M3D R_cur_T = R_cur.transpose();
    const V3D &t_cur = state_.pos_end;
    const M3D rot_var = state_.cov.block<3, 3>(0, 0);
    const M3D t_var = state_.cov.block<3, 3>(3, 3);

    // Fused world transform + point covariance update (avoids separate TransformLidar pass).
    for (size_t i = 0; i < n_pts; i++)
    {
      pointWithVar &pv = pv_list_[i];
      pv.point_w.noalias() = R_cur * point_imu_list_[i] + t_cur;
      const M3D &point_crossmat = cross_mat_list_[i];
      pv.var.noalias() = R_cur * body_cov_list_[i] * R_cur_T
                       - point_crossmat * rot_var * point_crossmat
                       + t_var;
    }

    BuildResidualListOMP(pv_list_, ptpl_list_);

    double total_residual = 0.0;
    effct_feat_num_ = 0;
    Eigen::Matrix<double, 6, 6> H6 = Eigen::Matrix<double, 6, 6>::Zero();
    Eigen::Matrix<double, 6, 1> HTz = Eigen::Matrix<double, 6, 1>::Zero();

    // Direct symmetric 6x6 register accumulation (100% mathematically identical to Hsub_T_R_inv * Hsub).
    for (size_t i = 0; i < n_pts; i++)
    {
      if (!useful_ptpl_[i]) continue;
      ++effct_feat_num_;
      const ResidualMatch &m = all_match_list_[i];
      const VoxelPlane &plane = *m.plane_ptr_;
      total_residual += std::fabs(m.dis_to_plane_);

      const V3D d_prop = point_world_prop_list_[i] - plane.center_;
      const V3D neg_n = -plane.normal_;
      const double sigma_l = symQuad6(d_prop, neg_n, plane.plane_var_);
      const double n_var_n = symQuad3(plane.normal_, var_prop_list_[i]);
      const double r_inv = 1.0 / (0.001 + sigma_l + n_var_n);

      const V3D n_body = R_cur_T * plane.normal_;
      const V3D A = point_imu_list_[i].cross(n_body);
      const double h[6] = {A[0], A[1], A[2], plane.normal_[0], plane.normal_[1], plane.normal_[2]};
      const double meas = -static_cast<double>(m.dis_to_plane_);

      for (int r = 0; r < 6; ++r)
      {
        const double hr_w = h[r] * r_inv;
        HTz[r] += hr_w * meas;
        for (int c = r; c < 6; ++c)
        {
          H6(r, c) += hr_w * h[c];
        }
      }
    }

    for (int r = 1; r < 6; ++r)
    {
      for (int c = 0; c < r; ++c) H6(r, c) = H6(c, r);
    }

    cout << "[ LIO ] Raw feature num: " << feats_undistort_->size() << ", downsampled feature num:" << feats_down_size_
         << " effective feature num: " << effct_feat_num_ << " average residual: " << total_residual / effct_feat_num_ << endl;

    EKF_stop_flg = false;
    flg_EKF_converged = false;
    H_T_H.block<6, 6>(0, 0) = H6;
    MD(DIM_STATE, DIM_STATE) K_1 = (H_T_H + state_.cov.inverse()).inverse();
    G.block<DIM_STATE, 6>(0, 0).noalias() = K_1.block<DIM_STATE, 6>(0, 0) * H6;
    auto vec = state_propagat - state_;
    VD(DIM_STATE)
    solution = K_1.block<DIM_STATE, 6>(0, 0) * HTz + vec - G.block<DIM_STATE, 6>(0, 0) * vec.block<6, 1>(0, 0);
    state_ += solution;
    auto rot_add = solution.block<3, 1>(0, 0);
    auto t_add = solution.block<3, 1>(3, 0);
    if ((rot_add.norm() * 57.3 < 0.01) && (t_add.norm() * 100 < 0.015)) { flg_EKF_converged = true; }
    V3D euler_cur = state_.rot_end.eulerAngles(2, 1, 0);

    if (flg_EKF_converged || ((rematch_num == 0) && (iterCount == (config_setting_.max_iterations_ - 2)))) { rematch_num++; }

    if (!EKF_stop_flg && (rematch_num >= 2 || (iterCount == config_setting_.max_iterations_ - 1)))
    {
      state_.cov = (I_STATE - G) * state_.cov;
      position_last_ = state_.pos_end;
      geoQuat_ = tf::createQuaternionMsgFromRollPitchYaw(euler_cur(0), euler_cur(1), euler_cur(2));
      EKF_stop_flg = true;
    }
    if (EKF_stop_flg) break;
  }
}

void VoxelMapManager::TransformLidar(const Eigen::Matrix3d rot, const Eigen::Vector3d t, const PointCloudXYZI::Ptr &input_cloud,
                                     pcl::PointCloud<pcl::PointXYZI>::Ptr &trans_cloud)
{
  trans_cloud->clear();
  trans_cloud->reserve(input_cloud->size());
  for (size_t i = 0; i < input_cloud->size(); i++)
  {
    pcl::PointXYZINormal p_c = input_cloud->points[i];
    Eigen::Vector3d p(p_c.x, p_c.y, p_c.z);
    p = (rot * (extR_ * p + extT_) + t);
    pcl::PointXYZI pi;
    pi.x = p(0);
    pi.y = p(1);
    pi.z = p(2);
    pi.intensity = p_c.intensity;
    trans_cloud->points.push_back(pi);
  }
}

void VoxelMapManager::BuildVoxelMap()
{
  float voxel_size = config_setting_.max_voxel_size_;
  float planer_threshold = config_setting_.planner_threshold_;
  int max_layer = config_setting_.max_layer_;
  int max_points_num = config_setting_.max_points_num_;
  std::vector<int> layer_init_num = convertToIntVectorSafe(config_setting_.layer_init_num_);

  std::vector<pointWithVar> input_points;

  for (size_t i = 0; i < feats_down_world_->size(); i++)
  {
    pointWithVar pv;
    pv.point_w << feats_down_world_->points[i].x, feats_down_world_->points[i].y, feats_down_world_->points[i].z;
    V3D point_this(feats_down_body_->points[i].x, feats_down_body_->points[i].y, feats_down_body_->points[i].z);
    M3D var;
    calcBodyCov(point_this, config_setting_.dept_err_, config_setting_.beam_err_, var);
    M3D point_crossmat;
    point_crossmat << SKEW_SYM_MATRX(point_this);
    var = (state_.rot_end * extR_) * var * (state_.rot_end * extR_).transpose() +
          (-point_crossmat) * state_.cov.block<3, 3>(0, 0) * (-point_crossmat).transpose() + state_.cov.block<3, 3>(3, 3);
    pv.var = var;
    input_points.push_back(pv);
  }

  uint plsize = input_points.size();
  for (uint i = 0; i < plsize; i++)
  {
    const pointWithVar p_v = input_points[i];
    float loc_xyz[3];
    for (int j = 0; j < 3; j++)
    {
      loc_xyz[j] = p_v.point_w[j] / voxel_size;
      if (loc_xyz[j] < 0) { loc_xyz[j] -= 1.0; }
    }
    VOXEL_LOCATION position((int64_t)loc_xyz[0], (int64_t)loc_xyz[1], (int64_t)loc_xyz[2]);
    auto iter = voxel_map_.find(position);
    if (iter != voxel_map_.end())
    {
      VoxelOctoTree *octo = iter->second;
      octo->temp_points_.push_back(p_v);
      octo->new_points_++;
    }
    else
    {
      VoxelOctoTree *octo_tree = new VoxelOctoTree(max_layer, 0, layer_init_num[0], max_points_num, planer_threshold);
      if (config_setting_.lru_enabled)
      {
        lru_order_.push_front(position);
        octo_tree->lru_it_ = lru_order_.begin();
      }
      octo_tree->quater_length_ = voxel_size / 4;
      octo_tree->voxel_center_[0] = (0.5 + position.x) * voxel_size;
      octo_tree->voxel_center_[1] = (0.5 + position.y) * voxel_size;
      octo_tree->voxel_center_[2] = (0.5 + position.z) * voxel_size;
      octo_tree->temp_points_.push_back(p_v);
      octo_tree->new_points_++;
      octo_tree->layer_init_num_ = layer_init_num;
      voxel_map_.emplace(position, octo_tree);
    }
  }
  for (auto iter = voxel_map_.begin(); iter != voxel_map_.end(); ++iter)
  {
    iter->second->init_octo_tree();
  }
}

V3F VoxelMapManager::RGBFromVoxel(const V3D &input_point)
{
  int64_t loc_xyz[3];
  for (int j = 0; j < 3; j++)
  {
    loc_xyz[j] = floor(input_point[j] / config_setting_.max_voxel_size_);
  }

  VOXEL_LOCATION position((int64_t)loc_xyz[0], (int64_t)loc_xyz[1], (int64_t)loc_xyz[2]);
  int64_t ind = loc_xyz[0] + loc_xyz[1] + loc_xyz[2];
  uint k((ind + 100000) % 3);
  V3F RGB((k == 0) * 255.0, (k == 1) * 255.0, (k == 2) * 255.0);
  // cout<<"RGB: "<<RGB.transpose()<<endl;
  return RGB;
}

void VoxelMapManager::UpdateVoxelMap(const std::vector<pointWithVar> &input_points)
{
  const float voxel_size = static_cast<float>(config_setting_.max_voxel_size_);
  const float inv_voxel = 1.0f / voxel_size;
  const float planer_threshold = static_cast<float>(config_setting_.planner_threshold_);
  const int max_layer = config_setting_.max_layer_;
  const int max_points_num = config_setting_.max_points_num_;
  const bool lru_en = config_setting_.lru_enabled;
  std::vector<int> layer_init_num = convertToIntVectorSafe(config_setting_.layer_init_num_);
  const size_t plsize = input_points.size();
  for (size_t i = 0; i < plsize; i++)
  {
    const pointWithVar &p_v = input_points[i];
    float lx = static_cast<float>(p_v.point_w[0]) * inv_voxel;
    float ly = static_cast<float>(p_v.point_w[1]) * inv_voxel;
    float lz = static_cast<float>(p_v.point_w[2]) * inv_voxel;
    if (lx < 0.0f) lx -= 1.0f;
    if (ly < 0.0f) ly -= 1.0f;
    if (lz < 0.0f) lz -= 1.0f;
    const VOXEL_LOCATION position(static_cast<int64_t>(lx), static_cast<int64_t>(ly), static_cast<int64_t>(lz));
    auto iter = voxel_map_.find(position);
    if (iter != voxel_map_.end())
    {
      VoxelOctoTree *octo = iter->second;
      octo->UpdateOctoTree(p_v);
      if (lru_en)
      {
        lru_order_.splice(lru_order_.begin(), lru_order_, octo->lru_it_);
      }
    }
    else
    {
      VoxelOctoTree *octo_tree = new VoxelOctoTree(max_layer, 0, layer_init_num[0], max_points_num, planer_threshold);
      if (lru_en)
      {
        lru_order_.push_front(position);
        octo_tree->lru_it_ = lru_order_.begin();
      }
      octo_tree->layer_init_num_ = layer_init_num;
      octo_tree->quater_length_ = voxel_size * 0.25f;
      octo_tree->voxel_center_[0] = (0.5 + position.x) * voxel_size;
      octo_tree->voxel_center_[1] = (0.5 + position.y) * voxel_size;
      octo_tree->voxel_center_[2] = (0.5 + position.z) * voxel_size;
      octo_tree->UpdateOctoTree(p_v);
      voxel_map_.emplace(position, octo_tree);
    }
  }
  map_roots_before_ = map_roots_after_ = voxel_map_.size();
  map_visited_ = map_erased_ = 0;
  map_cleanup_ms_ = 0;
}

void VoxelMapManager::BuildResidualListOMP(std::vector<pointWithVar> &pv_list, std::vector<PointToPlane> & /*ptpl_list*/)
{
  const double inv_voxel = 1.0 / config_setting_.max_voxel_size_;
  const size_t n_pts = pv_list.size();
  all_match_list_.resize(n_pts);
  useful_ptpl_.assign(n_pts, 0);
  #ifdef MP_EN
    omp_set_num_threads(MP_PROC_NUM);
    #pragma omp parallel for schedule(static)
  #endif
  for (int i = 0; i < static_cast<int>(n_pts); i++)
  {
    pointWithVar &pv = pv_list[i];
    float loc_xyz[3];
    for (int j = 0; j < 3; j++)
    {
      loc_xyz[j] = static_cast<float>(pv.point_w[j] * inv_voxel);
      if (loc_xyz[j] < 0.0f) { loc_xyz[j] -= 1.0f; }
    }
    const VOXEL_LOCATION position(static_cast<int64_t>(loc_xyz[0]), static_cast<int64_t>(loc_xyz[1]), static_cast<int64_t>(loc_xyz[2]));
    auto iter = voxel_map_.find(position);
    if (iter != voxel_map_.end())
    {
      VoxelOctoTree *current_octo = iter->second;
      ResidualMatch match;
      bool is_sucess = false;
      double best_sigma_l = 0.0, best_d2 = 0.0, best_score = std::numeric_limits<double>::infinity();
      build_single_residual(pv, current_octo, 0, is_sucess, best_sigma_l, best_d2, best_score, match);
      if (!is_sucess)
      {
        VOXEL_LOCATION near_position = position;
        if (loc_xyz[0] > (current_octo->voxel_center_[0] + current_octo->quater_length_)) { near_position.x += 1; }
        else if (loc_xyz[0] < (current_octo->voxel_center_[0] - current_octo->quater_length_)) { near_position.x -= 1; }
        if (loc_xyz[1] > (current_octo->voxel_center_[1] + current_octo->quater_length_)) { near_position.y += 1; }
        else if (loc_xyz[1] < (current_octo->voxel_center_[1] - current_octo->quater_length_)) { near_position.y -= 1; }
        if (loc_xyz[2] > (current_octo->voxel_center_[2] + current_octo->quater_length_)) { near_position.z += 1; }
        else if (loc_xyz[2] < (current_octo->voxel_center_[2] - current_octo->quater_length_)) { near_position.z -= 1; }
        if (!(near_position == position))
        {
          auto iter_near = voxel_map_.find(near_position);
          if (iter_near != voxel_map_.end())
          {
            build_single_residual(pv, iter_near->second, 0, is_sucess, best_sigma_l, best_d2, best_score, match);
          }
        }
      }
      // Lock-free write to disjoint index [i] (useful_ptpl_ is uint8_t, not bit-packed bool!)
      if (is_sucess)
      {
        useful_ptpl_[i] = 1;
        all_match_list_[i] = match;
      }
    }
  }
}

void VoxelMapManager::build_single_residual(pointWithVar &pv, const VoxelOctoTree *current_octo, const int current_layer, bool &is_sucess,
                                            double &best_sigma_l, double &best_d2, double &best_score, ResidualMatch &match)
{
  const int max_layer = config_setting_.max_layer_;
  const double sigma_num_sq = config_setting_.sigma_num_ * config_setting_.sigma_num_;
  const Eigen::Vector3d &p_w = pv.point_w;

  if (current_octo->plane_ptr_->is_plane_)
  {
    const VoxelPlane &plane = *current_octo->plane_ptr_;
    const double signed_dis = plane.normal_(0) * p_w(0) + plane.normal_(1) * p_w(1) + plane.normal_(2) * p_w(2) + plane.d_;
    const double d2 = signed_dis * signed_dis;
    const double dx = plane.center_(0) - p_w(0);
    const double dy = plane.center_(1) - p_w(1);
    const double dz = plane.center_(2) - p_w(2);
    const double dis_to_center = dx * dx + dy * dy + dz * dz;
    const double max_rad = 3.0 * static_cast<double>(plane.radius_);

    if (dis_to_center - d2 <= max_rad * max_rad)
    {
      const Eigen::Vector3d p_to_c = p_w - plane.center_;
      const Eigen::Vector3d neg_n = -plane.normal_;
      const double sigma_l = symQuad6(p_to_c, neg_n, plane.plane_var_) + symQuad3(plane.normal_, pv.var);
      if (d2 < sigma_num_sq * sigma_l)
      {
        if (!is_sucess)
        {
          is_sucess = true;
          best_sigma_l = sigma_l;
          best_d2 = d2;
          pv.normal = plane.normal_;
          match.plane_ptr_ = &plane;
          match.layer_ = current_layer;
          match.dis_to_plane_ = static_cast<float>(signed_dis);
        }
        else
        {
          // Maximizing (1/sqrt(sigma_l)) * exp(-0.5 * d2 / sigma_l) is strictly equivalent
          // to minimizing log(sigma_l) + d2 / sigma_l (avoids log/exp on single-match points!).
          if (!std::isfinite(best_score))
          {
            best_score = std::log(best_sigma_l) + best_d2 / best_sigma_l;
          }
          const double score = std::log(sigma_l) + d2 / sigma_l;
          if (score < best_score)
          {
            best_score = score;
            best_sigma_l = sigma_l;
            best_d2 = d2;
            pv.normal = plane.normal_;
            match.plane_ptr_ = &plane;
            match.layer_ = current_layer;
            match.dis_to_plane_ = static_cast<float>(signed_dis);
          }
        }
      }
    }
    return;
  }
  else
  {
    if (current_layer < max_layer)
    {
      for (size_t leafnum = 0; leafnum < 8; leafnum++)
      {
        if (current_octo->leaves_[leafnum] != nullptr)
        {
          build_single_residual(pv, current_octo->leaves_[leafnum], current_layer + 1, is_sucess,
                                best_sigma_l, best_d2, best_score, match);
        }
      }
    }
  }
}

void VoxelMapManager::pubVoxelMap()
{
  double max_trace = 0.25;
  double pow_num = 0.2;
  rclcpp::Rate loop(500);
  float use_alpha = 0.8;
  visualization_msgs::msg::MarkerArray voxel_plane;
  voxel_plane.markers.reserve(1000000);
  std::vector<VoxelPlane> pub_plane_list;
  for (auto iter = voxel_map_.begin(); iter != voxel_map_.end(); iter++)
  {
    GetUpdatePlane(iter->second, config_setting_.max_layer_, pub_plane_list);
  }
  for (size_t i = 0; i < pub_plane_list.size(); i++)
  {
    V3D plane_cov = pub_plane_list[i].plane_var_.block<3, 3>(0, 0).diagonal();
    double trace = plane_cov.sum();
    if (trace >= max_trace) { trace = max_trace; }
    trace = trace * (1.0 / max_trace);
    trace = pow(trace, pow_num);
    uint8_t r, g, b;
    mapJet(trace, 0, 1, r, g, b);
    Eigen::Vector3d plane_rgb(r / 256.0, g / 256.0, b / 256.0);
    double alpha;
    if (pub_plane_list[i].is_plane_) { alpha = use_alpha; }
    else { alpha = 0; }
    pubSinglePlane(voxel_plane, "plane", pub_plane_list[i], alpha, plane_rgb);
  }
  voxel_map_pub_->publish(voxel_plane);
  loop.sleep();
}

void VoxelMapManager::GetUpdatePlane(const VoxelOctoTree *current_octo, const int pub_max_voxel_layer, std::vector<VoxelPlane> &plane_list)
{
  if (current_octo->layer_ > pub_max_voxel_layer) { return; }
  if (current_octo->plane_ptr_->is_update_) { plane_list.push_back(*current_octo->plane_ptr_); }
  if (current_octo->layer_ < current_octo->max_layer_)
  {
    if (!current_octo->plane_ptr_->is_plane_)
    {
      for (size_t i = 0; i < 8; i++)
      {
        if (current_octo->leaves_[i] != nullptr) { GetUpdatePlane(current_octo->leaves_[i], pub_max_voxel_layer, plane_list); }
      }
    }
  }
  return;
}

void VoxelMapManager::pubSinglePlane(visualization_msgs::msg::MarkerArray &plane_pub, const std::string plane_ns, const VoxelPlane &single_plane,
                                     const float alpha, const Eigen::Vector3d rgb)
{
  visualization_msgs::msg::Marker plane;
  plane.header.frame_id = "odom";
  plane.header.stamp = rclcpp::Time();
  plane.ns = plane_ns;
  plane.id = single_plane.id_;
  plane.type = visualization_msgs::msg::Marker::CYLINDER;
  plane.action = visualization_msgs::msg::Marker::ADD;
  plane.pose.position.x = single_plane.center_[0];
  plane.pose.position.y = single_plane.center_[1];
  plane.pose.position.z = single_plane.center_[2];
  geometry_msgs::msg::Quaternion q;
  CalcVectQuation(single_plane.x_normal_, single_plane.y_normal_, single_plane.normal_, q);
  plane.pose.orientation = q;
  plane.scale.x = 3 * sqrt(single_plane.max_eigen_value_);
  plane.scale.y = 3 * sqrt(single_plane.mid_eigen_value_);
  plane.scale.z = 2 * sqrt(single_plane.min_eigen_value_);
  plane.color.a = alpha;
  plane.color.r = rgb(0);
  plane.color.g = rgb(1);
  plane.color.b = rgb(2);
  plane.lifetime = rclcpp::Duration::from_seconds(0.01);
  plane_pub.markers.push_back(plane);
}

void VoxelMapManager::CalcVectQuation(const Eigen::Vector3d &x_vec, const Eigen::Vector3d &y_vec, const Eigen::Vector3d &z_vec,
                                      geometry_msgs::msg::Quaternion &q)
{
  Eigen::Matrix3d rot;
  rot << x_vec(0), x_vec(1), x_vec(2), y_vec(0), y_vec(1), y_vec(2), z_vec(0), z_vec(1), z_vec(2);
  Eigen::Matrix3d rotation = rot.transpose();
  Eigen::Quaterniond eq(rotation);
  q.w = eq.w();
  q.x = eq.x();
  q.y = eq.y();
  q.z = eq.z();
}

void VoxelMapManager::mapJet(double v, double vmin, double vmax, uint8_t &r, uint8_t &g, uint8_t &b)
{
  r = 255;
  g = 255;
  b = 255;

  if (v < vmin) { v = vmin; }

  if (v > vmax) { v = vmax; }

  double dr, dg, db;

  if (v < 0.1242)
  {
    db = 0.504 + ((1. - 0.504) / 0.1242) * v;
    dg = dr = 0.;
  }
  else if (v < 0.3747)
  {
    db = 1.;
    dr = 0.;
    dg = (v - 0.1242) * (1. / (0.3747 - 0.1242));
  }
  else if (v < 0.6253)
  {
    db = (0.6253 - v) * (1. / (0.6253 - 0.3747));
    dg = 1.;
    dr = (v - 0.3747) * (1. / (0.6253 - 0.3747));
  }
  else if (v < 0.8758)
  {
    db = 0.;
    dr = 1.;
    dg = (0.8758 - v) * (1. / (0.8758 - 0.6253));
  }
  else
  {
    db = 0.;
    dg = 0.;
    dr = 1. - (v - 0.8758) * ((1. - 0.504) / (1. - 0.8758));
  }

  r = (uint8_t)(255 * dr);
  g = (uint8_t)(255 * dg);
  b = (uint8_t)(255 * db);
}

void VoxelMapManager::mapSliding()
{
  if (config_setting_.lru_enabled)
  {
    const double cleanup_start = omp_get_wtime();
    // Evict after the complete frame update, never during point insertion.
    while (voxel_map_.size() > static_cast<size_t>(config_setting_.lru_capacity))
    {
      const VOXEL_LOCATION key = lru_order_.back();
      auto it = voxel_map_.find(key);
      delete it->second;
      voxel_map_.erase(it);
      lru_order_.pop_back();
      ++map_visited_;
      ++map_erased_;
    }
    map_roots_after_ = voxel_map_.size();
    map_cleanup_ms_ = (omp_get_wtime() - cleanup_start) * 1000.0;
    return;
  }

  if((position_last_ - last_slide_position).norm() < config_setting_.sliding_thresh)
  {
    std::cout<<RED<<"[DEBUG]: Last sliding length "<<(position_last_ - last_slide_position).norm()<<RESET<<"\n";
    return;
  }

  //get global id now
  last_slide_position = position_last_;
  double t_sliding_start = omp_get_wtime();
  float loc_xyz[3];
  for (int j = 0; j < 3; j++)
  {
    loc_xyz[j] = position_last_[j] / config_setting_.max_voxel_size_;
    if (loc_xyz[j] < 0) { loc_xyz[j] -= 1.0; }
  }
  // VOXEL_LOCATION position((int64_t)loc_xyz[0], (int64_t)loc_xyz[1], (int64_t)loc_xyz[2]);//discrete global
  clearMemOutOfMap((int64_t)loc_xyz[0] + config_setting_.half_map_size, (int64_t)loc_xyz[0] - config_setting_.half_map_size,
                    (int64_t)loc_xyz[1] + config_setting_.half_map_size, (int64_t)loc_xyz[1] - config_setting_.half_map_size,
                    (int64_t)loc_xyz[2] + config_setting_.half_map_size, (int64_t)loc_xyz[2] - config_setting_.half_map_size);
  double t_sliding_end = omp_get_wtime();
  map_roots_after_ = voxel_map_.size();
  map_cleanup_ms_ = (t_sliding_end - t_sliding_start) * 1000.0;
  std::cout<<RED<<"[DEBUG]: Delete "<<map_erased_<<" root voxels"<<RESET<<"\n";
  std::cout<<RED<<"[DEBUG]: Map sliding using "<<t_sliding_end - t_sliding_start<<" secs"<<RESET<<"\n";
  return;
}

void VoxelMapManager::clearMemOutOfMap(const int& x_max,const int& x_min,const int& y_max,const int& y_min,const int& z_max,const int& z_min )
{
  // double delete_time = 0;
  // double last_delete_time = 0;
  for (auto it = voxel_map_.begin(); it != voxel_map_.end(); )
  {
    ++map_visited_;
    const VOXEL_LOCATION& loc = it->first;
    bool should_remove = loc.x > x_max || loc.x < x_min || loc.y > y_max || loc.y < y_min || loc.z > z_max || loc.z < z_min;
    if (should_remove){
      // last_delete_time = omp_get_wtime();
      delete it->second;
      it = voxel_map_.erase(it);
      // delete_time += omp_get_wtime() - last_delete_time;
      ++map_erased_;
    } else {
      ++it;
    }
  }

  // std::cout<<RED<<"[DEBUG]: Delete "<<delete_voxel_cout<<" voxels using "<<delete_time<<" s"<<RESET<<"\n";
}
