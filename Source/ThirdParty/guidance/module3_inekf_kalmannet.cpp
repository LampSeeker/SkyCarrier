#include "module3_inekf_kalmannet.hpp"
#include <algorithm>
#include <cmath>
#include <random>

namespace guidance {

Eigen::Matrix3d skew(const Eigen::Vector3d& v) noexcept {
    Eigen::Matrix3d m;
    m << 0.0, -v.z(), v.y(),
         v.z(), 0.0, -v.x(),
         -v.y(), v.x(), 0.0;
    return m;
}

std::pair<Eigen::Matrix3d, Eigen::Matrix3d> so3_exp_and_left_jacobian(const Eigen::Vector3d& phi) noexcept {
    const double theta = phi.norm();
    const Eigen::Matrix3d phi_hat = skew(phi);
    const Eigen::Matrix3d phi_hat_sq = phi_hat * phi_hat;
    const Eigen::Matrix3d eye3 = Eigen::Matrix3d::Identity();

    if (theta < 1e-7) {
        return {
            eye3 + phi_hat + 0.5 * phi_hat_sq,
            eye3 + 0.5 * phi_hat + (1.0 / 6.0) * phi_hat_sq
        };
    }
    const double sin_t = std::sin(theta);
    const double cos_t = std::cos(theta);
    const double c1 = sin_t / theta;
    const double c2 = (1.0 - cos_t) / (theta * theta);
    const double c3 = (theta - sin_t) / (theta * theta * theta);

    return {
        eye3 + c1 * phi_hat + c2 * phi_hat_sq,
        eye3 + c2 * phi_hat + c3 * phi_hat_sq
    };
}

Matrix5d exp_se23(const Vector9d& xi) noexcept {
    const auto [rot, j_l] = so3_exp_and_left_jacobian(xi.head<3>());
    Matrix5d out = Matrix5d::Identity();
    out.block<3, 3>(0, 0) = rot;
    out.block<3, 1>(0, 3) = j_l * xi.segment<3>(3);
    out.block<3, 1>(0, 4) = j_l * xi.segment<3>(6);
    return out;
}

Vector9d log_se23(const Matrix5d& x) noexcept {
    const Eigen::Matrix3d rot = x.block<3, 3>(0, 0);
    const double trace_val = std::clamp((rot.trace() - 1.0) * 0.5, -1.0, 1.0);
    const double theta = std::acos(trace_val);

    Eigen::Matrix3d phi_hat, j_l_inv;
    const Eigen::Matrix3d eye3 = Eigen::Matrix3d::Identity();

    if (theta < 1e-7) {
        phi_hat = 0.5 * (rot - rot.transpose());
        j_l_inv = eye3 - 0.5 * phi_hat + (1.0 / 12.0) * (phi_hat * phi_hat);
    } else {
        phi_hat = (theta / (2.0 * std::sin(theta))) * (rot - rot.transpose());
        const double half_theta = 0.5 * theta;
        const double cot_half = std::cos(half_theta) / std::sin(half_theta);
        const double c = (1.0 - theta * 0.5 * cot_half) / (theta * theta);
        j_l_inv = eye3 - 0.5 * phi_hat + c * (phi_hat * phi_hat);
    }

    Vector9d out;
    out.head<3>() << phi_hat(2, 1), phi_hat(0, 2), phi_hat(1, 0);
    out.segment<3>(3) = j_l_inv * x.block<3, 1>(0, 3);
    out.segment<3>(6) = j_l_inv * x.block<3, 1>(0, 4);
    return out;
}

Eigen::Matrix3d compensate_shutter_imu_rotation(
    const Eigen::Matrix3d& self_rot_world,
    const std::optional<Eigen::Vector3d>& omega_self,
    double shutter_dt
) noexcept {
    if (!omega_self.has_value() || std::abs(shutter_dt) < 1e-9) {
        return self_rot_world;
    }
    const auto [delta_rot, _] = so3_exp_and_left_jacobian(omega_self.value() * shutter_dt);
    return self_rot_world * delta_rot;
}

// --- KalmanNetGainEstimator ---

KalmanNetGainEstimator::KalmanNetGainEstimator(
    int state_dim, int obs_dim, int hidden_dim, bool include_state_evol, unsigned int seed
)
    : state_dim_(state_dim),
      obs_dim_(obs_dim),
      hidden_dim_(hidden_dim),
      include_state_evol_(include_state_evol) {
    const int in_dim = obs_dim * 2 + state_dim * (include_state_evol ? 2 : 1);
    std::mt19937 gen(seed);

    std::normal_distribution<double> dist_in(0.0, std::sqrt(2.0 / in_dim));
    w_in_ = Eigen::MatrixXd::NullaryExpr(hidden_dim, in_dim, [&] { return dist_in(gen); });
    b_in_ = Eigen::VectorXd::Zero(hidden_dim);

    const double scale_h = 1.0 / std::sqrt(static_cast<double>(hidden_dim));
    std::uniform_real_distribution<double> dist_h(-scale_h, scale_h);
    w_ih_ = Eigen::MatrixXd::NullaryExpr(3 * hidden_dim, hidden_dim, [&] { return dist_h(gen); });
    b_ih_ = Eigen::VectorXd::Zero(3 * hidden_dim);
    w_hh_ = Eigen::MatrixXd::NullaryExpr(3 * hidden_dim, hidden_dim, [&] { return dist_h(gen); });
    b_hh_ = Eigen::VectorXd::Zero(3 * hidden_dim);

    std::normal_distribution<double> dist_out(0.0, 0.05);
    w_out_ = Eigen::MatrixXd::NullaryExpr(state_dim * obs_dim, hidden_dim, [&] { return dist_out(gen); });
    b_out_ = Eigen::VectorXd::Zero(state_dim * obs_dim);
    h_ = Eigen::VectorXd::Zero(hidden_dim);
}

void KalmanNetGainEstimator::reset_hidden() noexcept {
    h_.setZero();
}

Eigen::VectorXd KalmanNetGainEstimator::sigmoid(const Eigen::VectorXd& x) {
    return (1.0 / (1.0 + (-x.array().max(-60.0).min(60.0)).exp())).matrix();
}

void KalmanNetGainEstimator::load_weights(
    const Eigen::MatrixXd& w_in, const Eigen::VectorXd& b_in,
    const Eigen::MatrixXd& w_ih, const Eigen::VectorXd& b_ih,
    const Eigen::MatrixXd& w_hh, const Eigen::VectorXd& b_hh,
    const Eigen::MatrixXd& w_out, const Eigen::VectorXd& b_out
) {
    w_in_ = w_in; b_in_ = b_in;
    w_ih_ = w_ih; b_ih_ = b_ih;
    w_hh_ = w_hh; b_hh_ = b_hh;
    w_out_ = w_out; b_out_ = b_out;
}

Eigen::MatrixXd KalmanNetGainEstimator::step(
    const Eigen::VectorXd& innovation,
    const Eigen::VectorXd& delta_obs,
    const Eigen::VectorXd& prev_dx,
    const std::optional<Eigen::VectorXd>& prev_dx_evol
) {
    const int in_dim = obs_dim_ * 2 + state_dim_ * (include_state_evol_ ? 2 : 1);
    Eigen::VectorXd feat(in_dim);
    feat.segment(0, obs_dim_) = innovation;
    feat.segment(obs_dim_, obs_dim_) = delta_obs;
    feat.segment(obs_dim_ * 2, state_dim_) = prev_dx;
    if (include_state_evol_) {
        if (prev_dx_evol.has_value()) {
            feat.segment(obs_dim_ * 2 + state_dim_, state_dim_) = prev_dx_evol.value();
        } else {
            feat.segment(obs_dim_ * 2 + state_dim_, state_dim_).setZero();
        }
    }

    const Eigen::VectorXd emb = (w_in_ * feat + b_in_).cwiseMax(0.0);
    const Eigen::VectorXd gi = w_ih_ * emb + b_ih_;
    const Eigen::VectorXd gh = w_hh_ * h_ + b_hh_;

    const Eigen::VectorXd r_gate = sigmoid(gi.segment(0, hidden_dim_) + gh.segment(0, hidden_dim_));
    const Eigen::VectorXd z_gate = sigmoid(gi.segment(hidden_dim_, hidden_dim_) + gh.segment(hidden_dim_, hidden_dim_));
    const Eigen::VectorXd n_gate = (gi.segment(2 * hidden_dim_, hidden_dim_).array() +
                                    r_gate.array() * gh.segment(2 * hidden_dim_, hidden_dim_).array()).tanh().matrix();

    h_ = ((1.0 - z_gate.array()) * n_gate.array() + z_gate.array() * h_.array()).matrix();
    const Eigen::VectorXd k_flat = w_out_ * h_ + b_out_;

    Eigen::MatrixXd k_gain(state_dim_, obs_dim_);
    for (int r = 0; r < state_dim_; ++r) {
        for (int c = 0; c < obs_dim_; ++c) {
            k_gain(r, c) = k_flat(r * obs_dim_ + c);
        }
    }
    return k_gain;
}

// --- TargetInEKF ---

TargetInEKF::TargetInEKF(
    double fx, double fy, double cx, double cy, double target_real_width,
    const std::optional<Eigen::Matrix3d>& cam_to_body_rot
) noexcept
    : fx_(fx), fy_(fy), cx_(cx), cy_(cy), W_real_(target_real_width),
      R_c_b_(cam_to_body_rot.value_or(Eigen::Matrix3d::Identity())) {
    Q.diagonal() << 0.05, 0.05, 0.05, 1.5, 1.5, 1.5, 0.2, 0.2, 0.2;
    reset();
}

void TargetInEKF::reset() noexcept {
    X.setIdentity();
    P.setZero();
    P.diagonal() << 0.1, 0.1, 0.1, 5.0, 5.0, 5.0, 2.0, 2.0, 2.0;
    initialized = false;
    prev_obs_.reset();
    prev_dx_.setZero();
    prev_state_vec_.setZero();
    prev_dx_evol_.setZero();
}

std::pair<Eigen::Vector3d, double> TargetInEKF::pixel_to_world_bearing_and_depth(
    const Eigen::Vector2d& uv,
    double w_px,
    const Eigen::Matrix3d& self_rot_world,
    const std::optional<Eigen::Vector3d>& omega_self,
    double shutter_dt
) const noexcept {
    const Eigen::Vector3d p_norm{(uv.x() - cx_) / fx_, (uv.y() - cy_) / fy_, 1.0};
    const Eigen::Vector3d b_cam = p_norm.normalized();
    const Eigen::Matrix3d rot_aligned = compensate_shutter_imu_rotation(self_rot_world, omega_self, shutter_dt);
    Eigen::Vector3d b_world = rot_aligned * R_c_b_ * b_cam;
    b_world /= std::max(b_world.norm(), 1e-9);
    const double est_depth = (fx_ * W_real_) / std::max(w_px, 1.0);
    return {b_world, est_depth};
}

void TargetInEKF::predict(double dt) noexcept {
    const Eigen::Vector3d v = X.block<3, 1>(0, 3);
    const Eigen::Vector3d p = X.block<3, 1>(0, 4);

    X.block<3, 1>(0, 4) = p + v * dt;

    Matrix9d a_mat = Matrix9d::Zero();
    a_mat.block<3, 3>(6, 3) = Eigen::Matrix3d::Identity();
    const Matrix9d phi = Matrix9d::Identity() + a_mat * dt;
    P = phi * P * phi.transpose() + Q * dt;
}

std::pair<Eigen::Vector3d, Eigen::Vector3d> TargetInEKF::update(
    const Eigen::Vector2d& uv,
    double w_px,
    const Eigen::Vector3d& self_pos,
    const Eigen::Matrix3d& self_rot_world,
    double dt,
    double latency_sec,
    const std::optional<Eigen::Vector3d>& omega_self,
    double shutter_dt,
    const std::optional<Eigen::Vector3d>& target_accel_est,
    KalmanNetGainEstimator* kalman_net
) {
    const auto [b_world, est_depth] = pixel_to_world_bearing_and_depth(uv, w_px, self_rot_world, omega_self, shutter_dt);
    const Eigen::Vector3d z_pos_world = self_pos + est_depth * b_world;
    Eigen::Vector4d obs_vec;
    obs_vec << b_world, est_depth;

    if (!initialized) {
        X.block<3, 1>(0, 4) = z_pos_world;
        initialized = true;
        prev_obs_ = obs_vec;
        prev_state_vec_.setZero();
        prev_state_vec_.segment<3>(3) = X.block<3, 1>(0, 3);
        prev_state_vec_.segment<3>(6) = X.block<3, 1>(0, 4);
        return {z_pos_world, Eigen::Vector3d::Zero()};
    }

    predict(dt);

    const Eigen::Vector3d p_pred = X.block<3, 1>(0, 4);
    const Eigen::Vector3d rel_p = p_pred - self_pos;
    const double dist = std::max(rel_p.norm(), 1e-3);
    const Eigen::Vector3d b_pred = rel_p / dist;

    Eigen::Vector4d innovation;
    innovation.head<3>() = b_world - b_pred;
    innovation(3) = est_depth - dist;

    const Eigen::Vector4d delta_obs = prev_obs_.has_value() ? Eigen::Vector4d(obs_vec - prev_obs_.value()) : Eigen::Vector4d::Zero();

    const Eigen::Matrix3d proj_perp = (Eigen::Matrix3d::Identity() - b_pred * b_pred.transpose()) / dist;
    Matrix4x9d h_mat = Matrix4x9d::Zero();
    h_mat.block<3, 3>(0, 6) = proj_perp;
    h_mat.block<1, 3>(3, 6) = b_pred.transpose();

    Eigen::Matrix4d r_cov = Eigen::Matrix4d::Zero();
    const double depth_std = depth_rel_std * dist;
    r_cov.diagonal() << bearing_var, bearing_var, bearing_var, std::max(0.5, depth_rel_std > 0.0 ? depth_std * depth_std : 0.15 * dist);

    Matrix9x4d k_gain;
    if (kalman_net != nullptr) {
        k_gain = kalman_net->step(innovation, delta_obs, prev_dx_, prev_dx_evol_);
    } else {
        const Eigen::Matrix4d s_mat = h_mat * P * h_mat.transpose() + r_cov;
        k_gain = P * h_mat.transpose() * s_mat.inverse();
    }

    const Vector9d xi = k_gain * innovation;
    X = exp_se23(xi) * X;
    const Matrix9d i_kh = Matrix9d::Identity() - k_gain * h_mat;
    P = i_kh * P * i_kh.transpose() + k_gain * r_cov * k_gain.transpose();

    Vector9d cur_state_vec = Vector9d::Zero();
    cur_state_vec.segment<3>(3) = X.block<3, 1>(0, 3);
    cur_state_vec.segment<3>(6) = X.block<3, 1>(0, 4);

    prev_dx_ = xi;
    prev_dx_evol_ = cur_state_vec - prev_state_vec_;
    prev_state_vec_ = cur_state_vec;
    prev_obs_ = obs_vec;

    const Eigen::Vector3d est_pos = X.block<3, 1>(0, 4);
    const Eigen::Vector3d est_vel = X.block<3, 1>(0, 3);
    Eigen::Vector3d future_pos = est_pos + est_vel * latency_sec;
    if (target_accel_est.has_value()) {
        future_pos += 0.5 * target_accel_est.value() * (latency_sec * latency_sec);
    }
    return {future_pos, est_vel};
}

} // namespace guidance
