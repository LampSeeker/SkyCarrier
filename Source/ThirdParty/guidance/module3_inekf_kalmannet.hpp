#pragma once

#include <Eigen/Dense>
#include <optional>
#include <utility>

namespace guidance {

using Vector9d = Eigen::Matrix<double, 9, 1>;
using Matrix9d = Eigen::Matrix<double, 9, 9>;
using Matrix5d = Eigen::Matrix<double, 5, 5>;
using Matrix9x4d = Eigen::Matrix<double, 9, 4>;
using Matrix4x9d = Eigen::Matrix<double, 4, 9>;

[[nodiscard]] Eigen::Matrix3d skew(const Eigen::Vector3d& v) noexcept;
[[nodiscard]] std::pair<Eigen::Matrix3d, Eigen::Matrix3d> so3_exp_and_left_jacobian(const Eigen::Vector3d& phi) noexcept;
[[nodiscard]] Matrix5d exp_se23(const Vector9d& xi) noexcept;
[[nodiscard]] Vector9d log_se23(const Matrix5d& mat) noexcept;

[[nodiscard]] Eigen::Matrix3d compensate_shutter_imu_rotation(
    const Eigen::Matrix3d& self_rot_world,
    const std::optional<Eigen::Vector3d>& omega_self = std::nullopt,
    double shutter_dt = 0.0
) noexcept;

class KalmanNetGainEstimator {
public:
    explicit KalmanNetGainEstimator(
        int state_dim = 9,
        int obs_dim = 4,
        int hidden_dim = 64,
        bool include_state_evol = false,
        unsigned int seed = 42
    );

    void reset_hidden() noexcept;

    [[nodiscard]] Eigen::MatrixXd step(
        const Eigen::VectorXd& innovation,
        const Eigen::VectorXd& delta_obs,
        const Eigen::VectorXd& prev_dx,
        const std::optional<Eigen::VectorXd>& prev_dx_evol = std::nullopt
    );

    void load_weights(
        const Eigen::MatrixXd& w_in, const Eigen::VectorXd& b_in,
        const Eigen::MatrixXd& w_ih, const Eigen::VectorXd& b_ih,
        const Eigen::MatrixXd& w_hh, const Eigen::VectorXd& b_hh,
        const Eigen::MatrixXd& w_out, const Eigen::VectorXd& b_out
    );

private:
    [[nodiscard]] static Eigen::VectorXd sigmoid(const Eigen::VectorXd& x);

    int state_dim_;
    int obs_dim_;
    int hidden_dim_;
    bool include_state_evol_;

    Eigen::MatrixXd w_in_;
    Eigen::VectorXd b_in_;
    Eigen::MatrixXd w_ih_;
    Eigen::VectorXd b_ih_;
    Eigen::MatrixXd w_hh_;
    Eigen::VectorXd b_hh_;
    Eigen::MatrixXd w_out_;
    Eigen::VectorXd b_out_;
    Eigen::VectorXd h_;
};

class TargetInEKF {
public:
    explicit TargetInEKF(
        double fx = 600.0,
        double fy = 600.0,
        double cx = 320.0,
        double cy = 240.0,
        double target_real_width = 0.45,
        const std::optional<Eigen::Matrix3d>& cam_to_body_rot = std::nullopt
    ) noexcept;

    void reset() noexcept;

    [[nodiscard]] std::pair<Eigen::Vector3d, double> pixel_to_world_bearing_and_depth(
        const Eigen::Vector2d& uv,
        double w_px,
        const Eigen::Matrix3d& self_rot_world,
        const std::optional<Eigen::Vector3d>& omega_self = std::nullopt,
        double shutter_dt = 0.0
    ) const noexcept;

    void predict(double dt) noexcept;

    [[nodiscard]] std::pair<Eigen::Vector3d, Eigen::Vector3d> update(
        const Eigen::Vector2d& uv,
        double w_px,
        const Eigen::Vector3d& self_pos_world,
        const Eigen::Matrix3d& self_rot_world,
        double dt = 0.02,
        double latency_sec = 0.035,
        const std::optional<Eigen::Vector3d>& omega_self = std::nullopt,
        double shutter_dt = 0.0,
        const std::optional<Eigen::Vector3d>& target_accel_est = std::nullopt,
        KalmanNetGainEstimator* kalman_net = nullptr
    );

    Matrix5d X = Matrix5d::Identity();
    Matrix9d P = Matrix9d::Zero();
    Matrix9d Q = Matrix9d::Zero();
    bool initialized = false;

    // Measurement noise. The defaults match the Python module.
    double bearing_var = 0.005;
    double depth_rel_std = 0.0; // depth error as a fraction of range, 0 keeps the variance at 0.15 * range

private:
    double fx_, fy_, cx_, cy_, W_real_;
    Eigen::Matrix3d R_c_b_;

    std::optional<Eigen::Vector4d> prev_obs_;
    Vector9d prev_dx_ = Vector9d::Zero();
    Vector9d prev_state_vec_ = Vector9d::Zero();
    Vector9d prev_dx_evol_ = Vector9d::Zero();
};

} // namespace guidance
