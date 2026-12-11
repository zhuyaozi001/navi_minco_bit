/**
 * @file registration_solver.cpp
 * @brief 构造点云对应、求解可观增量并生成测量信息。
 */

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <limits>
#include <numeric>
#include <sstream>
#include <utility>
#include <vector>

#include "backend/geometry.hpp"
#include "backend/logger.hpp"
#include "backend/math.hpp"
#include "backend/registration.hpp"
#include "backend/sampling.hpp"
#include "registration.hpp"

namespace backend {
namespace {

/// 对 [rho, phi] 顺序的切向量计算 SE(3) 指数映射；平移采用 SO(3) 左 Jacobian，
/// 以正确处理粗恢复步骤中的非小量旋转。
Eigen::Matrix4d se3Exp(const Eigen::Matrix<double, 6, 1>& tangent) {
    const Eigen::Vector3d rho = tangent.head<3>();
    const Eigen::Vector3d phi = tangent.tail<3>();
    const double theta = phi.norm();
    const Eigen::Matrix3d omega = skewMatrix(phi);
    const Eigen::Matrix3d omega_squared = omega * omega;

    Eigen::Matrix3d rotation = Eigen::Matrix3d::Identity();
    Eigen::Matrix3d left_jacobian = Eigen::Matrix3d::Identity();
    if (theta < 1.0e-8) {
        rotation += omega + 0.5 * omega_squared;
        left_jacobian += 0.5 * omega + (1.0 / 6.0) * omega_squared;
    } else {
        const double theta_squared = theta * theta;
        rotation += (std::sin(theta) / theta) * omega +
                    ((1.0 - std::cos(theta)) / theta_squared) * omega_squared;
        left_jacobian += ((1.0 - std::cos(theta)) / theta_squared) * omega +
                         ((theta - std::sin(theta)) / (theta_squared * theta)) * omega_squared;
    }

    Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
    transform.block<3, 3>(0, 0) = rotation;
    transform.block<3, 1>(0, 3) = left_jacobian * rho;
    return transform;
}

/// 计算 Huber 点残差权重，非正阈值返回单位权重。
double robustWeight(const double residual, const double huber_delta) {
    if (huber_delta <= 0.0) {
        return 1.0;
    }
    const double absolute = std::abs(residual);
    return absolute <= huber_delta ? 1.0 : huber_delta / absolute;
}

/// 计算 Huber 点残差代价，非正阈值退化为二次代价。
double robustCost(const double residual, const double huber_delta) {
    const double absolute = std::abs(residual);
    if (huber_delta <= 0.0 || absolute <= huber_delta) {
        return 0.5 * residual * residual;
    }
    return huber_delta * (absolute - 0.5 * huber_delta);
}

/// 是否输出用于离线归因的逐轮配准诊断；默认不改变日志量和求解路径。
bool registrationTraceEnabled() {
    static const bool enabled = [] {
        const char* value = std::getenv("BACKEND_REGISTRATION_TRACE");
        return value != nullptr && std::string(value) == "1";
    }();
    return enabled;
}

/// 将水平点方向映射到有界的等角扇区索引。
int sectorIndex(const Eigen::Vector3d& point, const int sectors) {
    const double angle = std::atan2(point.y(), point.x());
    const int index =
        static_cast<int>(std::floor((normalizeAngle(angle) + kPi) / (2.0 * kPi) * sectors));
    return std::clamp(index, 0, sectors - 1);
}

}  // namespace

/// 按目标锚点索引和距离门限建立当前位姿的点云对应。
std::vector<Registration::PlaneCorrespondence> Registration::buildCorrespondences(
    const PreparedLevel& level, const Cloud& source, const Eigen::Matrix4d& source_to_target,
    const std::vector<int>* previous_targets) const {
    std::vector<PlaneCorrespondence> correspondences;
    correspondences.reserve(source.size());
    const Eigen::Matrix3d rotation = source_to_target.block<3, 3>(0, 0);
    const Eigen::Vector3d translation = source_to_target.block<3, 1>(0, 3);
    const bool use_hysteresis = previous_targets != nullptr &&
                                previous_targets->size() == source.size() &&
                                config_.correspondence_hysteresis > 0.0;
    if (level.voxel_map) {
        std::vector<zlio::VoxelMap::QueryCache> caches(source.size());
        const zlio::Mat3 query_covariance =
            zlio::Mat3::Identity() * level.voxel_map_query_variance;
        for (std::size_t i = 0; i < source.size(); ++i) {
            if (!pointIsFinite(source[i]))
                continue;
            const auto& point = source[i];
            const zlio::Vec3 source_point(point.x, point.y, point.z);
            const zlio::Vec3 target_point = rotation * source_point + translation;
            const auto match = level.voxel_map->match(target_point, query_covariance, &caches[i]);
            if (!match || std::abs(match->residual) > level.max_correspondence_distance)
                continue;
            const double distance = std::abs(match->residual);
            correspondences.push_back({source_point, target_point, match->normal,
                                       match->normal * match->residual, match->residual, i, i,
                                       distance, distance});
        }
        return correspondences;
    }
    level.tree.query(
        source.size(), use_hysteresis ? 2 : 1,
        /// 将源点转换到目标坐标系后查询近邻。
        [&](std::size_t i) -> Eigen::Vector3d {
            const auto& p = source[i];
            return rotation * Eigen::Vector3d(p.x, p.y, p.z) + translation;
        },
        /// 验收对应锚点与残差并保存原始源点和目标系 Jacobian 支撑。
        [&](std::size_t i, const Eigen::Vector3d& target_point, const std::size_t* indices,
            const float* distances, std::size_t found) {
            if (!pointIsFinite(source[i]))
                return;
            if (distances[0] >
                level.max_correspondence_distance * level.max_correspondence_distance)
                return;
            if (!level.planes[indices[0]].valid)
                return;
            std::size_t selected = indices[0];
            const double nearest_distance = std::sqrt(static_cast<double>(distances[0]));
            double selected_distance = nearest_distance;
            if (use_hysteresis && (*previous_targets)[i] >= 0) {
                const std::size_t previous = static_cast<std::size_t>((*previous_targets)[i]);
                for (std::size_t neighbor = 1; neighbor < found; ++neighbor) {
                    const double previous_distance =
                        std::sqrt(static_cast<double>(distances[neighbor]));
                    if (indices[neighbor] == previous && level.planes[previous].valid &&
                        previous_distance <= nearest_distance + config_.correspondence_hysteresis &&
                        previous_distance <= level.max_correspondence_distance) {
                        selected = previous;
                        selected_distance = previous_distance;
                        break;
                    }
                }
            }
            const auto& plane = level.planes[selected];
            const Eigen::Vector3d residual_vector = target_point - plane.point;
            const double residual =
                config_.point_to_point ? residual_vector.norm() : plane.normal.dot(residual_vector);
            if (!std::isfinite(residual) || !residual_vector.allFinite())
                return;
            const auto& point = source[i];
            correspondences.push_back({Eigen::Vector3d(point.x, point.y, point.z), target_point,
                                       plane.normal, residual_vector, residual, i, selected,
                                       selected_distance, nearest_distance});
        });
    return correspondences;
}

/// 累加鲁棒正规方程并求解可观位姿增量。
Eigen::Matrix4d Registration::solveOnce(const std::vector<PlaneCorrespondence>& correspondences,
                                        const double huber_delta,
                                        const double max_correspondence_distance,
                                        PoseHessianAnalysis* analysis, bool* solved,
                                        PoseLinearSolveReport* report,
                                        double iteration_relaxation) const {
    Eigen::Matrix<double, 6, 6> information = Eigen::Matrix<double, 6, 6>::Zero();
    Eigen::Matrix<double, 6, 1> gradient = Eigen::Matrix<double, 6, 1>::Zero();
    for (const PlaneCorrespondence& correspondence : correspondences) {
        const double weight = robustWeight(correspondence.residual, huber_delta);
        if (config_.point_to_point) {
            // 三维残差 r=Rp+t-anchor；左扰动下 J=[I, -[Rp+t]x]。
            Eigen::Matrix<double, 3, 6> jacobian = Eigen::Matrix<double, 3, 6>::Zero();
            jacobian.block<3, 3>(0, 0).setIdentity();
            jacobian.block<3, 3>(0, 3) = -skewMatrix(correspondence.target);
            information.noalias() += weight * jacobian.transpose() * jacobian;
            gradient.noalias() += -weight * jacobian.transpose() * correspondence.residual_vector;
            continue;
        }
        Eigen::Matrix<double, 1, 6> jacobian;
        jacobian.block<1, 3>(0, 0) = correspondence.normal.transpose();
        // 左扰动作用于目标坐标系：d(Rp+t)/d(phi) = -[Rp+t]x。
        jacobian.block<1, 3>(0, 3) =
            -correspondence.normal.transpose() * skewMatrix(correspondence.target);
        information.noalias() += weight * jacobian.transpose() * jacobian;
        gradient.noalias() += -weight * jacobian.transpose() * correspondence.residual;
    }
    information = 0.5 * (information + information.transpose());

    const PoseHessianAnalysis spectral =
        analyzePoseHessian(information, config_.degeneracy_condition_threshold);
    if (analysis != nullptr) {
        *analysis = spectral;
    }
    Eigen::Matrix<double, 6, 1> increment = Eigen::Matrix<double, 6, 1>::Zero();
    if (!solveObservablePoseSystem(spectral, gradient, &increment, report)) {
        if (solved != nullptr) {
            *solved = false;
        }
        return Eigen::Matrix4d::Identity();
    }

    const double translation_limit = std::max(0.05, max_correspondence_distance);
    const bool coarse = max_correspondence_distance > config_.max_correspondence_distance * 1.5;
    const double rotation_limit = degreesToRadians(coarse ? 16.0 : 8.0);
    const double translation_norm = increment.head<3>().norm();
    const double rotation_norm = increment.tail<3>().norm();
    if (translation_norm > translation_limit) {
        increment.head<3>() *= translation_limit / translation_norm;
    }
    if (rotation_norm > rotation_limit) {
        increment.tail<3>() *= rotation_limit / rotation_norm;
    }
    increment *= iteration_relaxation;

    if (solved != nullptr) {
        *solved = true;
    }
    return se3Exp(increment);
}

/// 迭代单层点云配准，保留最终对应和正规方程诊断。
Registration::LevelRun Registration::runLevel(
    const PreparedLevel& level, const Cloud& source, const Eigen::Matrix4d& initial_guess,
    const int max_iterations, std::vector<PlaneCorrespondence> correspondences) const {
    constexpr double kAcceptedFinalTranslationStep = 1.0e-2;
    const double kAcceptedFinalRotationStep = degreesToRadians(0.1);
    const bool trace_enabled = registrationTraceEnabled();
    const bool fine_level =
        level.max_correspondence_distance <= config_.max_correspondence_distance * 1.5;
    const bool hysteresis_enabled = fine_level && config_.correspondence_hysteresis > 0.0;
    const char* level_name = fine_level ? "fine" : "coarse";
    LevelRun run;
    run.estimate = initial_guess;
    std::vector<int> support_trace;
    std::vector<double> translation_trace;
    std::vector<double> rotation_trace;
    std::vector<PlaneCorrespondence> previous_correspondences;
    const auto rebuild_correspondences = [&] {
        std::vector<int> previous_targets;
        if (hysteresis_enabled && !previous_correspondences.empty()) {
            previous_targets.assign(source.size(), -1);
            for (const auto& correspondence : previous_correspondences)
                previous_targets[correspondence.source_index] =
                    static_cast<int>(correspondence.target_index);
        }
        return buildCorrespondences(level, source, run.estimate,
                                    previous_targets.empty() ? nullptr : &previous_targets);
    };
    const auto log_iteration = [&](const char* stage, const int iteration,
                                   const std::vector<PlaneCorrespondence>& current,
                                   const PoseHessianAnalysis& analysis,
                                   const Eigen::Matrix4d& delta) {
        if (!trace_enabled)
            return;
        std::vector<int> previous_targets(source.size(), -1);
        std::vector<double> previous_weights(source.size(), 0.0);
        for (const auto& correspondence : previous_correspondences) {
            previous_targets[correspondence.source_index] =
                static_cast<int>(correspondence.target_index);
            previous_weights[correspondence.source_index] =
                robustWeight(correspondence.residual, level.huber_delta);
        }

        int common = 0;
        int switches = 0;
        int holds = 0;
        int weight_changes = 0;
        int downweighted = 0;
        double cost = 0.0;
        double squared_residual = 0.0;
        double target_distance = 0.0;
        double hold_extra_distance = 0.0;
        double weight_change = 0.0;
        double old_switch_distance = 0.0;
        double new_switch_distance = 0.0;
        for (const auto& correspondence : current) {
            const double weight = robustWeight(correspondence.residual, level.huber_delta);
            cost += robustCost(correspondence.residual, level.huber_delta);
            squared_residual += correspondence.residual * correspondence.residual;
            target_distance += correspondence.target_distance;
            downweighted += weight < 1.0;
            if (correspondence.target_distance > correspondence.nearest_distance + 1.0e-9) {
                ++holds;
                hold_extra_distance +=
                    correspondence.target_distance - correspondence.nearest_distance;
            }
            const std::size_t index = correspondence.source_index;
            if (previous_targets[index] < 0)
                continue;
            ++common;
            const double delta_weight = std::abs(weight - previous_weights[index]);
            weight_change += delta_weight;
            weight_changes += delta_weight > 1.0e-6;
            if (previous_targets[index] == static_cast<int>(correspondence.target_index))
                continue;
            ++switches;
            const auto& previous_point = (*level.target)[previous_targets[index]];
            old_switch_distance +=
                (correspondence.target -
                 Eigen::Vector3d(previous_point.x, previous_point.y, previous_point.z))
                    .norm();
            new_switch_distance += correspondence.target_distance;
        }
        const double count = static_cast<double>(std::max<std::size_t>(1, current.size()));
        const double condition = analysis.valid && analysis.eigenvalues(0) > 0.0
                                     ? analysis.eigenvalues(5) / analysis.eigenvalues(0)
                                     : std::numeric_limits<double>::infinity();
        std::ostringstream trace;
        trace << std::setprecision(9) << "REGISTRATION_TRACE level=" << level_name
              << " stage=" << stage << " iteration=" << iteration
              << " raw_plane=" << config_.raw_plane_support << " support=" << current.size()
              << " cost=" << cost << " rmse=" << std::sqrt(squared_residual / count)
              << " target_distance_mm=" << target_distance / count * 1000.0 << " common=" << common
              << " switches=" << switches << " holds=" << holds
              << " hold_extra_mm=" << (holds > 0 ? hold_extra_distance / holds * 1000.0 : 0.0)
              << " switch_old_mm=" << (switches > 0 ? old_switch_distance / switches * 1000.0 : 0.0)
              << " switch_new_mm=" << (switches > 0 ? new_switch_distance / switches * 1000.0 : 0.0)
              << " weight_changes=" << weight_changes
              << " mean_weight_change=" << weight_change / count << " downweighted=" << downweighted
              << " dt_mm=" << delta.block<3, 1>(0, 3).norm() * 1000.0
              << " dr_deg=" << rotationAngleFromMatrix(delta) * 180.0 / M_PI
              << " xyz=" << run.estimate.block<3, 1>(0, 3).transpose() << " rank=" << analysis.rank
              << " condition=" << condition << " schur_t=" << analysis.translation_condition
              << " schur_r=" << analysis.rotation_condition
              << " eigenvalues=" << analysis.eigenvalues.transpose()
              << " weak_eigenvector=" << analysis.eigenvectors.col(0).transpose() << " weak=";
        for (const bool weak : analysis.weak_directions)
            trace << weak;
        BACKEND_INFO_STREAM(trace.str());
    };

    for (int iteration = 0; iteration < std::max(1, max_iterations); ++iteration) {
        if (correspondences.empty()) {
            correspondences = rebuild_correspondences();
        }
        if (static_cast<int>(correspondences.size()) < level.min_correspondences) {
            break;
        }

        support_trace.push_back(static_cast<int>(correspondences.size()));
        bool solved = false;
        PoseHessianAnalysis iteration_analysis;
        const Eigen::Matrix4d delta =
            solveOnce(correspondences, level.huber_delta, level.max_correspondence_distance,
                      trace_enabled ? &iteration_analysis : nullptr, &solved, nullptr,
                      config_.iteration_relaxation);
        if (!solved) {
            break;
        }
        run.estimate = delta * run.estimate;
        ++run.iterations;
        const double translation = delta.block<3, 1>(0, 3).norm();
        const double rotation = rotationAngleFromMatrix(delta);
        translation_trace.push_back(translation);
        rotation_trace.push_back(rotation);
        log_iteration("iterate", iteration, correspondences, iteration_analysis, delta);
        if (trace_enabled || hysteresis_enabled)
            previous_correspondences = correspondences;
        if (translation < 1.0e-4 && rotation < degreesToRadians(0.02)) {
            correspondences = rebuild_correspondences();
            bool verification_solved = false;
            PoseHessianAnalysis verification_analysis;
            PoseLinearSolveReport verification_report;
            const Eigen::Matrix4d verification_step =
                solveOnce(correspondences, level.huber_delta, level.max_correspondence_distance,
                          &verification_analysis, &verification_solved, &verification_report);
            log_iteration("verify", iteration, correspondences, verification_analysis,
                          verification_step);
            if (verification_solved) {
                const double verification_translation = verification_step.block<3, 1>(0, 3).norm();
                const double verification_rotation = rotationAngleFromMatrix(verification_step);
                if (verification_translation <= kAcceptedFinalTranslationStep &&
                    verification_rotation <= kAcceptedFinalRotationStep) {
                    run.correspondences = std::move(correspondences);
                    run.hessian_analysis = verification_analysis;
                    run.linear_solve = verification_report;
                    run.final_translation_step = verification_translation;
                    run.final_rotation_step_rad = verification_rotation;
                    run.converged = true;
                    return run;
                }
            }
        } else {
            correspondences.clear();
        }
        if ((trace_enabled || hysteresis_enabled) && !correspondences.empty())
            previous_correspondences = correspondences;
    }

    run.correspondences = rebuild_correspondences();
    bool final_step_solved = false;
    const Eigen::Matrix4d final_step =
        solveOnce(run.correspondences, level.huber_delta, level.max_correspondence_distance,
                  &run.hessian_analysis, &final_step_solved, &run.linear_solve);
    log_iteration("final", run.iterations, run.correspondences, run.hessian_analysis, final_step);
    run.converged = false;
    if (final_step_solved) {
        run.final_translation_step = final_step.block<3, 1>(0, 3).norm();
        run.final_rotation_step_rad = rotationAngleFromMatrix(final_step);
        // 达到最大迭代数不代表收敛；在重建的最终对应集上用略宽阈值确认数值稳定。
        run.converged = run.final_translation_step <= kAcceptedFinalTranslationStep &&
                        run.final_rotation_step_rad <= kAcceptedFinalRotationStep;
    }
    if (!run.converged) {
        std::ostringstream trace;
        trace << "scan-to-map level convergence trace: iterations=" << run.iterations
              << ", final_dt=" << run.final_translation_step
              << ", final_dr_deg=" << run.final_rotation_step_rad * 180.0 / M_PI << ", steps_mm=";
        for (const double step : translation_trace)
            trace << step * 1000.0 << ',';
        trace << ", steps_deg=";
        for (const double step : rotation_trace)
            trace << step * 180.0 / M_PI << ',';
        trace << ", support=";
        for (const int support : support_trace)
            trace << support << ',';
        BACKEND_WARN_STREAM(trace.str());
    }
    return run;
}

/// 结合残差、覆盖和谱分析计算几何及可观性质量。
ObservabilityQuality Registration::evaluateQuality(
    const std::vector<PlaneCorrespondence>& correspondences, const int source_points,
    const PoseHessianAnalysis& analysis) const {
    constexpr int kSectors = 36;
    std::array<int, kSectors> sectors{};
    double sum_squared = 0.0;
    for (const PlaneCorrespondence& correspondence : correspondences) {
        sum_squared += correspondence.residual * correspondence.residual;
        sectors[sectorIndex(correspondence.source, kSectors)] = 1;
    }
    const int coverage = std::accumulate(sectors.begin(), sectors.end(), 0);
    const double rmse = correspondences.empty()
                            ? std::numeric_limits<double>::max()
                            : std::sqrt(sum_squared / static_cast<double>(correspondences.size()));

    ObservabilityThresholds thresholds;
    thresholds.min_correspondences = config_.min_correspondences;
    thresholds.min_correspondence_ratio = config_.min_correspondence_ratio;
    thresholds.max_residual_score = config_.max_rmse;
    thresholds.min_coverage_sectors = config_.min_coverage_sectors;
    return evaluateObservabilityQuality(source_points, static_cast<int>(correspondences.size()),
                                        coverage, rmse, analysis, thresholds);
}

/// 按残差尺度和独立信息预算构造原始位姿测量信息。
PoseMeasurementInformation Registration::buildMeasurementInformation(
    const PoseHessianAnalysis& analysis, const double rmse, const int correspondences,
    const double information_scale) const {
    PoseMeasurementInformation result;
    /// 标记位姿信息不可用并保存失败原因。
    const auto reject = [&](const std::string& reason) {
        result.invalid_reason = reason;
        return result;
    };
    if (!analysis.valid || !std::isfinite(rmse) || rmse < 0.0 ||
        !std::isfinite(information_scale) || information_scale <= 0.0 ||
        correspondences < config_.min_correspondences || analysis.rank <= 0) {
        if (!analysis.valid && !analysis.invalid_reason.empty()) {
            return reject(analysis.invalid_reason);
        }
        return reject(
            "registration information has invalid scaling, "
            "non-finite values, or insufficient residual support");
    }

    const double count = static_cast<double>(correspondences);
    const double residuals_per_correspondence = config_.point_to_point ? 3.0 : 1.0;
    const double degrees_of_freedom =
        std::max(1.0, residuals_per_correspondence * count - static_cast<double>(analysis.rank));
    result.residual_variance = std::max(config_.residual_std_floor * config_.residual_std_floor,
                                        rmse * rmse * count / degrees_of_freedom);
    if (!std::isfinite(result.residual_variance) || result.residual_variance <= 0.0) {
        return reject("invalid residual variance");
    }

    result.sqrt_information.resize(static_cast<Eigen::Index>(analysis.rank), 6);
    const double inverse_residual_std = std::sqrt(information_scale / result.residual_variance);
    const int first_retained = 6 - analysis.rank;
    for (int row = 0; row < analysis.rank; ++row) {
        const int eigen_index = first_retained + row;
        result.sqrt_information.row(row) =
            inverse_residual_std * std::sqrt(analysis.eigenvalues(eigen_index)) *
            analysis.eigenvectors.col(eigen_index).transpose() * analysis.diagonal_sqrt;
    }
    result.rank = analysis.rank;
    result.valid = validatePoseSqrtInformation(result.sqrt_information, &result.invalid_reason);
    return result;
}

/// 按对应原序累加残差平方和，空集合返回无穷大以表示没有初值支撑。
double Registration::residualRmse(const std::vector<PlaneCorrespondence>& correspondences) {
    double sum_squared = 0.0;
    for (const PlaneCorrespondence& correspondence : correspondences) {
        sum_squared += correspondence.residual * correspondence.residual;
    }
    return correspondences.empty()
               ? std::numeric_limits<double>::infinity()
               : std::sqrt(sum_squared / static_cast<double>(correspondences.size()));
}

/// 在局部位姿切空间施加共模协方差，并仅为满秩测量生成完整协方差。
void Registration::boundMeasurementInformation(RegistrationResult& result) const {
    if (result.measurement_information.valid &&
        (config_.measurement_translation_std_floor > 0.0 ||
         config_.measurement_rotation_std_floor_rad > 0.0)) {
        PoseCovariance6d common_mode_covariance = PoseCovariance6d::Zero();
        common_mode_covariance.diagonal().head<3>().setConstant(
            config_.measurement_translation_std_floor * config_.measurement_translation_std_floor);
        common_mode_covariance.diagonal().tail<3>().setConstant(
            config_.measurement_rotation_std_floor_rad *
            config_.measurement_rotation_std_floor_rad);

        const PoseSqrtInformation local_information = leftToRightPoseSqrtInformation(
            result.source_to_target, result.measurement_information.sqrt_information);
        const auto bounded_local_information =
            addPoseMeasurementCovariance(local_information, common_mode_covariance);
        if (!bounded_local_information.has_value()) {
            result.measurement_information.valid = false;
            result.measurement_information.invalid_reason =
                "failed to apply scan-to-map common-mode covariance";
        } else {
            result.measurement_information.sqrt_information =
                *bounded_local_information * poseAdjoint(result.source_to_target.inverse());
            result.measurement_information.valid =
                validatePoseSqrtInformation(result.measurement_information.sqrt_information,
                                            &result.measurement_information.invalid_reason);
        }
    }
    if (result.measurement_information.valid) {
        const auto covariance =
            poseCovarianceFromSqrtInformation(result.measurement_information.sqrt_information);
        if (covariance.has_value()) {
            result.covariance = *covariance;
            result.covariance_valid = true;
        }
    }
}

/// 执行细层与按需粗层配准，生成位姿似然和质量诊断。
RegistrationResult Registration::align(const Cloud& source, const Eigen::Matrix4d& initial_guess,
                                       const double information_scale,
                                       const Cloud::ConstPtr& shared_coarse_source) {
    RegistrationResult result;
    result.model_validity_rmse_limit =
        config_.max_rmse > 0.0
            ? std::max(2.0 * config_.max_rmse, 0.5 * config_.max_correspondence_distance)
            : config_.max_correspondence_distance;
    if (source.empty() || !initial_guess.allFinite() || !fine_level_ || !fine_level_->target ||
        fine_level_->target->empty()) {
        return result;
    }
    const Cloud::ConstPtr finite_source =
        source.is_dense ? nonOwningCloudPtr(source) : Cloud::ConstPtr(finiteCloudCopy(source));
    if (!finite_source || finite_source->empty()) {
        return result;
    }
    const Cloud& clean_source = *finite_source;

    std::vector<PlaneCorrespondence> fine_initial =
        buildCorrespondences(*fine_level_, clean_source, initial_guess);
    const double initial_rmse = residualRmse(fine_initial);
    const int required_support =
        std::max(config_.min_correspondences,
                 static_cast<int>(std::ceil(config_.coarse_trigger_min_correspondence_ratio *
                                            clean_source.size())));
    const double residual_trigger = result.model_validity_rmse_limit;
    const int initial_support = static_cast<int>(fine_initial.size());
    const bool needs_coarse = initial_support < required_support || initial_rmse > residual_trigger;

    Eigen::Matrix4d fine_seed = initial_guess;
    int total_iterations = 0;
    if (needs_coarse && ensureCoarseLevel()) {
        const Cloud::ConstPtr coarse_source =
            shared_coarse_source ? shared_coarse_source
                                 : voxelize(clean_source, 2.0 * config_.voxel_resolution);
        if (coarse_source && !coarse_source->empty()) {
            result.used_coarse_level = true;
            const LevelRun coarse = runLevel(*coarse_level_, *coarse_source, initial_guess,
                                             std::max(2, (config_.max_iterations + 1) / 2), {});
            total_iterations += coarse.iterations;
            if (coarse.iterations > 0 && coarse.estimate.allFinite()) {
                std::vector<PlaneCorrespondence> candidate_fine =
                    buildCorrespondences(*fine_level_, clean_source, coarse.estimate);
                const double candidate_rmse = residualRmse(candidate_fine);
                const bool enough_candidate_support =
                    static_cast<int>(candidate_fine.size()) >= config_.min_correspondences;
                const bool improves_support =
                    static_cast<int>(candidate_fine.size()) > initial_support;
                const bool improves_residual =
                    std::isfinite(candidate_rmse) && candidate_rmse + 1.0e-9 < initial_rmse;
                if (enough_candidate_support && (improves_support || improves_residual)) {
                    fine_seed = coarse.estimate;
                    fine_initial = std::move(candidate_fine);
                }
            }
        }
    }

    LevelRun fine = runLevel(*fine_level_, clean_source, fine_seed, config_.max_iterations,
                             std::move(fine_initial));
    total_iterations += fine.iterations;
    result.iterations = total_iterations;
    result.source_to_target = fine.estimate;
    result.quality = evaluateQuality(fine.correspondences, static_cast<int>(clean_source.size()),
                                     fine.hessian_analysis);
    result.measurement_information = buildMeasurementInformation(
        fine.hessian_analysis, result.quality.rmse, static_cast<int>(fine.correspondences.size()),
        information_scale);
    boundMeasurementInformation(result);
    result.hessian_analysis = fine.hessian_analysis;
    result.linear_solve = fine.linear_solve;
    result.final_translation_step = fine.final_translation_step;
    result.final_rotation_step_rad = fine.final_rotation_step_rad;
    result.converged = fine.converged;
    return result;
}

}  // namespace backend
