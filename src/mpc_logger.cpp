#include "mpc_logger.hpp"
#include <filesystem>
#include <iomanip>
#include <iostream>

namespace mpc {
namespace utils {

MPCLogger::MPCLogger() = default;
MPCLogger::~MPCLogger() { close(); }

bool MPCLogger::init(const std::string& log_dir) {
    try {
        std::filesystem::create_directories(log_dir);
    } catch (const std::exception& e) {
        std::cerr << "[MPCLogger] Failed to create log directory: " << e.what() << std::endl;
        return false;
    }

    main_log_.open(log_dir + "/mpc_main.log", std::ios::out | std::ios::trunc);
    state_log_.open(log_dir + "/mpc_state.csv", std::ios::out | std::ios::trunc);
    control_log_.open(log_dir + "/mpc_control.csv", std::ios::out | std::ios::trunc);
    detailed_log_.open(log_dir + "/mpc_detailed.csv", std::ios::out | std::ios::trunc);
    timing_log_.open(log_dir + "/mpc_timing.csv", std::ios::out | std::ios::trunc);
    telemetry_log_.open(log_dir + "/mpc_telemetry.csv", std::ios::out | std::ios::trunc);

    if (!main_log_.is_open() || !state_log_.is_open() || !control_log_.is_open() ||
        !detailed_log_.is_open() || !timing_log_.is_open() || !telemetry_log_.is_open()) {
        return false;
    }

    state_log_ << "time,x,y,psi,v,yaw_rate,s,e_y,e_psi,progress\n";
    state_log_ << std::fixed << std::setprecision(5);

    control_log_ << "time,a_cmd,delta_rad,steer_wheel_rad,t_fl,t_fr,t_rl,t_rr,solve_time_us\n";
    control_log_ << std::fixed << std::setprecision(5);

    detailed_log_ << "time,x,y,psi,v,yaw_rate,s,e_y,e_psi,kappa_ref,v_end_max,"
                  << "a_cmd,delta_cmd,steer_wheel_cmd,t_fl,t_fr,t_rl,t_rr,"
                  << "solver_status,solve_time_us,pred_ey_end,pred_v_end,friction_util\n";
    detailed_log_ << std::fixed << std::setprecision(5);

    timing_log_ << "iteration,time_sec,total_loop_ms,solver_ms,lin_time_ms,qp_time_ms,"
                << "proj_us,horizon_us,publish_us,qp_iter,qp_status,solver_status\n";
    timing_log_ << std::fixed << std::setprecision(5);

    telemetry_log_ << "time,lap_idx,s_lap,progress_pct,x,y,psi,v,yaw_rate,e_y,e_psi,kappa_ref,"
                   << "w_l,w_r,clearance_left,clearance_right,min_cone_clearance,v_end_max,slack_corridor,"
                   << "slack_grip,slack_rear,slack_speed,a_lon,a_lat,a_total,friction_util_pct,friction_headroom,"
                   << "delta_cmd,steer_wheel_cmd,delta_dot,jerk_lon,jerk_steer,"
                   << "t_fl,t_fr,t_rl,t_rr,solver_status,solve_time_us,lin_time_ms,qp_time_ms,"
                   << "qp_iter,cost_value,pred_ey_end,pred_v_end,pred_ey_1,pred_v_1,error_pred_ey,error_pred_v\n";
    telemetry_log_ << std::fixed << std::setprecision(5);

    return true;
}

void MPCLogger::close() {
    if (main_log_.is_open()) main_log_.close();
    if (state_log_.is_open()) state_log_.close();
    if (control_log_.is_open()) control_log_.close();
    if (detailed_log_.is_open()) detailed_log_.close();
    if (timing_log_.is_open()) timing_log_.close();
    if (telemetry_log_.is_open()) telemetry_log_.close();
}

void MPCLogger::logMain(const std::string& msg, double time) {
    if (main_log_.is_open()) {
        main_log_ << "[" << std::fixed << std::setprecision(3) << time << "] " << msg << std::endl;
    }
}

void MPCLogger::logState(double t, double x, double y, double psi, double v, double yaw_rate,
                        double s, double e_y, double e_psi, double progress) 
{
    if (state_log_.is_open()) {
        state_log_ << t << "," << x << "," << y << "," << psi << ","
                   << v << "," << yaw_rate << "," << s << "," << e_y << ","
                   << e_psi << "," << progress << "\n";
    }
}

void MPCLogger::logControl(double t, double a_cmd, double delta_cmd, double steer_wheel_cmd,
                          double t_fl, double t_fr, double t_rl, double t_rr, double solve_time_us) 
{
    if (control_log_.is_open()) {
        control_log_ << t << "," << a_cmd << "," << delta_cmd << "," << steer_wheel_cmd << ","
                     << t_fl << "," << t_fr << "," << t_rl << "," << t_rr << ","
                     << solve_time_us << "\n";
    }
}

void MPCLogger::logDetailed(double t, double x, double y, double psi, double v, double yaw_rate,
                           double s, double e_y, double e_psi, double kappa_ref, double v_end_max,
                           double a_cmd, double delta_cmd, double steer_wheel_cmd,
                           double t_fl, double t_fr, double t_rl, double t_rr,
                           int solver_status, double solve_time_us,
                           double pred_ey_end, double pred_v_end, double friction_util)
{
    if (detailed_log_.is_open()) {
        detailed_log_ << t << "," << x << "," << y << "," << psi << ","
                      << v << "," << yaw_rate << "," << s << "," << e_y << ","
                      << e_psi << "," << kappa_ref << "," << v_end_max << ","
                      << a_cmd << "," << delta_cmd << "," << steer_wheel_cmd << ","
                      << t_fl << "," << t_fr << "," << t_rl << "," << t_rr << ","
                      << solver_status << "," << solve_time_us << ","
                      << pred_ey_end << "," << pred_v_end << ","
                      << friction_util << "\n";
    }
}

void MPCLogger::logTiming(size_t iteration, double t_sec, double total_loop_ms, double solver_ms,
                          double prep_lin_ms, double feedback_qp_ms, double proj_us, double horizon_us,
                          double publish_us, int qp_iter, int qp_status, int solver_status)
{
    if (timing_log_.is_open()) {
        timing_log_ << iteration << ","
                    << t_sec << ","
                    << total_loop_ms << ","
                    << solver_ms << ","
                    << prep_lin_ms << ","
                    << feedback_qp_ms << ","
                    << proj_us << ","
                    << horizon_us << ","
                    << publish_us << ","
                    << qp_iter << ","
                    << qp_status << ","
                    << solver_status << "\n";
    }
}

void MPCLogger::logTelemetry(const TelemetryData& d) {
    if (telemetry_log_.is_open()) {
        telemetry_log_ << d.time << ","
                       << d.lap_idx << ","
                       << d.s_lap << ","
                       << d.progress_pct << ","
                       << d.x << ","
                       << d.y << ","
                       << d.psi << ","
                       << d.v << ","
                       << d.yaw_rate << ","
                       << d.e_y << ","
                       << d.e_psi << ","
                       << d.kappa_ref << ","
                       << d.w_l << ","
                       << d.w_r << ","
                       << d.clearance_left << ","
                       << d.clearance_right << ","
                       << d.min_cone_clearance << ","
                       << d.v_end_max << ","
                       << d.slack_corridor << ","
                       << d.slack_grip << ","
                       << d.slack_rear << ","
                       << d.slack_speed << ","
                       << d.a_lon << ","
                       << d.a_lat << ","
                       << d.a_total << ","
                       << d.friction_util_pct << ","
                       << d.friction_headroom << ","
                       << d.delta_cmd << ","
                       << d.steer_wheel_cmd << ","
                       << d.delta_dot << ","
                       << d.jerk_lon << ","
                       << d.jerk_steer << ","
                       << d.t_fl << ","
                       << d.t_fr << ","
                       << d.t_rl << ","
                       << d.t_rr << ","
                       << d.solver_status << ","
                       << d.solve_time_us << ","
                       << d.lin_time_ms << ","
                       << d.qp_time_ms << ","
                       << d.qp_iter << ","
                       << d.cost_value << ","
                       << d.pred_ey_end << ","
                       << d.pred_v_end << ","
                       << d.pred_ey_1 << ","
                       << d.pred_v_1 << ","
                       << d.error_pred_ey << ","
                       << d.error_pred_v << "\n";
    }
}

} // namespace utils
} // namespace mpc
