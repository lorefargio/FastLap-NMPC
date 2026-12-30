// Perception as in pacsim/config/perception.yaml (field of view, dead time, missed cones, colour
// errors, noise), plus what PACSim leaves out: random seeds and false detections.
#ifndef ETDV_MPC_SIM_PERCEPTION_MODEL_HPP
#define ETDV_MPC_SIM_PERCEPTION_MODEL_HPP

#include "cone_track_planner/cone_map.hpp"

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <deque>
#include <random>
#include <string>
#include <vector>

namespace sim {

struct TrueCone {
    Eigen::Vector2d position;
    int colour = 0;  // 1 = left (blue), -1 = right (yellow), 0 = other
};

struct PerceptionOptions {
    int seed = 1;
    double noise = 1.0;    // Scale of the position noise
    double misses = 1.0;   // Scale of the probability of missing a cone
    double ghosts = 0.0;   // False detections per scan
    double colours = 1.0;  // 0: no colour information at all
    double colour_swap = 0.0;   // Chance that a detection reports the colour of the other side
    double colour_wrong = 0.0;  // Share of the cones that always look like the other side
};

struct Scan {
    double stamp = 0.0, delivered = 0.0;
    planner::SensorView view;
    std::vector<planner::Detection> detections;
};

class PerceptionModel {
public:
    PerceptionModel(const std::string& yaml, const PerceptionOptions& opt) : opt_(opt), rng_(opt.seed), colour_rng_(opt.seed + 1000) {
        for (const auto& item : YAML::LoadFile(yaml)["perception_sensors"]) {
            const YAML::Node n = item["sensor"].IsMap() ? item["sensor"] : item;
            if (!n["enabled"].as<bool>()) continue;
            Sensor s;
            const auto position = n["pose"]["position"].as<std::vector<double>>();
            s.view.position = {position[0], position[1]};
            s.view.yaw = n["pose"]["orientation"].as<std::vector<double>>()[2];
            s.view.half_angle = n["observation"]["max_angle_horizontal"].as<double>();
            s.min_range = n["observation"]["min_range"].as<double>();
            s.max_range = n["observation"]["max_range"].as<double>();
            s.period = 1.0 / n["rate"].as<double>();
            s.delay = n["delay"]["mean"].as<double>();
            s.detect = curve(n["detection"]);
            s.classify = curve(n["classification"]);
            s.colour_range = n["classification"]["max_dist"].as<double>();
            s.sigma_xy = n["noise"]["cartesian"]["sigma"].as<std::vector<double>>()[0];
            s.sigma_range = n["noise"]["range"]["sigma"].as<double>();
            s.sigma_angle = n["noise"]["angle"]["sigma"].as<std::vector<double>>()[1];
            sensors_.push_back(s);
        }
    }

    /** Takes the scans due at time t. */
    void sample(double t, const planner::Pose& car, const std::vector<TrueCone>& cones) {
        for (Sensor& s : sensors_) {
            if (t < s.next - 1e-9) continue;
            s.next = t + s.period;
            queue_.push_back(scan(s, t, car, cones));
        }
    }

    /** The next scan whose dead time has passed. */
    bool receive(double t, Scan& out) {
        for (auto it = queue_.begin(); it != queue_.end(); ++it)
            if (it->delivered <= t) {
                out = *it;
                queue_.erase(it);
                return true;
            }
        return false;
    }

private:
    struct Curve { double p0, linear, quadratic, min; };
    struct Sensor {
        planner::SensorView view;
        double min_range, max_range, period, delay, colour_range, sigma_xy, sigma_range, sigma_angle;
        double next = 0.0;
        Curve detect, classify;
    };
    static Curve curve(const YAML::Node& n) {
        return {n["prob_min_dist"].as<double>(), n["prob_decrease_dist_linear"].as<double>(),
                n["prob_decrease_dist_quadratic"].as<double>(), n["min_prob"].as<double>()};
    }
    static double at(const Curve& c, double d) { return std::max(c.min, c.p0 - d * c.linear - d * d * c.quadratic); }

    Scan scan(const Sensor& s, double t, const planner::Pose& car, const std::vector<TrueCone>& cones) {
        std::uniform_real_distribution<double> u(0.0, 1.0);
        std::normal_distribution<double> gauss(0.0, 1.0);
        Scan out;
        out.stamp = t;
        out.delivered = t + s.delay;
        out.view = s.view;
        const planner::Pose sensor{s.view.position.x(), s.view.position.y(), s.view.yaw};
        auto report = [&](double range, double angle, double p_blue, double p_yellow) {
            range += opt_.noise * s.sigma_range * gauss(rng_);
            angle += opt_.noise * s.sigma_angle * gauss(rng_);
            Eigen::Vector2d p(range * std::cos(angle), range * std::sin(angle));
            p += opt_.noise * s.sigma_xy * Eigen::Vector2d(gauss(rng_), gauss(rng_));
            planner::Detection d;
            d.position = sensor.toMap(p);
            d.p_blue = p_blue;
            d.p_yellow = p_yellow;
            out.detections.push_back(d);
        };
        while (doubt_.size() < cones.size()) doubt_.push_back(u(colour_rng_));
        for (size_t i = 0; i < cones.size(); ++i) {
            const TrueCone& c = cones[i];
            const Eigen::Vector2d p = sensor.toLocal(car.toLocal(c.position));
            const double range = p.norm(), angle = std::atan2(p.y(), p.x());
            if (range < s.min_range || range > s.max_range || std::abs(angle) > s.view.half_angle) continue;
            if (u(rng_) < opt_.misses * (1.0 - at(s.detect, range - s.min_range))) continue;
            double blue = 0.0, yellow = 0.0;
            if (range <= s.colour_range) {
                const double p_right = at(s.classify, range - s.min_range), p_other = (1.0 - p_right) / 4.0;
                const double x = u(rng_);
                // The reported class: the true one, or any of the other four
                const bool correct = x < p_right, swapped = !correct && x < p_right + p_other;
                blue = yellow = p_other;
                if (c.colour == 0) {  // Timekeeping cones: unknown, now and then taken for one of the others
                    if (swapped) blue = p_right;
                    else if (!correct && x < p_right + 2.0 * p_other) yellow = p_right;
                } else if (correct || swapped) ((c.colour > 0) == correct ? blue : yellow) = p_right;
            }
            if (c.colour != 0 && (doubt_[i] < opt_.colour_wrong) != (u(colour_rng_) < opt_.colour_swap)) std::swap(blue, yellow);
            report(range, angle, opt_.colours * blue, opt_.colours * yellow);
        }
        std::poisson_distribution<int> ghosts(opt_.ghosts);
        for (int i = opt_.ghosts > 0.0 ? ghosts(rng_) : 0; i > 0; --i)
            report(2.0 + 18.0 * u(rng_), s.view.half_angle * (2.0 * u(rng_) - 1.0), 0.2, 0.2);
        return out;
    }

    PerceptionOptions opt_;
    std::mt19937 rng_;
    std::mt19937 colour_rng_;    // Apart, so that detections are the same whatever happens to the colours
    std::vector<double> doubt_;  // Per cone: below colour_wrong, always taken for the other side
    std::vector<Sensor> sensors_;
    std::deque<Scan> queue_;
};

} // namespace sim

#endif // ETDV_MPC_SIM_PERCEPTION_MODEL_HPP
