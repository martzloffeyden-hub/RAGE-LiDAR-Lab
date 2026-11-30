#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

constexpr double pi = 3.14159265358979323846;
constexpr double frame_dt = 1.0 / 60.0;
constexpr double reference_mass = 1500.0;
constexpr double contact_radius = 0.98;

struct Vec {
    double x = 0;
    double y = 0;
    Vec operator+(Vec b) const { return {x + b.x, y + b.y}; }
    Vec operator-(Vec b) const { return {x - b.x, y - b.y}; }
    Vec operator*(double scale) const { return {x * scale, y * scale}; }
    void operator+=(Vec b) { x += b.x; y += b.y; }
};

double dot(Vec a, Vec b) { return a.x * b.x + a.y * b.y; }
double norm(Vec a) { return std::hypot(a.x, a.y); }
Vec perp(Vec a) { return {-a.y, a.x}; }

struct Matrix {
    double a, b, c, d;
    Vec operator*(Vec r) const { return {a * r.x + b * r.y, c * r.x + d * r.y}; }
    Matrix operator*(Matrix r) const {
        return {a * r.a + b * r.c, a * r.b + b * r.d,
                c * r.a + d * r.c, c * r.b + d * r.d};
    }
    Matrix operator+(Matrix r) const { return {a + r.a, b + r.b, c + r.c, d + r.d}; }
    Matrix operator-(Matrix r) const { return {a - r.a, b - r.b, c - r.c, d - r.d}; }
    Matrix transpose() const { return {a, c, b, d}; }
    Matrix inverse() const {
        const double determinant = a * d - b * c;
        if (!(determinant > 0) || !std::isfinite(determinant)) {
            throw std::runtime_error("Non-positive joint pivot");
        }
        return {d / determinant, -b / determinant, -c / determinant, a / determinant};
    }
};

Matrix diagonal(double value) { return {value, 0, 0, value}; }
Matrix outer(Vec a, Vec b, double scale) {
    return {scale * a.x * b.x, scale * a.x * b.y,
            scale * a.y * b.x, scale * a.y * b.y};
}

struct Body {
    Vec position, velocity;
    double angle = 0;
    double spin = 0;
    double mass = reference_mass;
    double yaw_inertia() const { return mass * (4.4 * 4.4 + 1.9 * 1.9) / 12.0; }
    Vec axis() const { return {std::cos(angle), std::sin(angle)}; }
    Vec point_velocity(Vec offset) const { return velocity + perp(offset) * spin; }
    void impulse(Vec offset, Vec value) {
        velocity += value * (1 / mass);
        spin += dot(perp(offset), value) / yaw_inertia();
    }
};

struct Joint {
    Vec rear, front, bias, impulse;
    Matrix effective_mass;
    Matrix inverse;
};

struct Contact {
    std::size_t a, b;
    Vec offset_a, offset_b, normal;
    double inverse, bias;
    double impulse = 0;
};

struct Penetration {
    double adjacent = 0;
    double nonadjacent = 0;
};

enum class Method { forward, alternating, block };
enum class Tires { off, on };
enum class Episode { rest, coasting, isolated, steering, jackknife };

struct Config {
    std::string group;
    Episode episode = Episode::steering;
    int bodies = 10;
    Method method = Method::alternating;
    int substeps = 1;
    int iterations = 12;
    double stiffness = 900000;
    double damping_ratio = 0.9;
    double trailer_mass_ratio = 1;
    bool neighbor_contact = false;
    Tires tires = Tires::on;
    double clearance = 1.20;
};

struct Metrics {
    double peak_hitch = 0;
    double rms_hitch = 0;
    double peak_tail_excursion = 0;
    double peak_relative_yaw = 0;
    int contact_frames = 0;
    int adjacent_contact_frames = 0;
    int nonadjacent_contact_frames = 0;
    double peak_penetration = 0;
    double max_free_joint_residual = 0;
    double max_energy_growth = 0;
    double max_passive_energy_increase = 0;
    double max_isolated_extension_error = 0;
    double max_momentum_drift = 0;
    double max_angular_momentum_drift = 0;
    Vec final_tail;
    double final_tail_yaw = 0;
};

void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

double angular_distance(double a, double b) { return std::remainder(a - b, 2 * pi); }

double pulse(double time, double delay, double duration) {
    const double phase = (time - delay) / duration;
    return phase > 0 && phase < 1 ? std::pow(std::sin(pi * phase), 2) : 0;
}

class Simulation {
public:
    explicit Simulation(const Config& config)
        : config(config), dt(frame_dt / config.substeps), hitch(2.2 + config.clearance / 2),
          bodies(config.bodies),
          joints(config.bodies - 1), upper(config.bodies - 2),
          factor(config.bodies - 1), rhs(config.bodies - 1) {
        const double damping = 2 * config.damping_ratio *
                               std::sqrt(config.stiffness * reference_mass / 2);
        gamma = 1 / (dt * (damping + dt * config.stiffness));
        correction = dt * config.stiffness * gamma;
        for (std::size_t i = 0; i < bodies.size(); ++i) {
            bodies[i].position = {-2 * hitch * static_cast<double>(i), 0};
            bodies[i].mass = reference_mass * (i == 0 ? 1 : config.trailer_mass_ratio);
            if (config.episode == Episode::coasting || config.episode == Episode::steering ||
                config.episode == Episode::jackknife) {
                bodies[i].velocity = {8, 0};
            }
        }
        if (config.episode == Episode::isolated) {
            bodies.back().position.x -= 0.18;
            bodies.back().velocity.x = -1.0;
        }
        if (config.episode == Episode::jackknife) {
            // Start with intact hitches and a pre-bent first link.
            bodies[1].angle = 85.0 * pi / 180;
            for (std::size_t i = 1; i < bodies.size(); ++i) {
                bodies[i].position = bodies[i - 1].position -
                                     (bodies[i - 1].axis() + bodies[i].axis()) * hitch;
            }
        }
    }

    Metrics run() {
        Metrics result;
        const double initial_energy = kinetic_energy();
        const Vec initial_momentum = momentum();
        const double initial_angular_momentum = angular_momentum();
        const double initial_error = norm(bodies.back().position + Vec{2 * hitch, 0});
        const double initial_spring_energy = config.episode == Episode::isolated
            ? 0.5 * config.stiffness * initial_error * initial_error : 0;
        double square_sum = 0;
        std::size_t samples = 0;
        constexpr int frames = 360;
        for (int frame = 0; frame < frames; ++frame) {
            Penetration frame_penetration;
            for (int step = 0; step < config.substeps; ++step) {
                const double time = frame * frame_dt + step * dt;
                const Penetration p = advance(time, result.max_free_joint_residual);
                frame_penetration.adjacent = std::max(frame_penetration.adjacent, p.adjacent);
                frame_penetration.nonadjacent = std::max(frame_penetration.nonadjacent, p.nonadjacent);
            }
            result.adjacent_contact_frames += frame_penetration.adjacent > 0;
            result.nonadjacent_contact_frames += frame_penetration.nonadjacent > 0;
            const double peak_depth = std::max(frame_penetration.adjacent, frame_penetration.nonadjacent);
            result.contact_frames += peak_depth > 0;
            result.peak_penetration = std::max(result.peak_penetration, peak_depth);
            for (std::size_t i = 0; i < joints.size(); ++i) {
                const Body& a = bodies[i];
                const Body& b = bodies[i + 1];
                const double stretch = norm(b.position - a.position + (a.axis() + b.axis()) * hitch);
                result.peak_hitch = std::max(result.peak_hitch, stretch);
                square_sum += stretch * stretch;
                ++samples;
                result.peak_relative_yaw = std::max(result.peak_relative_yaw,
                                                   std::abs(angular_distance(a.angle, b.angle)));
            }
            result.peak_tail_excursion = std::max(result.peak_tail_excursion,
                                                   std::abs(bodies.back().position.y));
            result.max_energy_growth = std::max(result.max_energy_growth,
                kinetic_energy() - initial_energy - initial_spring_energy);
            if (config.episode == Episode::isolated) {
                const double signed_extension = bodies.front().position.x -
                                                bodies.back().position.x - 2 * hitch;
                const double exact = isolated_extension((frame + 1) * frame_dt);
                result.max_isolated_extension_error = std::max(
                    result.max_isolated_extension_error, std::abs(signed_extension - exact));
                const double energy = kinetic_energy() + 0.5 * config.stiffness *
                                      signed_extension * signed_extension;
                result.max_passive_energy_increase = std::max(
                    result.max_passive_energy_increase, energy - initial_energy - initial_spring_energy);
            }
            result.max_momentum_drift = std::max(result.max_momentum_drift,
                                                   norm(momentum() - initial_momentum));
            result.max_angular_momentum_drift = std::max(result.max_angular_momentum_drift,
                std::abs(angular_momentum() - initial_angular_momentum));
        }
        result.rms_hitch = std::sqrt(square_sum / static_cast<double>(samples));
        result.final_tail = bodies.back().position;
        result.final_tail_yaw = angular_distance(bodies.back().angle, 0);
        require(std::isfinite(result.rms_hitch) && std::isfinite(result.final_tail.x) &&
                    std::isfinite(result.final_tail.y) && std::isfinite(result.final_tail_yaw) &&
                    std::isfinite(result.max_energy_growth) &&
                    std::isfinite(result.max_momentum_drift) &&
                    std::isfinite(result.max_angular_momentum_drift), "Nonfinite simulation");
        return result;
    }

private:
    double isolated_extension(double time) const {
        const double omega = std::sqrt(config.stiffness / (reference_mass / 2));
        const double decay = config.damping_ratio * omega;
        const double damped = std::sqrt(omega * omega - decay * decay);
        return std::exp(-decay * time) * (0.18 * std::cos(damped * time) +
               (1 + 0.18 * decay) / damped * std::sin(damped * time));
    }

    void external_forces(double time) {
        if (config.tires == Tires::on) {
            // shortcut: passive lateral velocity and yaw decay in place of individual tire patches.
            const double lateral_decay = 1 - std::exp(-2.4 * dt);
            const double yaw_decay = std::exp(-0.7 * dt);
            for (auto& body : bodies) {
                const Vec lateral = perp(body.axis());
                body.velocity += lateral * (-dot(body.velocity, lateral) * lateral_decay);
                body.spin *= yaw_decay;
            }
        }
        if (config.episode != Episode::steering && config.episode != Episode::jackknife) return;
        auto& lead = bodies.front();
        const Vec axis = lead.axis();
        const double turn = 5.0 * pulse(time, 0.35, 0.8) - 5.0 * pulse(time, 1.15, 0.8);
        const double brake = -std::min(7.5 * pulse(time, 2, 1.2),
                                       std::max(0.0, dot(lead.velocity, axis)) / dt);
        lead.impulse(axis * 1.25, (axis * brake + perp(axis) * turn) * (lead.mass * dt));
    }

    void prepare_joints() {
        for (std::size_t i = 0; i < joints.size(); ++i) {
            const Body& a = bodies[i];
            const Body& b = bodies[i + 1];
            const Vec rear = a.axis() * -hitch;
            const Vec front = b.axis() * hitch;
            const Vec bias = (b.position - a.position + front - rear) * correction;
            const Matrix effective = diagonal(1 / a.mass + 1 / b.mass + gamma) +
                outer(perp(rear), perp(rear), 1 / a.yaw_inertia()) +
                outer(perp(front), perp(front), 1 / b.yaw_inertia());
            joints[i] = {rear, front, bias, {}, effective, effective.inverse()};
        }
        if (config.method != Method::block) return;
        factor[0] = joints[0].inverse;
        for (std::size_t i = 0; i < upper.size(); ++i) {
            const Body& shared = bodies[i + 1];
            upper[i] = diagonal(-1 / shared.mass) +
                       outer(perp(joints[i].front), perp(joints[i + 1].rear),
                             -1 / shared.yaw_inertia());
            const Matrix schur = joints[i + 1].effective_mass -
                                 upper[i].transpose() * factor[i] * upper[i];
            factor[i + 1] = schur.inverse();
        }
    }

    Vec residual(std::size_t i) const {
        const Joint& joint = joints[i];
        return bodies[i + 1].point_velocity(joint.front) -
               bodies[i].point_velocity(joint.rear) + joint.bias + joint.impulse * gamma;
    }

    void apply_joint(std::size_t i, Vec delta) {
        Joint& joint = joints[i];
        bodies[i].impulse(joint.rear, delta * -1);
        bodies[i + 1].impulse(joint.front, delta);
        joint.impulse += delta;
    }

    void solve_joints(bool reverse) {
        if (config.method == Method::block) {
            for (std::size_t i = 0; i < joints.size(); ++i) rhs[i] = residual(i) * -1;
            for (std::size_t i = 0; i < upper.size(); ++i) {
                rhs[i + 1] = rhs[i + 1] - upper[i].transpose() * (factor[i] * rhs[i]);
            }
            rhs.back() = factor.back() * rhs.back();
            for (std::size_t i = upper.size(); i > 0; --i) {
                rhs[i - 1] = factor[i - 1] * (rhs[i - 1] - upper[i - 1] * rhs[i]);
            }
            for (std::size_t i = 0; i < joints.size(); ++i) apply_joint(i, rhs[i]);
            return;
        }
        for (std::size_t index = 0; index < joints.size(); ++index) {
            const std::size_t i = reverse ? joints.size() - 1 - index : index;
            apply_joint(i, joints[i].inverse * (residual(i) * -1));
        }
    }

    Penetration find_contacts() {
        contacts.clear();
        if (config.episode == Episode::rest || config.episode == Episode::coasting ||
            config.episode == Episode::isolated) return {};
        Penetration peak;
        const double bias_scale = (1 - std::exp(-dt / 0.06)) / dt;
        // shortcut: two rigid disks per chassis with frictionless normal response.
        for (std::size_t i = 0; i < bodies.size(); ++i) {
            for (std::size_t j = i + (config.neighbor_contact ? 1 : 2); j < bodies.size(); ++j) {
                const Body& a = bodies[i];
                const Body& b = bodies[j];
                if (norm(b.position - a.position) >= 2 * (1.22 + contact_radius)) continue;
                for (const double end_a : {-1.22, 1.22}) {
                    for (const double end_b : {-1.22, 1.22}) {
                        const Vec offset_a = a.axis() * end_a;
                        const Vec offset_b = b.axis() * end_b;
                        const Vec gap = b.position - a.position + offset_b - offset_a;
                        const double distance = norm(gap);
                        const double depth = 2 * contact_radius - distance;
                        if (depth <= 0) continue;
                        const Vec normal = distance > 1e-12 ? gap * (1 / distance) : a.axis();
                        const Vec point_a = offset_a + normal * (distance * 0.5);
                        const Vec point_b = offset_b - normal * (distance * 0.5);
                        const double Jacobian_a = dot(perp(point_a), normal);
                        const double Jacobian_b = dot(perp(point_b), normal);
                        const double denominator = 1 / a.mass + 1 / b.mass +
                            Jacobian_a * Jacobian_a / a.yaw_inertia() +
                            Jacobian_b * Jacobian_b / b.yaw_inertia();
                        contacts.push_back({i, j, point_a, point_b, normal, 1 / denominator,
                                            -bias_scale * std::max(0.0, depth - 0.005)});
                        double& pair_type = j == i + 1 ? peak.adjacent : peak.nonadjacent;
                        pair_type = std::max(pair_type, depth);
                    }
                }
            }
        }
        return peak;
    }

    void solve_contacts() {
        for (auto& contact : contacts) {
            Body& a = bodies[contact.a];
            Body& b = bodies[contact.b];
            const double velocity = dot(b.point_velocity(contact.offset_b) -
                                        a.point_velocity(contact.offset_a), contact.normal);
            const double next = std::max(0.0, contact.impulse -
                                              (velocity + contact.bias) * contact.inverse);
            const Vec delta = contact.normal * (next - contact.impulse);
            a.impulse(contact.offset_a, delta * -1);
            b.impulse(contact.offset_b, delta);
            contact.impulse = next;
        }
    }

    Penetration advance(double time, double& max_free_joint_residual) {
        external_forces(time);
        prepare_joints();
        const Penetration penetration = find_contacts();
        for (int iteration = 0; iteration < config.iterations; ++iteration) {
            solve_joints(config.method == Method::alternating && iteration % 2 == 1);
            solve_contacts();
        }
        if (contacts.empty()) {
            for (std::size_t i = 0; i < joints.size(); ++i) {
                max_free_joint_residual = std::max(max_free_joint_residual, norm(residual(i)));
            }
        }
        for (auto& body : bodies) {
            body.position += body.velocity * dt;
            body.angle += body.spin * dt;
        }
        return penetration;
    }

    double kinetic_energy() const {
        double energy = 0;
        for (const auto& body : bodies) {
            energy += 0.5 * (body.mass * dot(body.velocity, body.velocity) +
                             body.yaw_inertia() * body.spin * body.spin);
        }
        return energy;
    }

    Vec momentum() const {
        Vec total;
        for (const auto& body : bodies) total += body.velocity * body.mass;
        return total;
    }

    double angular_momentum() const {
        double total = 0;
        for (const auto& body : bodies) {
            total += dot(perp(body.position), body.velocity * body.mass) +
                     body.yaw_inertia() * body.spin;
        }
        return total;
    }

    Config config;
    double dt;
    double hitch;
    double gamma;
    double correction;
    std::vector<Body> bodies;
    std::vector<Joint> joints;
    std::vector<Matrix> upper;
    std::vector<Matrix> factor;
    std::vector<Vec> rhs;
    std::vector<Contact> contacts;
};

const char* method_name(Method method) {
    switch (method) {
        case Method::forward: return "forward";
        case Method::alternating: return "alternating";
        case Method::block: return "block";
    }
    throw std::runtime_error("Unknown method");
}

const char* episode_name(Episode episode) {
    switch (episode) {
        case Episode::rest: return "rest";
        case Episode::coasting: return "coasting";
        case Episode::isolated: return "isolated";
        case Episode::steering: return "steering";
        case Episode::jackknife: return "jackknife";
    }
    throw std::runtime_error("Unknown episode");
}

double scalar_residual(const std::vector<double>& values) {
    double residual = 0;
    for (std::size_t i = 1; i + 1 < values.size(); ++i) {
        residual = std::max(residual, std::abs(2 * values[i] - values[i - 1] - values[i + 1] - 1));
    }
    return residual;
}

void scalar_sweep(const std::string& directory) {
    std::ofstream csv(directory + "/scalar.csv");
    require(csv.good(), "Cannot open scalar.csv");
    csv << "vehicles,condition_number,method,iterations,infinity_residual\n"
        << std::setprecision(12);
    for (const int n : {2, 5, 8, 9, 10, 11, 12, 16, 24, 32}) {
        const double condition = std::pow(1 / std::tan(pi / (2 * n)), 2);
        std::vector<double> analytic(n + 1, 0);
        for (int i = 1; i < n; ++i) analytic[i] = static_cast<double>(i * (n - i)) / 2;
        require(scalar_residual(analytic) == 0, "Analytical constraint residual");
        csv << n << ',' << condition << ",analytic,0,0\n";
        for (const auto method : {Method::forward, Method::alternating}) {
            std::vector<double> values(n + 1, 0);
            for (int iteration = 1; iteration <= 96; ++iteration) {
                const bool reverse = method == Method::alternating && iteration % 2 == 0;
                for (int index = 1; index < n; ++index) {
                    const int i = reverse ? n - index : index;
                    values[i] = (1 + values[i - 1] + values[i + 1]) * 0.5;
                }
                const double error = scalar_residual(values);
                if (n == 2) require(error == 0, "Single joint converges in one scalar pass");
                if (iteration == 1 || iteration == 4 || iteration == 12 || iteration == 24 ||
                    iteration == 48 || iteration == 96) {
                    csv << n << ',' << condition << ',' << method_name(method) << ','
                        << iteration << ',' << error << '\n';
                }
            }
        }
    }
    csv.close();
    require(csv.good(), "Cannot write scalar.csv");
}

std::vector<Config> scenarios() {
    std::vector<Config> cases;
    for (const auto episode : {Episode::rest, Episode::coasting, Episode::isolated}) {
        Config config{"control", episode, episode == Episode::isolated ? 2 : 16};
        config.tires = Tires::off;
        for (const auto method : {Method::forward, Method::alternating, Method::block}) {
            config.method = method;
            cases.push_back(config);
        }
    }
    for (const int bodies : {2, 5, 8, 9, 10, 11, 12, 16, 24}) {
        for (const auto method : {Method::forward, Method::alternating}) {
            cases.push_back({"length", Episode::steering, bodies, method});
        }
        cases.push_back({"length", Episode::steering, bodies, Method::block, 1, 1});
    }
    for (const int bodies : {8, 12, 24}) {
        for (const int substeps : {1, 2, 3, 4, 6, 12}) {
            for (const auto method : {Method::forward, Method::alternating}) {
                cases.push_back({"budget", Episode::steering, bodies, method, substeps, 12 / substeps});
            }
        }
    }
    for (const int bodies : {8, 12, 24}) {
        for (const int iterations : {1, 4, 12, 24, 48}) {
            for (const auto method : {Method::forward, Method::alternating}) {
                cases.push_back({"iterations", Episode::steering, bodies, method, 1, iterations});
            }
        }
    }
    for (const int substeps : {1, 2, 4, 8, 16, 32}) {
        Config isolated{"isolated_dt", Episode::isolated, 2, Method::block, substeps, 1};
        isolated.tires = Tires::off;
        cases.push_back(isolated);
        Config turn{"convergence", Episode::steering, 12, Method::block, substeps, 1};
        turn.neighbor_contact = true;
        turn.clearance = 0.10;
        cases.push_back(turn);
    }
    for (const double stiffness : {300000., 900000., 2700000.}) {
        for (const double damping : {0.25, 0.9, 1.8}) {
            for (const double mass_ratio : {0.5, 1.0, 3.0}) {
                for (const auto method : {Method::alternating, Method::block}) {
                    Config config{"tuning", Episode::steering, 12, method, 2,
                                  method == Method::block ? 1 : 6};
                    config.stiffness = stiffness;
                    config.damping_ratio = damping;
                    config.trailer_mass_ratio = mass_ratio;
                    cases.push_back(config);
                }
            }
        }
    }
    for (const int bodies : {2, 8, 10, 12, 16}) {
        for (const double clearance : {0.1, 1.2}) {
            for (const bool contact : {false, true}) {
                for (const auto method : {Method::alternating, Method::block}) {
                    for (const int substeps : {1, 4}) {
                        Config config{"neighbor", Episode::jackknife, bodies, method,
                                      substeps, 12 / substeps};
                        config.neighbor_contact = contact;
                        config.clearance = clearance;
                        cases.push_back(config);
                    }
                }
            }
        }
    }
    return cases;
}

void check_controls(const Config& config, const Metrics& metrics) {
    if (config.method == Method::block) {
        require(metrics.max_free_joint_residual < 1e-9, "Block solve residual on a contact-free step");
    }
    if (!config.neighbor_contact) {
        require(metrics.adjacent_contact_frames == 0, "Adjacent pair filter leaked a contact");
    }
    if (config.episode == Episode::rest || config.episode == Episode::coasting) {
        require(metrics.peak_hitch < 1e-9 && metrics.peak_tail_excursion < 1e-9 &&
                metrics.max_energy_growth < 1e-6 && metrics.max_momentum_drift < 1e-6 &&
                metrics.max_angular_momentum_drift < 1e-6 &&
                metrics.contact_frames == 0, "Straight equilibrium drift");
    }
    if (config.episode == Episode::isolated) {
        require(metrics.peak_hitch < 0.2 && metrics.rms_hitch < 0.03 &&
                metrics.max_energy_growth < 1e-6 && metrics.max_momentum_drift < 1e-6 &&
                metrics.max_angular_momentum_drift < 1e-6 &&
                metrics.max_passive_energy_increase < 1e-6 &&
                metrics.peak_tail_excursion < 1e-9, "Isolated joint passivity or momentum");
    }
}

void planar_sweep(const std::string& directory) {
    std::ofstream csv(directory + "/planar.csv");
    require(csv.good(), "Cannot open planar.csv");
    csv << "group,episode,vehicles,method,substeps,iterations,stiffness_N_m,damping_ratio_reference,"
        "trailer_lead_mass_ratio,neighbor_contacts,straight_clearance_m,peak_hitch_m,rms_hitch_m,"
        "peak_tail_excursion_m,peak_relative_yaw_rad,contact_frames,adjacent_contact_frames,"
        "nonadjacent_contact_frames,peak_penetration_m,max_contact_free_joint_velocity_residual_m_s,"
        "max_kinetic_growth_over_budget_J,max_isolated_energy_increase_J,max_isolated_extension_error_m,"
        "max_momentum_change_kg_m_s,max_angular_momentum_change_kg_m2_s,final_tail_x_m,"
        "final_tail_y_m,final_tail_yaw_rad\n" << std::setprecision(12);
    const auto cases = scenarios();
    double previous_isolated_error = 1;
    for (const auto& config : cases) {
        const Metrics m = Simulation(config).run();
        check_controls(config, m);
        if (config.group == "isolated_dt") {
            require(m.max_isolated_extension_error < previous_isolated_error,
                    "Isolated joint extension did not converge under timestep refinement");
            previous_isolated_error = m.max_isolated_extension_error;
        }
        csv << config.group << ',' << episode_name(config.episode) << ',' << config.bodies << ','
            << method_name(config.method) << ',' << config.substeps << ',' << config.iterations << ','
            << config.stiffness << ',' << config.damping_ratio << ',' << config.trailer_mass_ratio
            << ',' << config.neighbor_contact << ',' << config.clearance << ',' << m.peak_hitch
            << ',' << m.rms_hitch << ','
            << m.peak_tail_excursion << ',' << m.peak_relative_yaw << ',' << m.contact_frames << ','
            << m.adjacent_contact_frames << ',' << m.nonadjacent_contact_frames << ','
            << m.peak_penetration << ',' << m.max_free_joint_residual << ',' << m.max_energy_growth
            << ',' << m.max_passive_energy_increase << ',' << m.max_isolated_extension_error
            << ',' << m.max_momentum_drift << ',' << m.max_angular_momentum_drift << ','
            << m.final_tail.x << ',' << m.final_tail.y << ',' << m.final_tail_yaw << '\n';
    }
    csv.close();
    require(csv.good(), "Cannot write planar.csv");
    std::cout << "Verified equilibrium and isolated-joint controls across " << cases.size()
              << " planar cases\n";
}

}  // namespace

int main(int argc, char* argv[]) {
    if (argc != 2) {
        std::cerr << "Usage: tow_chain EXISTING_OUTPUT_DIRECTORY\n";
        return 2;
    }
    try {
        const auto start = std::chrono::steady_clock::now();
        scalar_sweep(argv[1]);
        planar_sweep(argv[1]);
        const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                                             start).count();
        std::cout << "Wrote scalar.csv and planar.csv in " << seconds << " s\n";
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
