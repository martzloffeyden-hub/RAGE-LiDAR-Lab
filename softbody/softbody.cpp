#include "solver_state.h"

#include <algorithm>
#include <array>
#include <limits>
#include <memory>
#include <stdexcept>
#include <vector>

namespace {
constexpr double eps = 1e-9;

struct Contact {
    Sample sample;
    ccd::Hit hit;
    double position_lambda = 0;
};

void require(bool value) {
    if (!value) throw std::invalid_argument("invalid soft body data");
}

template<class T>
std::vector<T> read(const T* data, uint32_t count) {
    require(!count || data);
    return count ? std::vector<T>(data, data + count) : std::vector<T>();
}

double determinant(const std::vector<SbVec3>& points, SbTet t) {
    const auto a = points[t.v[0]];
    return dot(points[t.v[1]] - a, cross(points[t.v[2]] - a, points[t.v[3]] - a));
}

SbVec3 bound_position(const SbBinding& binding, const std::vector<SbVec3>& points) {
    SbVec3 p{};
    for (uint32_t j = 0; j < 4; ++j) {
        if (binding.weight[j] > 0) p += points[binding.node[j]] * binding.weight[j];
    }
    return p;
}

SbVec3 bound_position(const Sample& sample, const std::vector<SbVec3>& points) {
    SbVec3 p{};
    for (uint32_t j = 0; j < sample.count; ++j) {
        const auto influence = sample.influences[j];
        p += points[influence.node] * influence.weight;
    }
    return p;
}

void add_influences(Sample& sample, const SbBinding& binding, double scale) {
    for (uint32_t j = 0; j < 4; ++j) {
        const double weight = binding.weight[j] * scale;
        if (weight == 0) continue;
        uint32_t k = 0;
        for (; k < sample.count && sample.influences[k].node < binding.node[j]; ++k) {}
        if (k == sample.count || sample.influences[k].node != binding.node[j]) {
            std::move_backward(sample.influences.begin()+k, sample.influences.begin()+sample.count,
                               sample.influences.begin()+sample.count+1);
            sample.influences[k] = {binding.node[j], weight};
            ++sample.count;
        } else {
            sample.influences[k].weight += weight;
        }
    }
}

void prepare_sample(Sample& sample, const std::vector<double>& inverse_mass) {
    for (uint32_t j = 0; j < sample.count; ++j) {
        const auto influence = sample.influences[j];
        const double inv = inverse_mass[influence.node];
        sample.inverse_mass += inv * influence.weight * influence.weight;
        if (inv > 0) sample.movable_weight += influence.weight;
    }
}

Mesh read_mesh(const SbSurface& surface, const std::vector<SbVec3>& rest) {
    Mesh mesh{read(surface.bindings, surface.vertex_count), read(surface.faces, surface.face_count)};
    for (auto& binding : mesh.bindings) {
        double sum = 0;
        for (uint32_t i = 0; i < 4; ++i) {
            const double weight = binding.weight[i];
            require(std::isfinite(weight) && weight >= 0 && weight <= 1);
            require(weight == 0 || binding.node[i] < rest.size());
            sum += weight;
        }
        require(std::abs(sum - 1) <= 1e-8);
        for (auto& weight : binding.weight) weight /= sum;
    }
    for (const auto& face : mesh.faces) {
        for (auto v : face.v) require(v < mesh.bindings.size());
        const auto a = bound_position(mesh.bindings[face.v[0]], rest);
        const auto b = bound_position(mesh.bindings[face.v[1]], rest);
        const auto c = bound_position(mesh.bindings[face.v[2]], rest);
        const double twice_area = length(cross(b - a, c - a));
        require(std::isfinite(twice_area) && twice_area > eps);
    }
    return mesh;
}

bool same_sample(const Sample& a, const Sample& b) {
    if (a.count != b.count) return false;
    for (uint32_t j = 0; j < a.count; ++j) {
        if (a.influences[j].node != b.influences[j].node ||
            std::abs(a.influences[j].weight - b.influences[j].weight) > 1e-8) return false;
    }
    return true;
}

void hold_contact(std::vector<Contact>& contacts, const ccd::World& world,
                  const Sample& sample, const ccd::Hit& hit) {
    if (sample.inverse_mass == 0) return;
    const auto duplicate = std::find_if(contacts.begin(), contacts.end(), [&](const Contact& c) {
        return ccd::same_plane(world.plane(c.hit.triangle),world.plane(hit.triangle)) && same_sample(sample,c.sample);
    });
    if (duplicate == contacts.end()) contacts.push_back({sample,hit,0});
    else if (hit.time < duplicate->hit.time) duplicate->hit.time = hit.time;
}

void apply_sample(std::vector<SbVec3>& vectors, const Sample& sample,
                  const std::vector<double>& inverse_mass, SbVec3 multiplier) {
    for (uint32_t j = 0; j < sample.count; ++j) {
        const auto influence = sample.influences[j];
        vectors[influence.node] += multiplier * (inverse_mass[influence.node] * influence.weight);
    }
}

void project_volume(std::vector<SbVec3>& positions, const std::vector<double>& inv, SbTet t,
                    double reference, double ratio) {
    const auto a = positions[t.v[0]], b = positions[t.v[1]], c = positions[t.v[2]], d = positions[t.v[3]];
    const auto e = b-a, f = c-a, g = d-a;
    const double sign = std::copysign(1.0, reference);
    const auto grad_b = cross(f,g) * sign;
    const double deficit = std::abs(reference) * ratio - dot(e, grad_b);
    if (deficit <= 0) return;
    const auto grad_c = cross(g,e) * sign, grad_d = cross(e,f) * sign;
    const SbVec3 gradients[] = {SbVec3{} - grad_b - grad_c - grad_d, grad_b, grad_c, grad_d};
    double denominator = 0;
    for (uint32_t j = 0; j < 4; ++j) denominator += inv[t.v[j]] * dot(gradients[j], gradients[j]);
    if (denominator <= eps * eps) return;
    for (uint32_t j = 0; j < 4; ++j) positions[t.v[j]] += gradients[j] * (inv[t.v[j]] * deficit / denominator);
}

bool ray_face(SbVec3 origin, SbVec3 direction, SbVec3 a, SbVec3 b, SbVec3 c, double& distance) {
    const auto ab = b-a, ac = c-a;
    const auto p = cross(direction, ac);
    const double det = dot(ab, p);
    if (std::abs(det) < eps) return false;
    const auto offset = origin-a;
    const auto q = cross(offset, ab);
    const double u = dot(offset, p) / det, v = dot(direction, q) / det;
    if (u < -eps || v < -eps || u+v > 1+eps) return false;
    distance = dot(ac, q) / det;
    return distance >= 0;
}
}

uint32_t sb_abi_version(void) { return 1; }

int sb_create(const SbModel* model, SbCore** output) {
    if (!output) return SB_BAD_ARGUMENT;
    *output = nullptr;
    if (!model || !model->node_count || !model->nodes) return SB_BAD_ARGUMENT;
    try {
        auto core = std::make_unique<SbCore>();
        for (uint32_t i = 0; i < model->node_count; ++i) {
            const auto& node = model->nodes[i];
            require(finite(node.position) && finite(node.velocity) && std::isfinite(node.mass) && node.mass >= 0);
            const double inverse_mass = node.mass > 0 ? 1 / node.mass : 0;
            require(std::isfinite(inverse_mass));
            core->rest.push_back(node.position);
            core->inverse_mass.push_back(inverse_mass);
            core->state.velocities.push_back(node.mass > 0 ? node.velocity : SbVec3{});
        }
        core->state.positions = core->rest;
        core->beam_specs = read(model->beams, model->beam_count);
        for (const auto& beam : core->beam_specs) {
            require(beam.a < core->rest.size() && beam.b < core->rest.size());
            const auto original = length(core->rest[beam.a] - core->rest[beam.b]);
            require(std::isfinite(original) && original > eps);
            require(std::isfinite(beam.stiffness) && beam.stiffness > 0);
            require(std::isfinite(beam.damping) && beam.damping >= 0);
            require(std::isfinite(beam.yield_force) && beam.yield_force >= 0);
            require(std::isfinite(beam.break_force) && beam.break_force >= 0);
            require(std::isfinite(beam.maximum_plastic_strain) && beam.maximum_plastic_strain >= 0 &&
                    beam.maximum_plastic_strain < 1);
            core->rest_length.push_back(original);
            core->state.beams.push_back({original, 1});
        }
        core->tetrahedra = read(model->tetrahedra, model->tetrahedron_count);
        for (auto t : core->tetrahedra) {
            for (auto v : t.v) require(v < core->rest.size());
            const auto original = determinant(core->rest, t);
            require(std::isfinite(original) && std::abs(original) > eps);
            core->rest_determinants.push_back(original);
        }
        core->visual = read_mesh(model->visual, core->rest);
        core->collision = read_mesh(model->collision, core->rest);
        core->world = ccd::World(read(model->world, model->world_triangle_count));
        for (const auto& binding : core->collision.bindings) {
            Sample sample;
            add_influences(sample, binding, 1);
            prepare_sample(sample,core->inverse_mass);
            core->samples.push_back(sample);
        }
        *output = core.release();
        return SB_OK;
    } catch (const std::invalid_argument&) {
        return SB_BAD_ARGUMENT;
    } catch (...) {
        return SB_INTERNAL_ERROR;
    }
}

void sb_destroy(SbCore* core) { delete core; }

int sb_step(SbCore* core, const SbStepConfig* cfg, SbStepStats* output) {
    if (!core || !cfg || !std::isfinite(cfg->dt) || cfg->dt < 1e-6 || cfg->dt > 0.05 || !finite(cfg->gravity) ||
        !std::isfinite(cfg->friction) || cfg->friction < 0 || !std::isfinite(cfg->minimum_tet_ratio) ||
        cfg->minimum_tet_ratio < 0 || cfg->minimum_tet_ratio > 1 || !cfg->iterations || cfg->iterations > 128) {
        return SB_BAD_ARGUMENT;
    }
    try {
        const double h = cfg->dt;
        const auto& inverse_mass = core->inverse_mass;
        const auto& previous = core->state.positions;
        State next = core->state;
        for (uint32_t i = 0; i < next.positions.size(); ++i) {
            if (inverse_mass[i] == 0) continue;
            next.velocities[i] += cfg->gravity * h;
            next.positions[i] += next.velocities[i] * h;
        }
        SbStepStats stats{};
        SbCcdStats collision_stats{0,0,0,0,0,0,-1};
        stats.min_signed_tet_ratio = core->tetrahedra.empty() ? 1 : std::numeric_limits<double>::infinity();
        std::vector<double> multipliers(core->beam_specs.size(), 0);
        const size_t vertex_count = core->world.empty() ? 0 : core->samples.size();
        std::vector<SbVec3> from(vertex_count), to(vertex_count);
        std::vector<ccd::Hit> point_hits(vertex_count), face_hits;
        std::vector<Contact> contacts;
        for (uint32_t n = 0; n < vertex_count; ++n) from[n] = bound_position(core->samples[n],previous);

        for (uint32_t iteration = 0; iteration <= cfg->iterations; ++iteration) {
            const bool cleanup = iteration == cfg->iterations;
            if (cleanup && contacts.empty()) break;
            if (!cleanup) {
                for (uint32_t m = 0; m < core->beam_specs.size(); ++m) {
                    if (!next.beams[m].active) continue;
                    const auto& b = core->beam_specs[m];
                    const auto delta = next.positions[b.b] - next.positions[b.a];
                    const double distance = length(delta);
                    if (distance <= eps) continue;
                    const double wi = inverse_mass[b.a], wj = inverse_mass[b.b];
                    if (wi + wj == 0) continue;
                    const double alpha = 1 / (b.stiffness * h * h);
                    const double dl = (next.beams[m].rest_length_m - distance - alpha * multipliers[m]) / (wi + wj + alpha);
                    multipliers[m] += dl;
                    const auto correction = delta * (dl / distance);
                    next.positions[b.a] += correction * -wi;
                    next.positions[b.b] += correction * wj;
                }
                if (cfg->minimum_tet_ratio > 0) {
                    for (uint32_t t = 0; t < core->tetrahedra.size(); ++t) {
                        project_volume(next.positions,inverse_mass,core->tetrahedra[t],core->rest_determinants[t],
                                       cfg->minimum_tet_ratio);
                    }
                }
            }
            if (core->world.empty()) continue;
            for (uint32_t n = 0; n < vertex_count; ++n) {
                to[n] = bound_position(core->samples[n],next.positions);
                if (!finite(to[n])) return SB_NONFINITE;
            }
            if (core->world.overlaps_body(from,to,collision_stats)) {
                for (uint32_t n = 0; n < vertex_count; ++n) {
                    const auto& sample = core->samples[n];
                    if (point_hits[n] || sample.inverse_mass == 0) continue;
                    point_hits[n] = core->world.point(from[n],to[n],collision_stats);
                    if (point_hits[n]) hold_contact(contacts,core->world,sample,point_hits[n]);
                }
                for (auto face : core->collision.faces) {
                    const uint32_t a = face.v[0], b = face.v[1], c = face.v[2];
                    core->world.face({from[a],from[b],from[c]},{to[a],to[b],to[c]},
                                     {point_hits[a],point_hits[b],point_hits[c]},face_hits,collision_stats);
                    for (const auto& hit : face_hits) {
                        Sample sample;
                        for (uint32_t j = 0; j < 3; ++j) {
                            add_influences(sample,core->collision.bindings[face.v[j]],hit.weights[j]);
                        }
                        prepare_sample(sample,inverse_mass);
                        hold_contact(contacts,core->world,sample,hit);
                    }
                }
            }
            const auto earlier_contact = [](const Contact& a, const Contact& b) {
                return a.hit.time < b.hit.time;
            };
            if (!std::is_sorted(contacts.begin(),contacts.end(),earlier_contact)) {
                std::stable_sort(contacts.begin(),contacts.end(),earlier_contact);
            }
            // shortcut: keep contact witnesses for this substep, use an event-based response if they slide off fast.
            for (auto& contact : contacts) {
                const auto& sample = contact.sample;
                const auto& plane = core->world.plane(contact.hit.triangle);
                const double depth = dot(plane.point - bound_position(sample,next.positions),plane.normal);
                // The final pass can only push out. Releasing a multiplier there could undo another contact.
                const double minimum_delta = cleanup ? 0 : -contact.position_lambda;
                const double dl = std::max(minimum_delta,depth/sample.inverse_mass);
                contact.position_lambda += dl;
                apply_sample(next.positions,sample,inverse_mass,plane.normal*dl);
            }
        }

        for (uint32_t i = 0; i < next.positions.size(); ++i) next.velocities[i] = (next.positions[i] - previous[i]) * (1 / h);
        for (uint32_t m = 0; m < core->beam_specs.size(); ++m) {
            auto& state = next.beams[m];
            if (!state.active) continue;
            const auto& b = core->beam_specs[m];
            const auto delta = next.positions[b.b] - next.positions[b.a];
            const double distance = length(delta);
            const double extension = distance - state.rest_length_m;
            const double trial_force = extension * b.stiffness;
            const double stored = trial_force * extension * 0.5;
            if (b.break_force > 0 && std::abs(trial_force) > b.break_force) {
                state.active = 0;
                ++stats.new_breaks;
                stats.released_elastic_j += stored;
                continue;
            }
            if (b.yield_force > 0 && b.maximum_plastic_strain > 0 && std::abs(trial_force) > b.yield_force) {
                const double original = core->rest_length[m];
                const double relaxed = distance - std::copysign(b.yield_force / b.stiffness, extension);
                state.rest_length_m = std::clamp(relaxed, original * (1 - b.maximum_plastic_strain),
                                               original * (1 + b.maximum_plastic_strain));
                const double remaining = distance - state.rest_length_m;
                stats.released_elastic_j += stored - 0.5 * b.stiffness * remaining * remaining;
            }
            const double wi = inverse_mass[b.a], wj = inverse_mass[b.b];
            if (b.damping > 0 && wi + wj > 0 && distance > eps) {
                const auto axis = delta * (1 / distance);
                const double relative = dot(next.velocities[b.b] - next.velocities[b.a], axis);
                const double removed_fraction = -std::expm1(-b.damping * h * (wi + wj));
                const auto impulse = axis * (relative * removed_fraction / (wi + wj));
                next.velocities[b.a] += impulse * wi;
                next.velocities[b.b] += impulse * -wj;
            }
            const double remaining = distance - state.rest_length_m;
            stats.elastic_j += 0.5 * b.stiffness * remaining * remaining;
        }

        for (const auto& contact : contacts) {
            const auto& sample = contact.sample;
            const auto& plane = core->world.plane(contact.hit.triangle);
            const auto normal = plane.normal;
            const double depth = dot(plane.point - bound_position(sample,next.positions),normal);
            const double normal_from_position = contact.position_lambda / h;
            double normal_impulse = 0;
            SbVec3 impulse{};
            if (depth >= -1e-6) {
                const auto velocity = bound_position(sample,next.velocities);
                const double normal_speed = dot(velocity,normal);
                normal_impulse = std::max(0.0,-normal_speed)/sample.inverse_mass;
                const auto tangent = velocity - normal*normal_speed;
                const double tangent_speed = length(tangent);
                impulse = normal*normal_impulse;
                if (cfg->friction > 0 && tangent_speed > eps) {
                    const double max_friction = cfg->friction*(normal_from_position+normal_impulse);
                    const double friction = std::min(max_friction,tangent_speed/sample.inverse_mass);
                    impulse += tangent*(-friction/tangent_speed);
                }
                apply_sample(next.velocities,sample,inverse_mass,impulse);
            }
            if (normal_from_position <= 0 && normal_impulse <= 0) continue;
            stats.world_impulse += (normal*normal_from_position+impulse)*sample.movable_weight;
            stats.max_contact_depth_m = std::max(stats.max_contact_depth_m,depth);
            ++stats.contacts;
            if (contact.hit.feature == ccd::Feature::Point) ++collision_stats.point_contacts;
            else if (contact.hit.feature == ccd::Feature::StaticVertex) ++collision_stats.static_vertex_contacts;
            else ++collision_stats.edge_contacts;
            if (collision_stats.first_contact_fraction < 0) collision_stats.first_contact_fraction = contact.hit.time;
        }

        for (uint32_t m = 0; m < core->beam_specs.size(); ++m) {
            if (next.beams[m].rest_length_m != core->rest_length[m]) ++stats.changed_rest;
        }
        for (uint32_t i = 0; i < next.positions.size(); ++i) {
            if (!finite(next.positions[i]) || !finite(next.velocities[i])) return SB_NONFINITE;
            if (inverse_mass[i] == 0) continue;
            const double mass = 1 / inverse_mass[i];
            stats.momentum += next.velocities[i] * mass;
            stats.kinetic_j += 0.5 * mass * dot(next.velocities[i], next.velocities[i]);
            stats.gravity_potential_j -= mass * dot(cfg->gravity, next.positions[i]);
        }
        for (uint32_t t = 0; t < core->tetrahedra.size(); ++t) {
            const double ratio = determinant(next.positions, core->tetrahedra[t]) / core->rest_determinants[t];
            if (!std::isfinite(ratio)) return SB_NONFINITE;
            stats.min_signed_tet_ratio = std::min(stats.min_signed_tet_ratio, ratio);
            if (ratio <= 0) ++stats.inverted_tetrahedra;
        }
        if (!finite(stats.momentum) || !finite(stats.world_impulse) ||
            !std::isfinite(stats.kinetic_j + stats.elastic_j + stats.gravity_potential_j + stats.released_elastic_j)) {
            return SB_NONFINITE;
        }
        core->state = std::move(next);
        core->ccd_stats = collision_stats;
        if (output) *output = stats;
        return SB_OK;
    } catch (...) {
        return SB_INTERNAL_ERROR;
    }
}

int sb_add_impulse(SbCore* core, uint32_t node, SbVec3 impulse) {
    if (!core || node >= core->rest.size() || !finite(impulse) || core->inverse_mass[node] == 0) return SB_BAD_ARGUMENT;
    const auto next_velocity = core->state.velocities[node] + impulse * core->inverse_mass[node];
    if (!finite(next_velocity)) return SB_NONFINITE;
    core->state.velocities[node] = next_velocity;
    return SB_OK;
}

int sb_copy_nodes(const SbCore* core, SbNode* output, uint32_t count) {
    if (!core || count != core->rest.size() || !output) return SB_BAD_ARGUMENT;
    for (uint32_t n = 0; n < count; ++n) {
        const double inv = core->inverse_mass[n];
        output[n] = {core->state.positions[n], core->state.velocities[n], inv > 0 ? 1 / inv : 0};
    }
    return SB_OK;
}

int sb_copy_beams(const SbCore* core, SbBeamState* output, uint32_t count) {
    if (!core || count != core->state.beams.size() || (count && !output)) return SB_BAD_ARGUMENT;
    if (count) std::copy(core->state.beams.begin(), core->state.beams.end(), output);
    return SB_OK;
}

int sb_copy_vertices(const SbCore* core, uint32_t surface, SbVec3* output, uint32_t count) {
    if (!core || surface > SB_REST_COLLISION || (count && !output)) return SB_BAD_ARGUMENT;
    const auto& mesh = surface == SB_VISUAL ? core->visual : core->collision;
    if (count != mesh.bindings.size()) return SB_BAD_ARGUMENT;
    const auto& points = surface == SB_REST_COLLISION ? core->rest : core->state.positions;
    for (uint32_t i = 0; i < count; ++i) output[i] = bound_position(mesh.bindings[i], points);
    return SB_OK;
}

int sb_copy_ccd_stats(const SbCore* core, SbCcdStats* output) {
    if (!core || !output) return SB_BAD_ARGUMENT;
    *output = core->ccd_stats;
    return SB_OK;
}

int sb_raycast(const SbCore* core, uint32_t surface, SbVec3 origin, SbVec3 direction,
               double max_distance_m, SbRayHit* output) {
    const double direction_length = length(direction);
    if (!core || !output || surface > SB_REST_COLLISION || !finite(origin) || !std::isfinite(direction_length) ||
        direction_length <= eps || !std::isfinite(max_distance_m) || max_distance_m <= 0) return SB_BAD_ARGUMENT;
    direction = direction * (1 / direction_length);
    const auto& mesh = surface == SB_VISUAL ? core->visual : core->collision;
    const auto& points = surface == SB_REST_COLLISION ? core->rest : core->state.positions;
    double closest = max_distance_m;
    SbRayHit hit{};
    bool found = false;
    for (uint32_t f = 0; f < mesh.faces.size(); ++f) {
        const auto& face = mesh.faces[f];
        const auto a = bound_position(mesh.bindings[face.v[0]], points);
        const auto b = bound_position(mesh.bindings[face.v[1]], points);
        const auto c = bound_position(mesh.bindings[face.v[2]], points);
        double distance = 0;
        if (!ray_face(origin, direction, a, b, c, distance) || distance > closest || (found && distance == closest)) continue;
        closest = distance;
        hit = {distance, origin + direction * distance, unit(cross(b-a, c-a)), f};
        found = true;
    }
    if (!found) return SB_MISS;
    *output = hit;
    return SB_OK;
}
