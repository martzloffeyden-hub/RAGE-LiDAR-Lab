#include "hybrid_exchange.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <vector>

namespace {
constexpr uint64_t ns_per_s = 1000000000;
constexpr double epsilon = 1e-8;

HyVec3 operator+(HyVec3 a, HyVec3 b) { return {a.x+b.x, a.y+b.y, a.z+b.z}; }
HyVec3 operator-(HyVec3 a, HyVec3 b) { return {a.x-b.x, a.y-b.y, a.z-b.z}; }
HyVec3 operator*(HyVec3 a, double s) { return {a.x*s, a.y*s, a.z*s}; }
double dot(HyVec3 a, HyVec3 b) { return a.x*b.x+a.y*b.y+a.z*b.z; }
HyVec3 cross(HyVec3 a, HyVec3 b) { return {a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x}; }
bool finite(HyVec3 a) { return std::isfinite(a.x) && std::isfinite(a.y) && std::isfinite(a.z); }
bool nonnegative(HyVec3 a) { return finite(a) && a.x >= 0 && a.y >= 0 && a.z >= 0; }

HyVec3 rotate(HyVec3 point, HyVec3 q, double w) {
    const auto t = cross(q, point)*2;
    return point+t*w+cross(q,t);
}

HyVec3 inv_inertia(const HyDof& b, HyVec3 world) {
    const HyVec3 q{b.rotation.x,b.rotation.y,b.rotation.z};
    const auto local = rotate(world,q*-1,b.rotation.w);
    const auto& inv = b.inverse_principal_inertia;
    return rotate({local.x*inv.x,local.y*inv.y,local.z*inv.z},q,b.rotation.w);
}

struct Jacobian {
    uint32_t index;
    HyVec3 linear, angular, delta_v, delta_w;
};

struct PreparedRow {
    size_t begin = 0, end = 0;
    double inverse_effective_mass = 0, lambda = 0;
};

bool add_anchor(const PreparedRow& row,std::vector<Jacobian>& terms,
                const HyAnchor& anchor,HyVec3 n,const HyDof* dofs,uint32_t count) {
    if (!anchor.count || anchor.count > HY_MAX_WEIGHTS || !finite(anchor.point)) return false;
    double total = 0;
    for (uint32_t i = 0; i < anchor.count; ++i) {
        const auto index = anchor.index[i];
        const auto weight = anchor.weight[i];
        if (index >= count || !std::isfinite(weight) || weight < 0 || weight > 1) return false;
        total += weight;
        if (weight == 0) continue;
        const auto existing = std::find_if(terms.begin()+row.begin,terms.end(),
                                           [index](const auto& item) { return item.index == index; });
        const auto j = n*weight;
        const auto moment = cross(anchor.point-dofs[index].com,j);
        if (existing==terms.end()) terms.push_back({index,j,moment,{},{}});
        else {
            existing->linear = existing->linear+j;
            existing->angular = existing->angular+moment;
        }
    }
    return std::abs(total-1) < epsilon;
}

struct Velocity { HyVec3 linear, angular; };

double relative_speed(const PreparedRow& row,const std::vector<Jacobian>& terms,
                      const std::vector<Velocity>& state) {
    double speed = 0;
    for (size_t j = row.begin; j < row.end; ++j) {
        const auto& term = terms[j];
        const auto& v = state[term.index];
        speed += dot(term.linear,v.linear)+dot(term.angular,v.angular);
    }
    return speed;
}

void apply(PreparedRow& row,const std::vector<Jacobian>& terms,std::vector<Velocity>& velocity,double next) {
    const double change = next-row.lambda;
    row.lambda = next;
    for (size_t j = row.begin; j < row.end; ++j) {
        const auto& term = terms[j];
        auto& v = velocity[term.index];
        v.linear = v.linear+term.delta_v*change;
        v.angular = v.angular+term.delta_w*change;
    }
}

bool same_anchor(const HyAnchor& a,const HyAnchor& b) {
    if (a.count!=b.count || dot(a.point-b.point,a.point-b.point)>epsilon*epsilon) return false;
    for (uint32_t i=0;i<a.count;++i)
        if (a.index[i]!=b.index[i] || a.weight[i]!=b.weight[i]) return false;
    return true;
}

int solve(const HyDof* dofs, uint32_t n, const HyRow* rows, uint32_t m, uint32_t iterations,
          HyImpulse* output, HySolveStats* stats, const HyCoulomb* contacts = nullptr,
          uint32_t contact_count = 0, double* row_ns = nullptr) {
    if ((n && (!dofs || !output)) || (m && !rows) || !iterations || iterations > 128 ||
        (contact_count && !contacts) || contact_count>m/3)
        return HY_BAD_ARGUMENT;
    std::vector<Velocity> velocity; velocity.reserve(n);
    std::vector<HyImpulse> impulse; impulse.reserve(n);
    std::vector<uint32_t> keys; keys.reserve(n);
    for (uint32_t i = 0; i < n; ++i) {
        const auto& b = dofs[i];
        const HyVec3 q{b.rotation.x,b.rotation.y,b.rotation.z};
        const double norm = dot(q,q)+b.rotation.w*b.rotation.w;
        if (!finite(b.com) || !finite(b.velocity) || !finite(b.omega) ||
            !std::isfinite(norm) || std::abs(norm-1) >= epsilon ||
            !std::isfinite(b.inverse_mass) || b.inverse_mass < 0 || !nonnegative(b.inverse_principal_inertia) ||
            !b.key.generation)
            return HY_BAD_ARGUMENT;
        keys.push_back(b.key.id);
        velocity.push_back({b.velocity,b.omega});
        impulse.push_back({b.key,{},{}});
    }
    std::sort(keys.begin(),keys.end());
    if (std::adjacent_find(keys.begin(),keys.end())!=keys.end()) return HY_BAD_ARGUMENT;
    std::vector<PreparedRow> prepared(m);
    std::vector<Jacobian> terms;
    terms.reserve(2*static_cast<size_t>(m));
    HySolveStats measured{};
    for (uint32_t i = 0; i < m; ++i) {
        const auto& r = rows[i];
        auto& w = prepared[i];
        w.begin = terms.size();
        if (r.mode > HY_OBSERVE_ONLY || !finite(r.direction) || std::abs(dot(r.direction,r.direction)-1) >= epsilon ||
            !std::isfinite(r.target_mps) || !std::isfinite(r.regularization) || r.regularization < 0 ||
            !std::isfinite(r.impulse_limit) || r.impulse_limit <= 0 ||
            !add_anchor(w,terms,r.a,r.direction,dofs,n) || !add_anchor(w,terms,r.b,r.direction*-1,dofs,n))
            return HY_BAD_ARGUMENT;
        w.end = terms.size();
        if (r.mode == HY_OBSERVE_ONLY) { ++measured.observed_rows; continue; }
        for (size_t j = w.begin; j < w.end; ++j) {
            auto& term = terms[j];
            const auto& body = dofs[term.index];
            term.delta_v = term.linear*body.inverse_mass;
            term.delta_w = inv_inertia(body,term.angular);
            w.inverse_effective_mass += dot(term.linear,term.delta_v)+dot(term.angular,term.delta_w);
        }
        if (!std::isfinite(w.inverse_effective_mass+r.regularization)) return HY_NONFINITE;
        if (w.inverse_effective_mass > 0) ++measured.active_rows;
        else ++measured.unresponsive_rows;
    }
    std::vector<double> friction;
    if (contact_count) friction.resize(m,-1);
    for (uint32_t i=0;i<contact_count;++i) {
        const auto& c=contacts[i];
        const uint32_t j=c.normal_row;
        if (j>=m || m-j<3 || !std::isfinite(c.coefficient) || c.coefficient<0 ||
            friction[j]>=0 || friction[j+1]>=0 || friction[j+2]>=0) return HY_BAD_ARGUMENT;
        const auto& normal=rows[j];
        const auto& u=rows[j+1];
        const auto& v=rows[j+2];
        if (normal.mode!=HY_UNILATERAL || u.mode!=HY_BILATERAL || v.mode!=HY_BILATERAL ||
            u.target_mps!=0 || v.target_mps!=0 || u.regularization!=0 || v.regularization!=0 ||
            std::abs(dot(normal.direction,u.direction))>=epsilon ||
            std::abs(dot(normal.direction,v.direction))>=epsilon ||
            std::abs(dot(u.direction,v.direction))>=epsilon ||
            !same_anchor(normal.a,u.a) || !same_anchor(normal.b,u.b) ||
            !same_anchor(normal.a,v.a) || !same_anchor(normal.b,v.b)) return HY_BAD_ARGUMENT;
        friction[j]=0;
        friction[j+1]=c.coefficient;
        friction[j+2]=0;
    }
    for (uint32_t iteration = 0; iteration < iterations; ++iteration) {
        for (uint32_t i = 0; i < m; ++i) {
            const auto& r = rows[i];
            auto& w = prepared[i];
            if (!friction.empty() && r.mode==HY_BILATERAL && friction[i]>=0) {
                auto& v=prepared[i+1];
                const double denom=w.inverse_effective_mass+v.inverse_effective_mass;
                if (!std::isfinite(denom)) return HY_NONFINITE;
                if (denom>0) {
                    double x=w.lambda-relative_speed(w,terms,velocity)/denom;
                    double y=v.lambda-relative_speed(v,terms,velocity)/denom;
                    const double size=std::hypot(x,y);
                    const double bound=std::min({r.impulse_limit,rows[i+1].impulse_limit,
                                                  friction[i]*prepared[i-1].lambda});
                    if (!std::isfinite(size)) return HY_NONFINITE;
                    if (size>bound) { x*=bound/size; y*=bound/size; }
                    apply(w,terms,velocity,x);
                    apply(v,terms,velocity,y);
                }
                ++i;
                continue;
            }
            if (w.inverse_effective_mass <= 0) continue;
            const double speed = relative_speed(w,terms,velocity);
            const double next = w.lambda+(r.target_mps-speed-r.regularization*w.lambda)/
                (w.inverse_effective_mass+r.regularization);
            if (!std::isfinite(next)) return HY_NONFINITE;
            const double clamped = std::clamp(next,r.mode == HY_BILATERAL ? -r.impulse_limit : 0.0,r.impulse_limit);
            apply(w,terms,velocity,clamped);
        }
    }
    for (uint32_t i = 0; i < m; ++i) {
        const auto& r = rows[i];
        const auto& w = prepared[i];
        if (w.inverse_effective_mass <= 0) continue;
        if (friction.empty() || r.mode!=HY_BILATERAL || friction[i]<0) {
            const double residual = r.target_mps-relative_speed(w,terms,velocity);
            if (!std::isfinite(residual)) return HY_NONFINITE;
            measured.max_speed_residual_mps = std::max(measured.max_speed_residual_mps,
                r.mode == HY_BILATERAL ? std::abs(residual) : residual);
            if (std::abs(w.lambda) == r.impulse_limit) ++measured.clipped_rows;
        }
        for (size_t j = w.begin; j < w.end; ++j) {
            const auto& term = terms[j];
            auto& result = impulse[term.index];
            result.linear_ns = result.linear_ns+term.linear*w.lambda;
            result.angular_nms = result.angular_nms+term.angular*w.lambda;
        }
    }
    for (uint32_t i = 0; i < n; ++i)
        if (!finite(velocity[i].linear) || !finite(velocity[i].angular) ||
            !finite(impulse[i].linear_ns) || !finite(impulse[i].angular_nms))
            return HY_NONFINITE;
    if (n) std::copy(impulse.begin(),impulse.end(),output);
    if (row_ns) for (uint32_t i=0;i<m;++i) row_ns[i]=prepared[i].lambda;
    if (stats) *stats = measured;
    return HY_OK;
}
}

struct HyExchange {
    HyClockConfig config;
    uint64_t tick = 0, observed = 0, last_token = 0, pending = 0;
    uint32_t remaining = 0;
    bool faulted = false;
};

namespace {
bool time_at(const HyClockConfig& cfg, uint64_t tick, uint64_t& result) {
    const uint64_t fraction = (tick % cfg.step_hz)*ns_per_s/cfg.step_hz;
    const uint64_t available = std::numeric_limits<uint64_t>::max()-cfg.epoch_ns;
    const uint64_t seconds = tick/cfg.step_hz;
    if (fraction > available || seconds > (available-fraction)/ns_per_s) return false;
    result = cfg.epoch_ns+seconds*ns_per_s+fraction;
    return true;
}

uint64_t completed(const HyClockConfig& cfg,uint64_t now) {
    const uint64_t elapsed = now-cfg.epoch_ns;
    return (elapsed/ns_per_s)*cfg.step_hz+(((elapsed%ns_per_s)+1)*cfg.step_hz-1)/ns_per_s;
}

bool window(const HyExchange& x,uint64_t now,HyWindow& result) {
    result = {};
    result.tick = x.tick;
    if (!time_at(x.config,x.tick,result.begin_ns) || !time_at(x.config,x.tick+1,result.end_ns)) return false;
    result.due_steps = completed(x.config,now)-x.tick;
    if (!x.pending && !x.faulted) {
        const auto budget = now > x.observed ? x.config.max_steps_per_observation : x.remaining;
        result.ready_steps = static_cast<uint32_t>(std::min<uint64_t>(result.due_steps,budget));
    }
    result.token = x.pending;
    return true;
}
}

uint32_t hy_abi_version(void) { return 1; }

int hy_solve(const HyDof* dofs,uint32_t n,const HyRow* rows,uint32_t m,uint32_t iterations,
             HyImpulse* output,HySolveStats* stats) {
    try { return solve(dofs,n,rows,m,iterations,output,stats); }
    catch (...) { return HY_INTERNAL_ERROR; }
}

int hy_solve_coulomb(const HyDof* dofs,uint32_t n,const HyRow* rows,uint32_t m,
                     const HyCoulomb* contacts,uint32_t count,uint32_t iterations,
                     HyImpulse* output,HySolveStats* stats,double* row_ns) {
    try { return solve(dofs,n,rows,m,iterations,output,stats,contacts,count,row_ns); }
    catch (...) { return HY_INTERNAL_ERROR; }
}

int hy_create(const HyClockConfig* config,HyExchange** output) {
    if (!output) return HY_BAD_ARGUMENT;
    *output = nullptr;
    uint64_t end = 0;
    if (!config || !config->step_hz || config->step_hz > 1000000 ||
        !config->max_steps_per_observation || !time_at(*config,1,end)) return HY_BAD_ARGUMENT;
    auto exchange = std::unique_ptr<HyExchange>(new (std::nothrow) HyExchange());
    if (!exchange) return HY_INTERNAL_ERROR;
    exchange->config = *config;
    exchange->observed = config->epoch_ns;
    *output = exchange.release();
    return HY_OK;
}

void hy_destroy(HyExchange* exchange) { delete exchange; }

int hy_observe(HyExchange* x,uint64_t now,HyWindow* output) {
    if (!x || !output) return HY_BAD_ARGUMENT;
    if (now < x->observed) return HY_STALE;
    HyWindow next{};
    if (!window(*x,now,next)) return HY_BAD_ARGUMENT;
    if (now > x->observed) x->remaining = x->config.max_steps_per_observation;
    x->observed = now;
    *output = next;
    return HY_OK;
}

int hy_prepare(HyExchange* x,uint64_t tick,uint64_t begin,
               const HyDof* dofs,uint32_t n,const HyRow* rows,uint32_t m,uint32_t iterations,
               HyImpulse* output,HySolveStats* stats,HyWindow* offer) {
    if (!x || !offer) return HY_BAD_ARGUMENT;
    if (x->faulted) return HY_FAULTED;
    if (x->pending) return HY_BUSY;
    HyWindow request{};
    if (!window(*x,x->observed,request) || x->last_token == std::numeric_limits<uint64_t>::max())
        return HY_BAD_ARGUMENT;
    if (tick != request.tick || begin != request.begin_ns) return HY_STALE;
    if (!request.ready_steps) return HY_NO_STEP;
    const int status = hy_solve(dofs,n,rows,m,iterations,output,stats);
    if (status != HY_OK) return status;
    request.token = x->pending = ++x->last_token;
    *offer = request;
    return HY_OK;
}

int hy_finish(HyExchange* x,uint64_t token,uint32_t disposition) {
    if (!x || disposition > HY_UNCERTAIN) return HY_BAD_ARGUMENT;
    if (!token || token != x->pending) return HY_STALE;
    x->pending = 0;
    if (disposition == HY_APPLIED) { ++x->tick; --x->remaining; }
    if (disposition == HY_UNCERTAIN) x->faulted = true;
    return HY_OK;
}

int hy_rebase(HyExchange* x,uint64_t now,uint64_t* discarded) {
    if (!x || !discarded) return HY_BAD_ARGUMENT;
    if (x->pending) return HY_BUSY;
    if (now < x->observed) return HY_STALE;
    const uint64_t new_tick = completed(x->config,now);
    uint64_t end = 0;
    if (!time_at(x->config,new_tick+1,end)) return HY_BAD_ARGUMENT;
    *discarded = new_tick-x->tick;
    x->tick = new_tick;
    x->observed = now;
    x->remaining = 0;
    x->faulted = false;
    return HY_OK;
}
