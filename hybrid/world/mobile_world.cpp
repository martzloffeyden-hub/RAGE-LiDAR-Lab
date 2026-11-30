#include "mobile_world.h"
#include "../coupling/hybrid_exchange.h"
#include "../../softbody/solver_state.h"

#include <algorithm>
#include <limits>
#include <map>
#include <memory>
#include <stdexcept>
#include <tuple>

namespace {
constexpr uint64_t min_step_ns = 1001;
constexpr uint64_t max_step_ns = 50000000;
constexpr double approach_threshold = 1e-7;
constexpr uint64_t support_memory_ns = 100000000;

struct MobileBody {
    std::unique_ptr<SbCore,decltype(&sb_destroy)> core{nullptr,&sb_destroy};
    size_t frame_slot = 0;
};

struct SurfaceFrame { std::vector<SbVec3> visual, collision; };
struct WorldFrame { uint64_t time; std::vector<SurfaceFrame> surfaces; };
struct EventHistory { uint64_t time; std::vector<McContact> contacts; };

using Bodies = std::map<uint64_t,MobileBody>;
using PatchId = std::tuple<uint64_t,uint64_t,uint32_t,uint32_t>;
struct Side { SbVec3 normal; uint64_t last_seen; };
using Sides = std::map<PatchId,Side>;

PatchId patch_id(const McContact& h) { return {h.body_a,h.body_b,h.face_a,h.face_b}; }

class Checkpoint {
    struct Save { SbCore* core; State state; SbCcdStats diagnostic; };
    std::vector<Save> before;
    bool active = true;
public:
    explicit Checkpoint(const Bodies& bodies) {
        before.reserve(bodies.size());
        for (const auto& entry : bodies) {
            SbCore* core = entry.second.core.get();
            before.push_back({core,core->state,core->ccd_stats});
        }
    }
    ~Checkpoint() { restore(); }
    void release() { active = false; }
    void restore() {
        if (!active) return;
        for (auto& save : before) {
            save.core->state = std::move(save.state);
            save.core->ccd_stats = save.diagnostic;
        }
        active = false;
    }
};

WorldFrame snapshot(const Bodies& bodies,uint64_t time) {
    WorldFrame frame{time,std::vector<SurfaceFrame>(bodies.size())};
    for (const auto& entry : bodies) {
        const auto& body = entry.second;
        const SbCore* core = body.core.get();
        auto& output = frame.surfaces[body.frame_slot];
        output.visual.resize(core->visual.bindings.size());
        output.collision.resize(core->collision.bindings.size());
        const auto n = static_cast<uint32_t>(output.visual.size());
        const auto m = static_cast<uint32_t>(output.collision.size());
        if (sb_copy_vertices(core,SB_VISUAL,output.visual.data(),n)!=SB_OK ||
            sb_copy_vertices(core,SB_COLLISION,output.collision.data(),m)!=SB_OK)
            throw std::runtime_error("invalid internal surface");
    }
    return frame;
}

int move_bodies(Bodies& bodies,const MwConfig& config,uint64_t elapsed) {
    if (!elapsed) return MW_OK;
    const SbStepConfig step{elapsed*1e-9,config.gravity,config.static_friction,
                            config.minimum_tet_ratio,config.solver_iterations};
    for (auto& entry : bodies)
        if (sb_step(entry.second.core.get(),&step,nullptr)!=SB_OK) return MW_UNRESOLVED;
    return MW_OK;
}

SbVec3 face_point(const std::vector<SbVec3>& vertices,const SbFace& face,const double* weights) {
    SbVec3 output{};
    for (uint32_t i = 0; i < 3; ++i) output += vertices[face.v[i]]*weights[i];
    return output;
}

SbVec3 separation(const Bodies& bodies,const WorldFrame& frame,const McContact& hit) {
    const auto& a = bodies.at(hit.body_a);
    const auto& b = bodies.at(hit.body_b);
    return face_point(frame.surfaces[a.frame_slot].collision,a.core->collision.faces[hit.face_a],hit.weights_a)-
           face_point(frame.surfaces[b.frame_slot].collision,b.core->collision.faces[hit.face_b],hit.weights_b);
}

bool aligned_patch(const MobileBody& b,const WorldFrame& frame,uint32_t index,SbVec3 normal) {
    const auto& v=frame.surfaces[b.frame_slot].collision;
    const auto& f=b.core->collision.faces[index];
    const SbVec3 n=cross(v[f.v[1]]-v[f.v[0]],v[f.v[2]]-v[f.v[0]]);
    const double magnitude=length(n);
    return magnitude>1e-10 && std::abs(dot(n,normal))>=.9999*magnitude;
}

bool known_planar_side(const Bodies& bodies,const WorldFrame& frame,const McContact& hit,SbVec3 normal,double tolerance) {
    return length(separation(bodies,frame,hit))<=tolerance &&
        aligned_patch(bodies.at(hit.body_a),frame,hit.face_a,normal) &&
        aligned_patch(bodies.at(hit.body_b),frame,hit.face_b,normal);
}

bool projection(const std::vector<SbVec3>& vertices,const SbFace& face,SbVec3 p,SbVec3 normal,
                double tolerance,double* weights,SbVec3& projected) {
    const auto origin=vertices[face.v[0]];
    const auto u=vertices[face.v[1]]-origin,v=vertices[face.v[2]]-origin;
    const auto plane=cross(u,v);
    const double height=dot(p-origin,plane)/dot(normal,plane);
    if (!std::isfinite(height) || std::abs(height)>tolerance) return false;
    projected=p-normal*height;
    const auto delta=projected-origin;
    const double uu=dot(u,u),uv=dot(u,v),vv=dot(v,v),du=dot(delta,u),dv=dot(delta,v);
    const double denominator=dot(plane,plane);
    weights[1]=(du*vv-dv*uv)/denominator;
    weights[2]=(dv*uu-du*uv)/denominator;
    weights[0]=1-weights[1]-weights[2];
    for (uint32_t i=0;i<3;++i)
        if (!(weights[i]>=-1e-9 && weights[i]<=1+1e-9)) return false;
    return true;
}

int refresh_support(const Bodies& bodies,const WorldFrame& start,const Sides& sides,double tolerance,
                    std::vector<McContact>& out,uint32_t capacity) {
    for (const auto& entry:sides) {
        const auto& [id,side]=entry;
        if (start.time-side.last_seen>support_memory_ns) continue;
        const auto& [a,b,fa,fb]=id;
        const auto& ba=bodies.at(a);
        const auto& bb=bodies.at(b);
        if (!aligned_patch(ba,start,fa,side.normal) || !aligned_patch(bb,start,fb,side.normal)) continue;
        const auto& va=start.surfaces[ba.frame_slot].collision;
        const auto& vb=start.surfaces[bb.frame_slot].collision;
        const auto begin=out.size();
        for (const bool from_a:{true,false}) {
            const auto& from=from_a ? va : vb;
            const auto& to=from_a ? vb : va;
            const auto& own=from_a ? ba.core->collision.faces[fa] : bb.core->collision.faces[fb];
            const auto& other=from_a ? bb.core->collision.faces[fb] : ba.core->collision.faces[fa];
            for (uint32_t i=0;i<3;++i) {
                McContact hit{};
                SbVec3 p{};
                const auto point=from[own.v[i]];
                if (!projection(to,other,point,side.normal,tolerance,from_a ? hit.weights_b : hit.weights_a,p))
                    continue;
                (from_a ? hit.weights_a : hit.weights_b)[i]=1;
                hit.position=(p+point)*.5;
                hit.normal=side.normal;
                hit.body_a=a;
                hit.body_b=b;
                hit.face_a=fa;
                hit.face_b=fb;
                hit.feature=MC_VERTEX_FACE;
                hit.flags=MC_INITIAL;
                if (std::any_of(out.begin()+begin,out.end(),[&](const auto& prior) {
                    return length(prior.position-hit.position)<=1e-9;
                })) continue;
                if (out.size()>=capacity) return MW_BUDGET;
                out.push_back(hit);
            }
        }
    }
    return MW_OK;
}

HyVec3 hy_vec(SbVec3 v) { return {v.x,v.y,v.z}; }
SbVec3 sb_vec(HyVec3 v) { return {v.x,v.y,v.z}; }

struct Endpoint { HyAnchor anchor{}; SbVec3 velocity{}; };

Endpoint contact_endpoint(const SbCore& body,const SbFace& face,const double* weights,
                          const std::vector<SbVec3>& vertices,uint32_t base) {
    Endpoint e;
    e.anchor.point = hy_vec(face_point(vertices,face,weights));
    double total = 0;
    for (uint32_t j = 0; j < 3; ++j) {
        const auto& b = body.collision.bindings[face.v[j]];
        for (uint32_t k = 0; k < 4; ++k) {
            const double weight = std::max(0.,weights[j])*b.weight[k];
            if (weight == 0) continue;
            const auto c = e.anchor.count++;
            e.anchor.index[c] = base+b.node[k];
            e.anchor.weight[c] = weight;
            e.velocity += body.state.velocities[b.node[k]]*weight;
            total += weight;
        }
    }
    if (total > 0) {
        for (uint32_t i=0; i<e.anchor.count; ++i) e.anchor.weight[i] /= total;
        e.velocity = e.velocity*(1/total);
    }
    return e;
}

int resolve(Bodies& bodies,const MwConfig& config,const WorldFrame& frame,
            const std::vector<const McContact*>& hits,MwStats& stats,
            const WorldFrame* prediction = nullptr,double friction = 0,MwSupportStats* support = nullptr) {
    std::vector<HyDof> dofs;
    std::vector<uint32_t> base(bodies.size());
    for (const auto& entry : bodies) {
        const auto& b = entry.second;
        const auto& core = *b.core;
        if (core.rest.size()>UINT32_MAX-dofs.size()) return MW_UNRESOLVED;
        base[b.frame_slot] = static_cast<uint32_t>(dofs.size());
        for (size_t i=0; i<core.rest.size(); ++i)
            dofs.push_back({{static_cast<uint32_t>(dofs.size()),1},hy_vec(core.state.positions[i]),
                            hy_vec(core.state.velocities[i]),{}, {0,0,0,1},{},core.inverse_mass[i]});
    }
    std::vector<HyRow> rows;
    std::vector<HyCoulomb> coulomb;
    for (const McContact* hit : hits) {
        const auto& a = bodies.at(hit->body_a);
        const auto& b = bodies.at(hit->body_b);
        const auto& va = frame.surfaces[a.frame_slot].collision;
        const auto& vb = frame.surfaces[b.frame_slot].collision;
        const auto& fa = a.core->collision.faces[hit->face_a];
        const auto& fb = b.core->collision.faces[hit->face_b];
        auto ea = contact_endpoint(*a.core,fa,hit->weights_a,va,base[a.frame_slot]);
        auto eb = contact_endpoint(*b.core,fb,hit->weights_b,vb,base[b.frame_slot]);
        const SbVec3 gap = sb_vec(ea.anchor.point)-sb_vec(eb.anchor.point);
        const double gap_size = length(gap);
        stats.maximum_witness_gap_m = std::max(stats.maximum_witness_gap_m,gap_size);
        if (!finite(gap) || gap_size > config.witness_tolerance_m) return MW_UNRESOLVED;
        const auto n=hit->normal;
        const double speed = dot(n,ea.velocity-eb.velocity);
        double target = -config.restitution*speed;
        if (prediction) {
            const double elapsed=(prediction->time-frame.time)*1e-9;
            target=speed-dot(n,separation(bodies,*prediction,*hit))/elapsed;
        }
        if (!std::isfinite(target) || !std::isfinite(speed)) return MW_UNRESOLVED;
        if (!prediction && -speed<=approach_threshold) continue;
        const auto point = hy_vec((sb_vec(ea.anchor.point)+sb_vec(eb.anchor.point))*.5);
        ea.anchor.point = eb.anchor.point = point;
        rows.push_back({ea.anchor,eb.anchor,hy_vec(n),target,0,config.impulse_limit_ns,HY_UNILATERAL});
        if (prediction && friction>0) {
            const auto u=unit(cross(n,std::abs(n.z)<.9 ? SbVec3{0,0,1} : SbVec3{1,0,0}));
            coulomb.push_back({static_cast<uint32_t>(rows.size()-1),friction});
            rows.push_back({ea.anchor,eb.anchor,hy_vec(u),0,0,config.impulse_limit_ns,HY_BILATERAL});
            rows.push_back({ea.anchor,eb.anchor,hy_vec(cross(n,u)),0,0,config.impulse_limit_ns,HY_BILATERAL});
        }
    }
    if (rows.empty()) return MW_UNRESOLVED;
    std::vector<HyImpulse> changes(dofs.size());
    HySolveStats solved{};
    const auto n=static_cast<uint32_t>(dofs.size()), m=static_cast<uint32_t>(rows.size());
    std::vector<double> row_ns(support ? m : 0);
    const int response=support ?
        hy_solve_coulomb(dofs.data(),n,rows.data(),m,coulomb.data(),static_cast<uint32_t>(coulomb.size()),
                        config.contact_iterations,changes.data(),&solved,row_ns.data()) :
        hy_solve(dofs.data(),n,rows.data(),m,config.contact_iterations,changes.data(),&solved);
    if (response!=HY_OK) return MW_UNRESOLVED;
    stats.maximum_speed_residual_mps = std::max(stats.maximum_speed_residual_mps,solved.max_speed_residual_mps);
    if (solved.clipped_rows || solved.unresponsive_rows || solved.max_speed_residual_mps > config.speed_tolerance_mps)
        return MW_UNRESOLVED;
    double impulse = 0;
    for (auto& entry : bodies) {
        auto& body = entry.second;
        for (size_t i=0; i<body.core->rest.size(); ++i) {
            if (body.core->inverse_mass[i]==0) continue;
            const auto j = sb_vec(changes[base[body.frame_slot]+i].linear_ns);
            const double magnitude = length(j);
            if (!std::isfinite(magnitude)) return MW_UNRESOLVED;
            if (magnitude>0 && sb_add_impulse(body.core.get(),static_cast<uint32_t>(i),j)!=SB_OK) return MW_UNRESOLVED;
            impulse += magnitude;
        }
    }
    if (support) {
        ++support->intervals;
        for (uint32_t i=0;i<m;++i) {
            ++support->rows;
            support->normal_ns+=row_ns[i];
            if (!coulomb.empty()) {
                support->tangential_ns+=std::hypot(row_ns[i+1],row_ns[i+2]);
                i+=2;
            }
        }
    } else {
        // The impact activity metric counts both sides before halving.
        stats.normal_impulse_ns += .5*impulse;
    }
    return MW_OK;
}
}

struct MwWorld {
    MwConfig config;
    uint64_t time = 0;
    Bodies bodies;
    std::vector<WorldFrame> history;
    EventHistory last_event;
    double mobile_friction = -1;
    Sides sides;
    MwSupportStats support{};
};

namespace {
int sweep(const Bodies& bodies,const WorldFrame& start,const WorldFrame& end,std::vector<McContact>& candidates,
          McBudget& budget,McStats& stats) {
    std::vector<McBodySweep> sweeps;
    for (const auto& entry:bodies) {
        const auto& b=entry.second;
        const auto& from=start.surfaces[b.frame_slot].collision;
        const auto& to=end.surfaces[b.frame_slot].collision;
        const auto& faces=b.core->collision.faces;
        if (!faces.empty()) sweeps.push_back({entry.first,from.data(),to.data(),faces.data(),
                                            static_cast<uint32_t>(from.size()),static_cast<uint32_t>(faces.size())});
    }
    stats={};
    if (sweeps.size()<2) return MW_OK;
    const int status=mc_detect_events_limited(sweeps.data(),static_cast<uint32_t>(sweeps.size()),candidates.data(),
                                           static_cast<uint32_t>(candidates.size()),&stats,&budget);
    if (status==MC_OK) return MW_OK;
    return status==MC_BUDGET ? MW_BUDGET : MW_INTERNAL;
}

const Side* live_side(const Sides& sides,const Bodies& bodies,const WorldFrame& start,const McContact& hit,double tolerance) {
    const auto past=sides.find(patch_id(hit));
    if (past==sides.end() || start.time-past->second.last_seen>support_memory_ns ||
        !known_planar_side(bodies,start,hit,past->second.normal,tolerance)) return nullptr;
    return &past->second;
}

int recheck_support(const Bodies& bodies,const WorldFrame& start,const WorldFrame& end,const Sides& sides,
                    double tol,std::vector<McContact>& candidates,McBudget& budget,
                    std::vector<const McContact*>& impacts) {
    McStats stats{};
    const int scanned=sweep(bodies,start,end,candidates,budget,stats);
    if (scanned!=MW_OK) return scanned;
    const double h=(end.time-start.time)*1e-9;
    for (uint64_t i=0;i<stats.required;++i) {
        const auto& hit=candidates[i];
        const auto* side=live_side(sides,bodies,start,hit,tol);
        const auto before=separation(bodies,start,hit), after=separation(bodies,end,hit);
        if (side) {
            if (dot(after,side->normal) < -tol) return MW_UNRESOLVED;
        } else if (dot(after-before,hit.normal)<-approach_threshold*h) {
            if (!impacts.empty() && h*1e9*(hit.fraction-impacts.front()->fraction)>min_step_ns) continue;
            impacts.push_back(&hit);
        }
    }
    return MW_OK;
}

int step(MwWorld& world,uint64_t end,const MwNodeImpulse* impulses,uint32_t count,MwStats& stats) {
    const auto& config = world.config;
    auto& bodies = world.bodies;
    Checkpoint whole(bodies);
    for (uint32_t i=0; i<count; ++i) {
        const auto& cmd = impulses[i];
        const auto found = bodies.find(cmd.body_id);
        if (found==bodies.end() ||
            sb_add_impulse(found->second.core.get(),cmd.node,cmd.impulse_ns)!=SB_OK)
            return MW_BAD_ARGUMENT;
    }
    std::vector<WorldFrame> pending;
    pending.push_back(snapshot(bodies,world.time));
    auto last_event = world.last_event;
    auto sides=world.sides;
    MwSupportStats support{};
    std::vector<McContact> candidates(config.max_witnesses);
    McBudget work=config.ccd_budget;
    const auto record_impact=[&](const WorldFrame& frame,const std::vector<const McContact*>& hits) {
        last_event={frame.time,{}};
        for (const auto* hit:hits) {
            last_event.contacts.push_back(*hit);
            if (world.mobile_friction<0 ||
                !known_planar_side(bodies,frame,*hit,hit->normal,config.witness_tolerance_m)) continue;
            const auto id=patch_id(*hit);
            if (sides.size()>=config.max_witnesses && !sides.count(id)) return false;
            sides[id]={hit->normal,frame.time};
        }
        ++stats.events;
        return true;
    };
    uint64_t trial_end = end;
    while (pending.back().time < end) {
        if (stats.trials>=config.max_trials) return MW_UNRESOLVED;
        ++stats.trials;
        const auto& start = pending.back();
        const uint64_t span = trial_end-start.time;
        if (span < min_step_ns) return MW_UNRESOLVED;
        Checkpoint trial(bodies);
        if (move_bodies(bodies,config,span)!=MW_OK) return MW_UNRESOLVED;
        auto predicted = snapshot(bodies,trial_end);
        McStats ccd_stats{};
        const int detected=sweep(bodies,start,predicted,candidates,work,ccd_stats);
        if (detected!=MW_OK) return detected;
        std::vector<McContact> projected;
        if (refresh_support(bodies,start,sides,config.witness_tolerance_m,projected,config.max_witnesses)!=MW_OK)
            return MW_BUDGET;
        std::vector<const McContact*> contacts,supported;
        double first_fraction = -1;
        bool unsided = false, support_load = false;
        const auto add_support=[&](const McContact& hit) {
            const auto gap=separation(bodies,predicted,hit);
            support_load=support_load || dot(gap,hit.normal)<-approach_threshold*span*1e-9;
            supported.push_back(&hit);
        };
        for (const auto& hit:projected) add_support(hit);
        for (uint64_t i=0; i<ccd_stats.required; ++i) {
                auto& hit = candidates[i];
                const auto* side=world.mobile_friction>=0 ? live_side(sides,bodies,start,hit,config.witness_tolerance_m) : nullptr;
                if (side) {
                    hit.normal=side->normal;
                    const auto id=patch_id(hit);
                    const auto duplicate=std::lower_bound(projected.begin(),projected.end(),id,
                        [](const auto& h,const auto& key) { return patch_id(h)<key; });
                    if (duplicate==projected.end() || patch_id(*duplicate)!=id) {
                        if (supported.size()>=config.max_witnesses) return MW_BUDGET;
                        add_support(hit);
                    }
                    continue;
                }
                if (first_fraction>=0 && span*(hit.fraction-first_fraction)>min_step_ns) {
                    if (sides.empty()) break;
                    continue;
                }
                const auto delta=separation(bodies,predicted,hit)-separation(bodies,start,hit);
                bool missing_side = false;
                if ((hit.flags&MC_INITIAL)!=0) {
                    const McContact* nearest = nullptr;
                    double best = std::numeric_limits<double>::infinity();
                    if (last_event.time==start.time) {
                        for (const auto& known : last_event.contacts) {
                            if (known.body_a!=hit.body_a || known.body_b!=hit.body_b ||
                                known.face_a!=hit.face_a || known.face_b!=hit.face_b) continue;
                            const double distance = length(known.position-hit.position);
                            if (distance<best) { best=distance; nearest=&known; }
                        }
                    }
                    if (nearest) hit.normal=nearest->normal;
                    else missing_side=true;
                }
                if (dot(delta,hit.normal) >= -approach_threshold*span*1e-9) continue;
                if (first_fraction < 0) first_fraction = hit.fraction;
                contacts.push_back(&hit);
                unsided = unsided || missing_side;
        }
        if (contacts.empty() && !support_load) {
            for (const auto* h:supported)
                if (known_planar_side(bodies,predicted,*h,h->normal,config.witness_tolerance_m))
                    sides.at(patch_id(*h)).last_seen=trial_end;
            pending.push_back(std::move(predicted));
            trial.release();
            trial_end = end;
            continue;
        }
        trial.restore();
        if (support_load) {
            Checkpoint event(bodies);
            MwSupportStats measured{};
            uint64_t shortened=0;
            std::vector<PatchId> activated;
            for (const auto* h:supported) activated.push_back(patch_id(*h));
            if (resolve(bodies,config,start,supported,stats,&predicted,world.mobile_friction,&measured)==MW_OK &&
                move_bodies(bodies,config,span)==MW_OK) {
                auto corrected=snapshot(bodies,trial_end);
                const bool residual_gap=std::any_of(supported.begin(),supported.end(),[&](const McContact* h) {
                    return dot(separation(bodies,corrected,*h),h->normal)<-config.witness_tolerance_m;
                });
                std::vector<const McContact*> impacts;
                const int verified=residual_gap ? MW_UNRESOLVED :
                    recheck_support(bodies,start,corrected,sides,config.witness_tolerance_m,candidates,work,impacts);
                if (verified==MW_BUDGET || verified==MW_INTERNAL) return verified;
                bool can_commit=verified==MW_OK;
                if (can_commit && !impacts.empty()) {
                    const double offset=span*std::clamp(impacts.front()->fraction,0.,1.);
                    const auto unknown=[](const McContact* h) { return (h->flags&MC_INITIAL)!=0; };
                    const bool certified=!std::any_of(impacts.begin(),impacts.end(),unknown);
                    if (offset<min_step_ns && certified) {
                        // The solver cannot integrate this interval. Verify the witness at its start.
                        if (stats.events==config.max_events) return MW_UNRESOLVED;
                        event.restore();
                        Checkpoint edge(bodies);
                        if (resolve(bodies,config,start,impacts,stats)==MW_OK) {
                            if (!record_impact(start,impacts)) return MW_BUDGET;
                            edge.release();
                            trial_end=end;
                            continue;
                        }
                        can_commit=false;
                    } else if (span-offset<=min_step_ns && certified) {
                        if (stats.events==config.max_events) return MW_UNRESOLVED;
                        can_commit=resolve(bodies,config,corrected,impacts,stats)==MW_OK;
                        if (can_commit && !record_impact(corrected,impacts)) return MW_BUDGET;
                    } else {
                        can_commit=false;
                        const auto candidate=static_cast<uint64_t>(std::ceil(offset));
                        if (candidate>=min_step_ns && span-candidate>=min_step_ns)
                            shortened=candidate;
                    }
                }
                if (can_commit) {
                    for (const auto& id:activated) sides.at(id).last_seen=trial_end;
                    support.intervals+=measured.intervals;
                    support.rows+=measured.rows;
                    support.normal_ns+=measured.normal_ns;
                    support.tangential_ns+=measured.tangential_ns;
                    pending.push_back(std::move(corrected));
                    event.release();
                    trial_end=end;
                    continue;
                }
            }
            const uint64_t half=shortened ? shortened : span/2;
            if (half<min_step_ns || end-start.time-half<min_step_ns) return MW_UNRESOLVED;
            trial_end=start.time+half;
            ++stats.splits;
            continue;
        }
        if (!contacts.empty() && stats.events==config.max_events) return MW_UNRESOLVED;
        bool resolved = false;
        if (!contacts.empty() && !unsided) {
            auto offset = static_cast<uint64_t>(std::floor(span*std::clamp(first_fraction,0.,1.)));
            if (offset<min_step_ns) offset = 0;
            else if (end-start.time-offset<min_step_ns) offset = end-start.time;
            Checkpoint event(bodies);
            if (move_bodies(bodies,config,offset)==MW_OK) {
                auto impact = snapshot(bodies,start.time+offset);
                if (resolve(bodies,config,impact,contacts,stats)==MW_OK) {
                    if (!record_impact(impact,contacts)) return MW_BUDGET;
                    if (offset) pending.push_back(std::move(impact));
                    event.release();
                    trial_end = end;
                    resolved = true;
                }
            }
        }
        if (!resolved) {
            const uint64_t half = span/2;
            if (half<min_step_ns || end-start.time-half<min_step_ns) return MW_UNRESOLVED;
            trial_end = start.time+half;
            ++stats.splits;
        }
    }
    stats.pieces = static_cast<uint32_t>(pending.size()-1);
    for (auto i=sides.begin();i!=sides.end();) {
        if (end-i->second.last_seen>support_memory_ns) i=sides.erase(i);
        else ++i;
    }
    world.history = std::move(pending);
    world.last_event = std::move(last_event);
    world.sides=std::move(sides);
    world.support=support;
    world.time = end;
    whole.release();
    return MW_OK;
}
}

uint32_t mw_abi_version(void) { return 1; }

int mw_create(const MwConfig* cfg,uint64_t epoch,MwWorld** output) {
    if (!output) return MW_BAD_ARGUMENT;
    *output = nullptr;
    if (!cfg || !finite(cfg->gravity) || !std::isfinite(cfg->static_friction) || cfg->static_friction<0 ||
        !(cfg->minimum_tet_ratio>=0 && cfg->minimum_tet_ratio<=1) || !(cfg->restitution>=0 && cfg->restitution<=1) ||
        !std::isfinite(cfg->witness_tolerance_m) || cfg->witness_tolerance_m<=0 || cfg->witness_tolerance_m>1 ||
        !std::isfinite(cfg->speed_tolerance_mps) || cfg->speed_tolerance_mps<0 ||
        !std::isfinite(cfg->impulse_limit_ns) || cfg->impulse_limit_ns<=0 ||
        !cfg->solver_iterations || cfg->solver_iterations>128 || !cfg->contact_iterations || cfg->contact_iterations>128 ||
        !cfg->max_trials || !cfg->max_events || !cfg->max_witnesses) return MW_BAD_ARGUMENT;
    try {
        *output = new MwWorld{*cfg,epoch,{},{},{},-1,{},{}};
        return MW_OK;
    } catch (...) { return MW_INTERNAL; }
}

int mw_create_with_support(const MwConfig* cfg,const MwContactPolicy* policy,uint64_t epoch,MwWorld** output) {
    if (!output) return MW_BAD_ARGUMENT;
    *output=nullptr;
    if (!policy || !std::isfinite(policy->friction) || policy->friction<0 || policy->friction>4) return MW_BAD_ARGUMENT;
    const int status=mw_create(cfg,epoch,output);
    if (status==MW_OK) (*output)->mobile_friction=policy->friction;
    return status;
}

int mw_copy_support_stats(const MwWorld* world,MwSupportStats* output) {
    if (!world || !output || world->history.empty()) return MW_BAD_ARGUMENT;
    *output=world->support;
    return MW_OK;
}

void mw_destroy(MwWorld* world) { delete world; }

int mw_add_body(MwWorld* world,uint64_t id,const SbModel* model) {
    if (!world || !world->history.empty() || world->bodies.count(id)) return MW_BAD_ARGUMENT;
    SbCore* core = nullptr;
    const int result = sb_create(model,&core);
    if (result!=SB_OK) return result==SB_BAD_ARGUMENT ? MW_BAD_ARGUMENT : MW_INTERNAL;
    MobileBody body;
    body.core.reset(core);
    body.frame_slot = world->bodies.size();
    try {
        world->bodies.emplace(id,std::move(body));
        return MW_OK;
    } catch (...) { return MW_INTERNAL; }
}

int mw_step(MwWorld* world,uint64_t begin,uint64_t end,MwStats* stats) {
    return mw_step_with_impulses(world,begin,end,nullptr,0,stats);
}

int mw_step_with_impulses(MwWorld* world,uint64_t begin,uint64_t end,
                          const MwNodeImpulse* impulses,uint32_t count,MwStats* stats) {
    if (!world || !stats || (count && !impulses) || world->bodies.empty() ||
        end<begin || end-begin<min_step_ns || end-begin>max_step_ns)
        return MW_BAD_ARGUMENT;
    if (begin!=world->time) return MW_STALE;
    try {
        MwStats attempt{};
        const int result = step(*world,end,impulses,count,attempt);
        *stats = attempt;
        return result;
    } catch (...) { return MW_INTERNAL; }
}

int mw_copy_nodes(const MwWorld* world,uint64_t id,SbNode* output,uint32_t count) {
    if (!world) return MW_BAD_ARGUMENT;
    const auto found = world->bodies.find(id);
    return found!=world->bodies.end() && sb_copy_nodes(found->second.core.get(),output,count)==SB_OK ?
        MW_OK : MW_BAD_ARGUMENT;
}

int mw_copy_beams(const MwWorld* world,uint64_t id,SbBeamState* output,uint32_t count) {
    if (!world) return MW_BAD_ARGUMENT;
    const auto found = world->bodies.find(id);
    return found!=world->bodies.end() && sb_copy_beams(found->second.core.get(),output,count)==SB_OK ?
        MW_OK : MW_BAD_ARGUMENT;
}

int mw_frame_time(const MwWorld* world,uint32_t index,uint64_t* time) {
    if (!world || !time || index>=world->history.size()) return MW_BAD_ARGUMENT;
    *time = world->history[index].time;
    return MW_OK;
}

int mw_copy_frame(const MwWorld* world,uint32_t index,uint64_t id,uint32_t surface,SbVec3* output,uint32_t count) {
    if (!world || index>=world->history.size() || surface>SB_COLLISION || (count && !output)) return MW_BAD_ARGUMENT;
    const auto found = world->bodies.find(id);
    if (found==world->bodies.end()) return MW_BAD_ARGUMENT;
    const auto& s = world->history[index].surfaces[found->second.frame_slot];
    const auto& points = surface==SB_VISUAL ? s.visual : s.collision;
    if (points.size()!=count) return MW_BAD_ARGUMENT;
    if (count) std::copy(points.begin(),points.end(),output);
    return MW_OK;
}
