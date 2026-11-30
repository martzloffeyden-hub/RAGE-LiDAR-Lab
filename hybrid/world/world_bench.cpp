#include "mobile_world.h"
#include "../coupling/hybrid_exchange.h"
#include "../geometry/geometry_exchange.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>

namespace {
void check(bool cond,const char* message) { if (!cond) throw std::runtime_error(message); }
void near(double actual,double expected,double tolerance,const char* label) {
    if (std::abs(actual-expected)<=tolerance) return;
    std::cerr << label << " expected=" << expected << " actual=" << actual << '\n';
    throw std::runtime_error(label);
}
void advanced(int result,const MwStats& s,const char* label) {
    if (result==MW_OK) return;
    std::cerr << label << " status=" << result << " trials=" << s.trials << " events=" << s.events
              << " splits=" << s.splits << " gap=" << s.maximum_witness_gap_m
              << " residual=" << s.maximum_speed_residual_mps << '\n';
    throw std::runtime_error(label);
}

using World = std::unique_ptr<MwWorld,decltype(&mw_destroy)>;
constexpr uint64_t ms = 1000000;
constexpr double p_tol = 2e-7,v_tol = 2e-6;

MwConfig config(double restitution=.5,uint32_t events=8) {
    return {{},0,0,restitution,5e-6,1e-6,10000,8,48,48,events,8192,{100000,100000,200000,100000,100000}};
}

World create(MwConfig cfg,uint64_t time=0,const MwContactPolicy* policy=nullptr) {
    MwWorld* w = nullptr;
    check((policy ? mw_create_with_support(&cfg,policy,time,&w) : mw_create(&cfg,time,&w))==MW_OK,"create world");
    return World(w,&mw_destroy);
}

void horizontal_plate(World& w,uint64_t id,double z,double radius,double mass,double vz) {
    const SbNode nodes[]={{{-radius,-radius,z},{0,0,vz},mass},{{radius,-radius,z},{0,0,vz},mass},
                          {{0,2*radius,z},{0,0,vz},mass}};
    SbBinding bindings[3]{};
    for (uint32_t i=0;i<3;++i) { bindings[i].node[0]=i; bindings[i].weight[0]=1; }
    const SbFace face{{0,1,2}};
    SbModel model{};
    model.nodes=nodes;
    model.node_count=3;
    model.visual=model.collision={bindings,3,&face,1};
    check(mw_add_body(w.get(),id,&model)==MW_OK,"register horizontal plate");
}

void plate(World& w,uint64_t id,double x,double speed,double mass,double y=0,
           bool distort=false,double stiffness=0) {
    SbNode nodes[] = {{{x,y-1,-1},{speed,0,0},mass},{{x,y+1,-1},{speed,0,0},mass},
                      {{x,y,1},{speed,0,0},mass}};
    SbBinding bindings[3]{};
    for (uint32_t i=0; i<3; ++i) { bindings[i].node[0]=i; bindings[i].weight[0]=1; }
    if (distort) nodes[0].velocity.x += 2;
    const SbFace face{{0,1,2}};
    const SbBeam beams[] = {{0,1,stiffness,2,0,0,0},{1,2,stiffness,2,0,0,0},{0,2,stiffness,2,0,0,0}};
    SbModel model{};
    model.nodes = nodes;
    model.node_count = 3;
    if (stiffness>0) {
        model.beams = beams;
        model.beam_count = 3;
    }
    model.collision = {bindings,3,&face,1};
    model.visual = model.collision;
    check(mw_add_body(w.get(),id,&model)==MW_OK,"register plate");
}

std::array<SbNode,3> nodes(const World& w,uint64_t id) {
    std::array<SbNode,3> out{};
    check(mw_copy_nodes(w.get(),id,out.data(),3)==MW_OK,"copy body");
    return out;
}

std::vector<LvVec3> vertices(const World& w,uint32_t frame,uint64_t id,uint32_t layer) {
    SbVec3 points[3]{};
    check(mw_copy_frame(w.get(),frame,id,layer,points,3)==MW_OK,"copy surface frame");
    std::vector<LvVec3> out;
    for (const auto& p : points) out.push_back({p.x,p.y,p.z});
    return out;
}

uint64_t frame_time(const World& w,uint32_t i) {
    uint64_t value=0;
    check(mw_frame_time(w.get(),i,&value)==MW_OK,"copy frame time");
    return value;
}

void expect_plate(const World& w,uint64_t id,double x,double speed) {
    for (const auto& node : nodes(w,id)) {
        near(node.position.x,x,p_tol,"plate position");
        near(node.velocity.x,speed,v_tol,"plate speed");
    }
}

struct Scene {
    GeometryExchange exchange;
    std::shared_ptr<const GeometryCatalog> catalog;
    std::array<LvInstance,4> instances{};

    explicit Scene(const World& w) {
        std::vector<GeometryMesh> meshes;
        for (uint32_t i=0; i<4; ++i) {
            const uint32_t body = 61+i/2;
            const auto layer = static_cast<GeometryLayer>(i%2);
            meshes.push_back({layer,true,vertices(w,0,body,i%2),{{0,1,2,body,.8f,0}}});
            const LvPose identity{{0,0,0},{0,0,0,1}};
            instances[i] = {body,i,identity,identity};
        }
        catalog = std::make_shared<const GeometryCatalog>(std::move(meshes));
    }

    double trace(const World& w,uint32_t a,uint32_t b,uint64_t time) {
        std::array<std::vector<LvVec3>,4> from,to;
        std::array<GeometryMotion,4> motion;
        for (uint32_t i=0; i<4; ++i) {
            from[i] = vertices(w,a,61+i/2,i%2); to[i] = vertices(w,b,61+i/2,i%2);
            motion[i] = {i,from[i],to[i]};
        }
        check(exchange.publish(catalog,{frame_time(w,a),frame_time(w,b),instances,motion})==LV_OK,"geometry publish");
        const auto view=exchange.read();
        const LvRay ray{time,{-1,0,0},{1,0,0}};
        const LvOptics optics{.02,10,0};
        LvResult render{}, collision{};
        const auto input=std::span(&ray,1);
        check(view.trace(GeometryLayer::optical,input,optics,std::span(&render,1))==LV_OK,"optical trace");
        check(view.trace(GeometryLayer::collision,input,optics,std::span(&collision,1))==LV_OK,"collision trace");
        check(render.flags==0 && render.echo_count==1 &&
              render.echoes[0].instance_id==61 && collision.flags==0 && collision.echo_count==1 &&
              collision.echoes[0].instance_id==61,"provenance");
        near(render.echoes[0].distance_m,collision.echoes[0].distance_m,1e-10,"layer alignment");
        return render.echoes[0].distance_m;
    }
};

void two_mobile(std::ostream& out) {
    auto w=create(config());
    plate(w,62,.12,-4,2);
    plate(w,61,0,8,1);
    MwStats stats{};
    const int result=mw_step(w.get(),0,20*ms,&stats);
    advanced(result,stats,"two mobile plates");
    check(stats.events==1 && stats.pieces==2,"expected a single impact boundary");
    expect_plate(w,61,.04,-4);
    expect_plate(w,62,.10,2);
    near(static_cast<double>(frame_time(w,1)),static_cast<double>(10*ms),1.001,"TOI ns");
    near(stats.normal_impulse_ns,36,3e-6,"closed form impulse");

    Scene sliced(w),coarse(w);
    const double pre=sliced.trace(w,0,1,5*ms);
    const double post=sliced.trace(w,1,2,15*ms);
    const double coarse_post=coarse.trace(w,0,2,15*ms);
    near(pre,1.04,p_tol,"pre-hit LiDAR");
    near(post,1.06,p_tol,"post-hit LiDAR");
    near(post-coarse_post,.03,p_tol,"interpolation around contact");
    out << "two_body_toi_ns," << frame_time(w,1) << '\n'
        << "two_body_activity_ns," << stats.normal_impulse_ns << '\n'
        << "two_body_speed_a_mps," << nodes(w,61)[0].velocity.x << '\n'
        << "two_body_speed_b_mps," << nodes(w,62)[0].velocity.x << '\n'
        << "two_body_witness_gap_m," << stats.maximum_witness_gap_m << '\n'
        << "sensor_coarse_error_m," << post-coarse_post << '\n';
}

void simultaneous_and_boundary(std::ostream& out) {
    for (const uint64_t first : {10*ms,15*ms}) {
        auto w=create(config());
        plate(w,4,0,10,1);
        plate(w,3,.10,0,1);
        plate(w,8,.20,-10,1);
        MwStats s{};
        const int initial=mw_step(w.get(),0,first,&s);
        advanced(initial,s,"simultaneous island");
        check(s.events==1,"simultaneous contacts split");
        const double residual=s.maximum_speed_residual_mps;
        if (first<15*ms) {
            const int next=mw_step(w.get(),first,15*ms,&s);
            advanced(next,s,"boundary separation");
            check(s.events==0,"duplicate impact at window boundary");
        }
        expect_plate(w,4,.075,-5);
        expect_plate(w,3,.100,0);
        expect_plate(w,8,.125,5);
        double momentum=0;
        for (const uint64_t id : {3,4,8})
            for (const auto& n : nodes(w,id)) momentum+=n.mass*n.velocity.x;
        near(momentum,0,1e-8,"three-body momentum");
        if (first==15*ms)
            out << "three_body_momentum_residual_ns," << std::abs(momentum) << '\n'
                << "three_body_speed_residual_mps," << residual << '\n';
    }
}

void rollback(std::ostream& out) {
    auto w=create(config(1,1));
    plate(w,1,0,10,1);
    plate(w,2,.1,0,1);
    plate(w,3,.2,0,1);
    MwStats s{};
    const int early=mw_step(w.get(),0,2*ms,&s);
    advanced(early,s,"initial clear step");
    check(mw_step(w.get(),2*ms,27*ms,&s)==MW_UNRESOLVED && s.events==1,"event cap");
    expect_plate(w,1,.02,10);
    expect_plate(w,2,.1,0);
    expect_plate(w,3,.2,0);
    check(frame_time(w,1)==2*ms,"failure overwrote history");
    check(mw_step(w.get(),3*ms,27*ms,&s)==MW_STALE,"accepted a stale time");
    const int a=mw_step(w.get(),2*ms,15*ms,&s);
    advanced(a,s,"first retry segment");
    const int b=mw_step(w.get(),15*ms,27*ms,&s);
    advanced(b,s,"second retry segment");
    expect_plate(w,1,.10,0);
    expect_plate(w,2,.20,0);
    expect_plate(w,3,.27,10);
    out << "event_cap_rollback_and_retry,1\n";

    auto unsided=create(config());
    plate(unsided,1,0,2,1);
    plate(unsided,2,0,0,1);
    check(mw_step(unsided.get(),0,5*ms,&s)==MW_UNRESOLVED,"unknown initial overlap accepted");
    expect_plate(unsided,1,0,2);
    out << "unknown_initial_overlap_refused,1\n";

    auto limited=config();
    limited.ccd_budget.face_pairs=1;
    auto capped=create(limited);
    for (const uint64_t id : {1,3,5}) {
        plate(capped,id,0,8,1,4*id);
        plate(capped,id+1,.12,-4,2,4*id);
    }
    check(mw_step(capped.get(),0,20*ms,&s)==MW_BUDGET && s.trials==1 && s.events==0,"CCD cap did not bound the pass");
    expect_plate(capped,1,0,8);
    expect_plate(capped,2,.12,-4);
    out << "ccd_cap_preserved_world,1\n";

    const SbVec3 start[]={{0,-1,-1},{0,1,-1},{0,0,1}};
    const SbVec3 finish[]={{.2,-1,-1},{.2,1,-1},{.2,0,1}};
    const SbVec3 wall[]={{.1,-1,-1},{.1,1,-1},{.1,0,1}};
    const SbFace face{{0,1,2}};
    const McBodySweep sweeps[]={{1,start,finish,&face,3,1},{2,wall,wall,&face,3,1}};
    McContact sample{};
    sample.body_a=999;
    McStats detected{};
    McBudget budget{10,10,10,10,10};
    check(mc_detect_events_limited(sweeps,2,&sample,1,&detected,&budget)==MC_BUDGET &&
          detected.required==2 && sample.body_a==999 && budget.face_pairs==9,"witness cap is atomic");
    out << "ccd_cap_exact_lower_bound," << detected.required << '\n';
}

void deformed(std::ostream& out) {
    auto w=create(config(.25,20));
    plate(w,1,0,5,1,0,true,15000);
    plate(w,2,.095,-4,2,0,false,10000);
    MwStats stats{};
    const int result=mw_step(w.get(),0,13*ms,&stats);
    advanced(result,stats,"deformed beam plates");
    const auto a=nodes(w,1), b=nodes(w,2);
    double momentum=0;
    for (const auto& n : a) momentum+=n.mass*n.velocity.x;
    for (const auto& n : b) momentum+=n.mass*n.velocity.x;
    near(momentum,-7,2e-7,"deformable momentum");
    check(stats.events>1 && stats.pieces>1 && std::abs(a[0].position.x-a[1].position.x)>.001,
          "expected a deforming manifold");
    out << "deformable_events," << stats.events << '\n'
        << "deformable_splits," << stats.splits << '\n'
        << "deformable_retiming_max_gap_m," << stats.maximum_witness_gap_m << '\n'
        << "deformable_momentum_residual_ns," << std::abs(momentum+7) << '\n'
        << "deformable_x_range_m," << std::abs(a[0].position.x-a[1].position.x) << '\n';
}

void forced_interval(std::ostream& out) {
    auto w=create(config());
    plate(w,61,0,8,1);
    plate(w,62,.12,-4,2);
    HyDof bodies[4]{};
    const auto moving=nodes(w,61);
    for (uint32_t i=0;i<4;++i) {
        auto& b=bodies[i];
        b.key={i+1,1};
        b.rotation.w=1;
        if (i<3) {
            const auto& n=moving[i];
            b.com={n.position.x,n.position.y,n.position.z};
            b.velocity.x=n.velocity.x;
            b.inverse_mass=1/n.mass;
        } else b.inverse_mass=1./3;
    }
    HyRow mount{};
    mount.mode=HY_BILATERAL;
    mount.direction={1,0,0};
    mount.impulse_limit=500;
    mount.a.count=3;
    for (uint32_t i=0;i<3;++i) {
        mount.a.index[i]=i;
        mount.a.weight[i]=1./3;
    }
    mount.b.count=1;
    mount.b.index[0]=3;
    mount.b.weight[0]=1;
    const HyClockConfig cfg{0,50,1};
    HyExchange* opened=nullptr;
    check(hy_create(&cfg,&opened)==HY_OK,"create host exchange");
    const std::unique_ptr<HyExchange,decltype(&hy_destroy)> exchange(opened,&hy_destroy);
    HyWindow t{}, offer{};
    check(hy_observe(exchange.get(),20*ms,&t)==HY_OK,"host window");
    HyImpulse adjustments[4]{};
    check(hy_prepare(exchange.get(),t.tick,t.begin_ns,bodies,4,&mount,1,8,adjustments,nullptr,&offer)==HY_OK,
          "host-to-world offer");
    MwNodeImpulse commands[3]{};
    for (uint32_t i=0;i<3;++i) {
        const auto& j=adjustments[i].linear_ns;
        commands[i]={61,i,{j.x,j.y,j.z}};
    }
    MwStats stats{};
    commands[2].body_id=999;
    check(mw_step_with_impulses(w.get(),t.begin_ns,t.end_ns,commands,3,&stats)==MW_BAD_ARGUMENT,"invalid host batch accepted");
    expect_plate(w,61,0,8);
    commands[2].body_id=61;
    const int result=mw_step_with_impulses(w.get(),t.begin_ns,t.end_ns,commands,3,&stats);
    advanced(result,stats,"valid host batch");
    near(adjustments[3].linear_ns.x,12,1e-9,"mock restitution to host");
    near(bodies[3].inverse_mass*adjustments[3].linear_ns.x,4,1e-9,"mock change of speed");
    expect_plate(w,61,.04,-4);
    expect_plate(w,62,.06,0);
    near(static_cast<double>(frame_time(w,1)),static_cast<double>(15*ms),1.001,"host shifted TOI");
    Scene sensor(w);
    near(sensor.trace(w,0,1,10*ms),1.04,p_tol,"host-coupled pre-hit echo");
    const double post_hit=sensor.trace(w,1,2,18*ms);
    near(post_hit,1.048,p_tol,"host-coupled post-hit echo");
    check(hy_finish(exchange.get(),offer.token,HY_APPLIED)==HY_OK,"acknowledge both authorities");
    out << "host_mobile_batch_rollback_and_retry,1\n" << "host_mobile_reaction_ns," << adjustments[3].linear_ns.x << '\n'
        << "host_mobile_toi_ns," << frame_time(w,1) << '\n'
        << "host_mobile_post_hit_echo_m," << post_hit << '\n';
}

void persistent_support(std::ostream& out) {
    auto cfg=config(0,16);
    cfg.gravity={0,0,-9.81};
    cfg.witness_tolerance_m=2e-5;
    cfg.contact_iterations=96;
    const MwContactPolicy policy{.35};
    constexpr uint64_t h=4*ms;
    constexpr double dt=h*1e-9;
    MwStats s{};
    auto old=create(cfg);
    horizontal_plate(old,131,0,20,0,0);
    horizontal_plate(old,130,.003,1,1,-1);
    uint32_t old_progress=0;
    int old_status=MW_OK;
    double old_gap=0;
    for (;old_progress<20;++old_progress) {
        old_status=mw_step(old.get(),old_progress*h,(old_progress+1)*h,&s);
        if (old_status!=MW_OK) break;
        old_gap=std::max(old_gap,std::abs(nodes(old,130)[0].position.z));
    }
    out << "impact_only_control_progress_steps," << old_progress << '\n'
        << "impact_only_control_status," << old_status << '\n'
        << "impact_only_control_max_gap_m," << old_gap << '\n';

    auto resting=create(cfg,0,&policy);
    horizontal_plate(resting,131,0,20,0,0);
    horizontal_plate(resting,130,.003,1,1,-1);
    double loaded=0, drag=0, gap=0, slide=0, expected_speed=.9, expected_slide=0;
    uint64_t time=0;
    uint32_t max_trials=0;
    for (uint32_t k=0;k<=260;++k) {
        const MwNodeImpulse kick[]={{130,0,{.72,.54,0}},{130,1,{.72,.54,0}},{130,2,{.72,.54,0}}};
        const int result=k==11 ? mw_step_with_impulses(resting.get(),time,time+h,kick,3,&s) :
            mw_step(resting.get(),time,time+h,&s);
        advanced(result,s,"persistent plate");
        time+=h;
        max_trials=std::max(max_trials,s.trials);
        MwSupportStats support{};
        check(mw_copy_support_stats(resting.get(),&support)==MW_OK,"support stats");
        if (k<11) continue;
        loaded+=support.normal_ns;
        drag+=support.tangential_ns;
        expected_speed=std::max(0.,expected_speed-policy.friction*9.81*dt);
        expected_slide+=expected_speed*dt;
        for (const auto& n:nodes(resting,130)) {
            gap=std::max(gap,std::abs(n.position.z));
            near(std::hypot(n.velocity.x,n.velocity.y),expected_speed,3e-5,"Coulomb sliding speed");
        }
    }
    slide=std::hypot(nodes(resting,130)[0].position.x+1,nodes(resting,130)[0].position.y+1);
    near(slide,expected_slide,3e-5,"discrete stopping distance");
    near(loaded,3*9.81,5e-4,"one second normal load");
    near(drag,2.7,1e-4,"contact stopped oblique momentum");
    check(gap<cfg.witness_tolerance_m,"support penetration");

    MwSupportStats before{}, retained{};
    check(mw_copy_support_stats(resting.get(),&before)==MW_OK,"last committed support");
    const MwNodeImpulse invalid[]={{130,0,{0,0,.6}},{130,99,{0,0,.6}}};
    check(mw_step_with_impulses(resting.get(),time,time+h,invalid,2,&s)==MW_BAD_ARGUMENT,"invalid support batch");
    check(mw_copy_support_stats(resting.get(),&retained)==MW_OK &&
          retained.normal_ns==before.normal_ns && retained.intervals==before.intervals &&
          retained.rows==before.rows,"failed batch replaced support stats");
    near(nodes(resting,130)[0].velocity.z,0,1e-8,"failed support batch escaped");

    const MwNodeImpulse release[]={{130,0,{0,0,.6}},{130,1,{0,0,.6}},{130,2,{0,0,.6}}};
    const int moved=mw_step_with_impulses(resting.get(),time,time+h,release,3,&s);
    advanced(moved,s,"separating plate");
    MwSupportStats after{};
    check(mw_copy_support_stats(resting.get(),&after)==MW_OK && after.normal_ns==0 && s.events==0,
          "cached side caught a release");
    near(nodes(resting,130)[0].velocity.z,.6-9.81*dt,1e-7,"unconstrained separation");

    out << "support_normal_one_second_ns," << loaded << '\n'
        << "support_slide_oblique_friction_ns," << drag << '\n'
        << "support_stopping_distance_m," << slide << '\n'
        << "support_max_gap_m," << gap << '\n'
        << "support_max_trials," << max_trials << '\n'
        << "support_failed_batch_preserved_state,1\n"
        << "support_release_preserved,1\n";
}

void supported_impact(std::ostream& out) {
    auto cfg=config(0,24);
    cfg.gravity={0,0,-9.81};
    cfg.witness_tolerance_m=2e-5;
    cfg.contact_iterations=120;
    const MwContactPolicy policy{0};
    auto w=create(cfg,0,&policy);
    horizontal_plate(w,10,0,20,0,0);
    SbNode nodeset[6]{};
    SbBinding bindings[6]{};
    for (uint32_t i=0;i<6;++i) {
        const double z=.003+.2*(i/3);
        const SbVec3 triangle[]={{-2,-2,z},{2,-2,z},{0,4,z}};
        nodeset[i]={triangle[i%3],{0,0,-1},.5};
        bindings[i].node[0]=i;
        bindings[i].weight[0]=1;
    }
    const SbFace faces[]={{{0,1,2}},{{3,4,5}}};
    const SbBeam beams[]={{0,3,200000,400,0,0,0},{1,4,200000,400,0,0,0},{2,5,200000,400,0,0,0}};
    SbModel model{};
    model.nodes=nodeset;
    model.node_count=6;
    model.beams=beams;
    model.beam_count=3;
    model.visual=model.collision={bindings,6,faces,2};
    check(mw_add_body(w.get(),11,&model)==MW_OK,"register two-height soft cage");
    horizontal_plate(w,12,.228,1,.5,-.5);

    uint32_t hit=0, reacted=0;
    double gap=0;
    for (uint32_t k=0;k<100;++k) {
        MwStats stats{};
        constexpr uint64_t h=2*ms;
        const int result=mw_step(w.get(),k*h,(k+1)*h,&stats);
        if (result!=MW_OK) {
            SbNode lower[6]{};
            check(mw_copy_nodes(w.get(),11,lower,6)==MW_OK,"inspect rejected cage state");
            const auto upper=nodes(w,12)[0];
            std::cerr << "at " << k << " settled floor " << lower[0].position.z << " cage top " << lower[3].position.z
                      << " upper " << upper.position.z << " velocities " << lower[0].velocity.z << ','
                      << lower[3].velocity.z << ',' << upper.velocity.z << '\n';
        }
        advanced(result,stats,"mobile-on-supported cage");
        MwSupportStats support{};
        check(mw_copy_support_stats(w.get(),&support)==MW_OK,"stack support stats");
        if (k>4 && stats.events>0) hit+=stats.events;
        if (k>4 && stats.events>0 && support.intervals>0) ++reacted;
        SbNode pins[6]{};
        check(mw_copy_nodes(w.get(),11,pins,6)==MW_OK,"read loaded soft cage");
        const auto top=nodes(w,12);
        gap=std::max({gap,-pins[0].position.z,pins[3].position.z-top[0].position.z});
        if (k==99) {
            near(top[0].velocity.z,0,1e-3,"stack at rest");
            check(pins[3].position.z<.2,"loaded cage did not compress");
        }
    }
    out << "supported_cage_secondary_events," << hit << '\n'
        << "supported_cage_impact_and_support_windows," << reacted << '\n'
        << "supported_cage_peak_overlap_m," << gap << '\n';
    check(hit>0 && reacted>0 && gap<cfg.witness_tolerance_m,"loaded cage did not admit a second body");
}

void performance(std::ostream& out) {
    using Clock = std::chrono::steady_clock;
    out << "bodies,simultaneous_pairs,samples,p50_ms,p95_ms,p99_ms\n";
    for (const uint32_t pair_count : {1u,8u,32u,128u}) {
        std::vector<double> values;
        for (int sample=-3; sample<60; ++sample) {
            auto w=create(config());
            for (uint32_t i=0; i<pair_count; ++i) {
                plate(w,i*2,0,8,1,4*i);
                plate(w,i*2+1,.12,-4,2,4*i);
            }
            MwStats s{};
            const auto start=Clock::now();
            const int result=mw_step(w.get(),0,20*ms,&s);
            const auto elapsed=std::chrono::duration<double,std::milli>(Clock::now()-start).count();
            advanced(result,s,"world capacity");
            check(s.events==1 && s.pieces==2,"capacity lost impact");
            near(s.normal_impulse_ns,36*pair_count,1e-5,"capacity impulse");
            if (sample>=0) values.push_back(elapsed);
        }
        std::sort(values.begin(),values.end());
        const auto percentile=[&values](double p){ return values[static_cast<size_t>(std::ceil(p*values.size()))-1]; };
        out << 2*pair_count << ',' << pair_count << ',' << values.size() << ','
            << percentile(.5) << ',' << percentile(.95) << ',' << percentile(.99) << '\n';
    }
}

void stack_performance(std::ostream& out) {
    using Clock = std::chrono::steady_clock;
    out << "bodies,samples,scheduled_shots,shots_with_returns,p95_physics_ms,p95_publication_ms,p95_rays_ms,p95_total_ms\n";
    for (const uint32_t count : {16u,64u,256u}) {
        GeometryExchange exchange;
        std::vector<GeometryMesh> meshes(2*count);
        std::vector<LvInstance> instances(2*count);
        const LvPose identity{{0,0,0},{0,0,0,1}};
        const LvPose sensor{{-2,0,0},{0,0,0,1}};
        for (uint32_t i=0;i<2*count;++i) {
            const uint32_t id=i/2;
            const double x=(id%2)*.12,y=(id/2)*4.;
            meshes[i]={static_cast<GeometryLayer>(i%2),true,
                       {{x,y-1,-1},{x,y+1,-1},{x,y,1}},{{0,1,2,id,.8f,0}}};
            instances[i]={id,i,identity,identity};
        }
        const auto catalog=std::make_shared<const GeometryCatalog>(std::move(meshes));
        std::array<std::vector<double>,4> samples;
        std::vector<std::vector<LvVec3>> first(2*count),last(2*count);
        std::vector<GeometryMotion> motion(2*count);
        std::vector<LvShot> shots;
        std::vector<LvRay> rays;
        std::vector<LvResult> echoes;
        uint64_t shot_total=0, hit_total=0;
        for (uint64_t run=0;run<44;++run) {
            const uint64_t begin=run*20*ms,end=begin+20*ms;
            auto world=create(config(),begin);
            for (uint32_t id=0;id<count;++id)
                plate(world,id,(id%2)*.12,id%2 ? -4 : 8,id%2 ? 2 : 1,(id/2)*4.);
            const auto span_ms=[](Clock::time_point start) {
                return std::chrono::duration<double,std::milli>(Clock::now()-start).count();
            };
            MwStats stats{};
            const auto all=Clock::now();
            const int result=mw_step(world.get(),begin,end,&stats);
            const double physics=span_ms(all);
            advanced(result,stats,"combined physics");
            check(stats.pieces==2,"combined impact count");
            double geometry=0,scanning=0;
            uint64_t count_shots=0, hits=0;
            for (uint32_t frame=0;frame<stats.pieces;++frame) {
                const auto stamp=Clock::now();
                for (uint32_t i=0;i<2*count;++i) {
                    first[i]=vertices(world,frame,i/2,i%2);
                    last[i]=vertices(world,frame+1,i/2,i%2);
                    motion[i]={i,first[i],last[i]};
                }
                const uint64_t a=frame_time(world,frame),b=frame_time(world,frame+1);
                check(exchange.publish(catalog,{a,b,instances,motion})==LV_OK,"combined geometry publish");
                geometry+=span_ms(stamp);
                const auto ray_start=Clock::now();
                uint64_t n=0;
                check(lv_vlp16_schedule(a,b,nullptr,0,&n)==LV_OK && n>0 && n<12000,"combined schedule size");
                shots.resize(n);
                rays.resize(n);
                echoes.resize(n);
                const auto ray_count=static_cast<uint32_t>(n);
                check(lv_vlp16_schedule(a,b,shots.data(),ray_count,&n)==LV_OK &&
                      lv_sensor_rays(shots.data(),ray_count,a,b,&sensor,&sensor,rays.data())==LV_OK,"combined rays");
                const LvOptics optics{.02,60,0};
                const auto view=exchange.read();
                check(view.trace(GeometryLayer::optical,rays,optics,echoes)==LV_OK,"combined scan");
                const LvRay probe{a+(b-a)/2,{-2,0,0},{1,0,0}};
                LvResult hit{};
                check(view.trace(GeometryLayer::collision,std::span(&probe,1),optics,std::span(&hit,1))==LV_OK &&
                      hit.flags==0 && hit.echo_count==1 && hit.echoes[0].instance_id==0,"combined collision sample");
                near(hit.echoes[0].distance_m,frame==0 ? 2.04 : 2.06,p_tol,"combined collision distance");
                scanning+=span_ms(ray_start);
                count_shots+=n;
                for (const auto& echo:echoes) {
                    check(!(echo.flags&(LV_RESULT_BAD_RAY|LV_RESULT_OUTSIDE_SNAPSHOT)),"invalid combined ray time");
                    if (echo.echo_count) ++hits;
                }
            }
            const double total=span_ms(all);
            uint64_t expected_shots=0;
            check(lv_vlp16_schedule(begin,end,nullptr,0,&expected_shots)==LV_OK && expected_shots==count_shots,
                  "split scanner cadence");
            if (run<4) continue;
            const double values[]={physics,geometry,scanning,total};
            for (uint32_t i=0;i<4;++i) samples[i].push_back(values[i]);
            shot_total+=count_shots;
            hit_total+=hits;
        }
        check(hit_total>0,"scanner never returned geometry over full turns");
        out << count << ',' << samples[0].size() << ',' << shot_total << ',' << hit_total;
        for (auto& column:samples) {
            std::sort(column.begin(),column.end());
            out << ',' << column[static_cast<size_t>(std::ceil(.95*column.size()))-1];
        }
        out << '\n';
    }
}
}

int main(int argc,char** argv) {
    if (argc!=4) return 2;
    try {
        std::ofstream evidence(argv[1]),capacity(argv[2]),stack(argv[3]);
        evidence.exceptions(std::ios::badbit|std::ios::failbit);
        capacity.exceptions(std::ios::badbit|std::ios::failbit);
        stack.exceptions(std::ios::badbit|std::ios::failbit);
        evidence << std::setprecision(16) << "metric,value\n";
        capacity << std::setprecision(8);
        check(mw_abi_version()==1,"world ABI version");
        two_mobile(evidence);
        simultaneous_and_boundary(evidence);
        rollback(evidence);
        deformed(evidence);
        forced_interval(evidence);
        persistent_support(evidence);
        supported_impact(evidence);
        performance(capacity);
        stack_performance(stack);
        std::cout << "Mobile SoftBody world and LiDAR checks passed\n";
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
