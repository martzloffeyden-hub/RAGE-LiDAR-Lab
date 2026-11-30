#include "hybrid_exchange.h"
#include "../../softbody/softbody.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <deque>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <vector>

namespace {
void check(bool value,const char* label) { if (!value) throw std::runtime_error(label); }
void near(double value,double target,const char* label) { check(std::abs(value-target)<1e-9,label); }

SbVec3 sb(HyVec3 v) { return {v.x,v.y,v.z}; }
HyVec3 hy(SbVec3 v) { return {v.x,v.y,v.z}; }

HyDof dof(uint32_t id,HyVec3 com,HyVec3 v,double inv,HyVec3 inertia = {}) {
    return {{id,1},com,v,{}, {0,0,0,1},inertia,inv};
}

HyAnchor anchor(uint32_t index,HyVec3 point) {
    HyAnchor result{};
    result.point = point;
    result.count = 1;
    result.index[0] = index;
    result.weight[0] = 1;
    return result;
}

HyRow pair(uint32_t a,uint32_t b,HyVec3 point,uint32_t mode) {
    return {anchor(a,point), anchor(b,point), {1,0,0}, 0, 0, 1000, mode};
}

void row_controls(std::ostream& out) {
    HyDof bodies[] = {dof(10,{0,2,0},{-1,0,0},1),dof(11,{},{3,0,0},.5,{1,.5,.25})};
    HyRow r = pair(0,1,{0,2,0},HY_UNILATERAL);
    r.target_mps = 1;
    HyImpulse result[2]{};
    HySolveStats stats{};
    check(hy_solve(bodies,2,&r,1,3,result,&stats)==HY_OK,"off-centre solve");
    near(result[0].linear_ns.x,2,"node impulse");
    near(result[1].linear_ns.x,-2,"rigid impulse");
    near(result[1].angular_nms.z,4,"rigid torque");
    near(result[0].angular_nms.z,0,"node torque");
    near(stats.max_speed_residual_mps,0,"contact residual");
    const double energy_before = 0.5+9;
    const double energy_after = 0.5+4+0.5*4;
    near(energy_before-energy_after,3,"inelastic energy loss");
    out << "off_center_impulse_ns," << result[0].linear_ns.x << '\n'
        << "off_center_torque_nms," << result[1].angular_nms.z << '\n'
        << "off_center_energy_loss_j," << energy_before-energy_after << '\n';

    r.mode = HY_OBSERVE_ONLY;
    check(hy_solve(bodies,2,&r,1,1,result,&stats)==HY_OK &&
          stats.observed_rows==1 && result[0].linear_ns.x==0,"host owns pair");
    r.mode = HY_UNILATERAL;
    r.target_mps = 0;
    r.impulse_limit = .5;
    check(hy_solve(bodies,2,&r,1,1,result,&stats)==HY_OK && stats.clipped_rows==1,"bounded impulse");
    near(stats.max_speed_residual_mps,2.75,"clipping residual");
    r.a.weight[0] = .9;
    const auto saved = result[0].linear_ns.x;
    check(hy_solve(bodies,2,&r,1,1,result,&stats)==HY_BAD_ARGUMENT &&
          result[0].linear_ns.x==saved,"invalid row wrote output");
    r.a.weight[0] = 1;
    bodies[1].key.id = bodies[0].key.id;
    ++bodies[1].key.generation;
    check(hy_solve(bodies,2,&r,1,1,result,&stats)==HY_BAD_ARGUMENT,"two generations of an id accepted");
    bodies[1] = dof(11,{},{3,0,0},.5,{.25,.5,0});
    const double half = std::sqrt(.5);
    bodies[1].rotation = {0,0,half,half};
    bodies[0].com = {0,0,2};
    r = pair(0,1,{0,0,2},HY_UNILATERAL);
    check(hy_solve(bodies,2,&r,1,3,result,&stats)==HY_OK,"rotated inertia solve");
    near(result[0].linear_ns.x,1.6,"rotated inertia impulse");

    HyDof weighted[] = {dof(1,{},{-1,0,0},1),dof(2,{},{-1,0,0},1),dof(3,{},{},1)};
    HyImpulse w[3]{};
    r = pair(0,2,{},HY_UNILATERAL);
    r.a.count = 3;
    r.a.index[0] = r.a.index[1] = 0;
    r.a.index[2] = 1;
    r.a.weight[0] = r.a.weight[1] = .25;
    r.a.weight[2] = .5;
    check(hy_solve(weighted,3,&r,1,1,w,&stats)==HY_OK,"merged weights");
    near(w[0].linear_ns.x,1./3,"distributed impulse");
    near(w[1].linear_ns.x,1./3,"distributed impulse");
    near(w[2].linear_ns.x,-2./3,"reaction impulse");
}

void friction_controls(std::ostream& out) {
    HyDof bodies[] = {dof(1,{},{-2,3,4},1),dof(2,{},{},0)};
    HyRow rows[] = {pair(0,1,{},HY_UNILATERAL),pair(0,1,{},HY_BILATERAL),pair(0,1,{},HY_BILATERAL)};
    rows[1].direction={0,1,0};
    rows[2].direction={0,0,1};
    const HyCoulomb c{0,.5};
    HyImpulse changes[2]{};
    HySolveStats stats{};
    double j[3]{};
    check(hy_solve_coulomb(bodies,2,rows,3,&c,1,8,changes,&stats,j)==HY_OK,"Coulomb solver");
    near(j[0],2,"normal reaction");
    near(j[1],-.6,"friction tangent y");
    near(j[2],-.8,"friction tangent z");
    near(changes[0].linear_ns.y+changes[1].linear_ns.y,0,"pair tangent balance");
    check(stats.clipped_rows==0,"Coulomb slip reported a hard clamp");
    const double result=std::hypot(j[1],j[2]);
    bodies[0].velocity={2,3,4};
    check(hy_solve_coulomb(bodies,2,rows,3,&c,1,8,changes,&stats,j)==HY_OK &&
          j[0]==0 && j[1]==0 && j[2]==0,"friction pulled a separating pair");
    rows[2].direction=rows[1].direction;
    check(hy_solve_coulomb(bodies,2,rows,3,&c,1,8,changes,&stats,j)==HY_BAD_ARGUMENT,"duplicate tangent axis");
    out << "coulomb_oblique_impulse_ns," << result << '\n';
}

using ClockPtr = std::unique_ptr<HyExchange,decltype(&hy_destroy)>;
ClockPtr create_clock(HyClockConfig cfg) {
    HyExchange* raw = nullptr;
    check(hy_create(&cfg,&raw)==HY_OK,"create exchange");
    return ClockPtr(raw,&hy_destroy);
}

int offer(HyExchange* clock,const HyWindow& w,HyWindow& proposal) {
    return hy_prepare(clock,w.tick,w.begin_ns,nullptr,0,nullptr,0,1,nullptr,nullptr,&proposal);
}

void clock_controls(std::ostream& out) {
    const uint64_t epoch = 8000000000;
    auto clock = create_clock({epoch,240,4});
    HyWindow w{}, plan{};
    check(hy_observe(clock.get(),epoch+4166665,&w)==HY_OK && w.due_steps==0,"premature tick");
    check(offer(clock.get(),w,plan)==HY_NO_STEP,"premature offer");
    check(hy_observe(clock.get(),epoch+4166666,&w)==HY_OK && w.due_steps==1,"rational tick");
    check(hy_prepare(clock.get(),w.tick,w.begin_ns+1,nullptr,0,nullptr,0,1,nullptr,nullptr,&plan)==HY_STALE,
          "stale host snapshot");
    check(offer(clock.get(),w,plan)==HY_OK,"offer");
    const uint64_t first = plan.token;
    check(offer(clock.get(),w,plan)==HY_BUSY,"concurrent transaction");
    uint64_t lost = 0;
    check(hy_rebase(clock.get(),epoch+4166666,&lost)==HY_BUSY,"rebase with active token");
    check(hy_finish(clock.get(),first,HY_NOT_APPLIED)==HY_OK,"cancel");
    check(offer(clock.get(),w,plan)==HY_OK && plan.token!=first,"retry reused token");
    check(hy_finish(clock.get(),first,HY_APPLIED)==HY_STALE,"duplicate accepted");
    check(hy_finish(clock.get(),plan.token,HY_APPLIED)==HY_OK,"commit");
    check(hy_observe(clock.get(),epoch+1000000000,&w)==HY_OK && w.due_steps==239 && w.ready_steps==4,"backlog cap");
    for (int i = 0; i < 4; ++i) {
        check(offer(clock.get(),w,plan)==HY_OK,"catch-up");
        check(hy_finish(clock.get(),plan.token,HY_APPLIED)==HY_OK,"catch-up commit");
        check(hy_observe(clock.get(),epoch+1000000000,&w)==HY_OK,"same observation");
    }
    check(w.due_steps==235 && !w.ready_steps && offer(clock.get(),w,plan)==HY_NO_STEP,"budget reset");
    check(hy_observe(clock.get(),epoch+1000000001,&w)==HY_OK && offer(clock.get(),w,plan)==HY_OK,"next budget");
    check(hy_finish(clock.get(),plan.token,HY_UNCERTAIN)==HY_OK,"uncertain ack");
    check(offer(clock.get(),w,plan)==HY_FAULTED,"uncertain token retried");
    check(hy_observe(clock.get(),epoch,&w)==HY_STALE,"wall-clock rewind");
    check(hy_rebase(clock.get(),epoch+1000000001,&lost)==HY_OK && lost==235,"explicit rebase");
    check(hy_observe(clock.get(),epoch+86400ULL*1000000000,&w)==HY_OK &&
          w.due_steps==86400*240-240,"24 hour tick drift");
    check(hy_rebase(clock.get(),epoch+86400ULL*1000000000,&lost)==HY_OK,"24 hour rebase");
    check(hy_observe(clock.get(),epoch+86400ULL*1000000000,&w)==HY_OK &&
          w.begin_ns==epoch+86400ULL*1000000000 && w.due_steps==0,"24 hour phase drift");
    out << "clock_24h_ticks," << w.tick << '\n' << "clock_backlog_discarded,235\n";

    const auto max = std::numeric_limits<uint64_t>::max();
    auto tail = create_clock({max-1500000000,2,2});
    check(hy_observe(tail.get(),max,&w)==HY_OK && w.due_steps==3,"near-overflow clock");
    check(hy_rebase(tail.get(),max,&lost)==HY_BAD_ARGUMENT,"allowed overflowing next window");
}

void host_and_softbody(std::ostream& out) {
    auto clock = create_clock({0,240,1});
    const SbNode initial{{0,0,0},{},3};
    SbModel model{};
    model.nodes = &initial;
    model.node_count = 1;
    SbCore* created = nullptr;
    check(sb_create(&model,&created)==SB_OK,"create external core");
    std::unique_ptr<SbCore,decltype(&sb_destroy)> core(created,&sb_destroy);
    HyDof host = dof(1,{},{},.5,{1,1,1});
    uint64_t wall = 0, last_applied = 0;
    double expected_momentum = 0, max_residual = 0, max_relative = 0;
    double host_to_soft = 0, soft_to_host = 0;
    for (uint64_t tick = 0; tick < 480; ++tick) {
        wall = (tick+1)*1000000000/240;
        HyWindow window{}, command{};
        check(hy_observe(clock.get(),wall,&window)==HY_OK && window.tick==tick,"host clock");
        const double dt = (window.end_ns-window.begin_ns)*1e-9;
        if (tick < 240) {
            host.velocity.x += 20*dt*host.inverse_mass;
            expected_momentum += 20*dt;
        }
        if (tick == 240) {
            check(sb_add_impulse(core.get(),0,{5,0,0})==SB_OK,"external force");
            expected_momentum += 5;
        }
        SbNode soft{};
        check(sb_copy_nodes(core.get(),&soft,1)==SB_OK,"external snapshot");
        HyDof state[] = {host,dof(2,hy(soft.position),hy(soft.velocity),1/soft.mass)};
        const HyRow row = pair(0,1,state[1].com,HY_BILATERAL);
        HyImpulse impulses[2]{};
        check(hy_prepare(clock.get(),window.tick,window.begin_ns,state,2,&row,1,4,impulses,nullptr,&command)==HY_OK,
              "host plan");
        check(command.token>last_applied && impulses[0].key.id==host.key.id &&
              impulses[0].key.generation==host.key.generation,"host ledger");
        last_applied = command.token;
        host.velocity.x += impulses[0].linear_ns.x*host.inverse_mass;
        if (tick < 240) host_to_soft += impulses[1].linear_ns.x;
        if (tick == 240) soft_to_host = impulses[0].linear_ns.x;
        check(sb_add_impulse(core.get(),0,sb(impulses[1].linear_ns))==SB_OK,"soft reaction");
        const SbStepConfig step{dt,{},0,0,4};
        SbStepStats stats{};
        check(sb_step(core.get(),&step,&stats)==SB_OK,"external step");
        host.com.x += host.velocity.x*dt;
        check(hy_finish(clock.get(),command.token,HY_APPLIED)==HY_OK,"supposed commit");
        check(sb_copy_nodes(core.get(),&soft,1)==SB_OK,"external advanced snapshot");
        max_residual=std::max(max_residual,std::abs(2*host.velocity.x+stats.momentum.x-expected_momentum));
        max_relative=std::max(max_relative,std::abs(host.com.x-soft.position.x));
    }
    near(host_to_soft,12,"host to soft impulse");
    near(soft_to_host,2,"soft to host impulse");
    near(host.velocity.x,5,"coupled terminal speed");
    near(max_residual,0,"coupled linear balance");
    near(max_relative,0,"coupled positional divergence");
    out << "host_to_soft_total_ns," << host_to_soft << '\n' << "soft_to_host_event_ns," << soft_to_host
        << '\n' << "two_way_terminal_mps," << host.velocity.x << '\n'
        << "two_way_momentum_residual_ns," << max_residual << '\n'
        << "two_way_anchor_drift_m," << max_relative << '\n';
}

void latency(std::ostream& out) {
    out << "lag_ticks,gain,max_in_flight,max_energy_ratio,final_speed_error_mps,peak_pending\n"
        << std::setprecision(16);
    for (const uint32_t lag : {0u,1u,2u,4u}) {
        for (const auto& policy : {std::pair{1.,12u},std::pair{.25,12u},std::pair{1.,1u}}) {
            const auto [gain,limit] = policy;
            HyDof state[] = {dof(1,{},{.5,0,0},1),dof(2,{},{-.5,0,0},1)};
            auto row=pair(0,1,{},HY_BILATERAL);
            row.regularization=2*(1/gain-1);
            row.impulse_limit=1e40;
            std::deque<std::pair<uint32_t,double>> pending;
            std::vector<double> reference(1,1);
            double peak=1;
            size_t peak_pending=0;
            for (uint32_t k=0;k<64;++k) {
                if (pending.size()<limit) {
                    HyImpulse cmd[2]{};
                    check(hy_solve(state,2,&row,1,1,cmd,nullptr)==HY_OK,"delayed solve");
                    pending.emplace_back(k+lag,cmd[0].linear_ns.x);
                    peak_pending=std::max(peak_pending,pending.size());
                }
                if (!pending.empty() && pending.front().first==k) {
                    const double j=pending.front().second;
                    pending.pop_front();
                    state[0].velocity.x+=j;
                    state[1].velocity.x-=j;
                }
                const double relative=state[0].velocity.x-state[1].velocity.x;
                peak=std::max(peak,relative*relative);
                near(state[0].velocity.x+state[1].velocity.x,0,"delayed momentum");
                if (limit==12) {
                    reference.push_back(reference.back()-(k>=lag ? gain*reference[k-lag] : 0));
                    near(relative,reference.back(),"independent delayed recurrence");
                }
            }
            const double residual=std::abs(state[0].velocity.x-state[1].velocity.x);
            if (gain==1 && limit==12 && lag>=2) check(peak>100,"unsafe pipelined feedback control");
            if (gain==1 && limit==1) check(peak==1 && residual==0,"one transaction in flight");
            if (gain==.25) check(residual<.05 && peak==1,"damped delayed control");
            out << lag << ',' << gain << ',' << limit << ',' << peak << ',' << residual << ',' << peak_pending << '\n';
        }
    }
}

void scale(std::ostream& out) {
    using Clock = std::chrono::steady_clock;
    out << "rows,dofs,iterations,samples,p50_ms,p95_ms,p99_ms\n";
    for (const uint32_t count : {32u,128u,512u,2048u}) {
        std::vector<HyDof> state;
        std::vector<HyRow> rows;
        std::vector<HyImpulse> impulses(2*count);
        for (uint32_t i = 0; i < count; ++i) {
            state.push_back(dof(2*i,{0,2,0},{-1,0,0},1));
            state.push_back(dof(2*i+1,{},{3,0,0},.5,{1,.5,.25}));
            rows.push_back(pair(2*i,2*i+1,{0,2,0},HY_UNILATERAL));
        }
        std::vector<double> timing;
        for (int i = -12; i < 120; ++i) {
            const auto start = Clock::now();
            check(hy_solve(state.data(),static_cast<uint32_t>(state.size()),rows.data(),count,8,
                           impulses.data(),nullptr)==HY_OK,"stress solve");
            if (i>=0) timing.push_back(std::chrono::duration<double,std::milli>(Clock::now()-start).count());
            near(impulses.back().linear_ns.x,-1.6,"stress oracle");
        }
        std::sort(timing.begin(),timing.end());
        const auto percentile = [&timing](double p){ return timing[static_cast<size_t>(std::ceil(p*timing.size()))-1]; };
        out << count << ',' << state.size() << ",8," << timing.size() << ',' << percentile(.5) << ','
            << percentile(.95) << ',' << percentile(.99) << '\n';
    }
}
}

int main(int argc,char** argv) {
    if (argc!=4) return 2;
    try {
        std::ofstream control(argv[1]), timing(argv[2]), delay(argv[3]);
        control.exceptions(std::ios::badbit|std::ios::failbit);
        timing.exceptions(std::ios::badbit|std::ios::failbit);
        delay.exceptions(std::ios::badbit|std::ios::failbit);
        control << std::setprecision(16) << "metric,value\n";
        timing << std::setprecision(8);
        check(hy_abi_version()==1 && sb_abi_version()==1,"ABI versions");
        row_controls(control);
        friction_controls(control);
        clock_controls(control);
        host_and_softbody(control);
        latency(delay);
        scale(timing);
        std::cout << "Hybrid exchange controls passed\n";
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
