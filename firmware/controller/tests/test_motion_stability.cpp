#include <cassert>
#include <cstdio>
#include <cmath>
#include "motion_inertial.hpp"
#include "motion_control.h"
static void yaw_q(double degrees,double q[4]) {
    q[0]=std::cos(degrees*MOTION_PI/360);q[1]=q[2]=0;q[3]=std::sin(degrees*MOTION_PI/360);
}
static void near(double actual,double expected,double tol=1e-5) { assert(std::fabs(actual-expected)<tol); }
int main() {
    double q[4]={1,0,0,0},g[3]={0,0,0},a[3]={0,0,9.80665},bias[3]={0,0,0};
    static MotionInertial n;
    // Body tipped by 90 degrees: gravity is still cancelled in world Z.
    double tilt[4]={std::sqrt(.5),0,std::sqrt(.5),0},side[3]={-9.80665,0,0};
    n.reset(tilt,bias,9.80665,side,g);
    for(int k=0;k<800;k++)n.update(side,g,bias,.00125);
    assert(n.valid&&n.window_ready);near(n.mean_az,0);near(n.ins.position[2],0);
    // Independent constant-acceleration result a=2, v=2t, z=t^2.
    a[2]=11.80665;n.reset(q,bias,9.80665,a,g);
    for(int k=0;k<799;k++)n.update(a,g,bias,.00125);
    assert(!n.window_ready);n.update(a,g,bias,.00125);
    assert(n.window_ready);near(n.mean_az,2);near(n.ins.velocity[2],2);near(n.ins.position[2],1);
    // Time-weighted window drops the old acceleration instead of a lifetime mean.
    a[2]=9.80665;
    for(int k=0;k<1000;k++)n.update(a,g,bias,k%2?.001:.0015);
    near(n.mean_az,0);assert(n.valid);
    n.update(a,g,bias,.02);assert(!n.valid&&!n.window_ready);
    n.update(a,g,bias,.00125);assert(!n.valid); // Requires explicit new start.
    n.reset(q,bias,9.80665,a,g);near(n.ins.position[2],0);near(n.ins.velocity[2],0);
    // Heading error must restore after a push even after angular velocity is zero.
    motion_config_t c=motion_defaults();c.controller_id=0;c.stabilize=true;
    motion_snapshot_t s;motion_begin(&s,&c,0,1);
    yaw_q(179,q);assert(motion_advance(&s,0,true,q,g));near(s.target_yaw_deg,179,1e-3);
    yaw_q(-179,q);assert(motion_advance(&s,20,true,q,g));near(s.yaw_error_deg,-2,1e-3);
    assert(s.correction_us[2]<0);near(s.correction_us[2],-1.6,1e-3);
    // Rate command advances target; release holds that target.
    s.config.yaw_rate_dps=10;motion_advance(&s,120,true,q,g);near(s.target_yaw_deg,180,1e-3);
    s.config.yaw_rate_dps=0;motion_advance(&s,220,true,q,g);near(s.target_yaw_deg,180,1e-3);
    float held=s.correction_us[2];motion_advance(&s,420,false,q,g);
    assert(!s.heading_valid);near(s.correction_us[2],held);
    yaw_q(60,q);motion_advance(&s,440,true,q,g);near(s.target_yaw_deg,60,1e-3);near(s.yaw_error_deg,0);
    motion_begin(&s,&c,500,2);yaw_q(-30,q);motion_advance(&s,500,true,q,g);near(s.target_yaw_deg,-30,1e-3);
    // Inertial feedback affects common amplitude only after a full valid window.
    s.config.inertial_assist=true;s.inertial_valid=true;s.mean_az=1;s.inertial_vz=.5;s.inertial_z=.2;
    motion_advance(&s,520,true,q,g);near(s.vertical_correction_us,0);
    s.inertial_window_ready=true;motion_advance(&s,540,true,q,g);near(s.vertical_correction_us,-16);
    s.mean_az=-1;s.inertial_vz=-.5;s.inertial_z=-.2;
    motion_advance(&s,560,true,q,g);near(s.vertical_correction_us,16);
    s.inertial_valid=false;motion_advance(&s,580,true,q,g);near(s.vertical_correction_us,0);
    // Symmetric nominal plant example: feedback reduces a finite vertical disturbance.
    // This is a synthetic sign/logic check, never an identified fin model.
    auto plant=[](bool enabled) {
        double z=0,v=0;
        for(int k=0;k<1000;k++) {
            const double disturbance=k<100?.1:0;
            const double u=enabled?-.5*z-1.2*v:0;
            const double acc=disturbance+u;
            z+=v*.01+.5*acc*.0001;v+=acc*.01;
        }
        return std::fabs(z);
    };
    assert(plant(true)<plant(false)*.1);
    puts("PASS gravity frame, 1s weighted window, analytic INS, gap latch, heading wrap/restore/rate/restart, vertical feedback gating; synthetic only");
}
