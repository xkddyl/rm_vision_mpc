#!/usr/bin/env python3
"""Compare shared production geometry with the actual frozen pre-refactor source."""
import argparse
from pathlib import Path
import subprocess
import tempfile

ROOT=Path(__file__).resolve().parents[1]


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--baseline',default='d7207d690841c6ab93cb7fb8d75db99b92d0168a')
    args=parser.parse_args()
    old=subprocess.check_output(['git','show',args.baseline+':src/rm_serial_driver/src/rm_serial_driver.cpp'],cwd=ROOT,text=True)
    a=old.index('        std::vector<AimReference> reference;')
    b=old.index('        reference_yaw =',a)
    old_loop=old[a:b]
    prefix=r'''
#include <algorithm>
#include <cassert>
#include <iostream>
#include <limits>
#include <random>
#include "rm_serial_driver/reference_window.hpp"
using namespace rm_serial_driver;
struct Vec{double x,y,z;};
struct OldTarget{Vec position,velocity;double yaw,v_yaw,radius_1,radius_2,dz;int armors_num;};
std::vector<AimReference> legacy(OldTarget *msg,double message_age,const ReferenceConfig &c){
const std::size_t mpc_horizon_=c.horizon;const double mpc_dt_=c.dt,system_delay_=c.delay;
const double bullet_speed_=c.bullet_speed,gravity_=c.gravity;const auto reference_mode_=c.mode;
'''
    suffix=r'''
return reference;}
int main(){std::mt19937 rng(20261202);std::uniform_real_distribution<double>d(-1,1);
unsigned cases=0,points=0;double max_error=0;
for(int mode=0;mode<2;++mode)for(int i=0;i<300;++i){ReferenceTarget t;
t.x=2+d(rng);t.y=2*d(rng);t.z=d(rng);t.vx=d(rng);t.vy=d(rng);t.vz=.1*d(rng);
t.yaw=3.14*d(rng);t.v_yaw=5*d(rng);t.radius_1=.2;t.radius_2=.25;t.dz=.1;t.armors_num=2+i%3;
ReferenceConfig c;c.mode=mode?AimReferenceMode::LineOfSight:AimReferenceMode::Ballistic;
OldTarget o{{t.x,t.y,t.z},{t.vx,t.vy,t.vz},t.yaw,t.v_yaw,t.radius_1,t.radius_2,t.dz,t.armors_num};
auto a=legacy(&o,.015,c);ReferenceTrace trace;auto b=build_reference_window(t,.015,c,&trace);
assert(a.size()==b.size());for(std::size_t k=0;k<a.size();++k){
max_error=std::max(max_error,std::abs(a[k].yaw-b[k].yaw));max_error=std::max(max_error,std::abs(a[k].pitch-b[k].pitch));
assert(std::abs(a[k].yaw-b[k].yaw)<1e-13 && std::abs(a[k].pitch-b[k].pitch)<1e-13);++points;}++cases;}
std::cout<<"Parity: "<<cases<<" windows, "<<points<<" points; max difference="<<max_error<<'\n';}
'''
    with tempfile.TemporaryDirectory() as folder:
        cpp=Path(folder)/'parity.cpp';exe=Path(folder)/'parity'
        cpp.write_text(prefix+old_loop+suffix)
        subprocess.run(['g++','-std=c++14','-O2','-Wall','-Wextra','-Werror','-UNDEBUG',
                        '-I'+str(ROOT/'src/rm_serial_driver/include'),str(cpp),'-o',str(exe)],check=True)
        subprocess.run([str(exe)],check=True)


if __name__=='__main__':
    main()
