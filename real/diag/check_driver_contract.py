#!/usr/bin/env python3
"""Compile actual driver command methods with an in-memory serial sink.

No ROS node, device, or driver process is launched. Requires g++ for this
development check; the driving code's Python dependencies are unchanged.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import re
import subprocess
import sys


def method(source, name):
    marker = 'LimoDriver::' + name + '('
    pos = source.index(marker)
    start = source.rfind('\n', 0, pos) + 1
    opening = source.index('{', pos)
    depth = 1
    end = opening + 1
    while depth and end < len(source):
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    if depth:
        raise ValueError('unbalanced method ' + name)
    return source[start:end]


PREAMBLE = r'''
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
namespace geometry_msgs { namespace msg {
struct Twist { using SharedPtr=std::shared_ptr<Twist>;
 struct XYZ { double x=0,y=0,z=0; }; XYZ linear,angular; };
}}
struct LimoFrame { uint16_t id=0; uint8_t data[8]={}; };
const int MSG_MOTION_COMMAND_ID=0x111;
class LimoDriver {
public:
 enum { MODE_FOUR_DIFF=0, MODE_ACKERMANN=1, MODE_MCNAMU=2 };
 int motion_mode_=MODE_ACKERMANN;
 double wheelbase_=.2,track_=.172,max_inner_angle_=.48869;
 double right_angle_scale_=1.,left_angle_scale_=1.;
 LimoFrame last; int sent=0;
 void sendFrame(const LimoFrame& frame) {last=frame; ++sent;}
 void twistCmdCallback(const geometry_msgs::msg::Twist::SharedPtr msg);
 void setMotionCommand(double,double,double,double);
 double convertCentralAngleToInner(double);
};
'''

MAIN = r'''
int main(int argc,char** argv) {
 if(argc!=2)return 2;
 std::string name=argv[1]; LimoDriver d;
 auto m=std::make_shared<geometry_msgs::msg::Twist>();
 bool zero=false; int sign=0; double expected_speed=0;
 if(name=="stop" || name=="negative_zero") {
  if(name=="negative_zero")m->linear.x=-0.;
  zero=true;
 } else if(name=="near_zero") {
  m->linear.x=1e-9;m->angular.z=.5;zero=true;
 } else if(name=="straight_forward" || name=="straight_reverse") {
  m->linear.x=name=="straight_forward"?.2:-.2;expected_speed=m->linear.x;
 } else if(name.substr(0,4)=="turn" || name.substr(0,5)=="clamp") {
  bool reverse=name.find("reverse")!=std::string::npos;
  bool right=name.find("right")!=std::string::npos;
  m->linear.x=reverse?-.2:.2;
  m->angular.z=(right?-1.:1.)*(name.substr(0,5)=="clamp"?1e6:.2);
  expected_speed=m->linear.x; sign=m->angular.z/m->linear.x>0?1:-1;
 } else if(name=="nan_speed" || name=="inf_yaw" || name=="nan_lateral") {
  m->linear.x=.2;
  if(name=="nan_speed")m->linear.x=std::numeric_limits<double>::quiet_NaN();
  if(name=="inf_yaw")m->angular.z=std::numeric_limits<double>::infinity();
  if(name=="nan_lateral")m->linear.y=std::numeric_limits<double>::quiet_NaN();
  zero=true;
 } else if(name.substr(0,7)=="serial_") {
  double v=.2,w=0.,l=0.,a=0.;
  if(name=="serial_nan_steer")a=std::numeric_limits<double>::quiet_NaN();
  else if(name=="serial_inf_speed")v=std::numeric_limits<double>::infinity();
  else if(name=="serial_over_speed")v=100.;
  else if(name=="serial_under_speed")v=-100.;
  else if(name=="serial_over_yaw")w=100.;
  else return 2;
  d.setMotionCommand(v,w,l,a);zero=true;
 } else return 2;
 if(name.substr(0,7)!="serial_")d.twistCmdCallback(m);
 if(d.sent!=1)throw std::runtime_error("expected one serial command");
 auto val=[&](int i){return static_cast<int16_t>(
     static_cast<uint16_t>(d.last.data[i])<<8|d.last.data[i+1]);};
 if(zero) {
  for(int i=0;i<8;++i)if(d.last.data[i])throw std::runtime_error("stop payload not zero");
 } else {
  if(val(0)!=static_cast<int>(expected_speed*1000.))throw std::runtime_error("speed mismatch");
  if(val(2)!=0||val(4)!=0)throw std::runtime_error("unexpected angular/lateral command");
  const int clamp=static_cast<int>(d.max_inner_angle_/d.right_angle_scale_*1000.);
  if(std::abs(val(6))>clamp)throw std::runtime_error("steering clamp exceeded");
  if(sign && val(6)*sign<=0)throw std::runtime_error("wrong forward/reverse curvature sign");
  if(name.substr(0,5)=="clamp" && std::abs(val(6))!=clamp)
   throw std::runtime_error("expected steering saturation");
  if(name.substr(0,4)=="turn") {
   const double k=std::fabs(m->angular.z/m->linear.x);
   const double angle=std::atan(d.wheelbase_*k/(1.-d.track_*k/2.));
   const int expected=static_cast<int>(angle/d.right_angle_scale_*1000.);
   if(std::abs(val(6))!=expected)throw std::runtime_error("curvature-to-steering mismatch");
  }
  if(!sign && val(6)!=0)throw std::runtime_error("straight steering not zero");
 }
 std::cout<<name<<" PASS\n";
}
'''


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--source', required=True, help='limo_driver.cpp to inspect')
    ap.add_argument('--header', required=True, help='matching limo_driver.h with geometry/calibration constants')
    ap.add_argument('--outdir', required=True, help='new evidence directory')
    args = ap.parse_args()
    source_path = Path(args.source).resolve()
    source = source_path.read_text()
    header_path = Path(args.header).resolve()
    header = header_path.read_text()
    constants = {}
    for name in ('wheelbase_', 'track_', 'max_inner_angle_',
                 'right_angle_scale_', 'left_angle_scale_'):
        found = re.search(r'static\s+constexpr\s+double\s+' + name + r'\s*=\s*([0-9.eE+-]+)\s*;', header)
        if found is None:
            raise ValueError('missing literal driver constant ' + name)
        value = float(found.group(1))
        if not math.isfinite(value) or value <= 0.:
            raise ValueError('invalid driver constant ' + name)
        constants[name] = value
    preamble = PREAMBLE
    for name, value in constants.items():
        preamble, count = re.subn(r'\b' + name + r'=[0-9.eE+-]+', name + '=' + repr(value), preamble)
        if count != 1:
            raise ValueError('fixture constant not unique: ' + name)
    out = Path(args.outdir).resolve()
    out.mkdir(parents=True, exist_ok=False)
    license_text = source[:source.index('#include')]
    harness = license_text + preamble + '\n'.join(method(source, name) for name in
        ('setMotionCommand', 'twistCmdCallback', 'convertCentralAngleToInner')) + MAIN
    (out / 'contract.cpp').write_text(harness)
    command = ['g++', '-std=c++14', '-O1', '-g',
               '-fsanitize=undefined,float-cast-overflow', '-fno-sanitize-recover=all',
               str(out / 'contract.cpp'), '-o', str(out / 'contract')]
    built = subprocess.run(command, capture_output=True, text=True)
    (out / 'compile.log').write_text(built.stdout + built.stderr)
    if built.returncode:
        print(built.stderr, file=sys.stderr)
        return 2
    cases = ['stop', 'negative_zero', 'near_zero', 'straight_forward', 'straight_reverse']
    cases += [kind + '_' + direction + '_' + turn for kind in ('turn', 'clamp')
              for direction in ('forward', 'reverse') for turn in ('left', 'right')]
    cases += ['nan_speed', 'inf_yaw', 'nan_lateral', 'serial_nan_steer',
              'serial_inf_speed', 'serial_over_speed', 'serial_under_speed', 'serial_over_yaw']
    checks = []
    for case in cases:
        run = subprocess.run([str(out / 'contract'), case], capture_output=True, text=True)
        (out / (case + '.log')).write_text(run.stdout + run.stderr)
        checks.append(dict(name=case, passed=run.returncode == 0, exit=run.returncode))
    result = dict(source=str(source_path), sha256=hashlib.sha256(source_path.read_bytes()).hexdigest(),
                  header=str(header_path), header_sha256=hashlib.sha256(header_path.read_bytes()).hexdigest(),
                  constants=constants,
                  pass_all=all(c['passed'] for c in checks), checks=checks,
                  scope='Actual command/serialization methods; stub serial sink; no ROS or hardware')
    (out / 'result.json').write_text(json.dumps(result, indent=2))
    print(json.dumps(result, indent=2))
    return 0 if result['pass_all'] else 1


if __name__ == '__main__':
    sys.exit(main())
