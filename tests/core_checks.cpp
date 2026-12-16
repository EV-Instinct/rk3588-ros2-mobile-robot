#include "instinct/pairing.hpp"
#include <iostream>
#include <stdexcept>
#include <string>

using namespace instinct;
int count = 0;
#define CHECK(x) do { if (!(x)) throw std::runtime_error(#x); ++count; } while(false)
bool near(double x,double y) { return std::abs(x-y) < 1e-8; }

int main() {
  const Ns t = 1000*ms;
  CHECK(plan(t,false,101,.001,true)->output_stamp == t+50*ms);
  CHECK(plan(t,true,101,.001,true)->output_stamp == t-50*ms);
  CHECK(plan(t,true,101,.001,false)->output_stamp == t-100*ms);
  CHECK(plan(t,false,101,.001,false)->output_stamp == t);
  CHECK(!plan(t,true,101,0,true));
  CHECK(!plan(t,false,101,0,true)->deskew);
  CHECK(!plan(t,false,1,.1,false));
  CHECK(!plan(t,false,100,NAN,true));
  CHECK(!plan(t,false,100,-.1,false));
  CHECK(!plan(t,false,101,.01,true));
  CHECK(!plan(2*ms,true,101,.001,true));
  CHECK(near(angle_offset(0,101,1,.1),-.05));
  CHECK(near(angle_offset(50,101,1,.1),0));
  CHECK(near(angle_offset(100,101,-1,.1),-.05));
  CHECK(!usable_rate(t,t-101*ms,1,0));
  CHECK(!usable_rate(t,t,1,.251));
  CHECK(!usable_rate(t,t,0,0));
  CHECK(usable_rate(t,t,.3,0));
  CHECK(!heading(0,0,0,0));
  CHECK(!heading(0,0,NAN,1));
  CHECK(near(*heading(0,0,0,1),0));

  Pairing f;
  auto imu = [&](int i,double y) {return f.imu(t+i*ms,y,t+i*ms);};
  auto pose = [&](int i,double x) {return f.pose(t+i*ms,{x,0,0},t+i*ms);};
  CHECK(!imu(0,3.12));
  CHECK(!pose(10,0));
  CHECK(!imu(20,3.14));
  CHECK(std::string(f.state())=="origin");
  CHECK(!imu(90,-3.12));
  CHECK(!pose(110,.04));
  const auto e = imu(130,-3.10);
  CHECK(e && near(e->pose.x,.04) && near(e->velocity.x,.4));
  CHECK(near(e->pose.yaw,wrap(-3.11-3.13)));
  CHECK(!f.pose(t+110*ms,{.05,0,0},t+130*ms));
  CHECK(std::string(f.state())=="invalid_pose");
  CHECK(!pose(160,NAN));
  CHECK(!imu(180,-3.08));
  CHECK(!pose(190,10));
  CHECK(!imu(200,-3.07));
  CHECK(std::string(f.state())=="outlier");
  CHECK(!f.check(t+461*ms));
  CHECK(!imu(470,0) && !f.active());

  Pairing g;
  g.imu(t,0,t);
  g.pose(t+40*ms,{0,0,0},t+40*ms);
  CHECK(!g.imu(t+81*ms,0,t+81*ms));
  CHECK(std::string(g.state())=="invalid_bracket");
  CHECK(!g.check(t));
  CHECK(std::string(g.state())=="clock_reset");
  CHECK(near(rotate({1,0,0},std::acos(-1.)/2).y,1));
  std::cout << count << " checks passed\n";
}
