// Synthetic constant-turn trajectory. All angular quantities use radians.
#include "instinct/pairing.hpp"
#include <algorithm>
#include <iomanip>
#include <iostream>
#include <stdexcept>

int main() {
  using namespace instinct;
  Pairing filter;
  constexpr double speed = .4, omega = .6;
  constexpr Ns origin = 10'000 * ms;
  int count = 0;
  double peak = 0, heading_error = 0, first_ray = 0, half_period = 0, midpoint = 0;
  std::cout << "time_s,x_m,y_m,reference_x_m,reference_y_m,error_mm\n";
  for (int i=0; i<=2000; ++i) {
    const double t = i*.01;
    const Ns now = origin + (i*10)*ms;
    filter.imu(now,wrap(omega*t),now);
    if (i%10) continue;
    const auto reference = [](double u) {
      return Pose{speed/omega*std::sin(omega*u),
                  speed/omega*(1-std::cos(omega*u)),wrap(omega*u)};
    };
    const auto truth = reference(t);
    auto lidar = truth;
    // Perturb only the reported orientation, keeping world displacement exact.
    lidar.yaw = wrap(lidar.yaw + .002*t);
    const auto e = filter.pose(now,lidar,now);
    if (i == 0) continue;
    if (!e) throw std::runtime_error(filter.state());
    ++count;
    const double error = std::hypot(e->pose.x-truth.x,e->pose.y-truth.y);
    peak = std::max(peak,error);
    heading_error = std::max(heading_error,std::abs(wrap(e->pose.yaw-truth.yaw)));
    if (!(i%100))
      std::cout << std::fixed << std::setprecision(5) << t << ',' << e->pose.x << ','
                << e->pose.y << ',' << truth.x << ',' << truth.y << ',' << error*1000 << '\n';
  }
  // 80 ms beam span with a 100 ms period and a first-ray input.
  for (int i=0;i<101;++i) {
    const auto timing = plan(origin,false,101,.0008,true).value();
    const double dt = i*.0008-.04;
    const auto square = [](double x) {return x*x;};
    first_ray += square(omega*dt);
    midpoint += square(omega*dt-angle_offset(i,101,omega,timing.span));
    half_period += square(omega*dt-angle_offset(i,101,omega,.1));
  }
  std::cerr << std::setprecision(6) << "pairs=" << count << " peak_mm=" << peak*1000
            << " max_yaw_error_rad=" << heading_error << " rms_mrad(raw,period,span)="
            << std::sqrt(first_ray/101)*1000 << ',' << std::sqrt(half_period/101)*1000
            << ',' << std::sqrt(midpoint/101)*1000 << '\n';
  if (count!=200 || peak>.04 || heading_error>1e-8 || midpoint>1e-12)
    throw std::runtime_error("trajectory regression");
}
