#include <wolf_wbid/wbid/constraints/joint_step_limits.h>

#include <cmath>
#include <limits>
#include <stdexcept>

namespace {

void require(bool condition, const char* message)
{
  if (!condition)
    throw std::runtime_error(message);
}

}  // namespace

int main()
{
  using wolf_wbid::JointStepLimits;
  const JointStepLimits bounded{0.0, 1.0, 2.0};
  double lower = 0.0;
  double upper = 0.0;
  require(bounded.valid(), "Valid arm limits rejected");
  require(bounded.accelerationBounds(0.95, 0.6, 0.1, lower, upper),
          "Expected feasible braking near the upper limit");
  require(std::abs(upper + 2.0) < 1e-10, "Upper position limit must require braking");
  require(bounded.accelerationBounds(0.05, -0.6, 0.1, lower, upper),
          "Expected feasible braking near the lower limit");
  require(std::abs(lower - 2.0) < 1e-10, "Lower position limit must require braking");
  require(!bounded.accelerationBounds(1.0, 3.0, 0.1, lower, upper),
          "Incompatible position and velocity bounds must fail");
  require(!bounded.accelerationBounds(0.5, 0.0, 0.0, lower, upper), "Zero period accepted");
  require(!bounded.accelerationBounds(0.5, std::numeric_limits<double>::quiet_NaN(), 0.1, lower, upper),
          "Nonfinite measurement accepted");

  require(bounded.accelerationBounds(0.95, 0.6, 0.01, lower, upper) &&
          bounded.reserveBrakingMargin(0.95, 0.6, 0.01, lower, upper),
          "Braking margin near the upper limit should be feasible");
  require(std::abs(upper - 15.0) < 1e-10, "Upper margin must taper outgoing speed");
  require(bounded.accelerationBounds(0.05, -0.6, 0.01, lower, upper) &&
          bounded.reserveBrakingMargin(0.05, -0.6, 0.01, lower, upper),
          "Braking margin near the lower limit should be feasible");
  require(std::abs(lower + 15.0) < 1e-10, "Lower margin must taper outgoing speed");

  const auto infinity = std::numeric_limits<double>::infinity();
  const JointStepLimits continuous{-infinity, infinity, 2.0};
  require(continuous.valid(), "Continuous joint limits rejected");
  require(continuous.accelerationBounds(7.0, 1.5, 0.25, lower, upper),
          "Continuous joint was treated as position bounded");
  require(lower == -14.0 && upper == 2.0, "Incorrect continuous joint velocity projection");
  require(continuous.reserveBrakingMargin(7.0, 1.5, 0.25, lower, upper) &&
          lower == -12.0 && upper == 0.0, "Continuous joint should reserve speed without a position limit");
  const JointStepLimits unrestricted{0.0, 1.0, infinity};
  require(!unrestricted.valid(), "Arm joint without a finite velocity limit accepted");
}
