// Copyright 2020 F1TENTH Foundation
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//   * Redistributions of source code must retain the above copyright
//     notice, this list of conditions and the following disclaimer.
//
//   * Redistributions in binary form must reproduce the above copyright
//     notice, this list of conditions and the following disclaimer in the
//     documentation and/or other materials provided with the distribution.
//
//   * Neither the name of the {copyright_holder} nor the names of its
//     contributors may be used to endorse or promote products derived from
//     this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

// Local safety integration: pure monotonic command-age state, independently testable.
#ifndef VESC_DRIVER__COMMAND_WATCHDOG_HPP_
#define VESC_DRIVER__COMMAND_WATCHDOG_HPP_

#include <chrono>
#include <cmath>
#include <stdexcept>

namespace vesc_driver
{
class CommandWatchdog
{
public:
  using Clock = std::chrono::steady_clock;
  explicit CommandWatchdog(double timeout = 0.0) : timeout_(timeout)
  {
    if (!std::isfinite(timeout) || timeout < 0.0) {
      throw std::invalid_argument("command_timeout must be finite and nonnegative");
    }
  }
  bool enabled() const {return timeout_ > 0.0;}
  bool speed(double value, Clock::time_point now = Clock::now())
  {
    have_speed_ = std::isfinite(value);
    speed_time_ = now;
    return have_speed_;
  }
  bool servo(double value, Clock::time_point now = Clock::now())
  {
    have_servo_ = std::isfinite(value);
    servo_time_ = now;
    return have_servo_;
  }
  bool fresh(Clock::time_point now = Clock::now()) const
  {
    if (!enabled()) {return true;}
    const double speed_age = std::chrono::duration<double>(now - speed_time_).count();
    const double servo_age = std::chrono::duration<double>(now - servo_time_).count();
    return have_speed_ && have_servo_ && speed_age >= 0.0 && servo_age >= 0.0 &&
           speed_age < timeout_ && servo_age < timeout_;
  }
private:
  double timeout_;
  bool have_speed_{false}, have_servo_{false};
  Clock::time_point speed_time_{}, servo_time_{};
};
}  // namespace vesc_driver
#endif  // VESC_DRIVER__COMMAND_WATCHDOG_HPP_
