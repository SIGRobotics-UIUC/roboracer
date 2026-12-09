// Copyright 2026 RoboRacer contributors. Licensed under BSD-3-Clause; see ../../LICENSE.
#include <chrono>
#include <limits>
#include <gtest/gtest.h>
#include "vesc_driver/command_watchdog.hpp"

using vesc_driver::CommandWatchdog;
using namespace std::chrono_literals;

TEST(CommandWatchdog, StartupBothInputsExpiryAndRepeatedStops)
{
  CommandWatchdog watchdog(0.2);
  const auto now = CommandWatchdog::Clock::now();
  EXPECT_FALSE(watchdog.fresh(now));
  EXPECT_TRUE(watchdog.speed(-1000.0, now));  // manual reverse is intentional
  EXPECT_FALSE(watchdog.fresh(now));
  EXPECT_TRUE(watchdog.servo(0.5854, now));
  EXPECT_TRUE(watchdog.fresh(now + 199ms));
  EXPECT_FALSE(watchdog.fresh(now + 200ms));
  EXPECT_FALSE(watchdog.fresh(now + 220ms));
  EXPECT_FALSE(watchdog.fresh(now - 1ms));
  watchdog.speed(1000.0, now + 250ms);
  EXPECT_FALSE(watchdog.fresh(now + 250ms));  // servo also must be fresh
  watchdog.servo(0.6, now + 250ms);
  EXPECT_TRUE(watchdog.fresh(now + 250ms));
}

TEST(CommandWatchdog, InvalidCommandsInvalidateState)
{
  CommandWatchdog watchdog(0.2);
  watchdog.speed(100.0);
  watchdog.servo(0.5);
  EXPECT_TRUE(watchdog.fresh());
  EXPECT_FALSE(watchdog.speed(std::numeric_limits<double>::quiet_NaN()));
  EXPECT_FALSE(watchdog.fresh());
  watchdog.speed(100.0);
  EXPECT_FALSE(watchdog.servo(std::numeric_limits<double>::infinity()));
  EXPECT_FALSE(watchdog.fresh());
}

TEST(CommandWatchdog, ReferenceModeAndParameterValidation)
{
  EXPECT_FALSE(CommandWatchdog().enabled());
  EXPECT_TRUE(CommandWatchdog().fresh());
  EXPECT_THROW(CommandWatchdog(-1), std::invalid_argument);
  EXPECT_THROW(CommandWatchdog(std::numeric_limits<double>::quiet_NaN()), std::invalid_argument);
}
