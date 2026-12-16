// Copyright 2023 Open Source Robotics Foundation, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifdef _WIN32
#include <windows.h>
#include <condition_variable>
#include <mutex>
#else
#include <pthread.h>
#include <signal.h>
#endif

#include <cstdio>
#include <iostream>
#include <stdexcept>

#include <zenoh.hxx>
#include <zenoh/api/session.hxx>

#include "../detail/zenoh_config.hpp"

#include "rmw/error_handling.h"
#include "rcutils/env.h"

#ifdef _WIN32
static bool running = true;
static std::mutex run_mutex;
static std::condition_variable run_cv;

BOOL WINAPI quit(DWORD ctrl_type)
{
  (void)ctrl_type;
  running = false;
  run_cv.notify_one();
  return true;
}
#endif

int main(int argc, char ** argv)
{
  (void)argc;
  (void)argv;

#ifndef _WIN32
  // Block SIGINT/SIGTERM before starting Zenoh so worker threads inherit the mask,
  // then handle shutdown synchronously with sigwait() (async-signal-safe).
  sigset_t sigset;
  sigemptyset(&sigset);
  sigaddset(&sigset, SIGINT);
  sigaddset(&sigset, SIGTERM);
  if (pthread_sigmask(SIG_BLOCK, &sigset, nullptr) != 0) {
    std::fprintf(stderr, "Error blocking shutdown signals.\n");
    return 1;
  }
#endif

  // Equivalent to rcutils_set_env_overwrite(ZENOH_LOG_ENV_VAR_STR, ZENOH_LOG_WARN_LEVEL_STR, 0)
  // in modern ROS 2.
  if (getenv(ZENOH_LOG_ENV_VAR_STR) == nullptr) {
    if (!rcutils_set_env(ZENOH_LOG_ENV_VAR_STR, ZENOH_LOG_WARN_LEVEL_STR)) {
      RMW_SET_ERROR_MSG("Error configuring Zenoh logging.");
      return RMW_RET_ERROR;
    }
  }

  // Enable the zenoh built-in logger
  zenoh::try_init_log_from_env();

  std::optional<zenoh::Config> config = rmw_zenoh_cpp::get_z_config(
    rmw_zenoh_cpp::ConfigurableEntity::Router);

  if (!config.has_value()) {
    RMW_SET_ERROR_MSG("Error configuring Zenoh router.");
    return 1;
  }

  zenoh::ZResult result;
  auto session = zenoh::Session::open(
    std::move(config.value()),
    zenoh::Session::SessionOptions::create_default(),
    &result);
  if (result != Z_OK) {
    std::cout << "Error opening Session!" << std::endl;
    return 1;
  }

  std::cout << "Started Zenoh router with id "
            << session.get_zid().to_string()
            << std::endl;

#ifdef _WIN32
  SetConsoleCtrlHandler(quit, TRUE);
  // Wait until it's time to exit.
  std::unique_lock lock(run_mutex);
  run_cv.wait(lock, [] {return !running;});
#else
  // Wait until SIGINT or SIGTERM arrives.
  int sig = 0;
  sigwait(&sigset, &sig);
#endif

  return 0;
}
