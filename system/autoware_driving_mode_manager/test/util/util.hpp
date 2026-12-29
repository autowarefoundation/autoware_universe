// Copyright 2026 The Autoware Contributors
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

#ifndef UTIL__UTIL_HPP_
#define UTIL__UTIL_HPP_

#include "core/init.hpp"
#include "core/main.hpp"
#include "mock.hpp"

#include <autoware_driving_mode_manager/plugin.hpp>

#include <memory>

struct InitData
{
  MockInterface * mock;
  std::unique_ptr<ManagerInit> init;
};

struct MainData
{
  MockInterface * mock;
  std::unique_ptr<ManagerMain> main;
};

InitData create_init_logic(std::shared_ptr<Plugin> plugin = nullptr);
MainData create_main_logic(std::shared_ptr<Plugin> plugin = nullptr);
void init_logic(ManagerInit & init);
void wait_transition(MockInterface * mock, ManagerMain * main, int loop_limit = 10);

#endif  // UTIL__UTIL_HPP_
